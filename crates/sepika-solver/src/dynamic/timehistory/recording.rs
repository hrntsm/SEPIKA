//! 立体時刻歴応答の代表応答・最大値・詳細フレームの記録。
//!
//! - [`auto_record_every`] — 記録フレーム数が概ね 1000 になるよう `record_every` を自動決定
//! - [`ThRecorder`] — 記録の状態機械（層別集計・部材内力包絡・フレーム間引き）
//! - [`member_forces_linear`] / [`member_forces_nonlinear`] — 部材端力分布の算定
//!   （線形は `recover_forces`、非線形は `state_member_forces`）

use super::common::accel_xy_at;
use super::config::GroundMotion;
use super::history::{prepare_history, record_history_step, update_story_drift};
use super::result::{AxialForcePeaks, ResponseHistory, ResponseResult, StoryResponse, ThRecording};
use crate::common::member_response::{ConfirmedTimeHistoryStep, MemberIndices, TimeHistoryBending};
use sepika_core::dof::{DofMap, DOF_PER_NODE};
use sepika_core::ids::ElemId;
use sepika_core::model::{ElementKind, Model};
use sepika_element::behavior::{Ctx, ElementBehavior, LoadedFrameResponse};
use sepika_element::frame::beam::MemberForces;
use sepika_element::frame::member_load::{FrameStrongBendingSpan, LoadedFrameSection};

/// 記録フレーム数が概ね 1000 になるよう `record_every`（間引き係数）を自動決定する。
/// `n_steps` はステップ数（フレーム数は `n_steps+1`）。
pub(crate) fn auto_record_every(n_steps: usize) -> usize {
    (n_steps / 1000).max(1)
}

/// 線形解析用: 全自由節点変位 `u_free` から各要素の部材内力分布を復元する
/// （`model.elements` と同じ並び。`behaviors` は事前に `build_behavior` で
/// 構築済みのもの）。
pub(crate) fn member_forces_linear(
    model: &Model,
    dofmap: &DofMap,
    behaviors: &[Box<dyn ElementBehavior>],
    u_free: &[f64],
) -> Result<Vec<Option<MemberForces>>, String> {
    behaviors
        .iter()
        .zip(&model.elements)
        .map(|(b, elem)| {
            let gdofs = b.global_dofs(dofmap);
            let u_elem = crate::common::elem_loop::gather_u_elem(&gdofs, u_free);
            let forces = b.recover_forces(&u_elem);
            if forces.as_ref().is_some_and(|forces| {
                forces
                    .at
                    .iter()
                    .any(|(xi, f)| !xi.is_finite() || f.iter().any(|v| !v.is_finite()))
            }) {
                return Err(format!(
                    "要素 ID {} の断面位置または断面力に非有限値があります",
                    elem.id.0
                ));
            }
            Ok(forces)
        })
        .collect()
}

pub(crate) struct NonlinearMemberResponse {
    pub forces: Vec<Option<MemberForces>>,
    pub loaded: Vec<Option<LoadedFrameResponse>>,
}

pub(super) fn confirmed_full_span(
    section: &LoadedFrameSection,
    length_mm: f64,
    forces: &MemberForces,
) -> Result<FrameStrongBendingSpan, String> {
    if length_mm != section.length_mm() {
        return Err("指定区間が同じ確定時刻の解析応答の全長と一致しません".into());
    }
    section.full_span_strong_bending(length_mm, forces)
}

impl NonlinearMemberResponse {
    pub fn strong_bending(
        &self,
        index: usize,
        length_mm: f64,
    ) -> Result<FrameStrongBendingSpan, String> {
        let section = self
            .loaded
            .get(index)
            .and_then(Option::as_ref)
            .ok_or("同じ確定時刻の荷重込み部材応答がありません")?;
        let forces = self
            .forces
            .get(index)
            .and_then(Option::as_ref)
            .ok_or("同じ確定時刻の断面力がありません")?;
        confirmed_full_span(&section.section, length_mm, forces)
    }
}

/// 同一試行状態の荷重込み断面力と回復元の応答を返す。欠落・不正応答はエラー。
pub(crate) fn member_forces_nonlinear(
    model: &Model,
    behaviors: &[Box<dyn ElementBehavior>],
) -> Result<NonlinearMemberResponse, sepika_math::solver::SolveError> {
    use sepika_math::solver::SolveError;
    let responses = crate::common::member_recording::member_recording_responses(
        model,
        behaviors,
        "非線形時刻歴解析",
    )
    .map_err(SolveError::InvalidInput)?;
    let ctx = Ctx { model };
    let forces = model
        .elements
        .iter()
        .zip(behaviors)
        .zip(&responses)
        .map(|((elem, behavior), response)| {
            let error = |reason: &str| {
                SolveError::InvalidInput(format!(
                    "要素 ID {} の非線形時刻歴解析部材記録: {reason}",
                    elem.id.0
                ))
            };
            let forces = behavior.state_member_forces(&ctx);
            let required = response.is_some()
                || matches!(elem.kind, ElementKind::Beam | ElementKind::Brace { .. });
            let Some(forces) = forces else {
                return if required {
                    Err(error("部材内力を取得できません"))
                } else {
                    Ok(None)
                };
            };
            if forces.at.is_empty()
                || forces.at.iter().any(|(xi, f)| {
                    !xi.is_finite() || !(0.0..=1.0).contains(xi) || f.iter().any(|v| !v.is_finite())
                })
            {
                return Err(error("断面位置または部材内力が不正です"));
            }
            match response {
                Some(response) => {
                    let positions: Vec<_> = forces.at.iter().map(|(xi, _)| *xi).collect();
                    response
                        .section
                        .recover(&positions)
                        .map(Some)
                        .map_err(|reason| error(&reason))
                }
                None => Ok(Some(forces)),
            }
        })
        .collect::<Result<_, _>>()?;
    Ok(NonlinearMemberResponse {
        forces,
        loaded: responses,
    })
}

/// 部材端力の包絡を更新する（各成分・各評価位置の絶対値最大。符号は極値の符号を保持）。
/// 評価位置数が一致しない場合は短い方の長さまでのみ更新する。
fn merge_peak_member_forces(peak: &mut [Option<MemberForces>], current: &[Option<MemberForces>]) {
    for (p, c) in peak.iter_mut().zip(current.iter()) {
        match (p.as_mut(), c) {
            (Some(pf), Some(cf)) => {
                let n = pf.at.len().min(cf.at.len());
                for i in 0..n {
                    for k in 0..6 {
                        if cf.at[i].1[k].abs() > pf.at[i].1[k].abs() {
                            pf.at[i].1[k] = cf.at[i].1[k];
                        }
                    }
                }
            }
            (None, Some(cf)) => *p = Some(cf.clone()),
            _ => {}
        }
    }
}

/// 部材内力分布を両端 2 点（最小 ξ・最大 ξ）のみへ間引く。
///
/// 包絡 `peak_member_forces` は全評価断面を保持する（本関数は適用しない）。
/// `at` が 2 点以下の要素はそのまま返す。
fn trim_member_forces_to_endpoints(forces: &[Option<MemberForces>]) -> Vec<Option<MemberForces>> {
    forces
        .iter()
        .map(|mf| {
            mf.as_ref().map(|f| {
                if f.at.len() <= 2 {
                    return f.clone();
                }
                let min =
                    f.at.iter()
                        .cloned()
                        .fold(f.at[0], |acc, x| if x.0 < acc.0 { x } else { acc });
                let max =
                    f.at.iter()
                        .cloned()
                        .fold(f.at[0], |acc, x| if x.0 > acc.0 { x } else { acc });
                MemberForces { at: vec![min, max] }
            })
        })
        .collect()
}

/// 階に属する節点の自由 DOF の一覧。
///
/// - `avg`: 階応答の代表値算定に使う当該方向並進 DOF と質量重みの組。
/// - `force`: 層せん断力の慣性力集計に使う DOF。当該方向の並進 DOF のみを含む。
#[derive(Default)]
struct StoryDofGroup {
    avg: Vec<(usize, f64)>,
    force: Vec<usize>,
}

struct StoryFrame {
    shear: Vec<f64>,
    accel: Vec<f64>,
    vel: Vec<f64>,
    disp: Vec<f64>,
}

impl StoryFrame {
    fn record_into(self, story: &mut StoryResponse, weight_above: &[f64], keep_frame: bool) {
        for ((peak, shear), &weight) in story
            .peak_shear_coeff
            .iter_mut()
            .zip(&self.shear)
            .zip(weight_above)
        {
            if weight > 0.0 {
                let coefficient = shear.abs() / weight;
                if coefficient > *peak {
                    *peak = coefficient;
                }
            }
        }
        for (peaks, values) in [
            (&mut story.peak_story_shear, &self.shear),
            (&mut story.peak_floor_accel, &self.accel),
            (&mut story.peak_floor_vel, &self.vel),
            (&mut story.peak_floor_disp, &self.disp),
        ] {
            for (peak, value) in peaks.iter_mut().zip(values) {
                let magnitude = value.abs();
                if magnitude > *peak {
                    *peak = magnitude;
                }
            }
        }
        if keep_frame {
            story.story_shear.push(self.shear);
            story.floor_accel.push(self.accel);
            story.floor_vel.push(self.vel);
            story.floor_disp.push(self.disp);
        }
    }
}

/// 初期点から最終確定点までの代表応答、最大値、詳細フレームを記録する。
/// [`Self::record_step`] は間引きの有無によらず確定点ごとに呼ぶ。
pub(crate) struct ThRecorder<'a, 'env> {
    model: &'a Model,
    dofmap: &'a DofMap,
    wave: &'a GroundMotion,
    m_r: [&'a [f64]; 2],
    observer: Option<(
        &'a mut super::CommittedMemberForcesObserver<'env>,
        MemberIndices<'a>,
    )>,
    record_every: usize,
    n_steps: u64,
    /// `weight_above[i]` = 当該層以上（i 番目〜最上層）の地震用重量の累積和。
    weight_above: Vec<f64>,
    groups_x: Vec<StoryDofGroup>,
    groups_y: Vec<StoryDofGroup>,

    time: Vec<f64>,
    peak_disp_free: Vec<f64>,
    story_drift_angle: Vec<f64>,
    history: ResponseHistory,
    history_mass: f64,

    frame_time: Vec<f64>,
    node_disp: Vec<Vec<[f64; 6]>>,
    member_forces: Vec<Vec<Option<MemberForces>>>,
    peak_member_forces: Vec<Option<MemberForces>>,
    axial_force_peaks: Vec<AxialForcePeaks>,

    story_x: StoryResponse,
    story_y: StoryResponse,
}

impl<'a, 'env> ThRecorder<'a, 'env> {
    /// `wave` は検証済みの地動入力。`m_r` は自由 DOF 空間の `M·r` を X・Y 順に渡す。
    /// `record_every` が `None` の場合は [`auto_record_every`] で自動決定する。
    pub(crate) fn new(
        model: &'a Model,
        dofmap: &'a DofMap,
        wave: &'a GroundMotion,
        m_r: [&'a [f64]; 2],
        record_every: Option<usize>,
        observer: Option<&'a mut super::CommittedMemberForcesObserver<'env>>,
    ) -> Self {
        let n_steps = wave.accel_x.len() - 1;
        let record_every = record_every
            .unwrap_or_else(|| auto_record_every(n_steps))
            .max(1);
        let layers = model.layers();
        let n_story = layers.len();

        let story_repr_z: Vec<f64> = layers
            .iter()
            .map(|layer| {
                let mut sum_z = 0.0;
                let mut cnt = 0.0f64;
                for &nid in &layer.node_ids {
                    if let Some(node) = model.nodes.get(nid.index()) {
                        sum_z += node.coord[2];
                        cnt += 1.0;
                    }
                }
                if cnt > 0.0 {
                    sum_z / cnt
                } else {
                    0.0
                }
            })
            .collect();

        let build_groups = |dir_idx: usize| -> Vec<StoryDofGroup> {
            let mut groups: Vec<StoryDofGroup> = layers
                .iter()
                .map(|layer| {
                    let mut g = StoryDofGroup::default();
                    for &nid in &layer.node_ids {
                        let ni = nid.index();
                        let Some(node) = model.nodes.get(ni) else {
                            continue;
                        };
                        if let Some(a) = dofmap.active(ni * DOF_PER_NODE + dir_idx) {
                            let w = node.mass.map(|m| m[dir_idx]).unwrap_or(0.0).max(0.0);
                            g.avg.push((a as usize, w));
                            g.force.push(a as usize);
                        }
                    }
                    g
                })
                .collect();
            if !groups.is_empty() {
                let mut assigned = vec![false; model.nodes.len()];
                for layer in &layers {
                    for &nid in &layer.node_ids {
                        if let Some(f) = assigned.get_mut(nid.index()) {
                            *f = true;
                        }
                    }
                }
                for (ni, done) in assigned.iter().enumerate() {
                    if *done {
                        continue;
                    }
                    let Some(node) = model.nodes.get(ni) else {
                        continue;
                    };
                    if let Some(a) = dofmap.active(ni * DOF_PER_NODE + dir_idx) {
                        let nearest = story_repr_z
                            .iter()
                            .enumerate()
                            .min_by(|(_, za), (_, zb)| {
                                (node.coord[2] - *za)
                                    .abs()
                                    .partial_cmp(&(node.coord[2] - *zb).abs())
                                    .unwrap_or(std::cmp::Ordering::Equal)
                            })
                            .map(|(i, _)| i);
                        if let Some(i) = nearest {
                            groups[i].force.push(a as usize);
                        }
                    }
                }
            }
            groups
        };

        let weights: Vec<f64> = layers.iter().map(|l| l.weight.unwrap_or(0.0)).collect();
        let mut weight_above = vec![0.0; weights.len()];
        {
            let mut acc = 0.0;
            for i in (0..weights.len()).rev() {
                acc += weights[i];
                weight_above[i] = acc;
            }
        }

        let story = StoryResponse {
            stories: layers.iter().map(|l| l.bottom).collect(),
            story_weight: weights,
            peak_shear_coeff: vec![0.0; n_story],
            peak_story_shear: vec![0.0; n_story],
            peak_floor_accel: vec![0.0; n_story],
            peak_floor_vel: vec![0.0; n_story],
            peak_floor_disp: vec![0.0; n_story],
            ..Default::default()
        };

        let (history, history_mass) = prepare_history(model, dofmap, wave, m_r);
        Self {
            model,
            dofmap,
            wave,
            m_r,
            observer: observer.map(|observer| (observer, MemberIndices::new(model))),
            record_every,
            n_steps: n_steps as u64,
            weight_above,
            groups_x: build_groups(0),
            groups_y: build_groups(1),
            time: Vec::with_capacity(n_steps + 1),
            peak_disp_free: vec![0.0; dofmap.n_active()],
            story_drift_angle: vec![0.0; model.layer_count()],
            history,
            history_mass,
            frame_time: Vec::new(),
            node_disp: Vec::new(),
            member_forces: Vec::new(),
            peak_member_forces: vec![None; model.elements.len()],
            axial_force_peaks: vec![AxialForcePeaks::default(); model.elements.len()],
            story_x: story.clone(),
            story_y: story,
        }
    }

    /// 階ごとの層せん断力・階絶対加速度・階速度・階変位を求める（1 方向分）。
    /// `m_r` は当該方向の `M·r`（自由 DOF 空間）、`ma_free` は自由 DOF 空間の
    /// `M·a_free`（[`super::common::sparse_matvec_into`] で 1 ステップに 1 回だけ
    /// 算定したものを共有する）、`xg` は当該時刻・当該方向の地動加速度。
    ///
    /// 層せん断力は「当該層以上に属する節点の並進 DOF の慣性力」の累積の符号反転
    /// （節点慣性力ベクトル `f_abs = M·a_free + ẍg・M・r` の当該方向並進成分のみを
    /// 集計、`history::record_history_step` のベースシアと同じ定義）。
    #[allow(clippy::too_many_arguments)]
    fn compute_story_dir(
        groups: &[StoryDofGroup],
        m_r: &[f64],
        u_free: &[f64],
        v_free: &[f64],
        a_free: &[f64],
        ma_free: &[f64],
        xg: f64,
    ) -> StoryFrame {
        let n = groups.len();
        let mut level_force = vec![0.0; n];
        let mut accel = vec![0.0; n];
        let mut vel = vec![0.0; n];
        let mut disp = vec![0.0; n];
        for (i, g) in groups.iter().enumerate() {
            if g.avg.is_empty() && g.force.is_empty() {
                continue;
            }
            let (mut total_w, mut sum_a, mut sum_v, mut sum_u) = (0.0, 0.0, 0.0, 0.0);
            let (mut simple_a, mut simple_v, mut simple_u) = (0.0, 0.0, 0.0);
            for &(dof, w) in &g.avg {
                let a_abs = a_free.get(dof).copied().unwrap_or(0.0) + xg;
                let v_val = v_free.get(dof).copied().unwrap_or(0.0);
                let u_val = u_free.get(dof).copied().unwrap_or(0.0);
                simple_a += a_abs;
                simple_v += v_val;
                simple_u += u_val;
                sum_a += w * a_abs;
                sum_v += w * v_val;
                sum_u += w * u_val;
                total_w += w;
            }
            if total_w > 0.0 {
                accel[i] = sum_a / total_w;
                vel[i] = sum_v / total_w;
                disp[i] = sum_u / total_w;
            } else if !g.avg.is_empty() {
                let cnt = g.avg.len() as f64;
                accel[i] = simple_a / cnt;
                vel[i] = simple_v / cnt;
                disp[i] = simple_u / cnt;
            }
            let mut lf = 0.0;
            for &dof in &g.force {
                let f_abs = ma_free.get(dof).copied().unwrap_or(0.0)
                    + xg * m_r.get(dof).copied().unwrap_or(0.0);
                lf += f_abs;
            }
            level_force[i] = lf;
        }
        let mut shear = vec![0.0; n];
        let mut acc = 0.0;
        for i in (0..n).rev() {
            acc += level_force[i];
            shear[i] = -acc;
        }
        StoryFrame {
            shear,
            accel,
            vel,
            disp,
        }
    }

    pub(crate) fn observe(
        &mut self,
        step: u64,
        time_s: f64,
        applied_long_term: bool,
        forces: &[Option<MemberForces>],
        loaded: &[Option<LoadedFrameResponse>],
        bending: &TimeHistoryBending<'_>,
    ) {
        if let Some((observer, members)) = &mut self.observer {
            observer(&ConfirmedTimeHistoryStep {
                members,
                step,
                time_s,
                applied_long_term,
                forces,
                loaded,
                bending,
            });
        }
    }

    /// 1 ステップ分の記録を追加する。`step` は確定した時刻ステップ番号
    /// （0 が初期状態、`n_steps` が最終ステップ）。`u_free`/`v_free`/`a_free` は
    /// 自由 DOF 空間の変位・速度・加速度。`ma_free` は同じ空間での相対慣性力。
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn record_step(
        &mut self,
        step: u64,
        time: f64,
        ma_free: &[f64],
        u_free: &[f64],
        v_free: &[f64],
        a_free: &[f64],
        member_forces_now: &[Option<MemberForces>],
    ) {
        let ground_accel = accel_xy_at(self.wave, step as usize);
        self.time.push(time);
        for (peak, disp) in self.peak_disp_free.iter_mut().zip(u_free) {
            *peak = peak.max(disp.abs());
        }
        update_story_drift(self.model, self.dofmap, u_free, &mut self.story_drift_angle);
        record_history_step(
            &mut self.history,
            self.model,
            self.dofmap,
            self.history_mass,
            u_free,
            ma_free,
            ground_accel,
        );

        merge_peak_member_forces(&mut self.peak_member_forces, member_forces_now);
        for (peaks, forces) in self.axial_force_peaks.iter_mut().zip(member_forces_now) {
            if let Some(forces) = forces {
                peaks.record(time, forces);
            }
        }

        let keep_frame = self.frame_time.is_empty()
            || step.is_multiple_of(self.record_every as u64)
            || step == self.n_steps;
        let (xg_x, xg_y) = ground_accel;
        for (groups, m_r, xg, story) in [
            (&self.groups_x, self.m_r[0], xg_x, &mut self.story_x),
            (&self.groups_y, self.m_r[1], xg_y, &mut self.story_y),
        ] {
            Self::compute_story_dir(groups, m_r, u_free, v_free, a_free, ma_free, xg).record_into(
                story,
                &self.weight_above,
                keep_frame,
            );
        }

        if keep_frame {
            self.frame_time.push(time);
            self.node_disp
                .push(self.dofmap.expand_to_nodes(u_free, self.model.nodes.len()));
            self.member_forces
                .push(trim_member_forces_to_endpoints(member_forces_now));
        }
    }

    /// 全ステップの代表応答・最大値と、間引き後の詳細フレームを返す。
    pub(crate) fn finish(
        self,
        nonlinear: bool,
        applied_long_term: bool,
        wall_capacities: Vec<(ElemId, [f64; 2])>,
    ) -> ResponseResult {
        let recording = ThRecording {
            record_every: self.record_every,
            frame_time: self.frame_time,
            node_disp: self.node_disp,
            story_x: self.story_x,
            story_y: self.story_y,
            member_forces: self.member_forces,
            peak_member_forces: self.peak_member_forces,
            axial_force_peaks: self.axial_force_peaks,
        };
        ResponseResult {
            wall_capacities,
            rc_wall_shear_method: self.model.stress_cfg.rc_wall_shear_method,
            non_converged_steps: 0,
            time: self.time,
            peak_disp: self
                .dofmap
                .expand_to_nodes(&self.peak_disp_free, self.model.nodes.len()),
            story_drift_angle: self.story_drift_angle,
            history: self.history,
            recording: Some(recording),
            nonlinear,
            applied_long_term,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sepika_core::dof::Dof6Mask;
    use sepika_core::ids::{ElemId, MaterialId, NodeId, SectionId, StoryId};
    use sepika_core::model::{
        ElementData, ElementKind, EndCondition, ForceRegime, LocalAxis, Material, MaterialCategory,
        Node, Section, Story,
    };

    #[test]
    fn axial_force_peaks_keep_both_signs_with_concurrent_forces_without_frame_decimation() {
        let model = two_story_density_mass_model(7.85e-9);
        let dofmap = DofMap::build(&model);
        let zeros = vec![0.0; dofmap.n_active()];
        let wave = GroundMotion {
            dt: 1.0,
            accel_x: vec![0.0; 5],
            accel_y: None,
            accel_theta: None,
        };
        let forces = |n, mz, middle_n| {
            vec![
                Some(MemberForces {
                    at: vec![
                        (0.0, [n, 0.0, 0.0, 0.0, 0.0, mz]),
                        (0.5, [middle_n, 0.0, 0.0, 0.0, 0.0, -mz]),
                        (1.0, [n, 0.0, 0.0, 0.0, 0.0, mz]),
                    ],
                }),
                None,
            ]
        };
        let history = [
            forces(0.0, 0.0, 0.0),
            forces(-3_322_800.0, 10_000_000.0, -2.0),
            forces(3_400_000.0, 0.0, 3.0),
            forces(-3_322_800.0, 11_000_000.0, -4.0),
            forces(0.0, 0.0, 0.0),
        ];
        let record_all = |every| {
            let mut recorder =
                ThRecorder::new(&model, &dofmap, &wave, [&zeros, &zeros], Some(every), None);
            for (step, member_forces) in history.iter().enumerate() {
                recorder.record_step(
                    step as u64,
                    step as f64,
                    &zeros,
                    &zeros,
                    &zeros,
                    &zeros,
                    member_forces,
                );
            }
            recorder.finish(false, false, Vec::new()).recording.unwrap()
        };
        for (every, expected_frames) in [(1, vec![0.0, 1.0, 2.0, 3.0, 4.0]), (4, vec![0.0, 4.0])] {
            let recording = record_all(every);
            assert_eq!(recording.frame_time, expected_frames);
            let envelope = recording.peak_member_forces[0].as_ref().unwrap();
            assert_eq!(
                envelope.at[0].1,
                [3_400_000.0, 0.0, 0.0, 0.0, 0.0, 11_000_000.0]
            );
            let snapshots = &recording.axial_force_peaks[0].snapshots;
            assert_eq!(snapshots.len(), 3);
            for (snapshot, step, positions) in [
                (&snapshots[0], 1, &[0, 2][..]),
                (&snapshots[1], 2, &[0, 1, 2][..]),
                (&snapshots[2], 3, &[1][..]),
            ] {
                assert_eq!(snapshot.time, step as f64);
                assert_eq!(&snapshot.forces, history[step][0].as_ref().unwrap());
                assert_eq!(snapshot.positions, positions);
            }
            assert!(recording.axial_force_peaks[1].snapshots.is_empty());
        }
    }

    /// 密度による一貫質量を持つ 2 層（3 節点）の柱列。曲げ回転（Ry）を解放し、一貫質量行列の並進-回転連成を有効にする。
    fn two_story_density_mass_model(density: f64) -> Model {
        let free_ux_ry = Dof6Mask(0b101110);
        Model {
            nodes: vec![
                Node {
                    id: NodeId(0),
                    coord: [0.0, 0.0, 0.0],
                    restraint: Dof6Mask::FIXED,
                    mass: None,
                    story: None,
                    support_spring: None,
                },
                Node {
                    id: NodeId(1),
                    coord: [0.0, 0.0, 3000.0],
                    restraint: free_ux_ry,
                    mass: None,
                    story: Some(StoryId(1)),
                    support_spring: None,
                },
                Node {
                    id: NodeId(2),
                    coord: [0.0, 0.0, 6000.0],
                    restraint: free_ux_ry,
                    mass: None,
                    story: Some(StoryId(2)),
                    support_spring: None,
                },
            ],
            elements: vec![
                ElementData {
                    id: ElemId(0),
                    kind: ElementKind::Beam,
                    nodes: smallvec::smallvec![NodeId(0), NodeId(1)],
                    section: Some(SectionId(0)),
                    local_axis: LocalAxis {
                        ref_vector: [1.0, 0.0, 0.0],
                    },
                    end_cond: [EndCondition::Fixed, EndCondition::Fixed],
                    force_regime: ForceRegime::default(),
                    rigid_zone: Default::default(),
                    end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
                    plastic_zone: None,
                    spring: None,
                },
                ElementData {
                    id: ElemId(1),
                    kind: ElementKind::Beam,
                    nodes: smallvec::smallvec![NodeId(1), NodeId(2)],
                    section: Some(SectionId(0)),
                    local_axis: LocalAxis {
                        ref_vector: [1.0, 0.0, 0.0],
                    },
                    end_cond: [EndCondition::Fixed, EndCondition::Fixed],
                    force_regime: ForceRegime::default(),
                    rigid_zone: Default::default(),
                    end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
                    plastic_zone: None,
                    spring: None,
                },
            ],
            sections: vec![Section {
                frame_use: Some(sepika_core::model::FrameSectionUse::Column),
                id: SectionId(0),
                name: "col".into(),
                area: 10000.0,
                iy: 8.333e6,
                iz: 8.333e6,
                j: 1.0e6,
                depth: 100.0,
                width: 100.0,
                as_y: 0.0,
                as_z: 0.0,
                floor: None,
                panel_thickness: None,
                thickness: None,
                shape: None,
                material: Some(MaterialId(0)),
                rebar_material: None,
                shear_rebar_material: None,
                property_basis: Default::default(),
            }],
            materials: vec![Material {
                strength_factor: None,
                concrete_class: Default::default(),
                id: MaterialId(0),
                name: "steel".into(),
                category: MaterialCategory::Steel,
                young: 205000.0,
                poisson: 0.3,
                density,
                shear: None,
                fc: None,
                fy: None,
            }],
            stories: vec![
                Story {
                    wall_weights: Vec::new(),
                    level_kind: Default::default(),
                    structure: Default::default(),
                    id: StoryId(0),
                    name: "1F".into(),
                    elevation: Some(0.0),
                    sl_offset_mm: Some(0.0),
                    node_ids: vec![NodeId(0)],
                    seismic_weight: None,
                    weight_override: None,
                    dynamic_mass: None,
                    standard_floor_load: None,
                    column_finish_area_weight: 0.0,
                    fireproof: Default::default(),
                },
                Story {
                    wall_weights: Vec::new(),
                    level_kind: Default::default(),
                    structure: Default::default(),
                    id: StoryId(1),
                    name: "2F".into(),
                    elevation: Some(3000.0),
                    sl_offset_mm: Some(0.0),
                    node_ids: vec![NodeId(1)],
                    seismic_weight: Some(1000.0),
                    weight_override: None,
                    dynamic_mass: None,
                    standard_floor_load: None,
                    column_finish_area_weight: 0.0,
                    fireproof: Default::default(),
                },
                Story {
                    wall_weights: Vec::new(),
                    level_kind: Default::default(),
                    structure: Default::default(),
                    id: StoryId(2),
                    name: "3F".into(),
                    elevation: Some(6000.0),
                    sl_offset_mm: Some(0.0),
                    node_ids: vec![NodeId(2)],
                    seismic_weight: Some(1000.0),
                    weight_override: None,
                    dynamic_mass: None,
                    standard_floor_load: None,
                    column_finish_area_weight: 0.0,
                    fireproof: Default::default(),
                },
            ],
            ..Default::default()
        }
    }

    /// 2 層・一貫質量モデルの層せん断力と階変位は、並進応答だけを集計する。
    #[test]
    fn test_story_shear_sum_matches_base_shear_with_consistent_mass() {
        let model = two_story_density_mass_model(7.85e-9);
        let dofmap = DofMap::build(&model);
        let reducer = crate::common::constraint::Reducer::build(&model, &dofmap);

        let damping = crate::dynamic::damping::Damping::StiffnessProportional {
            h: 0.02,
            omega: 10.0,
            basis: crate::dynamic::damping::StiffnessKind::Initial,
        };
        let dt = 0.001;
        let n_steps = 30;
        let wave = super::super::GroundMotion {
            dt,
            accel_x: {
                let mut a = vec![0.0; n_steps];
                a[0] = 2000.0;
                a[1] = -1000.0;
                a
            },
            accel_y: None,
            accel_theta: None,
        };
        let newmark = super::super::NewmarkCfg {
            beta: 0.25,
            gamma: 0.5,
            dt,
        };

        let result = super::super::linear_time_history_analysis(
            &model,
            &dofmap,
            &reducer,
            &wave,
            &newmark,
            &damping,
            &[0.0],
            &[0.0],
            None,
        )
        .expect("should run");

        let recording = result.recording.expect("recording");
        assert_eq!(recording.story_x.stories.len(), 2);
        assert_eq!(
            recording.story_x.floor_disp.len(),
            recording.frame_time.len()
        );
        assert_eq!(recording.node_disp.len(), recording.frame_time.len());
        let mut nontrivial_translation = [false; 2];
        let mut checked = 0;
        for (k, &t) in recording.frame_time.iter().enumerate() {
            // 時刻を再計算すると丸め誤差で一致しないため、記録済みの刻みそのものを照合する。
            let Some(step) = result.time.iter().position(|&tt| tt == t) else {
                continue;
            };
            assert_eq!(recording.story_x.floor_disp[k].len(), 2);
            for (layer, nontrivial) in nontrivial_translation.iter_mut().enumerate() {
                let node = &recording.node_disp[k][layer + 1];
                assert_eq!(recording.story_x.floor_disp[k][layer], node[0]);
                *nontrivial |= node[0].abs() > 1e-9 && (node[0] - node[4]).abs() > 1e-9;
            }
            let layer0_shear = recording.story_x.story_shear[k][0];
            let expected = result.history.base_shear[step];
            assert!(
                (layer0_shear - expected).abs() < expected.abs().max(1.0) * 1e-6,
                "frame {k} (t={t}): layer0 shear {layer0_shear} should match base shear {expected}"
            );
            checked += 1;
        }
        assert_eq!(checked, recording.frame_time.len());
        assert_eq!(nontrivial_translation, [true; 2]);
    }
}
