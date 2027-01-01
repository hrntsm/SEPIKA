//! 部材照査から参照する確定解析応答。

use std::collections::HashMap;

use sepika_core::ids::{ElemId, LoadCaseId};
use sepika_core::model::{ElementData, MemberLoad, MemberLoadKind, Model, RigidZone};
use sepika_element::behavior::LoadedFrameResponse;
use sepika_element::frame::beam::MemberForces;
use sepika_element::frame::member_load::{
    confirm_frame_recorded_section_cut, frame_point_load_right_forces, frame_strong_bending_span,
    girder_bending_intervals, verified_frame_strong_section_response,
    verified_girder_section_response, FrameStrongBendingSpan, LoadedFrameSection, MomentJump,
};
use sepika_element::transform::LocalFrame;

/// 応答を確定した荷重状態と解析時点。
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum ConfirmedLoadState<'a> {
    /// 荷重ケース ID と係数。時点は線形静的解析の最終結果。
    LinearStatic(&'a [(LoadCaseId, f64)]),
    /// 実行内の確定ステップ、時刻 \[s\]、長期初期載荷の設定。
    TimeHistory {
        step: u64,
        time_s: f64,
        applied_long_term: bool,
    },
}

/// 同じ解析結果・荷重状態・時点における一部材の応答。
pub struct ConfirmedMemberResponse<'a> {
    id: ElemId,
    state: ConfirmedLoadState<'a>,
    forces: Option<&'a MemberForces>,
    loaded_section: Option<(&'a LoadedFrameSection, &'a RigidZone)>,
    bending: BendingSource<'a>,
}

enum BendingSource<'a> {
    Static(&'a StaticMemberLoads<'a>, &'a ElementData),
    TimeHistory(&'a TimeHistoryBending<'a>, usize),
}

impl ConfirmedMemberResponse<'_> {
    pub fn member_id(&self) -> ElemId {
        self.id
    }

    pub fn load_state(&self) -> ConfirmedLoadState<'_> {
        self.state
    }

    /// 解析が指定の評価位置 ξ で記録した局所 [N, Qy, Qz, Mx, My, Mz] [N, N·mm]。物理位置や切断側を選ぶ API ではない。
    /// 集中部材荷重の切断側を確定できなければエラー。非線形時刻歴では同じ確定時刻の荷重込み応答で確認する。
    /// 欠落・重複・非有限値は補わない。
    pub fn recorded_section_forces(&self, xi: f64) -> Result<[f64; 6], &'static str> {
        require_finite_section(self.recorded_section_sample(xi)?)
    }

    /// 指定した評価位置と切断側を照合し、取得できない局所断面力成分を欠落として返す。
    pub fn recorded_section_components(&self, xi: f64) -> Result<[Option<f64>; 6], &'static str> {
        Ok(available_section_components(
            self.recorded_section_sample(xi)?,
        ))
    }

    fn recorded_section_sample(&self, xi: f64) -> Result<[f64; 6], &'static str> {
        let forces = self.forces.ok_or("部材の解析断面力がありません")?;
        if let BendingSource::Static(loads, elem) = self.bending {
            return loads.recorded_section_sample(elem, forces, xi);
        }
        let local = recorded_forces_at(forces, xi)?;
        if let Some((section, rigid_zone)) = self.loaded_section {
            section.confirm_recorded_section_cut(xi, rigid_zone)?;
        }
        Ok(local)
    }

    /// 両実材端を補剛端とする強軸曲げ分布と、照査範囲の最大曲げ位置の断面力を返す。
    /// 座標はi端起点 \[mm\]。時刻歴では解析応答の全長と厳密に一致する区間のみ指定できる。
    /// 分布の不足は `unverified_distribution` またはエラーで返す。
    pub fn strong_bending_span(
        &self,
        bounds_mm: [f64; 2],
        check_mm: [f64; 2],
    ) -> Result<FrameStrongBendingSpan, String> {
        let [start_mm, length_mm] = bounds_mm;
        if start_mm != 0.0 {
            return Err("単一補剛区間はi端から指定してください".into());
        }
        match self.bending {
            BendingSource::Static(loads, elem) => loads.recover_strong_bending_span(
                elem,
                length_mm,
                check_mm,
                self.forces.ok_or("部材の解析断面力がありません")?,
            ),
            BendingSource::TimeHistory(bending, index) => {
                if check_mm != bounds_mm {
                    return Err("時刻歴の補剛区間と照査範囲は両実材端間のみ指定できます".into());
                }
                bending(index, length_mm)
            }
        }
    }

    /// 両実材端を含む境界で区切った各補剛区間の曲げ分布を、境界順に返す。
    /// 座標はi端起点 \[mm\]。線形静的応答のみ。
    pub fn strong_bending_intervals(
        &self,
        boundaries_mm: &[f64],
        check_mm: [f64; 2],
    ) -> Result<Vec<FrameStrongBendingSpan>, String> {
        let BendingSource::Static(loads, elem) = self.bending else {
            return Err("複数補剛区間の曲げ分布は線形静的応答のみ取得できます".into());
        };
        loads.recover_strong_bending_intervals(
            elem,
            boundaries_mm,
            check_mm,
            self.forces.ok_or("部材の解析断面力がありません")?,
        )
    }
}

/// 同じ準備済み架構に対する単独ケースごとの取付位置と局所モーメント差。
#[derive(Default)]
pub struct GirderMoments(pub HashMap<LoadCaseId, HashMap<ElemId, Vec<MomentJump>>>);

impl GirderMoments {
    pub fn combine(
        &self,
        terms: &[(LoadCaseId, f64)],
    ) -> Result<HashMap<ElemId, Vec<MomentJump>>, &'static str> {
        self.combine_with(terms, |_, _| 1.)
    }

    fn combine_with(
        &self,
        terms: &[(LoadCaseId, f64)],
        multiplier: impl Fn(LoadCaseId, ElemId) -> f64,
    ) -> Result<HashMap<ElemId, Vec<MomentJump>>, &'static str> {
        let mut combined = HashMap::<ElemId, Vec<MomentJump>>::new();
        let mut count = None;
        for &(case, factor) in terms {
            if factor == 0. || self.0.is_empty() {
                continue;
            }
            let rows = self
                .0
                .get(&case)
                .ok_or("構成ケースの伝達モーメントがありません")?;
            if *count.get_or_insert(rows.len()) != rows.len() {
                return Err("構成ケース間で取付部材が一致しません");
            }
            for (&id, points) in rows {
                let factor = factor * multiplier(case, id);
                let values = combined.entry(id).or_insert_with(|| {
                    points
                        .iter()
                        .map(|p| MomentJump {
                            x_mm: p.x_mm,
                            delta_nmm: [0.; 3],
                        })
                        .collect()
                });
                if values.len() != points.len() {
                    return Err("構成ケース間で取付点数が一致しません");
                }
                for (sum, p) in values.iter_mut().zip(points) {
                    if sum.x_mm != p.x_mm {
                        return Err("構成ケース間で取付位置が一致しません");
                    }
                    for (v, m) in sum.delta_nmm.iter_mut().zip(p.delta_nmm) {
                        *v += factor * m;
                        if !v.is_finite() {
                            return Err("伝達モーメントが非有限です");
                        }
                    }
                }
            }
            if rows.len() != combined.len() {
                return Err("構成ケース間で取付部材が一致しません");
            }
        }
        Ok(combined)
    }
}

/// 線形静的解析の荷重ケース・荷重係数による部材荷重の索引。
pub struct StaticMemberLoads<'a> {
    moments: HashMap<ElemId, Vec<MomentJump>>,
    attachment_cuts: Option<&'a HashMap<ElemId, Vec<f64>>>,
    model: &'a Model,
    terms: &'a [(LoadCaseId, f64)],
    by_member: HashMap<ElemId, Vec<(f64, &'a MemberLoad)>>,
}

fn recorded_forces_at(forces: &MemberForces, xi: f64) -> Result<[f64; 6], &'static str> {
    let mut matches = forces.at.iter().filter(|(x, _)| *x == xi);
    let &(_, local) = matches
        .next()
        .ok_or("指定した評価位置の解析断面力がありません")?;
    if matches.next().is_some() {
        return Err("同一評価位置の断面力が重複しています");
    }
    Ok(local)
}

fn require_finite_section(local: [f64; 6]) -> Result<[f64; 6], &'static str> {
    if local.iter().any(|v| !v.is_finite()) {
        return Err("断面力が非有限です");
    }
    Ok(local)
}

fn available_section_components(local: [f64; 6]) -> [Option<f64>; 6] {
    local.map(|value| value.is_finite().then_some(value))
}

impl<'a> StaticMemberLoads<'a> {
    /// 部材ごとの追加倍率を部材荷重と取付点の伝達分に共通適用する。
    pub fn for_girders(
        model: &'a Model,
        terms: Option<&'a [(LoadCaseId, f64)]>,
        cases: &GirderMoments,
        multiplier: impl Fn(LoadCaseId, ElemId) -> f64,
    ) -> Result<Self, &'static str> {
        let terms = Self::required_terms(terms)?;
        let mut loads = Self::from_effective_terms(model, terms, &multiplier)?;
        loads.moments = cases.combine_with(terms, multiplier)?;
        Ok(loads)
    }

    /// 元材の i 端からの全長比。接続条件のない部材は空。
    pub fn attachment_positions(&self, id: ElemId) -> &[f64] {
        self.attachment_cuts
            .and_then(|by_id| by_id.get(&id))
            .map_or(&[], Vec::as_slice)
    }

    pub fn moment_jumps(&self, id: ElemId) -> &[MomentJump] {
        self.moments.get(&id).map_or(&[], Vec::as_slice)
    }

    /// 区間応答から全長比×材長の左極限を直接回収し、釣合いを照合した取付断面だけを指定する。
    pub fn with_attachment_cuts(mut self, cuts: &'a HashMap<ElemId, Vec<f64>>) -> Self {
        self.attachment_cuts = Some(cuts);
        self
    }

    /// `model` と `terms` は対象の解析と同じ入力を指定する。由来が不明ならエラー。
    pub fn from_terms(
        model: &'a Model,
        terms: Option<&'a [(LoadCaseId, f64)]>,
    ) -> Result<Self, &'static str> {
        Self::from_effective_terms(model, Self::required_terms(terms)?, |_, _| 1.)
    }

    fn required_terms(
        terms: Option<&'a [(LoadCaseId, f64)]>,
    ) -> Result<&'a [(LoadCaseId, f64)], &'static str> {
        terms
            .filter(|terms| !terms.is_empty())
            .ok_or("解析応答と同じ荷重ケース・荷重組合せの由来が未確認です")
    }

    fn from_effective_terms(
        model: &'a Model,
        terms: &'a [(LoadCaseId, f64)],
        multiplier: impl Fn(LoadCaseId, ElemId) -> f64,
    ) -> Result<Self, &'static str> {
        let mut by_member = HashMap::<_, Vec<_>>::new();
        for &(id, factor) in terms {
            let mut cases = model.load_cases.iter().filter(|case| case.id == id);
            let case = cases.next().ok_or("解析に用いた荷重ケースがありません")?;
            if cases.next().is_some() || !factor.is_finite() {
                return Err("荷重ケースIDまたは荷重係数が不正です");
            }
            if factor != 0.0 {
                for load in &case.member {
                    let factor = factor * multiplier(id, load.elem);
                    if !factor.is_finite() {
                        return Err("部材荷重の倍率が非有限です");
                    }
                    by_member.entry(load.elem).or_default().push((factor, load));
                }
            }
        }
        Ok(Self {
            model,
            terms,
            by_member,
            attachment_cuts: None,
            moments: HashMap::new(),
        })
    }

    pub fn for_member(&self, id: ElemId) -> &[(f64, &'a MemberLoad)] {
        self.by_member.get(&id).map_or(&[], Vec::as_slice)
    }

    /// 実材軸上の荷重とQy・Mz [N, N·mm] の釣合いを照合する。解析・荷重状態の由来は呼出側で確認する。
    pub fn recover_strong_section_response(
        &self,
        elem: &ElementData,
        forces: &MemberForces,
    ) -> Result<LoadedFrameSection, String> {
        let length_mm = self.model.member_length(elem);
        let frame = self.frame(elem, length_mm)?;
        if let Some(jumps) = self.moments.get(&elem.id) {
            return verified_girder_section_response(
                &frame,
                length_mm,
                self.for_member(elem.id),
                forces,
                jumps,
            );
        }
        verified_frame_strong_section_response(&frame, length_mm, self.for_member(elem.id), forces)
    }

    /// i端側として記録した断面力 [N, N·mm] に、同一検定位置の集中荷重を反映する。
    /// 検定位置 `xi` は全長比。正味の跳びがなければNone。
    pub fn point_load_right_forces(
        &self,
        elem: &ElementData,
        xi: f64,
        left: [Option<f64>; 6],
    ) -> Result<Option<[Option<f64>; 6]>, &'static str> {
        let length_mm = self.model.member_length(elem);
        let loads = self.for_member(elem.id);
        let position_mm = xi * length_mm;
        let moment = self
            .moment_jumps(elem.id)
            .iter()
            .find(|j| j.x_mm == position_mm && j.delta_nmm != [0.; 3]);
        if moment.is_none() && !loads.iter().any(|(_, load)| {
            matches!(load.kind, MemberLoadKind::Point { a, p } if a == position_mm && p != 0.0)
        }) {
            return Ok(None);
        }
        self.confirm_recorded_section_cut(elem, xi)?;
        let frame = self
            .frame(elem, length_mm)
            .map_err(|_| "部材の実材軸を確認できません")?;
        let forces =
            frame_point_load_right_forces(&frame, position_mm, loads.iter().copied(), left)?;
        if elem.kind == sepika_core::model::ElementKind::Brace {
            return Ok(forces.filter(|r| r[0] != left[0]).map(|r| {
                let mut axial = left;
                axial[0] = r[0];
                axial
            }));
        }
        let Some(jump) = moment else {
            return Ok(forces);
        };
        let mut right = forces.unwrap_or(left);
        for (v, delta) in right[3..].iter_mut().zip(jump.delta_nmm) {
            if let Some(m) = v {
                *m += delta;
                if !m.is_finite() {
                    return Err("取付点のj端側モーメントが非有限です");
                }
            }
        }
        Ok(Some(right))
    }

    /// 同じ部材・荷重状態と照合済みの断面力から評価位置 ξ の局所断面力 [N, N·mm] を取得する。
    /// 荷重点と評価断面の実距離が一致する記録は左極限。欠落・重複・非有限値・切断側不明はエラー。
    /// 解析の由来は認定しない。
    pub fn recorded_section_forces(
        &self,
        elem: &ElementData,
        forces: &MemberForces,
        xi: f64,
    ) -> Result<[f64; 6], &'static str> {
        require_finite_section(self.recorded_section_sample(elem, forces, xi)?)
    }

    /// 同じ評価位置・切断側で取得できない局所断面力成分は欠落として返す。応答の由来は認定しない。
    pub fn recorded_section_components(
        &self,
        elem: &ElementData,
        forces: &MemberForces,
        xi: f64,
    ) -> Result<[Option<f64>; 6], &'static str> {
        Ok(available_section_components(
            self.recorded_section_sample(elem, forces, xi)?,
        ))
    }

    fn recorded_section_sample(
        &self,
        elem: &ElementData,
        forces: &MemberForces,
        xi: f64,
    ) -> Result<[f64; 6], &'static str> {
        let local = recorded_forces_at(forces, xi)?;
        self.confirm_recorded_section_cut(elem, xi)?;
        Ok(local)
    }

    /// 評価位置 ξ と集中部材荷重が記録と同じ切断側にあることを確認する。個々の断面力の値は照合しない。
    pub fn confirm_recorded_section_cut(
        &self,
        elem: &ElementData,
        xi: f64,
    ) -> Result<(), &'static str> {
        let length_mm = self.model.member_length(elem);
        if !length_mm.is_finite() || length_mm <= 0.0 {
            return Err("有効な材軸長を取得できません");
        }
        let loads = self.for_member(elem.id);
        // 旧保存応答では任意位置の実距離が残らない。区間から直接回収した断面に限り切断側が既知。
        if self
            .attachment_cuts
            .and_then(|cuts| cuts.get(&elem.id))
            .is_some_and(|v| v.contains(&xi))
            && !elem
                .rigid_zone
                .face_stations(length_mm)
                .into_iter()
                .flatten()
                .any(|(x, _)| x == xi)
        {
            return Ok(());
        }
        if !loads.is_empty() {
            let frame = self
                .frame(elem, length_mm)
                .map_err(|_| "梁の実材軸が未確認です")?;
            confirm_frame_recorded_section_cut(
                &frame,
                length_mm,
                &elem.rigid_zone,
                xi,
                loads.iter().copied(),
            )?;
        }
        Ok(())
    }

    /// 両実材端間の強軸曲げを、指定した断面力と荷重の釣合いから回復する低水準操作。
    /// 断面力の解析実行・荷重状態の由来は認定しない。座標・長さは \[mm\]。
    pub fn recover_strong_bending_span(
        &self,
        elem: &ElementData,
        length_mm: f64,
        check_mm: [f64; 2],
        forces: &MemberForces,
    ) -> Result<FrameStrongBendingSpan, String> {
        let frame = self.frame(elem, length_mm)?;
        if let Some(jumps) = self.moments.get(&elem.id) {
            return girder_bending_intervals(
                &frame,
                length_mm,
                check_mm,
                &[0., length_mm],
                self.for_member(elem.id),
                forces,
                jumps,
            )?
            .pop()
            .ok_or_else(|| "大梁の補剛区間がありません".into());
        }
        frame_strong_bending_span(
            &frame,
            length_mm,
            check_mm,
            self.for_member(elem.id),
            forces,
        )
    }

    /// 断面力の由来を認定せず、両実材端を含む境界 \[mm\] 順に強軸曲げを回復する。
    pub fn recover_strong_bending_intervals(
        &self,
        elem: &ElementData,
        boundaries_mm: &[f64],
        check_mm: [f64; 2],
        forces: &MemberForces,
    ) -> Result<Vec<FrameStrongBendingSpan>, String> {
        let &length_mm = boundaries_mm.last().ok_or("補剛区間の境界がありません")?;
        let frame = self.frame(elem, length_mm)?;
        girder_bending_intervals(
            &frame,
            length_mm,
            check_mm,
            boundaries_mm,
            self.for_member(elem.id),
            forces,
            self.moment_jumps(elem.id),
        )
    }

    fn frame(&self, elem: &ElementData, length_mm: f64) -> Result<LocalFrame, String> {
        let [i, j] = self
            .model
            .primary_frame_axis_ends(elem)?
            .or_else(|| {
                let &[i, j] = elem.nodes.as_slice() else {
                    return None;
                };
                Some([self.model.node(i)?.coord, self.model.node(j)?.coord])
            })
            .ok_or("梁の実材軸が未確認です")?;
        if length_mm != self.model.member_length(elem) {
            return Err("指定した補剛区間と解析の実材軸全長が一致しません".into());
        }
        Ok(LocalFrame::from_nodes(i, j, elem.local_axis.ref_vector)?)
    }
}

/// 一つの線形静的結果の確定部材応答。
pub struct StaticMemberResponses<'a> {
    loads: StaticMemberLoads<'a>,
    members: MemberIndices<'a>,
    rows: HashMap<ElemId, Option<&'a MemberForces>>,
}

impl<'a> StaticMemberResponses<'a> {
    pub(crate) fn from_solved(
        model: &'a Model,
        terms: &'a [(LoadCaseId, f64)],
        forces: &'a [(ElemId, MemberForces)],
    ) -> Result<Self, &'static str> {
        let loads = StaticMemberLoads::from_effective_terms(model, terms, |_, _| 1.)?;
        let mut rows = HashMap::with_capacity(forces.len());
        for (id, mf) in forces {
            rows.entry(*id)
                .and_modify(|row| *row = None)
                .or_insert(Some(mf));
        }
        Ok(Self {
            loads,
            members: MemberIndices::new(model),
            rows,
        })
    }

    /// 指定部材の確定応答。部材または一意な解析断面力がなければエラー。
    pub fn member(&self, id: ElemId) -> Result<ConfirmedMemberResponse<'_>, &'static str> {
        let elem = &self.loads.model.elements[self.members.index(id)?];
        let forces = self
            .rows
            .get(&id)
            .ok_or("部材の解析断面力がありません")?
            .ok_or("部材の解析断面力が重複しています")?;
        Ok(ConfirmedMemberResponse {
            id,
            state: ConfirmedLoadState::LinearStatic(self.loads.terms),
            forces: Some(forces),
            loaded_section: None,
            bending: BendingSource::Static(&self.loads, elem),
        })
    }
}

pub(crate) type TimeHistoryBending<'a> =
    dyn Fn(usize, f64) -> Result<FrameStrongBendingSpan, String> + 'a;

pub(crate) struct MemberIndices<'a> {
    model: &'a Model,
    indices: HashMap<ElemId, Option<usize>>,
}

impl<'a> MemberIndices<'a> {
    pub(crate) fn new(model: &'a Model) -> Self {
        let mut indices = HashMap::with_capacity(model.elements.len());
        for (index, elem) in model.elements.iter().enumerate() {
            indices
                .entry(elem.id)
                .and_modify(|row| *row = None)
                .or_insert(Some(index));
        }
        Self { model, indices }
    }

    fn index(&self, id: ElemId) -> Result<usize, &'static str> {
        self.indices
            .get(&id)
            .ok_or("指定した部材がありません")?
            .ok_or("部材 ID が重複し、一意の解析応答を確認できません")
    }
}

/// 一つの時刻歴実行の、表示間引き前の確定時刻の応答。
pub struct ConfirmedTimeHistoryStep<'a> {
    pub(crate) members: &'a MemberIndices<'a>,
    pub(crate) step: u64,
    pub(crate) time_s: f64,
    pub(crate) applied_long_term: bool,
    pub(crate) forces: &'a [Option<MemberForces>],
    pub(crate) loaded: &'a [Option<LoadedFrameResponse>],
    pub(crate) bending: &'a TimeHistoryBending<'a>,
}

impl ConfirmedTimeHistoryStep<'_> {
    pub fn step(&self) -> u64 {
        self.step
    }

    /// 初期状態からの解析時刻 \[s\]。
    pub fn time_s(&self) -> f64 {
        self.time_s
    }

    /// 指定部材をこの確定時刻で参照する。応答成分の有無は個別の取得結果で確認する。
    pub fn member(&self, id: ElemId) -> Result<ConfirmedMemberResponse<'_>, &'static str> {
        let index = self.members.index(id)?;
        Ok(ConfirmedMemberResponse {
            id,
            state: ConfirmedLoadState::TimeHistory {
                step: self.step,
                time_s: self.time_s,
                applied_long_term: self.applied_long_term,
            },
            forces: self.forces.get(index).and_then(Option::as_ref),
            loaded_section: self.loaded.get(index).and_then(Option::as_ref).map(|load| {
                (
                    &load.section,
                    &self.members.model.elements[index].rigid_zone,
                )
            }),
            bending: BendingSource::TimeHistory(self.bending, index),
        })
    }
}
