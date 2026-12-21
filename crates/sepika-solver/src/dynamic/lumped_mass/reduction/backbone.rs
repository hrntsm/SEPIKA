//! 静的応答と増分履歴からの層別骨格同定。

use super::{static_drifts_mm, target_drift_mm};
use crate::dynamic::lumped_mass::{
    bending_drifts, identify_story_trilinear, LumpedMassModel, StickDim, StoryFitOptions,
    StoryIdentification,
};
use crate::nonlinear::pushover::{
    story_reference_node, CapacityPoint, PushoverResult, PushoverStep,
};
use crate::statics::{analysis::SeismicDir, linear::StaticOnce};
use sepika_core::model::{Layer, Model};
use sepika_math::solver::SolveError;

fn crossing(previous: f64, next: f64, target: f64) -> Option<f64> {
    if previous.abs() >= target {
        Some(0.0)
    } else if next.abs() >= target {
        let signed_target = target.copysign(next);
        Some((signed_target - previous) / (next - previous))
    } else {
        None
    }
}

/// 増分解析の終了目標へ初めて到達するまでの同定用応答。
pub struct IdentificationSource<'a> {
    model: &'a Model,
    po: &'a PushoverResult,
    layers: Vec<Layer>,
    last: usize,
    fraction: f64,
}

impl<'a> IdentificationSource<'a> {
    /// 終了目標が未記録、未到達、又は到達までの増分記録に使用不能な応答があれば失敗する。
    pub fn new(model: &'a Model, po: &'a PushoverResult) -> Result<Self, SolveError> {
        let layers = model.layers();
        let target = po.target.ok_or_else(|| {
            SolveError::InvalidInput(
                "元増分解析の終了目標が未記録です。増分解析を再実行してください".into(),
            )
        })?;
        if po.steps.len() != po.capacity_curve.len() {
            return Err(SolveError::InvalidInput(
                "元増分解析の確定ステップと性能曲線が不足・不整合です".into(),
            ));
        }
        if target
            .max_disp
            .into_iter()
            .chain(target.max_drift_angle)
            .any(|x| !x.is_finite() || x <= 0.0)
        {
            return Err(SolveError::InvalidInput(
                "元増分解析の終了目標が不正です".into(),
            ));
        }
        let require_admissible = |step| {
            if let Some(reason) = po.member_design_unavailable_at(step) {
                return Err(SolveError::InvalidInput(format!(
                    "元増分解析のstep {step}を同定に採用できません。{reason}"
                )));
            }
            Ok(())
        };
        if let Some(first) = po.capacity_curve.first() {
            require_admissible(first.step)?;
        }
        if po.steps.len() < 2 {
            return Err(SolveError::InvalidInput(
                "元増分解析の確定ステップと性能曲線が不足・不整合です".into(),
            ));
        }
        for i in 1..po.steps.len() {
            let p = &po.capacity_curve[i - 1];
            let n = &po.capacity_curve[i];
            require_admissible(n.step)?;
            if p.story_drift.len() != layers.len() || n.story_drift.len() != layers.len() {
                return Err(SolveError::InvalidInput(
                    "元増分解析の層間変位の数が不整合です".into(),
                ));
            }
            let mut fractions = Vec::new();
            if let Some(d) = target.max_disp {
                fractions.extend(crossing(p.roof_disp, n.roof_disp, d));
            }
            if let Some(r) = target.max_drift_angle {
                for (j, layer) in layers.iter().enumerate() {
                    fractions.extend(crossing(
                        p.story_drift[j],
                        n.story_drift[j],
                        target_drift_mm(r, layer.height),
                    ));
                }
            }
            if i + 1 == po.steps.len()
                && po.termination == crate::nonlinear::pushover::PushoverTermination::TargetReached
                && target.reached(
                    n.roof_disp.abs(),
                    n.story_drift
                        .iter()
                        .zip(&layers)
                        .map(|(d, l)| d.abs() / l.height)
                        .fold(0.0, f64::max),
                )
            {
                fractions.push(1.0);
            }
            if !target.is_enabled() {
                fractions.extend(crossing(
                    po.steps[i - 1].load_factor,
                    po.steps[i].load_factor,
                    1.0,
                ));
            }
            if let Some(f) = fractions.into_iter().min_by(f64::total_cmp) {
                return Ok(Self {
                    model,
                    po,
                    layers,
                    last: i,
                    fraction: f,
                });
            }
        }
        Err(SolveError::InvalidInput(
            "元増分解析の終了目標へ未到達です。同定上限までの追加解析が必要です".into(),
        ))
    }

    /// 終了目標を挟む後のステップの添字と、直前のステップからの補間率。
    pub fn limit(&self) -> (usize, f64) {
        (self.last, self.fraction)
    }

    /// 指定方向の層別骨格を下層から返す。曲げせん断型では曲げ剛性 [N·mm²] と階高 [mm] を指定する。
    pub fn identify(
        &self,
        elastic: &StaticOnce,
        dir: SeismicDir,
        base: &LumpedMassModel,
        bending: Option<(&[f64], &[f64])>,
        target_drift_angle: f64,
        secant_ratio: f64,
    ) -> Result<Vec<StoryIdentification>, SolveError> {
        let (last, fraction) = self.limit();
        let model = self.model;
        let po = self.po;
        let layers = &self.layers;
        let qel = elastic
            .story_shears
            .as_ref()
            .map(|q| q[dir.horizontal_index()].clone())
            .filter(|q| q.len() == layers.len())
            .ok_or_else(|| {
                SolveError::InvalidInput(format!(
                    "{dir:?}方向: 全要素の物理層せん断力が未記録です。弾性静的解析を再実行してください"
                ))
            })?;
        let del = static_drifts_mm(model, elastic, dir, base, layers)?;
        let dbel = if let Some((ei, h)) = bending {
            bending_drifts(h, ei, &qel)?
        } else {
            vec![0.0; layers.len()]
        };
        let initial: Vec<_> = qel
            .iter()
            .zip(&del)
            .zip(&dbel)
            .map(|((&q, &d), &b)| q / (d - b))
            .collect();
        let baseline = po.steps[..=last].iter().position(|s| s.load_factor == 0.0);
        let zeros = vec![0.0; layers.len()];
        let (d0, q0) = if let Some(i) = baseline {
            (
                step_drifts(
                    model,
                    layers,
                    dir,
                    &po.steps[i],
                    &po.capacity_curve[i],
                    base,
                )?,
                po.capacity_curve[i].story_shear.clone(),
            )
        } else {
            (zeros.clone(), zeros.clone())
        };
        let mut total = vec![Vec::new(); layers.len()];
        let mut curves = vec![Vec::new(); layers.len()];
        for j in 0..=last {
            let cp = &po.capacity_curve[j];
            let step = &po.steps[j];
            if cp.story_shear.len() != layers.len() || q0.len() != layers.len() {
                return Err(SolveError::InvalidInput(
                    "元増分解析の層せん断力が不足しています".into(),
                ));
            }
            let drift = step_drifts(model, layers, dir, step, cp, base)?;
            let q: Vec<_> = cp.story_shear.iter().zip(&q0).map(|(q, z)| q - z).collect();
            if let Some((&q_ref, &q_el_ref)) = q.first().zip(qel.first()) {
                let multiplier = q_ref / q_el_ref;
                let scale = q.iter().map(|v| v.abs()).fold(0.0, f64::max);
                if q.iter()
                    .zip(&qel)
                    .any(|(&q, &el)| !q.is_finite() || (q - multiplier * el).abs() > 1e-6 * scale)
                {
                    return Err(SolveError::InvalidInput(format!("{:?}方向: 弾性静的解析と増分解析の水平力分布が一致しません。荷重条件をそろえて再解析してください",dir)));
                }
            }
            let db = if let Some((ei, h)) = bending {
                bending_drifts(h, ei, &q)?
            } else {
                zeros.clone()
            };
            for i in 0..layers.len() {
                total[i].push(drift[i] - d0[i]);
                curves[i].push((drift[i] - d0[i] - db[i], q[i]));
            }
        }
        let manual_dir = match dir {
            SeismicDir::X => sepika_core::model::LumpedVibrationDir::X,
            SeismicDir::Y => sepika_core::model::LumpedVibrationDir::Y,
        };
        layers
            .iter()
            .enumerate()
            .map(|(i, l)| {
                let fail = |reason: String| {
                    SolveError::InvalidInput(format!(
                        "階 {} / {:?}: 等価降伏未同定・近似不成立: {reason}",
                        l.name, dir
                    ))
                };
                if !initial[i].is_finite() || initial[i] <= 0.0 {
                    return Err(fail(format!(
                        "正の初期せん断剛性を得られません Q={}, δ={}, δb={}",
                        qel[i], del[i], dbel[i]
                    )));
                }
                let blend = |a: f64, b: f64| a + fraction * (b - a);
                let dfit = blend(curves[i][last - 1].0, curves[i][last].0);
                let qfit = blend(curves[i][last - 1].1, curves[i][last].1);
                curves[i][last] = (dfit, qfit);
                total[i][last] = blend(total[i][last - 1], total[i][last]);
                let target = target_drift_mm(target_drift_angle, l.height);
                let mut area_limit = None;
                for j in 1..=last {
                    if let Some(f) = crossing(total[i][j - 1], total[i][j], target) {
                        area_limit =
                            Some(curves[i][j - 1].0 + f * (curves[i][j].0 - curves[i][j - 1].0));
                        break;
                    }
                }
                let da = area_limit.ok_or_else(|| {
                    fail(
                        "目標全層間変形角までのデータ不足。面積評価上限への追加解析が必要です"
                            .into(),
                    )
                })?;
                let manual: Vec<_> = model
                    .lumped_skeleton_intervals
                    .iter()
                    .filter(|s| s.story == l.bottom && s.dir == manual_dir)
                    .collect();
                if manual.len() > 1 {
                    return Err(fail("手動同定区間が重複しています".into()));
                }
                let fit = identify_story_trilinear(
                    &curves[i],
                    StoryFitOptions {
                        initial_stiffness: initial[i],
                        secant_ratio,
                        area_limit: da,
                        identification_limit: dfit,
                        manual_interval: manual.first().map(|s| s.interval_mm),
                    },
                )
                .map_err(|e| fail(e.to_string()))?;
                Ok(StoryIdentification {
                    story: l.bottom,
                    dir,
                    bending_yield_drift: dbel[i] * fit.skeleton.q2 / qel[i],
                    fit,
                    source_target: po.target.unwrap(),
                })
            })
            .collect()
    }
}

fn bad(layer: &Layer, reason: impl std::fmt::Display) -> SolveError {
    SolveError::InvalidInput(format!("階 {}: {reason}", layer.name))
}

fn step_drifts(
    model: &Model,
    layers: &[Layer],
    dir: SeismicDir,
    step: &PushoverStep,
    point: &CapacityPoint,
    base: &LumpedMassModel,
) -> Result<Vec<f64>, SolveError> {
    if base.dim == StickDim::Planar {
        return Ok(point.story_drift.clone());
    }
    if step.floor_disp.len() != model.stories.len() {
        return Err(SolveError::InvalidInput("3次元曲げせん断型に必要な増分解析の各階変位・ねじれ回転が不足しています。増分解析を再実行してください".into()));
    }
    let axis = dir.horizontal_index();
    layers
        .iter()
        .enumerate()
        .map(|(i, layer)| {
            let xy = base.spatial[i].rigidity_xy;
            let displacement = |sid: sepika_core::ids::StoryId| -> Result<f64, SolveError> {
                let story = &model.stories[sid.index()];
                let nid = story_reference_node(model, story).ok_or_else(|| {
                    bad(
                        layer,
                        format!("階 {} の増分応答の代表節点がありません", story.name),
                    )
                })?;
                let p = model.nodes[nid.index()].coord;
                let u = step.floor_disp[sid.index()];
                if u.iter().any(|v| !v.is_finite()) {
                    return Err(bad(
                        layer,
                        format!(
                            "階 {} の増分変位・ねじれ回転が非有限です: {:?}",
                            story.name, u
                        ),
                    ));
                }
                Ok(sepika_core::geom::rigid_floor_translation([p[0], p[1]], xy, u)[axis])
            };
            Ok(displacement(layer.top)? - displacement(layer.bottom)?)
        })
        .collect()
}
