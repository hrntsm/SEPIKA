//! 評価点と同じ実行の確定履歴。部材番号は壁展開後のモデルに対応する。
use super::{ElemId, EvaluationPoint, Model, PushoverResult};
use sepika_core::model::Layer;
use serde::{Deserialize, Serialize};

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct HoldingHistory {
    pub members_mm: Vec<(ElemId, Vec<[f64; 3]>)>,
    pub layers: Vec<(String, [f64; 2])>,
    pub series: Vec<ResponseSeries>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ResponseSeries {
    pub run_id: String,
    /// 最終確定点の層切断面で釣合いを確認した層力。設計用の採否は評価点で別途判定する。
    #[serde(default)]
    pub end_forces: Vec<
        Result<sepika_solver::nonlinear::pushover::story_response::StoryForceEvaluation, String>,
    >,
    #[serde(default)]
    pub termination: String,
    pub steps: Vec<ResponseStep>,
    pub missing_steps: Vec<u32>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct ResponseStep {
    pub step: u32,
    #[serde(default)]
    pub roof_panels: Vec<sepika_element::behavior::RoofPanelResponse>,
    pub roof_mm: f64,
    pub base_n: f64,
    pub stories: Vec<StoryResponse>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct StoryResponse {
    pub angle_rad: Option<f64>,
    pub shear_n: Option<f64>,
}

impl ResponseSeries {
    fn from_run(
        run: &PushoverResult,
        run_id: String,
        direction: sepika_solver::statics::analysis::SeismicDir,
        layers: &[Layer],
        saved_step: Option<u32>,
    ) -> Self {
        let compact = saved_step.is_some_and(|step| {
            run.reference_response(direction, step)
                .is_ok_and(|r| r.run_id == run_id)
                && run
                    .confirmed_history
                    .as_ref()
                    .is_some_and(|history| history.iter().all(|r| r.step == step || r.step == 0))
                && run.steps.len() == run.capacity_curve.len()
                && run
                    .capacity_curve
                    .iter()
                    .enumerate()
                    .all(|(i, p)| p.step as usize == i)
        });
        let mut missing_steps = Vec::new();
        let steps: Vec<_> = run
            .capacity_curve
            .iter()
            .filter_map(|p| {
                // 保存時に省いた中間ステップは層応答だけを照合し、仕口の履歴を復元しない。
                let roof_panels = match run.reference_response(direction, p.step) {
                    Ok(response) => response.roof_panels.clone(),
                    Err(_)
                        if compact
                            && run
                                .confirmed_history
                                .as_ref()?
                                .iter()
                                .all(|r| r.step != p.step)
                            && run.steps.get(p.step as usize).is_some_and(|s| {
                                s.story_drifts == p.story_drift
                                    && s.top_disp == p.roof_disp
                                    && s.base_shear == p.base_shear
                            })
                            && p.story_shear.len() == layers.len()
                            && p.story_shear.iter().all(|v| v.is_finite()) =>
                    {
                        Vec::new()
                    }
                    Err(_) => {
                        missing_steps.push(p.step);
                        return None;
                    }
                };
                let stories = layers
                    .iter()
                    .map(|l| StoryResponse {
                        angle_rad: p.story_angle_rad(l),
                        shear_n: p.story_shear.get(l.index).copied(),
                    })
                    .collect();
                Some(ResponseStep {
                    step: p.step,
                    roof_panels,
                    roof_mm: p.roof_disp,
                    base_n: p.base_shear,
                    stories,
                })
            })
            .collect();
        let end_forces = run
            .capacity_curve
            .last()
            .and_then(|p| run.reference_response(direction, p.step).ok())
            .filter(|record| record.cuts.len() == layers.len())
            .map(|record| {
                record
                    .cuts
                    .iter()
                    .enumerate()
                    .map(|(i, cut)| {
                        if i != cut.layer {
                            return Err("層切断面の順序が一致しません".into());
                        }
                        cut.evaluate()
                    })
                    .collect()
            })
            .unwrap_or_default();
        let mut termination = run.termination.describe().to_string();
        if let Some(angle) = run
            .target
            .and_then(|target| target.max_drift_angle)
            .filter(|a| a.is_finite() && *a > 0.)
        {
            termination = format!("目標層間変形角 1/{}　{termination}", angle.recip());
        }
        Self {
            end_forces,
            termination,
            run_id,
            steps,
            missing_steps,
        }
    }
}
impl HoldingHistory {
    /// 評価点が未選定でも、同じ解析実行の確定履歴だけを収録する。
    pub fn unevaluated(
        run: &PushoverResult,
        direction: sepika_solver::statics::analysis::SeismicDir,
        layers: &[Layer],
    ) -> Option<Self> {
        let series = ResponseSeries::from_run(
            run,
            run.wall_run.as_ref()?.run_id.clone(),
            direction,
            layers,
            None,
        );
        (!series.steps.is_empty()).then(|| Self {
            members_mm: Vec::new(),
            layers: layers
                .iter()
                .map(|l| (l.name.clone(), [l.bottom_elevation, l.top_elevation]))
                .collect(),
            series: vec![series],
        })
    }
    pub(super) fn collect(
        model: &Model,
        layers: &[Layer],
        runs: [(super::HoldingRun<'_>, &EvaluationPoint); 2],
    ) -> Self {
        let members_mm = model
            .elements
            .iter()
            .filter_map(|e| {
                let points = e
                    .nodes
                    .iter()
                    .map(|&n| model.node(n).map(|node| node.coord))
                    .collect::<Option<Vec<_>>>()?;
                Some((e.id, points))
            })
            .collect();
        let mut series = Vec::<ResponseSeries>::new();
        for (run, point) in runs {
            if series.iter().any(|s| s.run_id == point.run_id) {
                continue;
            }
            series.push(ResponseSeries::from_run(
                run.run,
                point.run_id.clone(),
                point.direction,
                layers,
                run.saved.then_some(point.step),
            ));
        }
        Self {
            members_mm,
            layers: layers
                .iter()
                .map(|l| (l.name.clone(), [l.bottom_elevation, l.top_elevation]))
                .collect(),
            series,
        }
    }
}
