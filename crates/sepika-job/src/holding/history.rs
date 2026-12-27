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
    ) -> Self {
        let mut missing_steps = Vec::new();
        let steps = run
            .capacity_curve
            .iter()
            .filter_map(|p| {
                let Ok(response) = run.reference_response(direction, p.step) else {
                    missing_steps.push(p.step);
                    return None;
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
                    roof_panels: response.roof_panels.clone(),
                    roof_mm: p.roof_disp,
                    base_n: p.base_shear,
                    stories,
                })
            })
            .collect();
        Self {
            termination: run.termination.describe().to_string(),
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
        runs: [(&PushoverResult, &EvaluationPoint); 2],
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
                run,
                point.run_id.clone(),
                point.direction,
                layers,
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
