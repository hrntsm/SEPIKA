use crate::{
    auto_loads::GeneratedSeismic,
    preparation_result::{calculated_weight_n, seismic_table, PrepSeismic},
    AnalysisSettings,
};
use sepika_core::{
    ids::{NodeId, StoryId},
    model::{LoadSource, Model},
};
use sepika_design_jp::secondary::story_metrics::{story_drifts_from_displacements, DriftRecord};
use sepika_solver::statics::analysis::{standard_seismic_cases, SeismicForceResultant};
use sepika_solver::statics::{analysis::SeismicDir, linear::segments::SegmentSolver};
use std::collections::BTreeMap;

/// 下層から順に、加力方向の符号付き層せん断力 \[N\] と同じ層の最大層間変位を保持する。
#[derive(Debug)]
pub struct LayerResponse {
    pub shear_n: f64,
    pub record: DriftRecord,
}

type DirectionResponse = Result<Vec<LayerResponse>, String>;

/// 標準地震力の生成時に採用した分布と、同じ下層順の載荷床。
#[derive(Debug)]
pub struct PreparedSeismic {
    pub table: PrepSeismic,
    pub floors: Vec<SeismicFloor>,
    responses: Option<[DirectionResponse; 2]>,
}

impl PreparedSeismic {
    /// 準備だけなら None。求解失敗は方向ごとに区別する。
    pub fn response(&self, dir: SeismicDir) -> Option<Result<&[LayerResponse], &str>> {
        self.responses.as_ref().map(|r| {
            r[usize::from(dir == SeismicDir::Y)]
                .as_deref()
                .map_err(String::as_str)
        })
    }
}

#[derive(Debug)]
pub struct SeismicFloor {
    pub top: StoryId,
    pub name: String,
    pub calculated_weight_n: Option<f64>,
    pub manual: bool,
    /// 上端床の Pi を受ける節点と各負担 \[N\]。標準 EX と EY は同じ配分。
    pub loads_n: Vec<(NodeId, f64)>,
    /// 当該層以上の合力。EX の Y、EY の X の順。
    pub resultants: [Result<SeismicForceResultant, String>; 2],
}

pub(super) fn collect(
    model: &Model,
    settings: &AnalysisSettings,
    data: GeneratedSeismic,
    solver: Option<&mut SegmentSolver>,
) -> Result<PreparedSeismic, String> {
    let [ex, ey] = standard_seismic_cases(model)?.ok_or("標準 EX・EY の載荷先がありません")?;
    let mut loads = BTreeMap::<_, Vec<_>>::new();
    if ex.nodal.len() != ey.nodal.len() {
        return Err("EX・EY の載荷先の数が一致しません".into());
    }
    for (x, y) in ex.nodal.iter().zip(&ey.nodal) {
        let LoadSource::SeismicAi(top) = x.source else {
            return Err("EX の載荷階が未確定です".into());
        };
        if x.source != y.source || x.node != y.node || x.values[0] != y.values[1] {
            return Err("EX・EY の載荷階、節点または配分が一致しません".into());
        }
        loads.entry(top).or_default().push((x.node, x.values[0]));
    }
    let mut floors = Vec::new();
    for layer in &data.distribution.layers {
        let top = layer.top;
        let story = &model.stories[top.index()];
        let [ex, ey] = data.resultants.each_ref().map(|rows| {
            rows.get(layer.index)
                .filter(|row| row.story_id == top)
                .ok_or("地震力の層と合力の対応が不明です")
                .map(|r| r.resultant.clone())
        });
        floors.push(SeismicFloor {
            top,
            name: story.name.clone(),
            calculated_weight_n: calculated_weight_n(model, top),
            manual: story.weight_override.is_some(),
            loads_n: loads
                .remove(&top)
                .ok_or_else(|| format!("{} の載荷先がありません", story.name))?,
            resultants: [ex?, ey?],
        });
    }
    if !loads.is_empty() {
        return Err("所属不明の地震力があります".into());
    }
    let responses = solver.map(|solver| {
        [ex, ey].map(|case| {
            let solved = solver.story_response(case.id).map_err(|e| e.to_string())?;
            let records = story_drifts_from_displacements(model, solved.dir, solved.disp);
            if records.len() != floors.len()
                || solved.shear_n.len() != floors.len()
                || records
                    .iter()
                    .zip(&data.distribution.layers)
                    .any(|(r, l)| r.bottom != l.bottom || r.top != l.top)
            {
                return Err("層応答と標準地震力の上下階が一致しません".into());
            }
            Ok(records
                .into_iter()
                .zip(solved.shear_n)
                .map(|(record, &shear_n)| LayerResponse { shear_n, record })
                .collect())
        })
    });
    Ok(PreparedSeismic {
        responses,
        table: seismic_table(settings, data.period_s, data.distribution),
        floors,
    })
}
