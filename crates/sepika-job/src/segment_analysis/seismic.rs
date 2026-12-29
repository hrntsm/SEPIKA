use crate::{
    auto_loads::GeneratedSeismic,
    preparation_result::{calculated_weight_n, seismic_table, PrepSeismic},
    AnalysisSettings,
};
use sepika_core::{
    ids::{NodeId, StoryId},
    model::{LoadSource, Model},
};
use sepika_solver::statics::analysis::{standard_seismic_cases, SeismicForceResultant};
use std::collections::BTreeMap;

/// 標準地震力の生成時に採用した分布と、同じ下層順の載荷床。
#[derive(Debug)]
pub struct PreparedSeismic {
    pub table: PrepSeismic,
    pub floors: Vec<SeismicFloor>,
}

#[derive(Debug)]
pub struct SeismicFloor {
    pub top: StoryId,
    pub name: String,
    pub calculated_weight_n: Option<f64>,
    pub manual: bool,
    /// 上端床の Pi を受ける節点と各負担 [N]。標準 EX と EY は同じ配分。
    pub loads_n: Vec<(NodeId, f64)>,
    /// 当該層以上の合力。EX の Y、EY の X の順。
    pub resultants: [Result<SeismicForceResultant, String>; 2],
}

pub(super) fn collect(
    model: &Model,
    settings: &AnalysisSettings,
    data: GeneratedSeismic,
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
    Ok(PreparedSeismic {
        table: seismic_table(settings, data.period_s, data.distribution),
        floors,
    })
}
