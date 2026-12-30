//! 一つの入力から準備計算、線形応力解析、断面算定を順に組み立てる。
use crate::member_design::{calculate_members, needs_segments, GirderChecks, GirderCuts};
use crate::preparation_result::{build_preparation_result, PreparationResult};
use crate::static_analysis::{StaticAllComputed, StaticFailure};
use crate::AnalysisSettings;
use sepika_core::diagnostic::{DiagSeverity, Diagnostic};
use sepika_core::ids::ElemId;
use sepika_core::model::Model;
use sepika_design_jp::{design_batch::DesignCheck, floor::FloorDesignChecks};
use std::collections::HashMap;

#[derive(Clone, Copy, PartialEq, Eq, Debug, Default, serde::Serialize, serde::Deserialize)]
pub enum CalculationScope {
    Preparation,
    Static,
    #[default]
    Design,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CalculationStage {
    Preparation,
    Static,
    Frame,
    Floor,
}

#[derive(serde::Serialize, serde::Deserialize)]
pub struct CalculationResults {
    pub preparation: PreparationResult,
    pub analysis: Option<AnalysisResults>,
}

#[derive(serde::Serialize, serde::Deserialize)]
pub struct AnalysisResults {
    pub responses: StaticAllComputed,
    pub design: Option<DesignResults>,
}

/// 変断面の検定位置 ξ と準備後の断面形状（寸法 mm）。解析用の一時断面 ID は保存しない。
pub type CheckedShapes =
    HashMap<ElemId, Vec<(f64, Option<sepika_core::section_shape::SectionShape>)>>;

fn checked_shapes(run: &GirderChecks) -> CheckedShapes {
    let model = &run.prepared;
    let positions = sepika_design_jp::design_position::CheckPositions::new(model);
    let mut shapes = CheckedShapes::new();
    for frame in run.rows.iter().filter_map(DesignCheck::checks) {
        for m in &frame.member_checks {
            if !model.girder_run_checks.contains_key(&m.elem)
                && !model
                    .element(m.elem)
                    .is_some_and(|e| model.has_member_end_sections(e))
            {
                continue;
            }
            let values = shapes.entry(m.elem).or_default();
            for p in &m.positions {
                if !values.iter().any(|(xi, _)| *xi == p.xi) {
                    let shape = positions
                        .section_at(m.elem, p.xi)
                        .and_then(|s| s.shape.clone());
                    values.push((p.xi, shape));
                }
            }
        }
    }
    shapes
}

#[derive(serde::Serialize, serde::Deserialize)]
pub struct DesignResults {
    pub shapes: CheckedShapes,
    pub rows: Vec<DesignCheck>,
    pub floor: FloorDesignChecks,
    pub cuts: GirderCuts,
    pub attachments: HashMap<ElemId, Vec<f64>>,
}

/// 進捗通知が失敗した工程には入らない。準備後の入力で診断し、エラー時は途中の応答を返さない。
pub fn run(
    model: &Model,
    settings: &AnalysisSettings,
    period_s: Result<f64, String>,
    scope: CalculationScope,
    diagnose: impl FnOnce(&Model) -> Vec<Diagnostic>,
    mut advance: impl FnMut(CalculationStage) -> Result<(), String>,
) -> Result<CalculationResults, String> {
    advance(CalculationStage::Preparation)?;
    settings.apply_parallelism();
    model.validate_reference_ids().map_err(|e| e.to_string())?;
    model
        .validate_frame_node_counts()
        .map_err(|e| e.to_string())?;
    model.inspect_frame().linear_input()?;
    let segmented = needs_segments(model)?;
    let (work, report) =
        crate::segment_analysis::prepare_segments(model, settings).map_err(|e| e.to_string())?;
    let mut diagnostics = diagnose(&work);
    diagnostics.extend(report.notices);
    let errors: Vec<_> = diagnostics
        .iter()
        .filter(|d| d.severity == DiagSeverity::Error)
        .map(|d| d.message.as_str())
        .collect();
    if !errors.is_empty() {
        return Err(errors.join(" / "));
    }
    let warnings = diagnostics
        .iter()
        .filter(|d| d.severity == DiagSeverity::Warning)
        .count();
    let mut preparation =
        build_preparation_result(&work, settings, &report.panels, period_s, (0, warnings))?;
    preparation.notices = diagnostics;
    if scope == CalculationScope::Preparation {
        return Ok(CalculationResults {
            preparation,
            analysis: None,
        });
    }
    if !preparation.is_ready() {
        return Err("準備計算に未解決の項目があります".into());
    }
    if work.load_cases.is_empty() {
        return Err("荷重ケースがありません".into());
    }
    let design = scope == CalculationScope::Design;
    if design && !work.combinations.iter().any(|c| !c.display_only) {
        return Err("断面検定対象の荷重組合せがありません".into());
    }
    let mut run = calculate_members(work, settings, vec![], segmented, design, advance)?;
    if let Some(StaticFailure::Case(_, s) | StaticFailure::Combination(_, s)) =
        run.responses.failures.first()
    {
        return Err(s.clone());
    }
    if !run.support_errors.is_empty() {
        return Err(run.support_errors.join(" / "));
    }
    match_input(model, &mut run)?;
    let shapes = checked_shapes(&run);
    let analysis = AnalysisResults {
        responses: run.responses,
        design: design.then_some(DesignResults {
            shapes,
            rows: run.rows,
            floor: (run.beams, run.slabs, run.support_errors),
            cuts: run.cuts,
            attachments: run.attachments,
        }),
    };
    Ok(CalculationResults {
        preparation,
        analysis: Some(analysis),
    })
}

fn match_input(model: &Model, run: &mut GirderChecks) -> Result<(), String> {
    if run.responses.cases.len() != model.load_cases.len()
        || run.responses.combos.len() != model.combinations.len()
        || run
            .responses
            .cases
            .iter()
            .any(|(id, _)| model.load_case(*id).is_none())
        || run.responses.combos.iter().any(|(id, terms)| {
            sepika_core::load_combo::combination(model, *id)
                .and_then(|combo| {
                    sepika_core::load_combo::effective_combination_terms(combo, &model.load_cases)
                })
                .as_ref()
                != Ok(terms)
        })
    {
        return Err("準備後の荷重ケース・組合せが入力と対応しません".into());
    }
    for (_, response) in &mut run.responses.cases {
        if response.disp.len() < model.nodes.len() {
            return Err(format!(
                "入力節点 {} 点に対し変位の記録が {} 点です",
                model.nodes.len(),
                response.disp.len()
            ));
        }
        let reactions = response
            .support_reactions
            .as_mut()
            .ok_or("支点反力がありません")?;
        reactions.nodes.retain(|(id, forces)| {
            id.index() < model.nodes.len() || is_recorded_support(&run.prepared, *id, forces)
        });
        if let Some((id, _)) = reactions
            .nodes
            .iter()
            .find(|(id, _)| id.index() >= model.nodes.len())
        {
            return Err(format!(
                "解析節点 #{} の支点反力を入力節点に対応付けられません",
                id.0
            ));
        }
        response.disp.truncate(model.nodes.len());
    }

    Ok(())
}

/// 剛床の自動拘束で反力が全成分ゼロの節点は、支点ばねがある場合だけ記録する。
pub fn is_recorded_support(
    model: &sepika_core::model::Model,
    id: sepika_core::ids::NodeId,
    forces: &[f64; 6],
) -> bool {
    *forces != [0.; 6]
        || !model.is_automatic_seismic_master_restraint(id)
        || model
            .node(id)
            .and_then(|n| n.support_spring)
            .is_some_and(|k| k.iter().any(|v| *v > 0.))
}
