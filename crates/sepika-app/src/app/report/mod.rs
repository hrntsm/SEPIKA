//! 計算書の抜粋。組立時に確定した同じ記録を両形式で参照する。
use super::diagnostics::{DiagnosticScope as Scope, DiagnosticSection, Status};
use super::references::{InputReference, RecordedSettings};
use super::*;
use sepika_core::ids::StoryId;
use sepika_core::model::Model;
use sepika_design_jp::{CheckKind, SectionCheck};
use serde::Serialize;
use std::collections::BTreeMap;

mod collect;
mod render;
#[cfg(test)]
mod tests;

struct Report<'a> {
    id: String,
    generated_unix_ms: u64,
    input: InputReference,
    model: &'a Model,
    sources: Vec<Source>,
    inputs: BTreeMap<String, CalculationInput>,
    diagnostics: Vec<DiagnosticSection>,
    saved_diagnostics: &'a [DiagnosticSection],
    drift: Vec<Drift>,
    checks: Checks<'a>,
    gaps: Vec<String>,
}

#[derive(Serialize)]
struct Source {
    id: String,
    kind: ResultInputKey,
    input: InputReference,
    calculation_input: String,
    snapshot_id: String,
    contract: u32,
    upstream: Vec<String>,
    terms: Vec<Term>,
    name: Option<String>,
}

#[derive(Serialize)]
struct Term {
    case: StaticCaseKey,
    factor: f64,
    source_id: String,
}

#[derive(Serialize)]
#[serde(untagged)]
enum CalculationSettings {
    Analysis {
        analysis: Box<AnalysisSettings>,
        period_s: Option<f64>,
    },
    Design(Box<result_validity::RecordedDesignSettings>),
}

#[derive(Serialize)]
struct CalculationInput {
    settings: CalculationSettings,
    #[serde(serialize_with = "serialize_model")]
    model: Model,
}

fn serialize_model<S: serde::Serializer>(model: &Model, serializer: S) -> Result<S::Ok, S::Error> {
    use serde::ser::SerializeStruct;
    let mut s = serializer.serialize_struct("Model", 9)?;
    s.serialize_field("stories", &model.stories)?;
    s.serialize_field("nodes", &model.nodes)?;
    s.serialize_field("members", &model.elements)?;
    s.serialize_field("sections", &model.sections)?;
    s.serialize_field("materials", &model.materials)?;
    s.serialize_field("axes", &model.axes)?;
    s.serialize_field("constraints", &model.constraints)?;
    s.serialize_field("load_cases", &model.load_cases)?;
    s.serialize_field("combinations", &model.combinations)?;
    s.end()
}

#[derive(Serialize)]
struct Drift {
    evidence_id: String,
    method_id: &'static str,
    source_id: Option<String>,
    direction: SeismicDir,
    bottom: StoryId,
    top: StoryId,
    story: String,
    above_ground: Option<bool>,
    height_mm: Option<f64>,
    target: Option<sepika_design_jp::secondary::stiffness_ratio::DriftTarget>,
    target_label: Option<String>,
    position_mm: Option<[f64; 2]>,
    displacement_mm: Option<f64>,
    angle: Option<f64>,
    limit: Option<f64>,
    ok: Option<bool>,
    reason: Option<String>,
    separate_checks: Vec<String>,
}

#[derive(Serialize, Default)]
struct Checks<'a> {
    source_id: Option<String>,
    loads: Vec<Load>,
    positions: Vec<Position<'a>>,
    reference_only: Vec<Reference<'a>>,
}

#[derive(Serialize)]
struct Reference<'a> {
    load: ResultInputKey,
    member: ElemId,
    xi: f64,
    check: &'a sepika_design_jp::CheckResult,
}

#[derive(Serialize)]
struct Load {
    key: ResultInputKey,
    name: String,
    state: Option<sepika_design_jp::design_load::DesignLoadState>,
    status: &'static str,
    reason: Option<String>,
    source_id: Option<String>,
}

#[derive(Serialize)]
struct Position<'a> {
    evidence_id: String,
    load: ResultInputKey,
    member: ElemId,
    section: SectionId,
    xi: f64,
    ratio: Option<f64>,
    ok: Option<bool>,
    reason: Option<&'a str>,
    envelope_incomplete: bool,
    basis: &'a str,
    detail: &'a str,
    components: Vec<Component<'a>>,
}

#[derive(Serialize)]
struct Component<'a> {
    evidence_id: String,
    method_id: &'static str,
    kind: CheckKind,
    ratio: Option<f64>,
    ok: Option<bool>,
    reason: Option<&'static str>,
    governing: bool,
    detail: &'a str,
    section_check: Option<&'a SectionCheck>,
}

impl App {
    /// 記録済みの計算書抜粋を保存する。記録が不足する場合は理由を収録する。
    pub fn save_calculation_report(&self, path: &std::path::Path) -> Result<(), String> {
        let report = Report::collect(self)?;
        let files = report.files().map_err(|e| e.to_string())?;
        sepika_io::report::save_report_zip(path, &files).map_err(|e| e.to_string())
    }
}
