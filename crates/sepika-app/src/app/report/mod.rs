//! 計算書の抜粋。組立時に確定した同じ記録を各形式で参照する。
use super::diagnostics::{DiagnosticScope as Scope, DiagnosticSection, Status};
use super::references::{InputReference, RecordedSettings};
use super::*;
use sepika_core::ids::StoryId;
use sepika_core::model::Model;
use sepika_design_jp::joint_wiring::{JointKind, RC_JOINT_ULTIMATE_STATIC_NOTICE};
use sepika_design_jp::{CheckKind, SectionCheck};
use serde::Serialize;
use std::collections::BTreeMap;

mod analysis;
mod collect;
mod coverage;
mod display;
mod document;
mod drawings;
pub use drawings::DrawingSnapshot;
mod figures;
mod html;
mod info;
mod links;
mod markdown;
mod markup;
mod material;
mod package;
mod pdf;
mod svg;
mod validate;

pub use coverage::{ReportCoverage, ReportDetail, ReportRequirement};

pub use info::{LoadBasis, ReportInfo, ReportMaterial, RequirementReview};
pub use package::{PrintOptions, ReportFormat, ReportOutput, ReportSnapshot};
const SCHEMA_VERSION: u32 = 12;

#[derive(Clone, Copy, Default, PartialEq, Eq, Serialize)]
pub enum ReportRoute {
    #[default]
    Unspecified,
    Route1,
    Route2,
    Route3,
}

/// ルートは記載事項の照合用。設計条件・解析結果を変更しない。
#[derive(Clone, Copy, PartialEq, Eq, Serialize)]
pub struct ReportOptions {
    pub route_x: ReportRoute,
    pub route_y: ReportRoute,
    pub analysis: bool,
    pub checks: bool,
    pub drift: bool,
    pub metrics: bool,
    pub holding: bool,
}

impl ReportOptions {
    pub fn for_drawings(analysis: bool, checks: bool) -> Result<Self, String> {
        if !analysis && !checks {
            return Err("応力解析か断面検定・床を選択してください".into());
        }
        Ok(Self {
            analysis,
            checks,
            drift: false,
            metrics: false,
            holding: false,
            ..Default::default()
        })
    }
}

impl Default for ReportOptions {
    fn default() -> Self {
        Self {
            route_x: ReportRoute::Unspecified,
            route_y: ReportRoute::Unspecified,
            analysis: true,
            checks: true,
            drift: true,
            metrics: true,
            holding: true,
        }
    }
}

#[derive(Serialize)]
struct Metrics<'a> {
    method_id: &'static str,
    sources: Vec<String>,
    rows: Vec<&'a calculation_records::MetricRow>,
}

#[derive(Serialize)]
struct Holding<'a> {
    method_id: &'static str,
    direction: SeismicDir,
    sign: sepika_solver::nonlinear::pushover::PushoverSign,
    record: Option<&'a calculation_records::HoldingRecord>,
    missing: Option<String>,
}
#[cfg(test)]
pub(super) mod tests;

const METHODS_JSON: &str = include_str!("methods.json");

struct Report<'a> {
    methods: serde_json::Value,
    id: String,
    info: &'a ReportInfo,
    generated_unix_ms: u64,
    input: InputReference,
    model: &'a Model,
    preparation: Option<&'a sepika_job::preparation_result::PreparationResult>,
    sources: Vec<Source>,
    inputs: BTreeMap<String, CalculationInput>,
    diagnostics: Vec<DiagnosticSection>,
    saved_diagnostics: &'a [DiagnosticSection],
    options: ReportOptions,
    metrics: Metrics<'a>,
    holding: Vec<Holding<'a>>,
    drift: Vec<Drift>,
    analysis: Vec<analysis::Analysis<'a>>,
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
    #[serde(skip)]
    model: Model,
}

fn serialize_model<S: serde::Serializer>(model: &Model, serializer: S) -> Result<S::Ok, S::Error> {
    use serde::ser::SerializeStruct;
    let mut s = serializer.serialize_struct("Model", 20)?;
    s.serialize_field("stories", &model.stories)?;
    s.serialize_field("nodes", &model.nodes)?;
    s.serialize_field("members", &model.elements)?;
    s.serialize_field("girder_runs", &model.girder_runs)?;
    s.serialize_field("girder_profiles", &model.girder_profiles)?;
    s.serialize_field("member_end_sections", &model.member_end_sections)?;
    s.serialize_field("sections", &model.sections)?;
    let materials: Vec<_> = model
        .materials
        .iter()
        .map(material::ReportMaterial::from)
        .collect();
    s.serialize_field("materials", &materials)?;
    s.serialize_field("axes", &model.axes)?;
    s.serialize_field("constraints", &model.constraints)?;
    s.serialize_field("load_cases", &model.load_cases)?;
    s.serialize_field("combinations", &model.combinations)?;
    s.serialize_field("wall_attrs", &model.wall_attrs)?;
    s.serialize_field("wall_plates", &model.wall_plates)?;
    s.serialize_field("wall_regions", &model.wall_regions)?;
    s.serialize_field("slabs", &model.slabs)?;
    s.serialize_field("floor_regions", &model.floor_regions)?;
    s.serialize_field("post_design_inputs", &model.post_design_inputs)?;
    s.serialize_field("steel_design_attrs", &model.steel_design_attrs)?;
    s.serialize_field("stress_cfg", &model.stress_cfg)?;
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
    within_one_over_120: Option<bool>,
    ok: Option<bool>,
    reason: Option<String>,
    separate_checks: Vec<String>,
}

#[derive(Serialize, Default)]
struct Checks<'a> {
    source_id: Option<String>,
    loads: Vec<Load<'a>>,
    additional: Vec<Additional<'a>>,
    secondary_members: &'a [BeamCheck],
    slabs: &'a [SlabCheck],
    positions: Vec<Position<'a>>,
    reference_only: Vec<Reference<'a>>,
    bars: &'a [calculation_records::SectionBars],
    #[serde(skip)]
    axes: &'a [sepika_core::model::AxisGroup],
}

#[derive(Serialize)]
struct Additional<'a> {
    seismic_scope: Option<&'a sepika_design_jp::steel_route_two::SeismicScope>,
    method_id: &'static str,
    #[serde(flatten)]
    record: &'a calculation_records::AdditionalRecord,
    outcome: &'a sepika_design_jp::CheckOutcome,
}

impl Additional<'_> {
    fn is_static_ultimate_notice(&self) -> bool {
        matches!(
            self.record.target,
            references::DesignCheckKey::Joint(_, JointKind::RcUltimate)
        ) && self.record.assessment == Some(sepika_design_jp::CheckAssessment::Unchecked)
            && self.record.ok.is_none()
            && self.record.ratio.is_none()
            && matches!(self.outcome, sepika_design_jp::CheckOutcome::Skipped { reason }
                if reason == RC_JOINT_ULTIMATE_STATIC_NOTICE)
    }
}

impl<'a> Checks<'a> {
    fn individual_additional(&self) -> impl Iterator<Item = (usize, &Additional<'a>)> {
        // 根拠へのポインタには、共通の案内も保持するJSONの添字を使う。
        self.additional
            .iter()
            .enumerate()
            .filter(|(_, a)| !a.is_static_ultimate_notice() && a.summary_notice().is_none())
    }
}

#[derive(Serialize)]
struct Reference<'a> {
    load: ResultInputKey,
    member: ElemId,
    xi: f64,
    check: &'a sepika_design_jp::CheckResult,
}

#[derive(Serialize)]
struct Load<'a> {
    column_beam_ratios: &'a [sepika_design_jp::steel::column_beam::ColumnBeamRatio],
    route_two_stories: &'a [sepika_design_jp::steel_route_two::SteelRouteTwoStory],
    key: ResultInputKey,
    name: String,
    state: Option<sepika_design_jp::design_load::DesignLoadState>,
    status: &'static str,
    reason: Option<String>,
    source_id: Option<String>,
}

#[derive(Serialize)]
struct Position<'a> {
    #[serde(skip_serializing_if = "Option::is_none")]
    checked_shape: Option<&'a sepika_core::section_shape::SectionShape>,
    #[serde(skip_serializing_if = "Option::is_none")]
    run_position_mm: Option<f64>,
    seismic_scope: Option<&'a sepika_design_jp::steel_route_two::SeismicScope>,
    evidence_id: String,
    load: ResultInputKey,
    member: ElemId,
    section: Option<SectionId>,
    xi: f64,
    ratio: Option<f64>,
    ok: Option<bool>,
    reason: Option<&'a str>,
    envelope_incomplete: bool,
    duration_peak: Option<calculation_records::DurationPeak>,
    basis: &'a str,
    detail: &'a str,
    components: Vec<Component<'a>>,
}

impl Position<'_> {
    fn fully_checked(&self) -> bool {
        self.ok.is_some() && self.reason.is_none()
    }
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
    /// 既定の章を含む計算書抜粋を単独の PDF に保存する。
    pub fn save_calculation_pdf(&self, path: &std::path::Path) -> Result<(), String> {
        self.save_calculation_pdf_with_options(path, ReportOptions::default())
    }

    /// 選択した章を記録済みの内容から組版する。組版失敗時は保存先を変更しない。
    pub fn save_calculation_pdf_with_options(
        &self,
        path: &std::path::Path,
        options: ReportOptions,
    ) -> Result<(), String> {
        self.report_snapshot(options, ReportFormat::Pdf, PrintOptions::default())?
            .generate()?
            .save(path)
    }

    /// 指定した抜粋を保存する場合の記載状況を、呼出時の記録から返す。
    pub fn preview_calculation_report(
        &self,
        options: ReportOptions,
    ) -> Result<Vec<ReportRequirement>, String> {
        let report = Report::collect_with(self, options)?;
        let (chapters, coverage) = report.chapters()?;
        links::Index::build(&report.id, &chapters)?;
        Ok(coverage)
    }

    /// 記録済みの計算書抜粋を保存する。記録が不足する場合は理由を収録する。
    pub fn save_calculation_report(&self, path: &std::path::Path) -> Result<(), String> {
        self.save_calculation_report_with_options(path, ReportOptions::default())
    }

    /// 選択した章と、共通の入力・診断・記載事項一覧を保存する。
    pub fn save_calculation_report_with_options(
        &self,
        path: &std::path::Path,
        options: ReportOptions,
    ) -> Result<(), String> {
        self.report_snapshot(options, ReportFormat::Electronic, PrintOptions::default())?
            .generate()?
            .save(path)
    }
}
