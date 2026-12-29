//! 検定結果を表と図で共有する表示行にまとめる。
use crate::app::{MemberChecks, INVALID_CHECK_COMPONENTS};
use sepika_core::ids::{ElemId, NodeId};
pub use sepika_design_jp::CheckCounts;
use sepika_design_jp::{
    assess_positions, checked_ratio,
    design_batch::Envelope,
    joint_wiring::JointCheck,
    ratio_verdict,
    steel_route_two::{PositionCheck, SeismicScope},
    CheckAssessment, CheckComponent, CheckKind, CheckOutcome,
};
use sepika_design_jp::{
    floor::BeamDesignResult,
    floor_bolt::BeamBoltResult,
    post::{PostCombinationResult, PostDesignResult},
};

pub const APPROVED_REBAR_WARNING: &str = "警告　設計者は大臣認定書・指定書の強度、使用部位、径、継手、定着などの適用条件を確認してください。";

/// 材料入力時に表示する認定主筋の長期・短期許容応力度。未指定の期間は未算定。
pub fn approved_rebar_limits(mat: &sepika_core::model::Material) -> String {
    let limit = |long_term| {
        sepika_design_jp::material_strength::approved_main_rebar_allowable(mat, long_term)
            .map_or_else(|| "未算定".into(), |v| format!("{v} N/mm²"))
    };
    format!(
        "主筋の許容引張・圧縮応力度　長期 {}　短期 {}",
        limit(true),
        limit(false)
    )
}

impl crate::app::App {
    pub fn ultimate_gravity_sources(
        &self,
    ) -> Result<impl Iterator<Item = (sepika_core::ids::LoadCaseId, &str, f64)>, String> {
        let model = &self.state().model;
        let terms = sepika_design_jp::design_load::ultimate_gravity_terms(model)?;
        Ok(terms.into_iter().map(|(id, factor)| {
            let name = model
                .load_cases
                .iter()
                .find(|case| case.id == id)
                .map(|case| case.name.as_str())
                .unwrap_or("不明");
            (id, name, factor)
        }))
    }

    /// 柱 ID、支持床数、積載荷重の低減率をモデルの登録順に返す。
    pub fn column_live_load_factors(&self) -> Vec<(ElemId, usize, f64)> {
        sepika_job::preparation_result::column_live_load_factors(&self.state().model)
    }
}

/// 検定比の文字と図に共通の表示区分。検定の成否は各結果の判定を使う。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RatioBand {
    Good,
    Caution,
    Exceeded,
}

impl RatioBand {
    pub fn for_ratio(ratio: f64) -> Self {
        if ratio <= 0.8 {
            Self::Good
        } else if ratio_verdict(ratio) == Some(true) {
            Self::Caution
        } else {
            Self::Exceeded
        }
    }

    pub fn for_margin(margin: f64) -> Self {
        if !margin.is_finite() {
            Self::Good
        } else if margin > 1e-9 {
            Self::for_ratio(1.0 / margin)
        } else {
            Self::Exceeded
        }
    }
}

#[derive(Clone, Copy)]
pub struct AssessmentView {
    source: CheckAssessment,
    verdict: Option<bool>,
}
impl AssessmentView {
    fn new(assessment: CheckAssessment) -> Self {
        Self {
            source: assessment,
            verdict: assessment.verdict(),
        }
    }

    pub fn joint(check: &JointCheck) -> Self {
        Self::new(check.assessment())
    }
    pub fn wall(check: &sepika_design_jp::wall_check::WallCheck) -> Option<Self> {
        check.assessment().map(Self::new)
    }
    pub fn ratio(self) -> Option<f64> {
        self.source.ratio()
    }
    pub fn verdict(self) -> Option<bool> {
        self.verdict
    }
    pub fn known_ng(self) -> bool {
        matches!(self.source, CheckAssessment::KnownNg(_))
    }
    pub fn reference(self) -> bool {
        matches!(self.source, CheckAssessment::Reference(_))
    }
    pub fn recommendation(self) -> bool {
        matches!(self.source, CheckAssessment::Recommendation)
    }
}

pub struct MemberRow<'a> {
    pub elem: ElemId,
    pub pos: f64,
    pub assessment: AssessmentView,
    pub basis: String,
    pub detail: String,
    pub components: Vec<&'a CheckComponent>,
}

pub(crate) fn unchecked_reason(
    review: Option<&str>,
    components_complete: bool,
) -> std::borrow::Cow<'_, str> {
    match review {
        Some(reason) if components_complete => reason.into(),
        Some(reason) => format!("{reason}。{INVALID_CHECK_COMPONENTS}").into(),
        None => INVALID_CHECK_COMPONENTS.into(),
    }
}

pub fn member_rows(members: &[MemberChecks]) -> (Vec<MemberRow<'_>>, CheckCounts) {
    let rows: Vec<_> = members
        .iter()
        .flat_map(|m| {
            assess_positions(&m.positions).map(move |(p, assessment, slenderness_reason)| match &p
                .outcome
            {
                CheckOutcome::Checked(cr) => MemberRow {
                    elem: m.elem,
                    pos: p.xi,
                    assessment: AssessmentView::new(assessment),
                    basis: if let Some(reason) = slenderness_reason {
                        unchecked_reason(
                            Some(reason),
                            sepika_design_jp::evaluate_check(cr).complete,
                        )
                        .into_owned()
                    } else if matches!(assessment, CheckAssessment::Checked(_)) {
                        cr.basis.clone()
                    } else {
                        INVALID_CHECK_COMPONENTS.into()
                    },
                    detail: scoped_detail(p.seismic_scope.as_ref(), &cr.detail),
                    components: if assessment.ratio().is_some() || slenderness_reason.is_some() {
                        cr.valid_components().collect()
                    } else {
                        Vec::new()
                    },
                },
                CheckOutcome::Skipped { reason } => MemberRow {
                    elem: m.elem,
                    pos: p.xi,
                    assessment: AssessmentView::new(assessment),
                    basis: scoped_detail(p.seismic_scope.as_ref(), reason),
                    detail: String::new(),
                    components: Vec::new(),
                },
            })
        })
        .collect();
    let counts = rows.iter().map(|row| row.assessment.source).collect();
    (rows, counts)
}

pub struct JointRow {
    pub node: NodeId,
    pub label: String,
    pub assessment: AssessmentView,
    pub basis: String,
    pub detail: String,
}

pub const COLUMN_BEAM_HEADINGS: [&str; 12] = [
    "階",
    "節点",
    "方向",
    "対象",
    "柱計 [kN·m]",
    "分母 [kN·m]",
    "耐力比",
    "下限",
    "選択ルート",
    "検定比",
    "判定",
    "内訳・未算定理由",
];

pub fn column_beam_cells(
    row: &sepika_design_jp::steel::column_beam::ColumnBeamRatio,
) -> [String; 12] {
    use sepika_core::units::to_display::moment_kn_m;
    let mut cells = [
        row.floor.clone(),
        row.node.map_or_else(|| "階計".into(), |n| n.0.to_string()),
        row.direction.clone(),
        row.scope.clone(),
        String::new(),
        String::new(),
        String::new(),
        String::new(),
        row.route.label().into(),
        String::new(),
        row.status().into(),
        row.detail.clone(),
    ];
    match &row.result {
        Ok(value) => {
            cells[4] = format!("{:.3}", moment_kn_m(value.columns_nmm));
            cells[5] = format!("{:.3}", moment_kn_m(value.denominator_nmm));
            cells[6] = format!("{:.5}", value.ratio());
            cells[7] = format!("{:.1}", value.lower_limit);
            match &row.outcome {
                Some(sepika_design_jp::CheckOutcome::Checked(check)) => {
                    cells[9] = format!("{:.5}", check.ratio());
                }
                Some(sepika_design_jp::CheckOutcome::Skipped { reason }) => {
                    cells[11] = format!("{reason}　{}", row.detail)
                }
                None => {}
            }
        }
        Err(reason) => cells[11] = format!("{reason}　{}", row.detail),
    }
    cells
}

pub fn joint_rows(joints: &[JointCheck]) -> (Vec<JointRow>, CheckCounts) {
    let rows: Vec<_> = joints
        .iter()
        .map(|j| match &j.outcome {
            CheckOutcome::Checked(cr) => {
                let assessment = j.assessment();
                let mut detail = scoped_detail(j.seismic_scope.as_ref(), &cr.detail);
                for component in &cr.components {
                    if component.detail.is_empty() {
                        continue;
                    }
                    if !detail.is_empty() {
                        detail.push('\n');
                    }
                    detail.push_str(&component.detail);
                }
                JointRow {
                    node: j.node,
                    label: j.label.clone(),
                    assessment: AssessmentView::new(assessment),
                    basis: if matches!(
                        assessment,
                        CheckAssessment::Checked(_) | CheckAssessment::Reference(_)
                    ) {
                        cr.basis.clone()
                    } else {
                        INVALID_CHECK_COMPONENTS.into()
                    },
                    detail,
                }
            }
            CheckOutcome::Skipped { reason } => JointRow {
                node: j.node,
                label: j.label.clone(),
                assessment: AssessmentView::joint(j),
                basis: scoped_detail(j.seismic_scope.as_ref(), reason),
                detail: String::new(),
            },
        })
        .collect();
    let counts = rows.iter().map(|row| row.assessment.source).collect();
    (rows, counts)
}
fn scoped_detail(scope: Option<&SeismicScope>, detail: &str) -> String {
    match scope {
        Some(SeismicScope::Unavailable) | None => detail.to_owned(),
        Some(scope) => format!("{}\n{detail}", scope.description()),
    }
}

/// 検定式の表示順。
pub const ALL_KINDS: [CheckKind; 8] = [
    CheckKind::Bending,
    CheckKind::Shear,
    CheckKind::Bond,
    CheckKind::FlexuralBond,
    CheckKind::AxialBending,
    CheckKind::Axial,
    CheckKind::Deflection,
    CheckKind::Provision,
];

/// 検定成分に現れる式を定義順に重複なく返す。
pub fn available_check_kinds<'a, I>(components_iter: I) -> Vec<CheckKind>
where
    I: IntoIterator<Item = &'a [CheckComponent]>,
{
    let mut present = [false; ALL_KINDS.len()];
    for comps in components_iter {
        for c in comps {
            if let Some(idx) = ALL_KINDS.iter().position(|k| *k == c.kind) {
                present[idx] = true;
            }
        }
    }
    ALL_KINDS
        .iter()
        .copied()
        .zip(present)
        .filter_map(|(k, p)| p.then_some(k))
        .collect()
}

/// ホバー詳細ツールチップの1行分（1検定位置）の判定表示。
pub enum RowVerdict {
    Ok,
    Ng,
    NgUnrated,
    /// 検定不能（理由）。
    Skipped(String),
}

/// ホバー詳細ツールチップの1行分（1検定位置）のデータ。
pub struct TooltipRow {
    /// 検定位置 xi ∈ [0,1]
    pub xi: f64,
    /// 列（`kinds`）に対応する検定比。該当式がない列・検定不能の行は `None`。
    pub values: Vec<Option<f64>>,
    pub verdict: RowVerdict,
}

/// 検定位置の順に、評価できた検定式別の値と未評価の理由を返す。
pub fn build_tooltip_rows(positions: &[PositionCheck]) -> (Vec<CheckKind>, Vec<TooltipRow>) {
    let kinds = available_check_kinds(positions.iter().filter_map(|p| match &p.outcome {
        CheckOutcome::Checked(cr) if checked_ratio(cr).is_some() => Some(cr.components.as_slice()),
        CheckOutcome::Checked(_) => None,
        CheckOutcome::Skipped { .. } => None,
    }));
    let rows = assess_positions(positions)
        .map(|(p, assessment, slenderness_reason)| match &p.outcome {
            CheckOutcome::Checked(cr) if checked_ratio(cr).is_none() => TooltipRow {
                xi: p.xi,
                values: vec![None; kinds.len()],
                verdict: RowVerdict::Skipped(INVALID_CHECK_COMPONENTS.into()),
            },
            CheckOutcome::Checked(cr) => {
                let values = kinds.iter().map(|k| cr.max_ratio_for_kind(*k)).collect();
                TooltipRow {
                    xi: p.xi,
                    values,
                    verdict: match (assessment, assessment.verdict()) {
                        (CheckAssessment::KnownNg(_), _) => RowVerdict::NgUnrated,
                        (_, Some(true)) => RowVerdict::Ok,
                        (_, Some(false)) => RowVerdict::Ng,
                        (_, None) => RowVerdict::Skipped(
                            slenderness_reason
                                .unwrap_or(INVALID_CHECK_COMPONENTS)
                                .into(),
                        ),
                    },
                }
            }
            CheckOutcome::Skipped { reason } => TooltipRow {
                xi: p.xi,
                values: vec![None; kinds.len()],
                verdict: RowVerdict::Skipped(reason.clone()),
            },
        })
        .collect();
    (kinds, rows)
}

/// 判定を伴う表示値。参考値など、比があっても合否を確定できない場合がある。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RatioView {
    value: f64,
    verdict: Option<bool>,
}

impl RatioView {
    fn new(value: f64) -> Self {
        Self {
            value,
            verdict: ratio_verdict(value),
        }
    }

    pub fn value(self) -> f64 {
        self.value
    }
    pub fn verdict(self) -> Option<bool> {
        self.verdict
    }

    pub fn bolt_end(bolts: &BeamBoltResult, end: usize) -> Option<Self> {
        Some(Self {
            value: bolts.ratios.get(end).copied().flatten()?,
            verdict: bolts.end_verdict(end),
        })
    }

    pub fn component(component: &CheckComponent) -> Self {
        Self::new(component.ratio)
    }

    pub fn post(post: &PostDesignResult) -> Option<Self> {
        Some(Self {
            value: post.evaluated_ratio()?,
            verdict: post.verdict(),
        })
    }
}

pub fn web_shear(row: &BeamDesignResult) -> Option<(&str, RatioView)> {
    row.web_shear_check().map(|(component, verdict)| {
        (
            component.detail.as_str(),
            RatioView {
                value: component.ratio,
                verdict,
            },
        )
    })
}

/// 床配筋の入力位置。境界の始点、X・Y方向の終点を全体座標の平面位置 [mm] で示す。
pub fn slab_bar_axes(model: &sepika_core::model::Model, slab: &sepika_core::model::Slab) -> String {
    let Some(points) = slab.boundary_coords(model).filter(|p| p.len() == 4) else {
        return "四辺の支持境界を確認してください".into();
    };
    let xy = |i: usize| format!("({:.0}, {:.0})", points[i][0], points[i][1]);
    format!("始点 {}　X終点 {}　Y終点 {} mm", xy(0), xy(1), xy(3))
}

/// 現在の入力と一致する検定記録から抜粋した二次部材・床板の結果。
pub struct FloorChecks {
    members: Vec<sepika_design_jp::floor::BeamCheck>,
    slabs: Vec<sepika_design_jp::floor::SlabCheck>,
}

impl crate::app::App {
    pub fn recorded_floor_checks(&self) -> Result<FloorChecks, String> {
        self.require_design_input()?;
        let bundle = self
            .state()
            .scoped
            .results
            .as_ref()
            .ok_or("検定記録がありません")?;
        Ok(FloorChecks {
            members: bundle.beam_checks.clone(),
            slabs: bundle.slab_checks.clone(),
        })
    }
}

impl FloorChecks {
    pub fn member(
        &self,
        target: sepika_design_jp::floor::BeamCheckTarget,
    ) -> Option<&BeamDesignResult> {
        self.members.iter().find(|r| r.1 == target).map(|r| &r.2)
    }

    pub fn slab(
        &self,
        id: sepika_core::ids::SlabId,
    ) -> Option<&sepika_design_jp::floor::SlabDesignResult> {
        self.slabs.iter().find(|r| r.0 == id).map(|r| &r.1)
    }
}

pub struct BeamSummary {
    pub forces_available: bool,
    pub deflection_denominator: Option<f64>,
    pub overall: Option<RatioView>,
}

impl From<&BeamDesignResult> for BeamSummary {
    fn from(row: &BeamDesignResult) -> Self {
        Self {
            forces_available: row.forces_available(),
            deflection_denominator: row.deflection_denominator(),
            overall: (!row.unchecked).then_some(RatioView {
                value: row.ratio,
                verdict: Some(row.ok),
            }),
        }
    }
}

pub struct PostDeflection {
    pub axes_mm: [Option<f64>; 2],
    pub resultant_mm: Option<f64>,
    pub relative: Option<f64>,
    pub ratio: Option<RatioView>,
    pub exceeded_without_ratio: bool,
}

impl PostDeflection {
    pub fn from_combination(combination: &PostCombinationResult, span_mm: f64) -> Option<Self> {
        let displacement = combination.displacement.as_ref()?;
        Some(Self {
            axes_mm: displacement.axes_mm,
            resultant_mm: displacement.resultant_mm,
            relative: displacement.relative(span_mm),
            ratio: combination.deflection_ratio.map(RatioView::new),
            exceeded_without_ratio: combination.deflection_limit_exceeded_without_ratio,
        })
    }
}

pub fn markers<'a>(
    envelope: &'a Envelope<'a>,
    elem: ElemId,
) -> impl Iterator<Item = (f64, RatioView)> + 'a {
    envelope
        .markers(elem)
        .map(|(xi, ratio)| (xi, RatioView::new(ratio)))
}

#[cfg(test)]
mod tests {
    use super::*;
    use sepika_design_jp::CheckResult;

    #[test]
    fn 余裕度の表示は合否境界と注意域を検定比と共有する() {
        assert_eq!(RatioBand::for_margin(1.25), RatioBand::Good);
        assert_eq!(RatioBand::for_margin(1.), RatioBand::Caution);
        assert_eq!(RatioBand::for_margin(0.999), RatioBand::Exceeded);
        assert_eq!(RatioBand::for_margin(0.), RatioBand::Exceeded);
    }

    #[test]
    fn 検定表と位置別の表示は未評価を含む場合に確認済みの超過だけを残す() {
        let positions =
            [[1., 0.5], [0.5, f64::NAN], [f64::NAN, 1.01]].map(|ratios| PositionCheck {
                xi: 0.5,
                seismic_scope: None,
                outcome: CheckOutcome::Checked(CheckResult {
                    basis: String::new(),
                    detail: String::new(),
                    components: ratios
                        .into_iter()
                        .map(|ratio| CheckComponent {
                            section: None,
                            kind: CheckKind::Shear,
                            ratio,
                            detail: String::new(),
                        })
                        .collect(),
                }),
            });
        let members = [MemberChecks {
            elem: ElemId(0),
            positions: positions.into(),
        }];
        let (rows, counts) = member_rows(&members);
        let (_, tooltip) = build_tooltip_rows(&members[0].positions);
        assert_eq!(counts.checked, 1);
        assert_eq!(counts.unchecked, 2);
        assert_eq!(counts.ng, 1);
        assert_eq!(rows[0].assessment.ratio(), Some(1.));
        assert_eq!(rows[0].assessment.verdict(), Some(true));
        assert!(matches!(tooltip[0].verdict, RowVerdict::Ok));
        assert_eq!(rows[1].assessment.ratio(), None);
        assert_eq!(rows[1].assessment.verdict(), None);
        assert!(matches!(tooltip[1].verdict, RowVerdict::Skipped(_)));
        assert_eq!(rows[2].assessment.ratio(), Some(1.01));
        assert_eq!(rows[2].assessment.verdict(), Some(false));
        assert!(rows[2].assessment.known_ng());
        assert!(matches!(tooltip[2].verdict, RowVerdict::NgUnrated));
    }

    #[test]
    fn ボルトの片端の比があっても未検定理由があれば合否を返さない() {
        let bolts = BeamBoltResult {
            symbol: String::new(),
            input: Default::default(),
            axial_n: [0.; 2],
            q_n: [0.; 2],
            supported: [true; 2],
            qa_per_bolt_n: None,
            qa_n: None,
            ratios: [Some(0.8), None],
            reasons: vec!["終端が未設定".into()],
        };
        let ratio = RatioView::bolt_end(&bolts, 0).unwrap();
        assert_eq!(ratio.value(), 0.8);
        assert_eq!(ratio.verdict(), None);
        assert_eq!(RatioView::bolt_end(&bolts, 1), None);
    }
}
