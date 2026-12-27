//! 荷重状態ごとの架構検定と最大検定比。
use crate::steel_route_two::PositionCheck;
use crate::{design_load::DesignLoad, wall_check::WallCheck, LoadTerm};
use sepika_core::ids::{ElemId, NodeId};

/// 1 部材分の断面検定結果（検定位置の列。`positions` は `xi` 昇順）。
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct MemberChecks {
    pub elem: ElemId,
    pub positions: Vec<PositionCheck>,
}

use crate::joint_wiring::JointCheck;

/// フラットな `(部材, 位置別の検定結果)` の列を部材単位にグループ化し、部材内を
/// `xi` 昇順に並べ替える（`run_design_check` での検定結果組み立てに使う）。
/// 部材の出現順は入力列での初出順を保つ。
pub fn group_member_checks(flat: Vec<(ElemId, PositionCheck)>) -> Vec<MemberChecks> {
    let mut order: Vec<ElemId> = Vec::new();
    let mut by_elem: std::collections::HashMap<ElemId, Vec<PositionCheck>> =
        std::collections::HashMap::new();
    for (elem, position) in flat {
        by_elem
            .entry(elem)
            .or_insert_with(|| {
                order.push(elem);
                Vec::new()
            })
            .push(position);
    }
    order
        .into_iter()
        .map(|elem| {
            let mut positions = by_elem.remove(&elem).unwrap_or_default();
            positions.sort_by(|a, b| a.xi.partial_cmp(&b.xi).unwrap_or(std::cmp::Ordering::Equal));
            MemberChecks { elem, positions }
        })
        .collect()
}

#[derive(Default, Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct FrameChecks {
    /// 柱梁耐力比。指定したルートの検定だけを集計する。
    #[serde(default)]
    pub column_beam_ratios: Vec<crate::steel::column_beam::ColumnBeamRatio>,
    #[serde(default)]
    pub route_two_stories: Vec<crate::steel_route_two::SteelRouteTwoStory>,
    #[serde(default)]
    pub diagnostics: Vec<sepika_core::diagnostic::Diagnostic>,
    pub member_checks: Vec<MemberChecks>,
    #[serde(default)]
    pub rc_section_references: Vec<(ElemId, f64, crate::CheckResult)>,
    pub joint_checks: Vec<JointCheck>,
    pub wall_checks: Vec<WallCheck>,
    pub rc_column_ductility_advisories: Vec<crate::RcColumnDuctilityAdvisory>,
}

#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct DesignCheck {
    pub source: DesignLoad,
    pub state: Option<crate::design_load::DesignLoadState>,
    pub status: CheckStatus,
}

#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub enum CheckStatus {
    DisplayOnly,
    Failed(String),
    Checked(FrameChecks),
}

use crate::CheckAssessment;
use sepika_core::diagnostic::{DiagSeverity, DiagTarget, Diagnostic};

fn assessment_diagnostics(
    outcome: &CheckOutcome,
    assessment: CheckAssessment,
    missing: &'static str,
    exceeded: &'static str,
    mut add: impl FnMut(Diagnostic),
) {
    if matches!(
        assessment,
        CheckAssessment::Unchecked | CheckAssessment::KnownNg(_)
    ) {
        let reason = match outcome {
            CheckOutcome::Skipped { reason } => reason.as_str(),
            CheckOutcome::Checked(_) => {
                "未検定の項目があります。別途照査の要否を確認してください。"
            }
        };
        add(Diagnostic::warning(missing, reason));
    }
    if assessment.verdict() == Some(false) {
        if let Some(ratio) = assessment.ratio() {
            add(Diagnostic::warning(
                exceeded,
                format!("検定比 {ratio:.4} が上限を超えています。"),
            ));
        }
    }
}

impl WallCheck {
    fn included_in_batch(&self) -> bool {
        self.seismic_target
            && self.skip_kind != Some(WallSkipKind::NotApplicable)
            && self.kind != WallCheckKind::ReferenceSkeleton
    }
}

impl FrameChecks {
    /// 表示中の検定位置によらず、部材別の注意と未算定を返す。
    pub fn calculation_diagnostics(&self) -> Vec<sepika_core::diagnostic::Diagnostic> {
        use crate::RcColumnDuctilityComparison;
        let mut rows = self.diagnostics.clone();
        let qd1_positions: HashSet<_> = self
            .diagnostics
            .iter()
            .filter(|d| d.code == "D07020")
            .filter_map(|d| match d.target {
                Some(DiagTarget::Member(member)) => Some((member, d.position.as_deref()?)),
                _ => None,
            })
            .collect();
        for advisory in &self.rc_column_ductility_advisories {
            for (xi, comparison) in &advisory.positions {
                let d=match comparison {
                    RcColumnDuctilityComparison::Unavailable=>Diagnostic::warning("D07023","RC柱の短期圧縮靱性推奨値と比較できません"),
                    RcColumnDuctilityComparison::Compared{compression_n_per_mm2,standard_n_per_mm2,exceeds_standard:true}=>Diagnostic::warning("D07022",format!("短期圧縮応力度 {compression_n_per_mm2:.3} N/mm² が靱性の標準推奨値 {standard_n_per_mm2:.3} N/mm² を超えます。適用条件を確認してください。")),
                    _=>continue,
                };
                rows.push(d.member(advisory.elem).at(format!("ξ={xi}")));
            }
        }
        for member in &self.member_checks {
            if member.positions.is_empty() {
                rows.push(
                    Diagnostic::warning("D07024", "検定位置がありません").member(member.elem),
                );
            }
            for (position, assessment, _) in crate::assess_positions(&member.positions) {
                let mut add = |d: Diagnostic| {
                    rows.push(d.member(member.elem).at(format!("ξ={}", position.xi)))
                };
                assessment_diagnostics(&position.outcome, assessment, "D07024", "D07026", &mut add);
                if let CheckOutcome::Checked(result) = &position.outcome {
                    for component in &result.components {
                        if let Some(w) = component.rc_beam_qd1_slab_warning() {
                            let location = format!("ξ={}", position.xi);
                            if !qd1_positions.contains(&(member.elem, location.as_str())) {
                                add(Diagnostic::warning("D07020", w));
                            }
                        }
                        if let Some(w) = component.steel_column_assumed_c() {
                            add(Diagnostic::new("D07021", DiagSeverity::Info, w));
                        }
                    }
                }
            }
        }
        for row in &self.column_beam_ratios {
            let mut diagnostic = match &row.outcome {
                Some(CheckOutcome::Skipped { reason }) => Diagnostic::warning("D07047", reason),
                _ => continue,
            };
            diagnostic.target = row.node.map(DiagTarget::Node);
            rows.push(diagnostic.at(format!("柱梁耐力比　{}　{}", row.floor, row.direction)));
        }
        for joint in self.joint_checks.iter().filter(|j| j.is_assessment()) {
            assessment_diagnostics(
                &joint.outcome,
                joint.assessment(),
                "D07027",
                "D07028",
                |mut d| {
                    d.target = Some(DiagTarget::Node(joint.node));
                    rows.push(d.at(&joint.label));
                },
            );
        }
        for wall in self.wall_checks.iter().filter(|w| w.included_in_batch()) {
            if let Some(assessment) = wall.assessment() {
                assessment_diagnostics(&wall.outcome, assessment, "D07029", "D07030", |mut d| {
                    d.target = wall.node.map(DiagTarget::Node);
                    rows.push(d.at(wall.label()));
                });
            }
        }
        rows
    }
}

impl DesignCheck {
    pub fn combination_id(&self) -> Option<sepika_core::ids::LoadCombinationId> {
        match self.source {
            DesignLoad::Combination(id) => Some(id),
            _ => None,
        }
    }
    fn missing_reason(&self) -> Option<&str> {
        match &self.status {
            CheckStatus::Failed(reason) => Some(reason),
            CheckStatus::Checked(_) if self.state.is_none() => Some("荷重状態が未判定です"),
            _ => None,
        }
    }

    pub fn term(&self) -> Option<LoadTerm> {
        use crate::design_load::LoadDuration;
        Some(match self.state?.duration {
            LoadDuration::Long => LoadTerm::Long,
            LoadDuration::Short => LoadTerm::Short,
        })
    }
    pub fn checks(&self) -> Option<&FrameChecks> {
        match &self.status {
            CheckStatus::Checked(checks) => Some(checks),
            _ => None,
        }
    }
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum CheckScope {
    #[default]
    All,
    Long,
    Short,
    Combination(sepika_core::ids::LoadCombinationId),
}

impl CheckScope {
    pub fn includes(self, row: &DesignCheck) -> bool {
        if matches!(row.status, CheckStatus::DisplayOnly) {
            return false;
        }
        match self {
            Self::All => true,
            Self::Long => row.term() != Some(LoadTerm::Short),
            Self::Short => row.term() != Some(LoadTerm::Long),
            Self::Combination(id) => row.combination_id() == Some(id),
        }
    }
}

use crate::{
    check_is_unrated, ratio_verdict,
    wall_check::{WallCheckKind, WallSkipKind},
    CheckComponent, CheckOutcome, CheckRatioFilter,
};
use sepika_core::ids::WallPlateId;
use std::collections::{BTreeMap, HashSet};

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum CheckTarget {
    Member(ElemId),
    Joint(NodeId),
    ColumnBeamFloor(Option<sepika_core::ids::StoryId>),
    Wall(
        Option<WallPlateId>,
        Option<ElemId>,
        Option<NodeId>,
        WallCheckKind,
    ),
}

impl CheckTarget {
    pub fn label(self) -> String {
        match self {
            Self::Member(id) => format!("部材{}", id.0),
            Self::Joint(id) => format!("節点{}", id.0),
            Self::ColumnBeamFloor(story) => story.map_or_else(
                || "柱梁耐力比・階不明".into(),
                |id| format!("柱梁耐力比・階ID{}", id.0),
            ),
            Self::Wall(plate, elem, node, kind) => {
                let id = plate
                    .map(|id| format!("壁版{}", id.0))
                    .or_else(|| elem.map(|id| format!("壁要素{}", id.0)))
                    .or_else(|| node.map(|id| format!("壁節点{}", id.0)))
                    .unwrap_or_else(|| "壁".into());
                format!("{id} {}", kind.label())
            }
        }
    }
}

/// 支配値の出所。同じ位置の別の切断側・検定式も元の行で区別する。
#[derive(Clone, Copy, Debug)]
pub struct GoverningCheck<'a> {
    pub index: Option<usize>,
    pub target: CheckTarget,
    pub position: Option<&'a PositionCheck>,
    pub outcome: &'a CheckOutcome,
    pub component: &'a CheckComponent,
}

#[derive(Default, Debug, Clone, Copy)]
pub struct Maximum<'a> {
    pub governing: Option<GoverningCheck<'a>>,
    pub incomplete: bool,
}

impl<'a> Maximum<'a> {
    fn include(&mut self, other: Self) {
        self.incomplete |= other.incomplete;
        if let Some(item) = other.governing {
            if self
                .governing
                .is_none_or(|prev| prev.component.ratio < item.component.ratio)
            {
                self.governing = Some(item);
            }
        }
    }

    /// 未検定を含む場合、確認できた NG だけを表示する。
    pub fn displayed(&self) -> Option<(f64, bool)> {
        let ratio = self.governing?.component.ratio;
        let ok = ratio_verdict(ratio)?;
        (!self.incomplete || !ok).then_some((ratio, ok))
    }

    pub fn verdict(&self) -> &'static str {
        match (self.displayed(), self.incomplete) {
            (Some((_, false)), true) => "NG（未検定あり）",
            (_, true) => "未検定",
            (Some((_, false)), false) => "NG",
            (Some((_, true)), false) => "OK",
            (None, false) => "対象外",
        }
    }
}

#[derive(Default)]
pub struct Envelope<'a> {
    pub overall: Maximum<'a>,
    pub targets: BTreeMap<CheckTarget, Maximum<'a>>,
    pub positions: BTreeMap<ElemId, BTreeMap<u64, Maximum<'a>>>,
    pub failed: usize,
    pub included: usize,
}

#[derive(Default)]
pub struct EnvelopeSummary {
    pub max_ratio: Option<f64>,
    pub ng_count: usize,
    pub node_count: usize,
}

impl<'a> Envelope<'a> {
    /// 集計に用いた検定式の範囲で、壁は支配項目の算定済み検定比を最大値に含める。
    pub fn summary(&self, filter: CheckRatioFilter) -> EnvelopeSummary {
        let mut summary = EnvelopeSummary::default();
        for (target, max) in &self.targets {
            let displayed = max.displayed();
            let ratio = if matches!(target, CheckTarget::Wall(..)) {
                max.governing
                    .and_then(|g| crate::ratio_for_filter(g.outcome, filter).map(|v| v.0))
            } else {
                displayed.map(|v| v.0)
            };
            if let Some(r) = ratio {
                summary.max_ratio = Some(summary.max_ratio.map_or(r, |previous| previous.max(r)));
            }
            if let Some((_, ok)) = displayed {
                summary.ng_count += usize::from(!ok);
                summary.node_count += usize::from(matches!(target, CheckTarget::Joint(_)));
            }
        }
        summary
    }

    fn add<const DETAILS: bool>(
        &mut self,
        index: Option<usize>,
        target: CheckTarget,
        position: Option<&'a PositionCheck>,
        outcome: &'a CheckOutcome,
        filter: CheckRatioFilter,
    ) {
        let (best, complete) = match outcome {
            CheckOutcome::Checked(result) => {
                crate::check_ratio::governing_component(result, filter)
            }
            CheckOutcome::Skipped { .. } => (None, false),
        };
        let mut row = Maximum {
            incomplete: !complete,
            governing: best.map(|component| GoverningCheck {
                index,
                target,
                position,
                outcome,
                component,
            }),
        };
        if let (CheckTarget::Member(id), Some(p)) = (target, position) {
            if !(0.0..=1.0).contains(&p.xi) {
                row = Maximum {
                    incomplete: true,
                    governing: None,
                };
            } else if DETAILS {
                self.positions
                    .entry(id)
                    .or_default()
                    .entry(p.xi.abs().to_bits())
                    .or_default()
                    .include(row);
            }
        }
        if DETAILS {
            self.targets.entry(target).or_default().include(row);
        }
        self.overall.include(row);
    }
}

pub fn frames(
    rows: &[DesignCheck],
    batch: bool,
    scope: CheckScope,
) -> impl Iterator<Item = (Option<usize>, &FrameChecks)> {
    rows.iter().enumerate().filter_map(move |(i, row)| {
        if batch && !scope.includes(row) {
            return None;
        }
        Some((batch.then_some(i), row.checks()?))
    })
}

/// 登録順、検定位置順、成分順で最初の同率最大を採用する。
pub fn envelope(
    rows: &[DesignCheck],
    batch: bool,
    scope: CheckScope,
    filter: CheckRatioFilter,
) -> Envelope<'_> {
    aggregate::<true>(rows, batch, scope, filter, |_| {})
}

/// 登録順に各組合せの最大と全体の包絡を同時に求める。表示専用の行は空欄。
pub fn batch_summary(rows: &[DesignCheck]) -> (Envelope<'_>, Vec<Maximum<'_>>) {
    let mut maxima = Vec::with_capacity(rows.len());
    let all = aggregate::<true>(rows, true, CheckScope::All, CheckRatioFilter::Max, |max| {
        maxima.push(max)
    });
    (all, maxima)
}

fn aggregate<'a, const DETAILS: bool>(
    rows: &'a [DesignCheck],
    batch: bool,
    scope: CheckScope,
    filter: CheckRatioFilter,
    mut visit: impl FnMut(Maximum<'a>),
) -> Envelope<'a> {
    let mut result = Envelope::default();
    let mut member_reviews = HashSet::new();
    for (i, row) in rows.iter().enumerate() {
        if batch && !scope.includes(row) {
            visit(Maximum::default());
            continue;
        }
        let previous = std::mem::take(&mut result.overall);
        if batch {
            result.included += 1;
            if row.missing_reason().is_some() {
                result.failed += 1;
                result.overall.incomplete = true;
            }
        }
        if let Some(frame) = row.checks() {
            result.include_frame::<DETAILS>(batch.then_some(i), frame, filter, &mut member_reviews);
        }
        let maximum = std::mem::replace(&mut result.overall, previous);
        visit(maximum);
        result.overall.include(maximum);
    }
    if result.failed > 0 {
        result.overall.incomplete = true;
        for item in result
            .targets
            .values_mut()
            .chain(result.positions.values_mut().flat_map(|p| p.values_mut()))
        {
            item.incomplete = true;
        }
    }
    result.finish(member_reviews)
}

impl<'a> Envelope<'a> {
    /// 全組合せの対象件数と最大を求め、登録順に行の最大を渡す。表示専用の行は空欄。
    pub fn batch_overview(
        rows: &'a [DesignCheck],
        visit: impl FnMut(Maximum<'a>),
    ) -> (usize, Maximum<'a>) {
        let all = aggregate::<false>(rows, true, CheckScope::All, CheckRatioFilter::Max, visit);
        (all.included, all.overall)
    }

    /// 部材内の材軸位置に対応する包絡値。正負のゼロは同じ位置とする。
    pub fn position_maximum(&self, elem: ElemId, xi: f64) -> Option<&Maximum<'a>> {
        self.positions.get(&elem)?.get(&xi.abs().to_bits())
    }

    pub fn for_frame(frame: &'a FrameChecks, filter: CheckRatioFilter) -> Self {
        let mut result = Self::default();
        let mut member_reviews = HashSet::new();
        result.include_frame::<true>(None, frame, filter, &mut member_reviews);
        result.finish(member_reviews)
    }

    fn finish(mut self, member_reviews: HashSet<ElemId>) -> Self {
        for id in member_reviews {
            if let Some(positions) = self.positions.get_mut(&id) {
                for maximum in positions.values_mut() {
                    maximum.incomplete = true;
                }
            }
        }
        self
    }

    fn include_frame<const DETAILS: bool>(
        &mut self,
        index: Option<usize>,
        frame: &'a FrameChecks,
        filter: CheckRatioFilter,
        member_reviews: &mut HashSet<ElemId>,
    ) {
        for m in &frame.member_checks {
            let target = CheckTarget::Member(m.elem);
            if m.positions.is_empty() {
                if DETAILS {
                    member_reviews.insert(m.elem);
                    self.targets.entry(target).or_default().incomplete = true;
                }
                self.overall.incomplete = true;
            }
            for p in &m.positions {
                if DETAILS && p.outcome.rc_column_slenderness_reason().is_some() {
                    member_reviews.insert(m.elem);
                }
                self.add::<DETAILS>(index, target, Some(p), &p.outcome, filter);
            }
        }
        for row in &frame.column_beam_ratios {
            if let Some(outcome) = &row.outcome {
                let target = row
                    .node
                    .map_or(CheckTarget::ColumnBeamFloor(row.story), CheckTarget::Joint);
                self.add::<DETAILS>(index, target, None, outcome, filter);
            }
        }
        for j in &frame.joint_checks {
            let target = CheckTarget::Joint(j.node);
            if j.is_assessment() {
                self.add::<DETAILS>(index, target, None, &j.outcome, filter);
            } else if j.is_reference() {
                if DETAILS {
                    self.targets.entry(target).or_default().incomplete = true;
                }
                self.overall.incomplete = true;
            }
        }
        for wall in &frame.wall_checks {
            if wall.included_in_batch() {
                self.add::<DETAILS>(
                    index,
                    CheckTarget::Wall(wall.plate, wall.elem, wall.node, wall.kind),
                    None,
                    &wall.outcome,
                    filter,
                );
            }
        }
    }

    pub fn markers(&self, id: ElemId) -> impl Iterator<Item = (f64, f64)> + '_ {
        self.positions
            .get(&id)
            .into_iter()
            .flatten()
            .filter_map(|(&bits, max)| Some((f64::from_bits(bits), max.displayed()?.0)))
    }
}

pub fn governing_column_assumption(positions: &[PositionCheck]) -> Option<&'static str> {
    let mut result = Envelope::default();
    for p in positions {
        result.add::<false>(
            None,
            CheckTarget::Member(ElemId(0)),
            Some(p),
            &p.outcome,
            CheckRatioFilter::Max,
        );
    }
    let (ratio, _) = result.overall.displayed()?;
    positions
        .iter()
        .find_map(|position| match &position.outcome {
            CheckOutcome::Checked(result) => result
                .components
                .iter()
                .filter(|component| component.ratio == ratio)
                .find_map(CheckComponent::steel_column_assumed_c),
            CheckOutcome::Skipped { .. } => None,
        })
}

#[derive(Default)]
pub struct ComponentComparison<'a> {
    pub maximum: Maximum<'a>,
    pub items: Vec<(Option<usize>, &'a CheckComponent)>,
}

#[derive(Default)]
pub struct PositionComparison<'a> {
    pub components: BTreeMap<crate::CheckKind, ComponentComparison<'a>>,
    pub missing: Vec<(Option<usize>, Option<&'a str>)>,
}

pub fn compare_positions(
    rows: &[DesignCheck],
    id: ElemId,
) -> BTreeMap<u64, PositionComparison<'_>> {
    let mut positions = BTreeMap::<u64, PositionComparison>::new();
    let mut incomplete = Vec::new();
    for (i, row) in rows.iter().enumerate() {
        if let Some(reason) = row.missing_reason() {
            incomplete.push((Some(i), Some(reason)));
        }
        let Some(frame) = row.checks() else { continue };
        let index = Some(i);

        for m in frame.member_checks.iter().filter(|m| m.elem == id) {
            if m.positions.is_empty() {
                incomplete.push((index, Some("検定位置がありません")));
            }
            for p in &m.positions {
                let pos = positions.entry(p.xi.abs().to_bits()).or_default();
                match &p.outcome {
                    CheckOutcome::Checked(cr) => {
                        for component in cr.valid_components() {
                            let entry = pos.components.entry(component.kind).or_default();
                            entry.items.push((index, component));
                            entry.maximum.include(Maximum {
                                incomplete: false,
                                governing: Some(GoverningCheck {
                                    index,
                                    target: CheckTarget::Member(id),
                                    position: Some(p),
                                    outcome: &p.outcome,
                                    component,
                                }),
                            });
                        }
                        if check_is_unrated(&p.outcome) {
                            pos.missing.push((index, None));
                        }
                    }
                    CheckOutcome::Skipped { reason } => {
                        let missing = if p.outcome.rc_column_slenderness_reason().is_some() {
                            &mut incomplete
                        } else {
                            &mut pos.missing
                        };
                        missing.push((index, Some(reason)));
                    }
                }
            }
        }
    }
    for pos in positions.values_mut() {
        pos.missing.extend_from_slice(&incomplete);
        if !pos.missing.is_empty() {
            for comparison in pos.components.values_mut() {
                comparison.maximum.incomplete = true;
            }
        }
    }
    positions
}
