use super::*;
use references::DesignCheckKey::{Joint, Wall};
use sepika_core::diagnostic::{DiagSeverity, DiagTarget, Diagnostic};
use sepika_core::ids::NodeId;
use sepika_design_jp::joint_wiring::{RcJointRole, RC_JOINT_BIAXIAL_NOTE};
use sepika_design_jp::steel::column_beam::{
    ColumnBeamRatio, ColumnBeamRoute, COLUMN_BEAM_ROUTE_NOTICE,
};
use sepika_design_jp::wall_check::{WallCheckKind, WALL_ROUTE3_NOTICE, WALL_ROUTE_NOTICE};
use sepika_design_jp::{CheckAssessment, CheckOutcome};
use std::collections::BTreeSet;

pub(super) fn static_notice(d: &Diagnostic) -> bool {
    d.code == "D07027"
        && d.severity == DiagSeverity::Warning
        && d.message == RC_JOINT_ULTIMATE_STATIC_NOTICE
}

pub(super) fn missing_route(row: &ColumnBeamRatio) -> bool {
    row.route == ColumnBeamRoute::Unspecified
        && matches!(&row.outcome,
        Some(CheckOutcome::Skipped { reason }) if reason == COLUMN_BEAM_ROUTE_NOTICE)
}

pub(in crate::app::report) enum Notice<'a> {
    Wall(&'static str),
    Hoop(&'a str),
    Review(&'a str),
}

impl Additional<'_> {
    pub(in crate::app::report) fn summary_notice(&self) -> Option<Notice<'_>> {
        let r = self.record;
        let CheckOutcome::Skipped { reason } = self.outcome else {
            return None;
        };
        if r.ok.is_some() || r.ratio.is_some() || reason.is_empty() {
            return None;
        }
        match (&r.target, r.assessment?) {
            (
                Wall {
                    kind: WallCheckKind::SafetyShear,
                    elem: Some(id),
                    ..
                },
                CheckAssessment::Unchecked,
            ) => [WALL_ROUTE_NOTICE, WALL_ROUTE3_NOTICE]
                .into_iter()
                .find(|notice| *reason == format!("耐震壁 ID {}: {notice}", id.0))
                .map(Notice::Wall),
            (Joint(_, JointKind::RcHoopRecommendation), CheckAssessment::Recommendation) => {
                Some(Notice::Hoop(reason))
            }
            (Joint(_, JointKind::RcBiaxial), CheckAssessment::Unchecked)
                if reason == RC_JOINT_BIAXIAL_NOTE =>
            {
                Some(Notice::Review(reason))
            }
            (
                Joint(
                    _,
                    JointKind::RcShear {
                        role: RcJointRole::SeparateReview,
                        ..
                    },
                ),
                CheckAssessment::Unchecked,
            ) => Some(Notice::Review(reason)),
            _ => None,
        }
    }

    pub(in crate::app::report) fn joint_plane(&self) -> bool {
        matches!(
            self.record.target,
            Joint(
                _,
                JointKind::RcShear {
                    role: RcJointRole::Assessment,
                    ..
                }
            )
        ) && matches!(self.record.assessment, Some(CheckAssessment::Checked(_)))
            && self.record.ok.is_some()
            && self.record.ratio.is_some()
            && matches!(self.outcome, CheckOutcome::Checked(_))
    }
}

pub(super) fn target_label(r: &calculation_records::AdditionalRecord) -> String {
    match r.target {
        Joint(node, _) => format!("節点 #{}　{}", node.0, r.label),
        _ => r.label.clone(),
    }
}

pub(super) fn plane_detail(v: &sepika_design_jp::CheckResult) -> String {
    let (basis, detail) = match v.basis.split_once('。') {
        Some((title, warnings)) if v.detail.ends_with(warnings) => {
            (title, v.detail.trim_end_matches(warnings))
        }
        _ => (v.basis.as_str(), v.detail.as_str()),
    };
    let mut lines = vec![basis, detail];
    lines.extend(v.components.iter().map(|c| c.detail.as_str()));
    lines.join("\n")
}

#[derive(Default)]
struct Reviews<'a> {
    reasons: BTreeMap<&'a str, BTreeSet<String>>,
    planes: Vec<&'a calculation_records::AdditionalRecord>,
}

#[derive(Default)]
pub(super) struct Grouped<'a> {
    warnings: BTreeSet<(&'static str, Option<NodeId>, String, &'a str)>,
    columns: usize,
    walls: BTreeMap<&'static str, usize>,
    hoops: BTreeMap<&'a str, BTreeMap<NodeId, BTreeSet<String>>>,
    reviews: BTreeMap<NodeId, Reviews<'a>>,
}

impl<'a> Grouped<'a> {
    pub(super) fn new(checks: &'a Checks<'_>) -> Self {
        let mut groups = Self::default();
        for row in checks
            .loads
            .iter()
            .flat_map(|l| l.column_beam_ratios)
            .filter(|r| missing_route(r))
        {
            groups.columns += 1;
            groups.warnings.insert((
                "D07047",
                row.node,
                format!("柱梁耐力比　{}　{}", row.floor, row.direction),
                COLUMN_BEAM_ROUTE_NOTICE,
            ));
        }
        for a in &checks.additional {
            let r = a.record;
            if let Joint(node, _) = r.target {
                if a.joint_plane() {
                    groups.reviews.entry(node).or_default().planes.push(r);
                }
            }
            let Some(notice) = a.summary_notice() else {
                continue;
            };
            let load = r
                .load
                .as_ref()
                .map_or_else(|| "荷重指定なし".into(), inputs::load_label);
            match (notice, &r.target) {
                (Notice::Wall(notice), Wall { node, .. }) => {
                    *groups.walls.entry(notice).or_default() += 1;
                    if let CheckOutcome::Skipped { reason } = a.outcome {
                        groups
                            .warnings
                            .insert(("D07029", *node, r.label.clone(), reason));
                    }
                }
                (Notice::Hoop(reason), Joint(node, _)) => {
                    groups
                        .hoops
                        .entry(reason)
                        .or_default()
                        .entry(*node)
                        .or_default()
                        .insert(load);
                }
                (Notice::Review(reason), Joint(node, _)) => {
                    groups
                        .warnings
                        .insert(("D07027", Some(*node), r.label.clone(), reason));
                    let review = groups.reviews.entry(*node).or_default();
                    for part in reason.split('。').filter(|p| !p.is_empty()) {
                        review.reasons.entry(part).or_default().insert(load.clone());
                    }
                }
                _ => unreachable!(),
            }
        }
        groups
    }

    pub(super) fn individual<'s>(
        &'s self,
        s: &'s DiagnosticSection,
    ) -> impl Iterator<Item = &'s diagnostics::DiagnosticGroup> {
        s.rows.iter().filter(|g| {
            let d = &g.diagnostic;
            if s.stage != diagnostics::Stage::Design || d.severity != DiagSeverity::Warning {
                return true;
            }
            let node = match d.target {
                Some(DiagTarget::Member(_)) => return true,
                Some(DiagTarget::Node(n)) => Some(n),
                None => None,
            };
            !static_notice(d)
                && !self.warnings.contains(&(
                    d.code.as_str(),
                    node,
                    d.position.clone().unwrap_or_default(),
                    d.message.as_str(),
                ))
        })
    }

    pub(super) fn routes(&self, c: &mut Chapter) {
        if self.columns > 0 {
            c.list([format!("{COLUMN_BEAM_ROUTE_NOTICE}（{}件）。各階・方向の耐力と個別の未算定理由は第7章を参照してください。", self.columns)]);
        }
        for (notice, count) in &self.walls {
            c.list([format!(
                "RC壁の短期安全性照査（{count}件・未検定）　{notice}。"
            )]);
        }
    }

    pub(super) fn shows_plane(&self, a: &Additional<'_>) -> bool {
        a.joint_plane()
            && matches!(a.record.target, Joint(node, _) if self.reviews.get(&node).is_some_and(|r| !r.reasons.is_empty()))
    }

    pub(super) fn joints(&self, c: &mut Chapter) {
        if self.reviews.values().any(|r| !r.reasons.is_empty()) {
            c.list([
                "Warn　面内せん断の検定比は1以下でOK、1を超えるとNGです。",
                "面内がOKでも、記載の事項は別途照査してください。",
            ]);
            let t = c.table(
                "RC柱梁接合部の面内検定と警告",
                &["節点・最大検定比", "照査事項と対象荷重"],
            );
            t.kind = TableKind::Findings;
            for (node, review) in &self.reviews {
                if review.reasons.is_empty() {
                    continue;
                }
                let max = review
                    .planes
                    .iter()
                    .filter_map(|r| r.ratio)
                    .reduce(f64::max);
                let mut by_load = BTreeMap::<_, Vec<_>>::new();
                for (reason, loads) in &review.reasons {
                    by_load.entry(loads).or_default().push(*reason);
                }
                let mut exceeded = BTreeMap::<_, Vec<_>>::new();
                for plane in &review.planes {
                    if let (Some(false), Some(ratio)) = (plane.ok, plane.ratio) {
                        let load = plane
                            .load
                            .as_ref()
                            .map_or_else(|| "荷重指定なし".into(), inputs::load_label);
                        exceeded
                            .entry((&plane.label, display::ratio(ratio)))
                            .or_default()
                            .push(load);
                    }
                }
                let mut lines = exceeded
                    .into_iter()
                    .map(|((label, ratio), loads)| {
                        format!("NG　{label}　検定比 {ratio}　{}", loads.join("、"))
                    })
                    .collect::<Vec<_>>();
                for (loads, reasons) in by_load {
                    lines.push(loads.iter().cloned().collect::<Vec<_>>().join("、"));
                    lines.extend(reasons.into_iter().map(|s| format!("・{s}")));
                }
                let verdict = match max.and_then(sepika_design_jp::ratio_verdict) {
                    Some(true) => "OK",
                    Some(false) => "NG",
                    None => "判定なし",
                };
                let label = format!(
                    "節点 #{}\n{}　{verdict}",
                    node.0,
                    value(max.map(display::ratio))
                );
                let row = t.row(cells![label, lines.join("\n")]);
                row.flag(max.is_some_and(|v| v > 1.0));
                for r in &review.planes {
                    row.link(&r.evidence_id);
                }
            }
        }
        if !self.hoops.is_empty() {
            let t = c.table(
                "RC接合部帯筋の推奨間隔",
                &["対象荷重", "対象節点と推奨事項"],
            );
            t.kind = TableKind::Findings;
            for (reason, nodes) in &self.hoops {
                let mut by_load = BTreeMap::<_, Vec<_>>::new();
                for (node, loads) in nodes {
                    by_load
                        .entry(loads)
                        .or_default()
                        .push(format!("#{}", node.0));
                }
                for (loads, ids) in by_load {
                    t.row(cells![
                        loads.iter().cloned().collect::<Vec<_>>().join("、"),
                        format!("{reason}\n節点 {}", ids.join("、"))
                    ]);
                }
            }
        }
    }
}
