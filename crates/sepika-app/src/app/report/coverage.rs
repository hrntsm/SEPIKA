use super::*;

pub(super) const CATALOG_VERSION: &str = "2026-12-26.3";

#[derive(Serialize)]
pub struct ReportRequirement {
    pub id: &'static str,
    pub description: &'static str,
    pub section: &'static str,
    pub in_scope: bool,
    pub review: &'static str,
    pub origin: &'static str,
    pub x: ReportCoverage,
    pub y: ReportCoverage,
}

#[derive(Serialize)]
pub struct ReportCoverage {
    pub in_route: Option<bool>,
    pub status: &'static str,
    pub applicability: &'static str,
    pub summary: DetailSummary,
    pub file: Option<&'static str>,
    pub evidence_ids: Vec<String>,
    pub gaps: Vec<String>,
    pub details: Vec<ReportDetail>,
}

#[derive(Default, Serialize)]
pub struct DetailSummary {
    pub recorded: usize,
    pub missing: usize,
    pub reference: usize,
    pub failed: usize,
}

impl ReportCoverage {
    pub fn description(&self) -> String {
        let mut label = self.status.to_string();
        if !self.applicability.is_empty() {
            label.push_str(&format!("　{}", self.applicability));
        }
        if !self.details.is_empty() {
            let s = &self.summary;
            label.push_str(&format!(
                "　記録 {}・不足等 {}・参考等 {}・判定NG {}",
                s.recorded, s.missing, s.reference, s.failed
            ));
        }
        label
    }
}

impl ReportRequirement {
    /// 設計者の記述に指定できる記載事項 ID と明示事項を掲載順に返す。
    pub fn catalog() -> impl Iterator<Item = (&'static str, &'static str)> {
        catalog().map(|[id, description, ..]| (id, description))
    }

    pub fn in_scope(id: &str) -> bool {
        !matches!(
            id,
            "C08"
                | "C09"
                | "C10"
                | "C11"
                | "C12"
                | "C13"
                | "C35"
                | "C36"
                | "C37"
                | "C38"
                | "C39"
                | "C40"
        )
    }

    pub fn needs_review(&self) -> bool {
        [&self.x, &self.y].iter().any(|r| {
            !r.gaps.is_empty()
                || r.summary.failed > 0
                || matches!(r.applicability, "未確認" | "再確認")
        })
    }
}

#[derive(Clone, Copy)]
pub(super) enum CheckState {
    Verdict(Option<bool>),
    Reference,
    Excluded,
}

impl ReportRoute {
    fn includes(self, id: &str) -> Option<bool> {
        use ReportRoute::*;
        match self {
            Unspecified => None,
            Route1 => Some(id.starts_with('C')),
            Route2 => Some(!id.starts_with('U')),
            Route3 => Some(!id.starts_with('R')),
        }
    }

    pub(super) fn label(self) -> &'static str {
        match self {
            Self::Unspecified => "未指定",
            Self::Route1 => "ルート1",
            Self::Route2 => "ルート2",
            Self::Route3 => "ルート3",
        }
    }
}

pub(super) fn catalog() -> impl Iterator<Item = [&'static str; 4]> {
    include_str!("requirements.tsv").lines().map(|line| {
        let mut fields = line.split('\t');
        std::array::from_fn(|_| fields.next().expect("記載事項の定義"))
    })
}

impl Report<'_> {
    pub(super) fn coverage(&self, chapters: &mut [document::Chapter]) -> Vec<ReportRequirement> {
        let mut rows: Vec<_> = catalog()
            .map(|[id, description, section, origin]| ReportRequirement {
                id,
                description,
                section,
                origin,
                in_scope: ReportRequirement::in_scope(id),
                review: self.info.review(id),
                x: self.coverage_for(id, SeismicDir::X, self.options.route_x),
                y: self.coverage_for(id, SeismicDir::Y, self.options.route_y),
            })
            .collect();
        for (id, dir, detail) in chapters.iter_mut().flat_map(|c| c.listings.drain(..)) {
            let item = rows.iter_mut().find(|r| r.id == id).expect("記載事項ID");
            for (d, row) in [(SeismicDir::X, &mut item.x), (SeismicDir::Y, &mut item.y)] {
                if dir.is_none_or(|v| v == d)
                    && row.in_route != Some(false)
                    && row.status != "抜粋対象外"
                {
                    row.details.push(detail.clone());
                }
            }
        }
        for item in &mut rows {
            for (dir, row) in [(SeismicDir::X, &mut item.x), (SeismicDir::Y, &mut item.y)] {
                if !item.in_scope || row.in_route == Some(false) {
                    continue;
                }
                if item.id == "C32" && self.options.checks {
                    use sepika_design_jp::design_load::LoadDuration;
                    for (duration, name) in
                        [(LoadDuration::Long, "長期"), (LoadDuration::Short, "短期")]
                    {
                        if !self.checks.loads.iter().any(|l| {
                            l.status != "excluded"
                                && l.state.is_some_and(|s| s.duration == duration)
                                && self.load_direction(&l.key).is_none_or(|d| d == dir)
                        }) {
                            row.details.push(ReportDetail {
                                target: name.into(),
                                element: "断面検定比図",
                                status: "未検定",
                                reason: "該当期間の検定用荷重の記録なし".into(),
                                verdict: None,
                                calculation: None,
                                adoption: None,
                                figure: None,
                                evidence_id: None,
                            });
                        }
                    }
                }
                if row.status != "抜粋対象外" {
                    if self
                        .info
                        .notes
                        .get(item.id)
                        .is_some_and(|n| !n.trim().is_empty())
                    {
                        row.evidence_ids.push(format!("note-{}", item.id));
                    }
                    for (i, _) in self
                        .info
                        .materials
                        .iter()
                        .enumerate()
                        .filter(|(_, m)| m.requirement == item.id)
                    {
                        row.evidence_ids.push(format!("material-index-{i}"));
                    }
                }
                if row.status != "抜粋対象外" {
                    let axis = usize::from(dir == SeismicDir::Y);
                    row.applicability = "未確認";
                    if let Some(review) = self
                        .info
                        .reviews
                        .get(item.id)
                        .map(|r| &r[axis])
                        .filter(|r| **r != RequirementReview::default())
                    {
                        row.applicability = review.label(self.info.revision);
                        row.evidence_ids.push(format!("review-{}-{axis}", item.id));
                    }
                }
                row.finish(item.id);
                if row.status == "未収録"
                    && row.details.iter().all(|d| d.element == "設計者記述")
                    && item.origin.contains(['設', '別'])
                {
                    row.status = "設計者確認待ち";
                }
            }
        }
        rows
    }

    pub(super) fn check_listings(&self, c: &mut document::Chapter) {
        use sepika_core::model::ElementKind;
        let Some((_, model)) = self.design_input_record() else {
            return;
        };
        for load in self.checks.loads.iter().filter(|l| l.status != "excluded") {
            let dir = self.load_direction(&load.key);
            let seen: std::collections::HashSet<_> = self
                .checks
                .positions
                .iter()
                .filter(|p| p.load == load.key)
                .map(|p| p.member)
                .collect();
            for e in model.elements.iter().filter(|e| {
                matches!(e.kind, ElementKind::Beam | ElementKind::Brace) && !seen.contains(&e.id)
            }) {
                c.listing(
                    "C28",
                    dir,
                    format!("{}　部材 #{}", load.name, e.id.0),
                    "検定位置",
                    "未検定",
                    load.reason
                        .as_deref()
                        .unwrap_or("位置記録なし。検定対象・除外理由を要確認"),
                );
            }
        }
        for p in &self.checks.positions {
            let dir = self.load_direction(&p.load);
            let label = format!(
                "部材 #{} ξ={} {}",
                p.member.0,
                p.xi,
                document::inputs::load_label(&p.load)
            );
            let d = c.listing(
                "C28",
                dir,
                &label,
                "検定位置",
                if p.section.is_some() {
                    "記録あり"
                } else {
                    "一部不足"
                },
                p.reason.unwrap_or(""),
            );
            d.evidence_id = Some(p.evidence_id.clone());
            d.verdict = p.ok;
            d.calculation = Some(if p.envelope_incomplete {
                "一部未検定"
            } else if p.ok.is_some() {
                "検定済み"
            } else {
                "判定なし"
            });
            for component in &p.components {
                let target = format!("{label} {}", component.kind.label());
                for (id, element) in [
                    ("C29", "発生応力度"),
                    ("C30", "許容応力度"),
                    ("C31", "検定比"),
                ] {
                    if matches!(id, "C29" | "C30") {
                        if let Some((quantity, available)) = component.other_quantity(id) {
                            let unused = if !available && id == "C30" {
                                component.unused_reason(quantity)
                            } else {
                                None
                            };
                            let d = c.listing(
                                id,
                                dir,
                                &target,
                                quantity,
                                if available {
                                    "別量で比較"
                                } else if unused.is_some() {
                                    "不使用"
                                } else {
                                    "未収録"
                                },
                                unused.map_or_else(
                                    || document::results::comparison(component.section_check),
                                    str::to_owned,
                                ),
                            );
                            d.calculation = Some(if component.ok.is_some() {
                                "検定済み"
                            } else {
                                "判定なし"
                            });
                            d.evidence_id = Some(component.evidence_id.clone());
                            continue;
                        }
                        let parts = component.stress_parts(id);
                        if !parts.is_empty() {
                            for (part, stress) in parts {
                                let unused = if id == "C30" && stress.is_none() {
                                    component.unused_reason(part)
                                } else {
                                    None
                                };
                                let d = c.listing(
                                    id,
                                    dir,
                                    format!("{target}　{part}"),
                                    element,
                                    if unused.is_some() {
                                        "不使用"
                                    } else if stress.is_some() {
                                        "記録あり"
                                    } else {
                                        "未収録"
                                    },
                                    stress.map_or_else(
                                        || unused.unwrap_or("該当条件と許容値の記録を確認").into(),
                                        |v| format!("{v} N/mm²"),
                                    ),
                                );
                                d.calculation = Some(if component.ok.is_some() {
                                    "検定済み"
                                } else {
                                    "判定なし"
                                });
                                d.evidence_id = Some(component.evidence_id.clone());
                            }
                            continue;
                        }
                    }
                    let present = component.records(id);
                    let reason = if present {
                        component.reason.unwrap_or("")
                    } else if id == "C31" {
                        "比の記録なし"
                    } else {
                        "応力度の記録なし。耐力式等の適用を個別確認"
                    };
                    let d = c.listing(
                        id,
                        dir,
                        &target,
                        element,
                        if present { "記録あり" } else { "未収録" },
                        reason,
                    );
                    d.calculation = Some(if component.ok.is_some() {
                        "検定済み"
                    } else {
                        "判定なし"
                    });
                    d.evidence_id = Some(component.evidence_id.clone());
                    d.verdict = component.ok;
                }
            }
        }
        for a in &self.checks.additional {
            let r = a.record;
            let dir = r.load.as_ref().and_then(|k| self.load_direction(k));
            let label = format!(
                "{}　{}",
                r.load
                    .as_ref()
                    .map_or_else(|| "荷重指定なし".into(), document::inputs::load_label),
                r.label
            );
            let (status, reason) = match a.outcome {
                sepika_design_jp::CheckOutcome::Skipped { reason } => ("未検定", reason.clone()),
                sepika_design_jp::CheckOutcome::Checked(v) => (
                    if r.ratio.is_some() {
                        "記録あり"
                    } else if r.assessment.is_none() {
                        "別途照査"
                    } else {
                        "未収録"
                    },
                    format!("{}　{}", v.basis, v.detail),
                ),
            };
            let d = c.listing("C31", dir, label, "接合部・耐力壁の検定比", status, reason);
            d.evidence_id = Some(r.evidence_id.clone());
            d.verdict = r.ok;
            d.calculation = Some(match a.outcome {
                sepika_design_jp::CheckOutcome::Skipped { .. } => "未検定",
                _ => document::results::assessment(r.assessment),
            });
        }
    }

    pub(super) fn load_direction(&self, key: &ResultInputKey) -> Option<SeismicDir> {
        if let ResultInputKey::Static(StaticCaseKey::Seismic(d)) = key {
            return Some(*d);
        }
        if !matches!(key, ResultInputKey::Combo(_)) {
            return None;
        }
        let mut dirs = self
            .sources
            .iter()
            .find(|s| s.kind == *key)?
            .terms
            .iter()
            .filter_map(|t| match t.case {
                StaticCaseKey::Seismic(d) => Some(d),
                _ => None,
            });
        let first = dirs.next()?;
        dirs.all(|d| d == first).then_some(first)
    }

    fn coverage_for(&self, id: &str, dir: SeismicDir, route: ReportRoute) -> ReportCoverage {
        let mut row = ReportCoverage {
            in_route: route.includes(id),
            status: "未収録",
            applicability: "",
            summary: DetailSummary::default(),
            file: None,
            evidence_ids: Vec::new(),
            gaps: Vec::new(),
            details: Vec::new(),
        };
        if !ReportRequirement::in_scope(id) {
            row.status = "SEPIKA対象外";
            return row;
        }
        if row.in_route == Some(false) {
            row.status = "指定ルート外";
            return row;
        }
        let mut partial = None;
        let mut omitted = false;
        match id {
            "C02" if !self.model.materials.is_empty() => {
                row.file = Some("model");
                partial = Some("材料の規格・全使用部位を要確認");
            }
            "C03" => {
                for (key, model) in
                    std::iter::once(("current", self.model)).chain(self.design_input_record())
                {
                    for m in &model.materials {
                        if m.fc.is_some() || m.fy.is_some() {
                            row.evidence_ids.push(format!("material-{key}-{}", m.id.0));
                        }
                    }
                }
                if !row.evidence_ids.is_empty() {
                    row.file = Some("model");
                    partial = Some("Fc・fy の入力値。許容応力度・耐力と算出根拠は別途確認");
                }
            }
            "C16" if !self.model.sections.is_empty() => {
                row.file = Some("model");
                partial = Some("全階・全通りの対応を要確認");
            }
            "C14" | "C15" => {}
            "C26" => omitted = !self.options.analysis,
            "C32" => omitted = !self.options.checks,
            "C25" | "C27" if self.options.analysis || id == "C27" => {
                omitted = !self.options.analysis;
                for a in &self.analysis {
                    if self.load_direction(&a.key).is_some_and(|d| d != dir) {
                        continue;
                    }
                    if !a.members.is_empty() || (id == "C27" && a.reactions.is_some()) {
                        row.evidence_ids.push(a.evidence_id.clone());
                    }
                    for reason in &a.gaps {
                        row.gaps.push(format!("{}　{reason}", a.label));
                    }
                }
                if !row.evidence_ids.is_empty() {
                    row.file = Some("analysis");
                    partial = Some("全荷重・全架構の対応と記載内容は要確認");
                }
            }
            "C25" | "C28" | "C29" | "C30" | "C31" => {
                omitted = !self.options.checks;
                for l in &self.checks.loads {
                    if l.status == "failed" && self.load_direction(&l.key).is_none_or(|d| d == dir)
                    {
                        row.gaps.push(format!("荷重 {:?} の検定失敗", l.key));
                    }
                }
                for p in &self.checks.positions {
                    if self.load_direction(&p.load).is_some_and(|d| d != dir) {
                        continue;
                    }
                    if id == "C28" {
                        row.evidence_ids.push(p.evidence_id.clone());
                    } else {
                        for c in &p.components {
                            if c.records(id) {
                                row.evidence_ids.push(c.evidence_id.clone());
                            }
                        }
                    }
                    if p.reason.is_some() || p.components.is_empty() {
                        row.gaps.push(format!(
                            "部材 #{} ξ={} {:?} の未検定を確認",
                            p.member.0, p.xi, p.load
                        ));
                    }
                }
                for a in &self.checks.additional {
                    if a.record
                        .load
                        .as_ref()
                        .and_then(|key| self.load_direction(key))
                        .is_some_and(|d| d != dir)
                    {
                        continue;
                    }
                    if id == "C28" || (id == "C31" && a.record.ratio.is_some()) {
                        row.evidence_ids.push(a.record.evidence_id.clone());
                    }
                }
                if !row.evidence_ids.is_empty() {
                    row.file = Some("checks");
                    partial = Some("対象部材・接合部、全荷重方向と成分の網羅性は未確認");
                }
            }
            "C33" | "C34" => {
                omitted = !self.options.checks;
                if (id == "C33"
                    && (!self.checks.slabs.is_empty() || !self.checks.secondary_members.is_empty()))
                    || (id == "C34"
                        && self
                            .checks
                            .secondary_members
                            .iter()
                            .any(|(_, _, s)| s.post.is_none() && s.forces_available()))
                {
                    row.file = Some("checks");
                    partial = Some(if id == "C34" {
                        "使用上の支障の適用条件・たわみと制限値の比較を要確認"
                    } else {
                        "床板・二次部材の対象範囲・支持・荷重・仕様を要確認"
                    });
                }
            }
            "D01" | "D02" | "D03" | "D04" | "R01" | "R02" | "R03" | "R04" | "R06" => {
                let drift = id.starts_with('D');
                omitted = if drift {
                    !self.options.drift
                } else {
                    !self.options.metrics
                };
                if !omitted {
                    for pair in self.model.stories.windows(2) {
                        let (bottom, top) = (pair[0].id, pair[1].id);
                        let found = if drift {
                            self.drift
                                .iter()
                                .find(|v| {
                                    v.direction == dir
                                        && v.bottom == bottom
                                        && v.top == top
                                        && match id {
                                            "D01" => v.source_id.is_some(),
                                            "D02" => v.displacement_mm.is_some(),
                                            _ => v.angle.is_some(),
                                        }
                                })
                                .map(|v| &v.evidence_id)
                        } else {
                            self.metrics
                                .rows
                                .iter()
                                .find(|v| {
                                    v.direction == dir
                                        && v.bottom == bottom
                                        && v.top == top
                                        && match id {
                                            "R01" => v.metric.rs_basis.is_some(),
                                            "R02" => {
                                                v.metric.rs.is_ok() && v.metric.rs_basis.is_some()
                                            }
                                            "R03" => {
                                                v.metric.rigidity_cases.is_some()
                                                    || v.metric
                                                        .rigid_floor
                                                        .as_ref()
                                                        .is_some_and(|f| !f.reference)
                                            }
                                            "R04" => v.metric.re.is_ok(),
                                            _ => v.metric.rs.is_ok() && v.metric.re.is_ok(),
                                        }
                                })
                                .map(|v| &v.evidence_id)
                        };
                        if let Some(e) = found {
                            row.evidence_ids.push(e.clone())
                        } else {
                            row.gaps.push(format!(
                                "{}（階ID {}〜{}）の記録不足",
                                pair[0].name, bottom.0, top.0
                            ));
                        }
                    }
                }
                if !row.evidence_ids.is_empty() {
                    row.file = Some(if drift { "drift" } else { "metrics" });
                    if !matches!(id, "D04" | "R06") {
                        partial = Some("入力・算出方法の詳細を要確認");
                    }
                }
            }
            "U01" | "U02" | "U03" | "U04" | "U05" | "U07" | "U08" | "U09" | "U10" | "U11"
            | "U12" | "U13" => {
                omitted = !self.options.holding;
                for h in self.holding.iter().filter(|h| h.direction == dir) {
                    let sign = h.sign.label();
                    let Some((rec, e)) = h
                        .record
                        .and_then(|r| Some((r, r.details.evaluation.as_ref()?)))
                    else {
                        row.gaps
                            .push(format!("{sign} Ds判定用・耐力比較用の記録不足"));
                        continue;
                    };
                    row.evidence_ids.push(rec.evidence_id.clone());
                    if rec.reason.is_some() {
                        row.gaps.push(format!("{sign} 採用保留"));
                    }
                    if matches!(id, "U03" | "U11") && e.groups.is_empty() {
                        row.gaps.push(format!("{sign} 群種別の記録なし"));
                    }
                    if id == "U11" && e.member_ranks.is_empty() {
                        row.gaps.push(format!(
                            "{sign} 個別部材の種別記録なし。指定条件・部材群を確認"
                        ));
                    }
                    for layer in &e.layers {
                        if id == "U04"
                            && layer
                                .comparison
                                .as_ref()
                                .is_ok_and(|(_, v)| v.shape.factors.is_none())
                        {
                            row.gaps
                                .push(format!("{sign} 層{} Fs・Feの記録なし", layer.layer + 1));
                        }
                        if let Err(reason) = &layer.comparison {
                            row.gaps
                                .push(format!("{sign} 層{} {reason}", layer.layer + 1));
                        }
                    }
                    if !rec.details.noncollapsed.is_empty() {
                        row.gaps.push(format!("{sign} 非崩壊階は別途確認"));
                    }
                }
                if !row.evidence_ids.is_empty() {
                    row.file = Some("holding");
                    if id != "U09" {
                        partial = Some("評価点と層別の記録。算定条件・図書との対応を要確認");
                    }
                }
            }
            "D05" => {
                omitted = !self.options.drift;
                if !omitted {
                    row.gaps
                        .push("緩和の適用条件と損傷の検証資料を設計者が確認".into());
                }
            }
            "R05" | "R07" => {
                omitted = !self.options.checks;
                for (i, l) in self
                    .checks
                    .loads
                    .iter()
                    .enumerate()
                    .filter(|(_, l)| self.load_direction(&l.key) == Some(dir))
                {
                    for j in 0..l.route_two_stories.len() {
                        row.evidence_ids.push(format!("route-two-{i}-{j}"));
                    }
                }
                if !row.evidence_ids.is_empty() {
                    row.file = Some("checks");
                    partial = Some("S造の地震時割増しのみ。その他の適用条件・告示基準の確認が必要");
                }
            }
            "U06" => omitted = !self.options.holding,
            _ => {}
        }
        if omitted {
            row.status = "抜粋対象外";
        } else if row.file.is_some() {
            if let Some(reason) = partial {
                row.gaps.push(reason.into());
            }
            row.status = if row.gaps.is_empty() {
                "数値記録あり"
            } else {
                "一部不足"
            };
        } else if row.gaps.is_empty() && !matches!(id, "C14" | "C15" | "C32") {
            row.gaps.push("該当条件と別途図書・記録を要確認".into());
        }
        row
    }
}

#[derive(Clone, Serialize)]
pub struct ReportDetail {
    pub target: String,
    pub element: &'static str,
    pub status: &'static str,
    pub reason: String,
    pub verdict: Option<bool>,
    pub calculation: Option<&'static str>,
    pub adoption: Option<&'static str>,
    pub figure: Option<String>,
    pub evidence_id: Option<String>,
}

impl ReportDetail {
    pub fn description(&self) -> String {
        let mut parts = Vec::new();
        if let Some(state) = self.calculation {
            parts.push(state.to_string());
        }
        if let Some(state) = self.adoption {
            parts.push(format!("採否 {state}"));
        }
        if let Some(ok) = self.verdict {
            parts.push(format!("判定 {}", if ok { "OK" } else { "NG" }));
        }
        parts.push(self.reason.clone());
        parts.join("　")
    }
}

impl document::Chapter {
    pub(super) fn listing(
        &mut self,
        id: &'static str,
        dir: Option<SeismicDir>,
        target: impl Into<String>,
        element: &'static str,
        status: &'static str,
        reason: impl Into<String>,
    ) -> &mut ReportDetail {
        self.listings.push((
            id,
            dir,
            ReportDetail {
                target: target.into(),
                element,
                status,
                reason: reason.into(),
                verdict: None,
                calculation: None,
                adoption: None,
                figure: None,
                evidence_id: None,
            },
        ));
        &mut self.listings.last_mut().unwrap().2
    }

    pub(super) fn list_checks(
        &mut self,
        dir: Option<SeismicDir>,
        f: &figures::Figure,
        excluded: bool,
        states: &[CheckState],
    ) {
        let d = self.listed_figure("C32", dir, "断面検定比図", f);
        if excluded
            || (!states.is_empty()
                && states
                    .iter()
                    .all(|s| matches!(s, CheckState::Reference | CheckState::Excluded)))
        {
            d.status = "参考・対象外";
        } else if states.is_empty()
            || states
                .iter()
                .any(|s| matches!(s, CheckState::Verdict(None)))
        {
            d.status = "未検定";
            d.reason.push_str("　未検定の位置または荷重あり");
        }
    }

    pub(super) fn listed_figure(
        &mut self,
        id: &'static str,
        dir: Option<SeismicDir>,
        element: &'static str,
        f: &figures::Figure,
    ) -> &mut ReportDetail {
        let mut reasons = f.gaps.clone();
        if f.plot
            .as_ref()
            .is_some_and(|p| p.samples.is_empty() || p.samples.iter().any(|s| s.xy.is_none()))
        {
            reasons.push("座標または応答の欠測あり".into());
        }
        let status = if reasons.is_empty() {
            "記録あり"
        } else {
            "一部不足"
        };
        let d = self.listing(id, dir, &f.title, element, status, reasons.join("、"));
        d.figure = Some(f.file.clone());
        d
    }
}

impl Component<'_> {
    fn unused_reason(&self, part: &str) -> Option<&'static str> {
        use sepika_design_jp::UnusedLimit::*;
        match (part, self.section_check?.unused_limit?) {
            (
                "強軸曲げ",
                SteelInteraction {
                    strong_bending: true,
                    ..
                },
            ) => Some("強軸曲げの許容値を使用しない検定"),
            (
                "軸圧縮",
                SteelInteraction {
                    compression: true, ..
                },
            ) => Some("軸圧縮の許容値を使用しない検定"),
            ("曲げモーメント N·mm", BeamZeroMoment) => {
                Some("強軸曲げ需要がゼロのため許容曲げモーメント不使用")
            }
            ("付着", BondZeroMoment) => Some("曲げモーメントがゼロのため許容値不使用"),
            ("付着", BondZeroMomentAndShear) => {
                Some("曲げモーメントとせん断力がゼロのため許容値不使用")
            }
            _ => None,
        }
    }

    fn other_quantity(&self, id: &str) -> Option<(&'static str, bool)> {
        use sepika_design_jp::SectionComparison::*;
        let demand = id == "C29";
        Some(match &self.section_check?.comparison {
            RcBeamBending { allowable_nmm, .. } => {
                ("曲げモーメント N·mm", demand || allowable_nmm.is_some())
            }
            RcShear {
                demand_n,
                allowable_n,
                ..
            } => (
                "せん断力 N",
                if demand { demand_n } else { allowable_n }
                    .iter()
                    .any(Option::is_some)
                    && (demand
                        || demand_n
                            .iter()
                            .zip(allowable_n)
                            .all(|(q, a)| q.is_none() || a.is_some())),
            ),
            RcAxial { .. } => ("圧縮軸力 N", true),
            RcMomentBounds { .. } => ("曲げ限界 N·mm", true),
            SteelSlenderness { .. } => ("細長比（無次元）", true),
            _ => return None,
        })
    }

    fn stress_parts(&self, id: &str) -> Vec<(&'static str, Option<f64>)> {
        use sepika_design_jp::SectionComparison::*;
        let Some(section) = self.section_check else {
            return vec![];
        };
        match (&section.comparison, id) {
            (RcBond { demand_mpa, .. }, "C29") => vec![("付着", Some(*demand_mpa))],
            (RcBond { allowable_mpa, .. }, "C30") => vec![("付着", *allowable_mpa)],
            (SteelStress { demand_mpa, .. }, "C29") => vec![("応力度", Some(*demand_mpa))],
            (SteelStress { allowable_mpa, .. }, "C30") => vec![("応力度", Some(*allowable_mpa))],
            (
                SteelInteraction {
                    axial_mpa,
                    strong_mpa,
                    weak_mpa,
                    ..
                },
                "C29",
            ) => vec![
                ("軸方向", Some(*axial_mpa)),
                ("強軸曲げ", Some(*strong_mpa)),
                ("弱軸曲げ", Some(*weak_mpa)),
            ],
            (
                SteelInteraction {
                    compression_limit_mpa,
                    tension_limit_mpa,
                    strong_limit_mpa,
                    weak_limit_mpa,
                    ..
                },
                "C30",
            ) => vec![
                ("軸圧縮", *compression_limit_mpa),
                ("軸引張", Some(*tension_limit_mpa)),
                ("強軸曲げ", *strong_limit_mpa),
                ("弱軸曲げ", Some(*weak_limit_mpa)),
            ],
            (
                SteelCombinedShear {
                    normal_mpa,
                    shear_mpa,
                    ..
                },
                "C29",
            ) => vec![("垂直", Some(*normal_mpa)), ("せん断", Some(*shear_mpa))],
            (
                SteelCombinedShear {
                    normal_limit_mpa,
                    shear_limit_mpa,
                    ..
                },
                "C30",
            ) => vec![
                ("垂直", Some(*normal_limit_mpa)),
                ("せん断", Some(*shear_limit_mpa)),
            ],
            (
                RcBiaxial {
                    concrete_mpa,
                    steel_compression_mpa,
                    steel_tension_mpa,
                    ..
                },
                "C29",
            ) => vec![
                ("コンクリート", Some(*concrete_mpa)),
                ("鉄筋圧縮", Some(*steel_compression_mpa)),
                ("鉄筋引張", Some(*steel_tension_mpa)),
            ],
            (
                RcBiaxial {
                    concrete_limit_mpa,
                    steel_limit_mpa,
                    ..
                },
                "C30",
            ) => vec![
                ("コンクリート", Some(*concrete_limit_mpa)),
                ("鉄筋", Some(*steel_limit_mpa)),
            ],
            _ => vec![],
        }
    }

    fn records(&self, id: &str) -> bool {
        use sepika_design_jp::SectionComparison::*;
        if id == "C31" {
            return self.ratio.is_some();
        }
        let Some(section) = self.section_check else {
            return false;
        };
        if id == "C25" {
            return true;
        }
        match &section.comparison {
            RcBond { allowable_mpa, .. } => id == "C29" || allowable_mpa.is_some(),
            SteelInteraction { .. } | RcBiaxial { .. } | SteelCombinedShear { .. } => {
                self.stress_parts(id).iter().any(|(_, v)| v.is_some())
            }
            SteelStress { .. } => true,
            RcBeamBending { .. }
            | RcShear { .. }
            | RcAxial { .. }
            | RcMomentBounds { .. }
            | SteelSlenderness { .. } => {
                self.other_quantity(id).is_some_and(|(_, present)| present)
            }
        }
    }
}

impl ReportCoverage {
    fn finish(&mut self, id: &str) {
        if self.in_route == Some(false) || self.status == "抜粋対象外" {
            return;
        }
        if self.file.is_none()
            && self.details.iter().any(|d| {
                d.status == "記録あり" && d.element != "設計者記述" && d.evidence_id.is_some()
            })
        {
            self.file = match id {
                "C17" | "C18" | "C19" | "C20" | "C21" | "C22" | "C23" => Some("model"),
                "C26" => Some("analysis"),
                "D05" => Some("drift"),
                _ => None,
            };
        }
        self.add_missing_listing(id);
        for d in &self.details {
            match d.status {
                "記録あり" => self.summary.recorded += 1,
                "参考・対象外" | "抜粋対象外" | "不使用" | "別量で比較" => {
                    self.summary.reference += 1
                }
                _ => self.summary.missing += 1,
            }
            if d.verdict == Some(false) {
                self.summary.failed += 1;
            }
        }
        let missing = self.summary.missing;
        if missing > 0 {
            self.gaps.push(format!("対象別の不足・要確認 {missing} 件"));
        }
        if id == "C26" {
            self.gaps
                .push("暴風時の水平力分担は出力対象外。適用条件を確認".into());
        }
        if self.details.iter().any(|d| d.figure.is_some()) {
            self.file.get_or_insert("figures");
            if self.gaps.is_empty() && matches!(id, "C14" | "C15" | "C32") {
                self.gaps
                    .push("対象の網羅性・記載内容は設計者が確認".into());
            }
        }
        if self.file.is_some() && !self.gaps.is_empty() {
            self.status = "一部不足";
        } else if self.file.is_some() && self.status == "未収録" {
            self.status = "記録あり";
        }
    }

    fn add_missing_listing(&mut self, id: &str) {
        if self.details.iter().all(|d| d.element == "設計者記述") {
            let (element, status) = match id {
                "C14" => ("略伏図", "図面未作成"),
                "C15" => ("略軸組図", "図面未作成"),
                "C16" => ("断面図", "図面未作成"),
                "C25" if self.file == Some("checks") => ("部材応力表", "抜粋対象外"),
                "C25" => ("部材応力表", "未算定"),
                "C26" => ("せん断力・分担率", "未算定"),
                "C27" => ("応力図・支点反力図", "図面未作成"),
                "R03" => ("重心・剛心位置図", "図面未作成"),
                "U07" => ("外力分布図", "図面未作成"),
                "U10" | "U12" => ("部材応力図・ヒンジ図", "図面未作成"),
                "U13" => ("層せん断力－層間変形角", "図面未作成"),
                _ => return,
            };
            self.details.push(ReportDetail {
                target: "対象記録なし".into(),
                element,
                status,
                reason: "対応する入力・実行記録を確認してください".into(),
                verdict: None,
                calculation: None,
                adoption: None,
                figure: None,
                evidence_id: None,
            });
        }
    }
}
