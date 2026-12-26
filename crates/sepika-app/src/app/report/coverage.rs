use super::*;

pub(super) const CATALOG_VERSION: &str = "2026-12-26";

#[derive(Serialize)]
pub struct ReportRequirement {
    pub id: &'static str,
    pub description: &'static str,
    pub section: &'static str,
    pub origin: &'static str,
    pub x: ReportCoverage,
    pub y: ReportCoverage,
}

#[derive(Serialize)]
pub struct ReportCoverage {
    pub in_route: Option<bool>,
    pub status: &'static str,
    pub file: Option<&'static str>,
    pub evidence_ids: Vec<String>,
    pub gaps: Vec<String>,
    pub details: Vec<ReportDetail>,
}

impl ReportRequirement {
    /// 設計者の記述に指定できる記載事項 ID と明示事項を掲載順に返す。
    pub fn catalog() -> impl Iterator<Item = (&'static str, &'static str)> {
        catalog().map(|[id, description, ..]| (id, description))
    }

    pub fn needs_review(&self) -> bool {
        !self.x.gaps.is_empty() || !self.y.gaps.is_empty()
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
                x: self.coverage_for(id, SeismicDir::X, self.options.route_x),
                y: self.coverage_for(id, SeismicDir::Y, self.options.route_y),
            })
            .collect();
        for (id, dir, detail) in chapters.iter_mut().flat_map(|c| c.listings.drain(..)) {
            let item = rows.iter_mut().find(|r| r.id == id).expect("記載事項ID");
            for (d, row) in [(SeismicDir::X, &mut item.x), (SeismicDir::Y, &mut item.y)] {
                if dir.is_none_or(|v| v == d) && row.in_route != Some(false) {
                    row.details.push(detail.clone());
                }
            }
        }
        for item in &mut rows {
            for (dir, row) in [(SeismicDir::X, &mut item.x), (SeismicDir::Y, &mut item.y)] {
                if item.id == "C32" && row.in_route != Some(false) && self.options.checks {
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
                                figure: None,
                                evidence_id: None,
                            });
                        }
                    }
                }
                row.finish(item.id);
                if row.status == "未収録"
                    && row.details.is_empty()
                    && item.origin.contains(['設', '別'])
                {
                    row.status = "設計者確認待ち";
                }
            }
        }
        rows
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
            file: None,
            evidence_ids: Vec::new(),
            gaps: Vec::new(),
            details: Vec::new(),
        };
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
                        use sepika_design_jp::SectionComparison::*;
                        for c in &p.components {
                            let has_value = match id {
                                "C25" => c.section_check.is_some(),
                                "C31" => c.ratio.is_some(),
                                _ => matches!(
                                    c.section_check.map(|s| &s.comparison),
                                    Some(
                                        RcBiaxial { .. }
                                            | RcBond { .. }
                                            | SteelInteraction { .. }
                                            | SteelStress { .. }
                                            | SteelCombinedShear { .. }
                                    )
                                ),
                            };
                            if has_value {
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
                    if id == "C28" || (id == "C31" && a.record.ok.is_some()) {
                        row.evidence_ids.push(a.record.evidence_id.clone());
                    }
                }
                if !row.evidence_ids.is_empty() {
                    row.file = Some("checks");
                    partial = Some("対象部材・接合部、全荷重方向と成分の網羅性は未確認");
                }
            }
            "C33" => {
                omitted = !self.options.checks;
                if !self.checks.slabs.is_empty() || !self.checks.secondary_members.is_empty() {
                    row.file = Some("checks");
                    partial = Some("床板・二次部材の記録のみ。基礎ぐい等を要確認");
                }
            }
            "D01" | "D02" | "D03" | "D04" | "R02" | "R03" | "R04" | "R06" => {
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
                                            "R02" => v.metric.rs.is_ok(),
                                            "R03" => v.metric.rigidity_cases.is_some(),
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
                    for layer in &e.layers {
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
            "R01" | "R05" | "R07" => omitted = !self.options.metrics,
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
    pub figure: Option<String>,
    pub evidence_id: Option<String>,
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

impl ReportCoverage {
    fn finish(&mut self, id: &str) {
        if self.in_route == Some(false) || self.status == "抜粋対象外" {
            return;
        }
        if self.details.is_empty() {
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
                figure: None,
                evidence_id: None,
            });
        }
        let missing = self
            .details
            .iter()
            .filter(|d| d.status != "記録あり")
            .count();
        if missing > 0 {
            self.gaps.push(format!("対象別の不足・要確認 {missing} 件"));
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
        }
    }
}
