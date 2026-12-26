use super::*;

pub(super) const CATALOG_VERSION: &str = "2026-12-26";

#[derive(Serialize)]
pub(super) struct Requirement<'a> {
    pub id: &'static str,
    pub description: &'static str,
    pub section: &'static str,
    pub origin: &'static str,
    pub x: Coverage<'a>,
    pub y: Coverage<'a>,
}

#[derive(Serialize)]
pub(super) struct Coverage<'a> {
    pub in_route: Option<bool>,
    pub status: &'static str,
    pub file: Option<&'static str>,
    pub evidence_ids: Vec<&'a str>,
    pub gaps: Vec<String>,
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

impl Report<'_> {
    pub(super) fn coverage(&self) -> Vec<Requirement<'_>> {
        include_str!("requirements.tsv")
            .lines()
            .map(|line| {
                let mut fields = line.split('\t');
                let id = fields.next().unwrap();
                Requirement {
                    id,
                    description: fields.next().unwrap(),
                    section: fields.next().unwrap(),
                    origin: fields.next().unwrap(),
                    x: self.coverage_for(id, SeismicDir::X, self.options.route_x),
                    y: self.coverage_for(id, SeismicDir::Y, self.options.route_y),
                }
            })
            .collect()
    }

    fn coverage_for(&self, id: &str, dir: SeismicDir, route: ReportRoute) -> Coverage<'_> {
        let mut row = Coverage {
            in_route: route.includes(id),
            status: "未収録",
            file: None,
            evidence_ids: Vec::new(),
            gaps: Vec::new(),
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
            "C25" | "C27" if self.options.analysis || id == "C27" => {
                omitted = !self.options.analysis;
                for a in &self.analysis {
                    if matches!(a.key,ResultInputKey::Static(StaticCaseKey::Seismic(d)) if d!=dir) {
                        continue;
                    }
                    if !a.members.is_empty() || (id == "C27" && a.reactions.is_some()) {
                        row.evidence_ids.push(&a.evidence_id);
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
                    if l.status == "failed" {
                        row.gaps.push(format!("荷重 {:?} の検定失敗", l.key));
                    }
                }
                for p in &self.checks.positions {
                    if id == "C28" {
                        row.evidence_ids.push(&p.evidence_id);
                    } else {
                        use sepika_design_jp::SectionComparison::*;
                        for c in &p.components {
                            let has_value = match id {
                                "C31" => c.ratio.is_some(),
                                "C25" => c.section_check.is_some(),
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
                                row.evidence_ids.push(&c.evidence_id);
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
                    if id == "C28" || (id == "C31" && a.record.ok.is_some()) {
                        row.evidence_ids.push(&a.record.evidence_id);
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
                            row.evidence_ids.push(e)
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
            "U01" | "U02" | "U03" | "U04" | "U05" | "U08" | "U09" | "U10" | "U11" | "U12" => {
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
                    row.evidence_ids.push(&rec.evidence_id);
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
            "U06" | "U07" | "U13" => omitted = !self.options.holding,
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
        } else if row.gaps.is_empty() {
            row.gaps.push("該当条件と別途図書・記録を要確認".into());
        }
        row
    }
}
