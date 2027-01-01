//! 表示形式を決める前に、収録する章・表と各行の参照先を固定する。
use super::*;

fn has_static_ultimate_notice(s: &DiagnosticSection) -> bool {
    s.stage == diagnostics::Stage::Design
        && s.rows.iter().any(|g| notices::static_notice(&g.diagnostic))
}

pub(super) struct ReportLoad<'a> {
    pub case: &'a sepika_core::model::LoadCase,
    pub basis: Option<&'a LoadBasis>,
    pub requirement: Option<&'static str>,
    pub distribution: Option<&'static str>,
}

pub(super) struct Chapter {
    pub title: &'static str,
    pub markdown: &'static str,
    pub html: &'static str,
    pub data: &'static str,
    pub blocks: Vec<Block>,
    pub listings: Vec<(&'static str, Option<SeismicDir>, ReportDetail)>,
}

pub(super) enum Block {
    Note(String),
    List(Vec<String>),
    Table(Table),
    HingeHistory(HingeHistory),
    Figure(Box<figures::Figure>),
}

pub(super) struct HingeHistory {
    pub title: String,
    pub parents: Vec<String>,
    pub prefix: String,
    pub rows: Vec<HingeRow>,
}

pub(super) const HINGE_COLUMNS: &[&str] = &["ステップ", "部材", "位置 ξ", "レベル", "塑性率"];

pub(super) struct HingeRow {
    pub id: String,
    #[cfg(not(target_arch = "wasm32"))]
    pub label: String,
    pub cells: [String; 5],
}

pub(super) struct Table {
    pub title: String,
    pub columns: &'static [&'static str],
    pub rows: Vec<Row>,
    pub kind: TableKind,
}

#[derive(PartialEq)]
pub(super) enum TableKind {
    Standard,
    Findings,
    Diagnostics,
}

#[derive(Default)]
pub(super) struct Row {
    pub cells: Vec<String>,
    /// セルの各行を一項目として表示する列（0始まり）。
    pub list_column: Option<usize>,
    pub target: Option<Target>,
    pub links: Vec<String>,
    pub figure: Option<String>,
    pub attention: bool,
    pub jumps: Vec<(usize, String)>,
    pub data: Option<&'static str>,
}

pub(super) struct Target {
    pub id: String,
    pub label: String,
    pub pointer: String,
}

impl Chapter {
    pub(super) fn note(&mut self, text: impl Into<String>) {
        self.blocks.push(Block::Note(text.into()));
    }

    fn list(&mut self, items: impl IntoIterator<Item = impl Into<String>>) {
        self.blocks
            .push(Block::List(items.into_iter().map(Into::into).collect()));
    }

    fn table(&mut self, title: impl Into<String>, columns: &'static [&'static str]) -> &mut Table {
        self.blocks.push(Block::Table(Table {
            title: title.into(),
            columns,
            rows: Vec::new(),
            kind: TableKind::Standard,
        }));
        let Some(Block::Table(table)) = self.blocks.last_mut() else {
            unreachable!()
        };
        table
    }

    pub(super) fn rows(&self) -> impl Iterator<Item = &Row> {
        self.blocks.iter().flat_map(|block| match block {
            Block::Table(table) => table.rows.as_slice(),
            Block::Note(_) | Block::List(_) | Block::Figure(_) | Block::HingeHistory(_) => &[],
        })
    }
}

impl Table {
    fn row(&mut self, cells: Vec<String>) -> &mut Row {
        debug_assert_eq!(cells.len(), self.columns.len(), "{}", self.title);
        self.rows.push(Row {
            cells,
            ..Default::default()
        });
        self.rows.last_mut().unwrap()
    }
}

impl Row {
    fn at(
        &mut self,
        id: impl Into<String>,
        label: impl Into<String>,
        pointer: impl Into<String>,
    ) -> &mut Self {
        self.target = Some(Target {
            id: id.into(),
            label: label.into(),
            pointer: pointer.into(),
        });
        self
    }

    fn link(&mut self, id: impl Into<String>) -> &mut Self {
        self.links.push(id.into());
        self
    }

    fn jump(&mut self, column: usize, id: impl Into<String>) -> &mut Self {
        debug_assert!(column < self.cells.len());
        self.jumps.push((column, id.into()));
        self
    }

    fn source(&mut self, id: Option<&String>) -> &mut Self {
        if let Some(id) = id {
            self.link(format!("run-{id}"));
        }
        self
    }

    fn flag(&mut self, attention: bool) -> &mut Self {
        self.attention = attention;
        self
    }
}

macro_rules! cells {
    ($($value:expr),+ $(,)?) => {vec![$(($value).to_string()),+]};
}

mod analysis_rows;
pub(super) mod inputs;
mod notices;
pub(super) mod results;

pub(super) fn duration_peak_label(peak: calculation_records::DurationPeak) -> &'static str {
    if peak.incomplete {
        "期間別算定済み最大・支配未確定"
    } else {
        "期間別最大"
    }
}

macro_rules! chapter {
    ($name:literal, $title:literal, $data:literal) => {
        Chapter {
            title: $title,
            markdown: concat!("markdown/", $name, ".md"),
            html: concat!("html/", $name, ".html"),
            data: concat!("data/", $data, ".json"),
            blocks: Vec::new(),
            listings: Vec::new(),
        }
    };
}

impl Report<'_> {
    pub(super) fn chapters(&self) -> Result<(Vec<Chapter>, Vec<ReportRequirement>), String> {
        self.validate()?;
        let mut chapters = Vec::new();
        let mut overview = chapter!("00_計算概要", "00　計算概要", "sources");
        self.overview(&mut overview);
        chapters.push(overview);
        let mut info = chapter!("計算書情報", "計算書情報・設計者記述", "report_info");
        let cases = self.report_loads();
        self.descriptions(&mut info, &cases);
        chapters.push(info);
        let mut outline = chapter!("01_建築物概要", "01　建築物概要・計算方針", "report_info");
        outline.list(["水平力分担の出力範囲は地震時です。暴風時の水平力分担は対象外で、風圧力の入力・荷重分布は別に示します。"]);
        self.outline(&mut outline);
        chapters.push(outline);
        let mut materials = chapter!("02_使用構造材料", "02　使用構造材料", "model");
        let mut structure = chapter!("04_構造計算モデル", "04　構造計算モデル", "model");
        let mut loads = chapter!("05_荷重・外力", "05　荷重・外力", "model");
        self.input_drawings(&mut structure, &mut loads, &cases);
        Self::load_cases(&mut loads, &cases);
        self.inputs(&mut materials, &mut structure);
        chapters.extend([materials, structure]);
        self.floor_loads(&mut loads);
        chapters.push(loads);
        if self.options.analysis {
            let mut c = chapter!("06_応力解析", "06　応力解析", "analysis");
            self.static_chapter(&mut c);
            chapters.push(c);
        }
        if self.options.checks {
            let mut checks = chapter!("07_断面検定", "07　断面検定", "checks");
            self.check_drawings(&mut checks);
            if self.checks.source_id.is_some() {
                let rows = drawings::schedule(self.model, true)?;
                if !rows.is_empty() {
                    checks.note(drawings::LENGTHS);
                    let t = checks.table("一本材・変断面の入力断面", drawings::HEADINGS);
                    for row in rows {
                        t.row(row.into());
                    }
                }
            }
            self.sections(&mut checks);
            self.check_listings(&mut checks);
            chapters.push(checks);
            let mut floor = chapter!("08_床板・二次部材", "08　床板・二次部材", "checks");
            self.floor(&mut floor);
            chapters.push(floor);
        }
        if self.options.drift {
            let mut c = chapter!("10_層間変形角", "10　層間変形角", "drift");
            self.drifts(&mut c);
            self.drift_drawings(&mut c);
            chapters.push(c);
        }
        if self.options.metrics {
            let mut c = chapter!("11_剛性率・偏心率等", "11　剛性率・偏心率等", "metrics");
            self.story_metrics(&mut c);
            self.metric_drawings(&mut c);
            chapters.push(c);
        }
        if self.options.holding {
            let mut c = chapter!("12_保有水平耐力", "12　保有水平耐力", "holding");
            self.capacity(&mut c);
            chapters.push(c);
        }
        let mut diagnostics = chapter!("13_計算診断", "13　計算診断", "diagnostics");
        self.diagnoses(&mut diagnostics);
        chapters.push(diagnostics);
        let mut catalog = chapter!("記載事項一覧", "記載事項一覧", "coverage");
        let coverage = self.coverage(&mut chapters);
        self.requirements(&mut catalog, &coverage);
        chapters.push(catalog);
        let mut methods = chapter!("算出方法", "算出方法と単位", "methods");
        let data = &self.methods;
        methods.list([data["limitations"].as_str().unwrap_or_default()]);
        for (id, name) in [
            ("story-drift", "層間変形角"),
            ("story-metrics", "形状係数"),
            ("holding", "必要保有水平耐力"),
        ] {
            methods.note(name);
            self.method_list(&mut methods, id);
        }
        let table = methods.table("方法の定義", &["方法ID", "掲載節", "記録内容"]);
        for (id, method) in data["methods"]
            .as_object()
            .ok_or("算出方法の定義がありません")?
        {
            let detail = method
                .as_object()
                .ok_or("算出方法の定義が不正です")?
                .iter()
                .filter(|(key, _)| !matches!(key.as_str(), "chapter" | "items"))
                .map(|(key, v)| {
                    format!(
                        "{key}　{}",
                        v.as_str().map_or_else(|| v.to_string(), str::to_owned)
                    )
                })
                .collect::<Vec<_>>()
                .join(" ／ ");
            table
                .row(cells![
                    id,
                    method["chapter"].as_str().unwrap_or("—"),
                    detail
                ])
                .at(
                    format!("method-{id}"),
                    format!("方法 {id}"),
                    format!("/methods/{id}"),
                );
        }
        let table = methods.table("単位", &["項目", "単位"]);
        for (key, v) in data["units"].as_object().ok_or("単位がありません")? {
            table.row(cells![key, v.as_str().unwrap_or("—")]);
        }
        chapters.push(methods);
        Ok((chapters, coverage))
    }

    fn outline(&self, c: &mut Chapter) {
        c.note(format!("SEPIKA {}　照合ルート X {} ／ Y {}。使用条件と建物との対照は設計者の記述です。未記入は該当なしを意味しません。",env!("CARGO_PKG_VERSION"),self.options.route_x.label(), self.options.route_y.label()));
        for (title, range) in [
            ("建築物概要・プログラムの使用条件", "C01"..="C01"),
            ("材料・工法・計算の仮定", "C02"..="C07"),
            ("荷重・検討根拠の補足", "C17"..="U13"),
        ] {
            let t = c.table(title, &["ID", "項目", "設計者記述"]);
            for &(id, key, label) in ReportInfo::FIELDS
                .iter()
                .filter(|(id, _, _)| range.contains(id))
            {
                let value = self.info.outline.get(key).filter(|v| !v.trim().is_empty());
                let row = t.row(cells![id, label, value.map_or("未記入", String::as_str)]);
                let req = format!("requirement-{id}");
                row.jump(0, &req).link(req);
                if value.is_some() {
                    if !matches!(
                        key,
                        "above"
                            | "below"
                            | "penthouse"
                            | "area"
                            | "floor_area"
                            | "height"
                            | "eaves"
                    ) {
                        row.list_column = Some(2);
                    }
                    row.at(format!("outline-{key}"), label, format!("/outline/{key}"));
                }
            }
        }
        for &(id, key, label) in ReportInfo::FIELDS {
            let present = self
                .info
                .outline
                .get(key)
                .is_some_and(|v| !v.trim().is_empty());
            if key == "share" && !present {
                continue;
            }
            let dir = match key {
                "route_x" => Some(SeismicDir::X),
                "route_y" => Some(SeismicDir::Y),
                _ => None,
            };
            let detail = c.listing(
                id,
                dir,
                label,
                "設計者記述",
                if present { "記録あり" } else { "未記入" },
                if present {
                    "適用条件・内容は要確認"
                } else {
                    "該当の有無と根拠を記入"
                },
            );
            if present {
                detail.evidence_id = Some(format!("outline-{key}"));
            }
        }
    }

    fn descriptions(&self, c: &mut Chapter, cases: &[ReportLoad<'_>]) {
        if !self.info.load_bases.is_empty() {
            let t = c.table(
                "荷重ケース別の採用根拠（設計者記述）",
                &[
                    "ケースID",
                    "由来",
                    "区分",
                    "採用条件・算出方法",
                    "出典・参照箇所",
                    "記録",
                ],
            );
            for (id, b) in &self.info.load_bases {
                let current = cases
                    .iter()
                    .position(|l| l.case.id.0 == *id && l.basis.is_some());
                let status = if current.is_none() {
                    "変更・削除につき再確認"
                } else if b.complete() {
                    "記述あり"
                } else {
                    "記入途中"
                };
                let row = t.row(cells![
                    id,
                    b.origin,
                    b.category,
                    b.condition,
                    b.source,
                    status
                ]);
                if !b.condition.trim().is_empty() {
                    row.list_column = Some(3);
                }
                row.at(
                    format!("load-basis-{id}"),
                    format!("荷重 #{id} の根拠"),
                    format!("/load_bases/{id}"),
                );
                if let Some(i) = current {
                    row.link(format!("load-case-{i}"));
                }
            }
        }
        let fields = c.table("表紙情報", &["項目", "記載内容"]);
        for (label, text) in self.info.cover() {
            fields.row(cells![
                label,
                if text.trim().is_empty() {
                    "未記入"
                } else {
                    text
                }
            ]);
        }
        c.note("以下は設計者の記述です。記載事項の充足や計算結果の適否を自動判定しません。");
        if self.info.notes.is_empty() {
            c.note("設計者記述は未記入です。");
        } else {
            let table = c.table("設計者記述", &["記載事項", "説明"]);
            for (id, note) in &self.info.notes {
                let requirement = format!("requirement-{id}");
                let row = table.row(cells![id, note]);
                row.list_column = Some(1);
                row.at(
                    format!("note-{id}"),
                    format!("{id} 設計者記述"),
                    format!("/notes/{id}"),
                )
                .jump(0, &requirement)
                .link(requirement);
            }
        }
        if !self.info.reviews.is_empty() {
            let t = c.table(
                "適用条件の確認記録",
                &[
                    "ID",
                    "方向",
                    "確認時の改訂",
                    "設計者判断",
                    "確認者",
                    "確認日",
                    "判断根拠",
                ],
            );
            for (id, pair) in &self.info.reviews {
                for (axis, v) in pair.iter().enumerate() {
                    if *v == RequirementReview::default() {
                        continue;
                    }
                    let dir = ["X", "Y"][axis];
                    t.row(cells![
                        id,
                        dir,
                        value(v.revision),
                        v.label(self.info.revision),
                        v.reviewer,
                        v.date,
                        v.reason
                    ])
                    .at(
                        format!("review-{id}-{axis}"),
                        format!("{id} {dir} 適用条件"),
                        format!("/reviews/{id}/{axis}"),
                    )
                    .link(format!("requirement-{id}"));
                }
            }
        }
        c.note("別途資料は索引のみです。資料本体は未添付です。確認状況は資料ごとに入力された内容です。");
        if self.info.materials.is_empty() {
            c.note("別途資料は未登録です。");
        } else {
            let table = c.table(
                "別途資料索引",
                &["記載事項", "資料名", "版", "担当者", "掲載先", "確認状況"],
            );
            for (i, m) in self.info.materials.iter().enumerate() {
                let field = |v: &str| {
                    if v.trim().is_empty() {
                        "未記入".to_owned()
                    } else {
                        v.to_owned()
                    }
                };
                let row = table.row(cells![
                    if m.requirement.is_empty() {
                        "共通"
                    } else {
                        &m.requirement
                    },
                    field(&m.title),
                    field(&m.edition),
                    field(&m.author),
                    field(&m.location),
                    format!(
                        "{}　対象 {}　確認者 {}　確認日 {}",
                        if m.reviewed {
                            "確認済み"
                        } else {
                            "未確認"
                        },
                        field(&m.target),
                        field(&m.reviewer),
                        field(&m.reviewed_on)
                    )
                ]);
                row.at(
                    format!("material-index-{i}"),
                    format!("別途資料 {}", i + 1),
                    format!("/materials/{i}"),
                );
                if !m.requirement.is_empty() {
                    let id = format!("requirement-{}", m.requirement);
                    row.jump(0, &id).link(id);
                }
            }
        }
    }

    fn requirements(&self, c: &mut Chapter, coverage: &[ReportRequirement]) {
        c.note(format!("記載事項版 {}　X {} ／ Y {}。適用条件と別途資料は設計者が確認してください。取得元は入＝入力、算＝計算、設＝設計者、別＝別途資料です。",coverage::CATALOG_VERSION,self.options.route_x.label(),self.options.route_y.label()));
        c.note("基礎・地盤、屋根ふき材・外装材・帳壁はSEPIKA対象外です。C33は床板・小梁等に限定します。法令上の適用は個別に確認してください。");
        let table = c.table(
            "方向別の記載状況",
            &["ID", "明示事項", "節", "取得元", "X", "Y"],
        );
        for (i, item) in coverage.iter().enumerate() {
            let status = |r: &ReportCoverage| {
                format!(
                    "{}{}　{}",
                    if item.in_scope && r.in_route.is_none() {
                        "適用未確認・"
                    } else {
                        ""
                    },
                    r.description(),
                    r.gaps.join("、")
                )
            };
            let row = table.row(cells![
                item.id,
                item.description,
                item.section,
                format!("{}　{}", item.origin, item.review),
                status(&item.x),
                status(&item.y)
            ]);
            row.at(format!("requirement-{}", item.id), item.id, format!("/{i}"))
                .flag(item.needs_review());
            let mut ids = std::collections::BTreeSet::new();
            for r in [&item.x, &item.y] {
                row.data = row.data.or(r.file);
                for id in &r.evidence_ids {
                    if ids.insert(id) {
                        row.link(id);
                    }
                }
            }
        }
        c.note("件数は対象別の掲載行数です。判定NGは内数です。適用条件の確認は設計者が記録した時点の判断です。入力・結果・ルートの変更後は再確認してください。別途資料の確認や記録の不足、判定結果は独立して示します。");
        let table = c.table(
            "対象別の掲載状況",
            &[
                "ID",
                "方向",
                "対象",
                "必要要素",
                "掲載状況",
                "不足・確認事項",
            ],
        );
        for (i, item) in coverage.iter().enumerate() {
            for (axis, r) in [("x", &item.x), ("y", &item.y)] {
                for (j, d) in r.details.iter().enumerate() {
                    let row = table.row(cells![
                        item.id,
                        axis.to_uppercase(),
                        d.target,
                        d.element,
                        d.status,
                        d.description()
                    ]);
                    row.at(
                        format!("detail-{}-{axis}-{j}", item.id),
                        format!("{} {axis} {}", item.id, d.element),
                        format!("/{i}/{axis}/details/{j}"),
                    )
                    .link(format!("requirement-{}", item.id))
                    .flag(d.status != "記録あり" || d.verdict == Some(false));
                    row.figure.clone_from(&d.figure);
                    if let Some(id) = &d.evidence_id {
                        row.link(id);
                    }
                }
            }
        }
    }
}

fn value<T: std::fmt::Display>(v: Option<T>) -> String {
    v.map_or_else(|| "—".into(), |v| v.to_string())
}
