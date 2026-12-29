use super::*;
use sepika_app::grid::{self, CellRef, GridState};
use std::collections::{BTreeMap, BTreeSet, HashSet};

mod keyed;
mod properties;

pub const ITEMS: [&str; 10] = [
    "断面割当",
    "材端の個別回転",
    "手入力荷重",
    "床板の配置",
    "小梁・間柱の配置",
    "断面寸法",
    "配筋",
    "材料",
    "基本の材端条件",
    "剛域長",
];
pub const MODES: [CopyMode; 6] = [
    CopyMode::Off,
    CopyMode::Empty,
    CopyMode::Update,
    CopyMode::Mirror,
    CopyMode::Link,
    CopyMode::Independent,
];

pub fn revision(s: &State) -> u64 {
    s.project.session.state().scoped.undo.revision()
}

#[derive(Default)]
pub struct Transfer {
    pub from: usize,
    pub focus: usize,
    pub to: BTreeSet<usize>,
    pub modes: [CopyMode; 10],
    pub shared: usize,
    pub symbol: String,
    pub placement: bool,
    pub scoped: bool,
    pub details: Vec<CopyDetail>,
    pub highlighted: Option<usize>,
    pub expected_target: Option<ElemId>,
    pub revision: u64,
}
impl Transfer {
    pub fn link_rows(&self, s: &State) -> Vec<(usize, String)> {
        let m = s.project.model();
        let selected: HashSet<_> = s
            .selection
            .iter()
            .filter_map(|&i| s.project.members.get(i)?.element)
            .collect();
        if m.story_links.is_empty() {
            return Vec::new();
        }
        let stories = m.node_stories();
        m.story_links
            .iter()
            .enumerate()
            .filter_map(|(i, l)| {
                let a = m
                    .input_member_story(m.element(l.source)?, &stories)?
                    .index();
                let b = m
                    .input_member_story(m.element(l.target)?, &stories)?
                    .index();
                if selected.is_empty() {
                    if a != self.from || (!self.to.is_empty() && !self.to.contains(&b)) {
                        return None;
                    }
                } else if !selected.contains(&l.source.index())
                    && !selected.contains(&l.target.index())
                {
                    return None;
                }
                Some((
                    i,
                    format!(
                        "{} #{} → {} #{}　{}　{}",
                        s.project.level(a),
                        l.source.0,
                        s.project.level(b),
                        l.target.0,
                        l.item.label(),
                        if l.active { "連動中" } else { "個別" }
                    ),
                ))
            })
            .collect()
    }

    pub fn pick_link(&mut self, s: &mut State, i: usize) -> Result<()> {
        use sepika_app::model::StoryLinkItem;
        let m = s.project.model();
        let link = *m
            .story_links
            .get(i)
            .ok_or_else(|| anyhow!("連動関係を選び直してください"))?;
        let stories = m.node_stories();
        let level = |id| {
            m.element(id)
                .and_then(|e| m.input_member_story(e, &stories))
                .map(|st| st.index())
                .ok_or_else(|| anyhow!("部材の所属階を確認してください"))
        };
        let from = level(link.source)?;
        let to = level(link.target)?;
        let j = s
            .project
            .members
            .iter()
            .position(|v| v.element == Some(link.source.index()))
            .ok_or_else(|| anyhow!("基準階の部材を確認してください"))?;
        *self = Self {
            from,
            focus: to,
            to: BTreeSet::from([to]),
            scoped: true,
            expected_target: Some(link.target),
            ..Default::default()
        };
        let k = match link.item {
            StoryLinkItem::Section => 0,
            StoryLinkItem::Rotations => 1,
            StoryLinkItem::MemberLoads => 2,
        };
        self.modes[k] = if link.active {
            CopyMode::Independent
        } else {
            CopyMode::Link
        };
        s.select([j], crate::state::Selection::Replace);
        Ok(())
    }
    pub fn comparison(&self) -> Option<[usize; 2]> {
        let target = if self.to.contains(&self.focus) {
            self.focus
        } else {
            *self.to.first()?
        };
        Some([self.from, target])
    }
    pub fn prepare(&mut self, s: &State) -> Result<Draft> {
        let m = s.project.model();
        self.details.clear();
        self.highlighted = None;
        self.revision = revision(s);
        let from = m
            .stories
            .get(self.from)
            .ok_or_else(|| anyhow!("複製元がありません"))?
            .id;
        ensure!(!self.to.is_empty(), "複製先を選んでください");
        ensure!(
            self.placement || self.modes.iter().any(|v| *v != CopyMode::Off),
            "反映する項目を選んでください"
        );
        let [
            sections,
            ends,
            loads,
            slabs,
            secondary,
            dimensions,
            reinforcement,
            materials,
            conditions,
            zones,
        ] = self.modes;
        let shared = match self.shared {
            1 => SharedSection::All,
            2 => SharedSection::Separate(self.symbol.trim().to_string()),
            _ => SharedSection::Hold,
        };
        let modes = CopyModes {
            sections,
            ends,
            loads,
            slabs,
            secondary,
        };
        let destinations = self
            .to
            .iter()
            .map(|&i| {
                m.stories
                    .get(i)
                    .map(|s| s.id)
                    .ok_or_else(|| anyhow!("複製先を選び直してください"))
            })
            .collect::<Result<Vec<_>>>()?;
        let mut op = StoryTransfer::new(from, destinations, modes)
            .with_placement(self.placement)
            .with_attributes(StoryAttributes {
                dimensions,
                reinforcement,
                materials,
                conditions,
                zones,
                shared,
            });
        if self.scoped {
            let mut scope = StoryScope::default();
            for member in s
                .selection
                .iter()
                .filter_map(|&i| s.project.members.get(i))
                .filter(|v| v.story == Some(from))
            {
                match member.support {
                    Some(SupportMemberId::Primary(id)) => {
                        scope.primary.insert(id);
                    }
                    Some(SupportMemberId::Secondary(id)) => {
                        scope.secondary.insert(id);
                    }
                    None => {}
                }
                if let Some(id) = member.slab {
                    let region = m
                        .slab_assignment_region(id)
                        .ok_or_else(|| anyhow!("床板 #{} の支持領域を確認してください", id.0))?;
                    scope.floors.insert(region.id);
                }
                scope.walls.extend(member.wall);
            }
            ensure!(
                !scope.is_empty(),
                "複製元の部材・床板・壁版を選んでください"
            );
            op = op.only_selected(scope);
        }
        let report = op.preview(m);
        if let Some(reason) = report.rejection {
            bail!("{reason}");
        }
        if let Some(id) = self.expected_target {
            ensure!(
                report.links_changed == 1 && report.details.iter().any(|d| d.elem == Some(id)),
                "連動先の位置が変わりました。対応関係を確認してください"
            );
        }
        let mut text = report.summary();
        for row in &report.details {
            if row.item == "一本材" && row.after.contains("直接") {
                text.push_str(&format!(
                    "　{} 一本材　{}",
                    s.project.level(row.story.index()),
                    row.after
                ));
            }
        }
        if !report.mismatched_sections.is_empty() {
            text.push_str(&format!(
                "　先の断面を維持 {}",
                report.mismatched_sections.join("・")
            ));
        }
        let changed = report.changed();
        let mut counts = BTreeMap::new();
        for row in &report.details {
            *counts.entry(row.story.index()).or_insert(0usize) += 1;
        }
        self.details = report.details;
        ensure!(changed, "変更なし　{text}");
        let mut d = Draft::default();
        d.ops.push(Box::new(op));
        d.text = format!(
            "{}\n{text}",
            self.to
                .iter()
                .map(|i| format!(
                    "{}　確認 {} 行",
                    m.stories[*i].name,
                    counts.get(i).copied().unwrap_or(0)
                ))
                .collect::<Vec<_>>()
                .join(" ／ ")
        );
        Ok(d)
    }
}

#[derive(Clone, Copy, Default, Debug, PartialEq, Eq)]
pub enum Page {
    #[default]
    Nodes,
    Sections,
    Ends,
    Factors,
    Materials,
    Properties,
    Rules,
    Nodal,
    Point,
    Distributed,
}
impl Page {
    pub const ALL: [Self; 10] = [
        Self::Nodes,
        Self::Sections,
        Self::Ends,
        Self::Factors,
        Self::Materials,
        Self::Properties,
        Self::Rules,
        Self::Nodal,
        Self::Point,
        Self::Distributed,
    ];
    pub fn name(self) -> &'static str {
        match self {
            Self::Nodes => "節点",
            Self::Sections => "断面割当",
            Self::Ends => "材端条件",
            Self::Factors => "部材剛性",
            Self::Materials => "断面材料",
            Self::Properties => "材料物性",
            Self::Rules => "階別材料",
            Self::Point => "部材集中荷重",
            Self::Distributed => "部材分布荷重",
            Self::Nodal => "節点荷重",
        }
    }
    pub fn headers(self) -> &'static [&'static str] {
        match self {
            Self::Nodes => &["X mm", "Y mm", "Z mm"],
            Self::Sections => &["中央断面", "i 端", "j 端"],
            Self::Ends => &["ねじり x", "弱軸 y", "強軸 z"],
            Self::Factors => &["EIz", "EIy", "GAy", "GAz", "EA", "GJ"],
            Self::Properties => &[
                "材料名",
                "E N/mm²",
                "ν",
                "ρ t/m³",
                "強度 N/mm²",
                "長期用F N/mm²",
                "短期用F N/mm²",
            ],
            Self::Materials => &["主材料", "主筋・縦筋", "せん断補強筋・横筋"],
            Self::Rules => &["鋼材", "コンクリート"],
            Self::Point => &["P N"],
            Self::Distributed => &["始点 N/mm", "終点 N/mm"],
            Self::Nodal => &["Fx N", "Fy N", "Fz N", "Mx N·mm", "My N·mm", "Mz N·mm"],
        }
    }
}
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Row {
    Node(NodeId),
    Member(ElemId),
    Material(SectionId),
    Property(MaterialId),
    Rule(Option<StoryId>),
    Force(LoadCaseId, usize),
    Load(LoadCaseId, usize),
}
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub enum End {
    #[default]
    I,
    J,
    Axis(usize),
}
#[derive(Clone, Copy, PartialEq)]
pub enum Pick {
    Page(Page),
    End(End),
    Filter,
    Cell(usize, usize, bool),
    Row(usize, bool, bool),
    All,
    Column(usize),
    Reference,
    Fill,
    CopyList,
    ImportList,
}
#[derive(Default)]
pub struct Sheet {
    pub page: Page,
    pub rows: Vec<Row>,
    pub grid: GridState,
    pub filtered: bool,
    pub end: End,
    pub revision: u64,
    pub changes: Vec<String>,
    pub reference: Option<usize>,
    pub editing: bool,
}
impl Sheet {
    pub fn reset(&mut self, s: &State, page: Page, filtered: bool) {
        let m = s.project.model();
        let elems: HashSet<_> = s
            .selection
            .iter()
            .filter_map(|&i| s.project.members[i].element.map(|j| m.elements[j].id))
            .collect();
        let nodes: HashSet<_> = elems
            .iter()
            .flat_map(|id| m.elements[id.index()].nodes.iter().copied())
            .collect();
        let sections: HashSet<_> = s
            .selection
            .iter()
            .flat_map(|&i| s.project.members[i].sections.into_iter().flatten())
            .collect();
        let rows: Vec<Row> = match page {
            Page::Nodes => {
                m.nodes
                    .iter()
                    .filter(|n| {
                        (!filtered || nodes.contains(&n.id))
                            && !m.generated_masters.contains(&n.id)
                            && !m.frame_connections.iter().any(
                                |c| matches!(c,FrameConnection::Attachment{node,..}if *node==n.id),
                            )
                    })
                    .map(|n| Row::Node(n.id))
                    .collect()
            }
            Page::Properties => m
                .materials
                .iter()
                .filter(|mat| {
                    !filtered
                        || sections
                            .iter()
                            .any(|id| properties::uses(&m.sections[id.index()], mat.id))
                })
                .map(|mat| Row::Property(mat.id))
                .collect(),
            Page::Materials => m
                .sections
                .iter()
                .filter(|sec| !filtered || sections.contains(&sec.id))
                .map(|sec| Row::Material(sec.id))
                .collect(),
            Page::Rules => {
                let selected: HashSet<_> = s
                    .selection
                    .iter()
                    .filter_map(|&i| s.project.members[i].story)
                    .collect();
                (!filtered)
                    .then_some(Row::Rule(None))
                    .into_iter()
                    .chain(
                        m.stories
                            .iter()
                            .filter(|st| !filtered || selected.contains(&st.id))
                            .map(|st| Row::Rule(Some(st.id))),
                    )
                    .collect()
            }
            Page::Point | Page::Distributed => m
                .load_cases
                .iter()
                .flat_map(|lc| {
                    lc.manual_member()
                        .filter(|(_, l)| {
                            (!filtered || elems.contains(&l.elem))
                                && (page == Page::Point)
                                    == matches!(l.kind, MemberLoadKind::Point { .. })
                        })
                        .map(|(i, _)| Row::Force(lc.id, i))
                })
                .collect(),
            Page::Nodal => m
                .load_cases
                .iter()
                .flat_map(|lc| {
                    lc.nodal
                        .iter()
                        .enumerate()
                        .filter(|(_, l)| {
                            !l.source.is_auto() && (!filtered || nodes.contains(&l.node))
                        })
                        .map(|(i, _)| Row::Load(lc.id, i))
                })
                .collect(),
            _ => m
                .elements
                .iter()
                .filter(|e| {
                    (!filtered || elems.contains(&e.id))
                        && e.kind == ElementKind::Beam
                        && e.nodes.len() == 2
                })
                .map(|e| Row::Member(e.id))
                .collect(),
        };
        *self = Self {
            page,
            filtered,
            revision: revision(s),
            grid: GridState::new(rows.len(), page.headers().len()),
            rows,
            ..Default::default()
        };
    }
    pub fn linked(&self, p: &Project, r: usize) -> Vec<usize> {
        let m = p.model();
        p.members
            .iter()
            .enumerate()
            .filter_map(|(i, member)| {
                let at_node = |n| {
                    member
                        .element
                        .is_some_and(|j| m.elements[j].nodes.contains(&n))
                };
                let matched = match self.rows[r] {
                    Row::Node(n) => at_node(n),
                    Row::Member(id) => member.element == Some(id.index()),
                    Row::Property(id) => member
                        .sections
                        .iter()
                        .flatten()
                        .any(|sid| properties::uses(&m.sections[sid.index()], id)),
                    Row::Material(id) => member.sections.contains(&Some(id)),
                    Row::Rule(st) => st.is_none() || member.story == st,
                    Row::Force(lc, i) => {
                        member.element == Some(m.load_case(lc)?.member[i].elem.index())
                    }
                    Row::Load(lc, i) => at_node(m.load_case(lc)?.nodal[i].node),
                };
                matched.then_some(i)
            })
            .collect()
    }
    pub fn title(&self, p: &Project, r: usize) -> String {
        let m = p.model();
        match self.rows[r] {
            Row::Property(id) => properties::title(&m.materials[id.index()]),
            Row::Rule(st) => st.map_or_else(
                || "建物標準".into(),
                |id| m.stories[id.index()].name.clone(),
            ),
            Row::Force(id, i) => {
                let lc = m.load_case(id).unwrap();
                let l = &lc.member[i];
                format!(
                    "{} #{} {} {}",
                    lc.name,
                    l.elem.0,
                    if l.extent == MemberLoadExtent::FullLengthUniform {
                        "全長"
                    } else {
                        ""
                    },
                    l.name
                )
            }
            Row::Node(id) => format!("節点 #{}", id.0),
            Row::Member(id) => format!(
                "#{}　{}",
                id.0,
                m.element_section(&m.elements[id.index()])
                    .map_or_else(|| "未割当".into(), |s| s.display_name())
            ),
            Row::Material(id) => m.sections[id.index()].display_name(),
            Row::Load(id, i) => {
                let lc = m.load_case(id).unwrap();
                let l = &lc.nodal[i];
                format!("{} #{} {}", lc.name, l.node.0, l.name)
            }
        }
    }
    fn side(&self, p: &Project, id: ElemId) -> Result<usize> {
        match self.end {
            End::I => Ok(0),
            End::J => Ok(1),
            End::Axis(i) => {
                let m = p.model();
                let e = &m.elements[id.index()];
                let axis = &p.axes[i];
                let matches = [0, 1].map(|k| axis.contains(m.nodes[e.nodes[k].index()].coord));
                ensure!(
                    matches[0] != matches[1],
                    "部材 #{} で {} 端を特定できません",
                    id.0,
                    axis.name
                );
                Ok(usize::from(matches[1]))
            }
        }
    }
    pub fn value(&self, p: &Project, row: usize, col: usize) -> String {
        let m = p.model();
        match self.rows[row] {
            Row::Property(id) => properties::value(&m.materials[id.index()], col),
            Row::Rule(st) => {
                let scope = material_scope(m, st, col);
                m.material_plan
                    .rules
                    .iter()
                    .find(|r| r.scope == scope)
                    .map_or_else(
                        || "-".into(),
                        |r| m.materials[r.material.index()].name.clone(),
                    )
            }
            Row::Force(id, i) => force_values(&m.load_case(id).unwrap().member[i])[col].to_string(),
            Row::Node(id) => m.nodes[id.index()].coord[col].to_string(),
            Row::Load(id, i) => m.load_case(id).unwrap().nodal[i].values[col].to_string(),
            Row::Material(id) => {
                let role = SectionMaterialRole::ALL[col];
                let sec = &m.sections[id.index()];
                if role != SectionMaterialRole::Main && role.size(sec).is_none() {
                    return "対象外".into();
                }
                if m.material_plan.link(id, role).is_some() {
                    return "標準".into();
                }
                role.assigned(sec)
                    .map_or_else(|| "-".into(), |v| m.materials[v.index()].name.clone())
            }
            Row::Member(id) => match self.page {
                Page::Factors => m.elastic_member(id).factors[col].to_string(),
                Page::Ends => self.side(p, id).map_or_else(
                    |_| "対象外".into(),
                    |k| match m.elastic_member(id).rotations[k][col] {
                        Some(EndCondition::SemiRigid { k_theta }) => k_theta.to_string(),
                        v => frame::label(v),
                    },
                ),
                _ => {
                    let sid = if col == 0 {
                        m.elements[id.index()].section
                    } else {
                        m.member_end_sections(id)[col - 1]
                    };
                    sid.map_or_else(|| "-".into(), |sid| format!("#{}", sid.0))
                }
            },
        }
    }
    pub fn tsv(&self, p: &Project) -> Result<String> {
        ensure!(!self.rows.is_empty(), "表示行がありません");
        let rect = self.grid.rect();
        ensure!(
            (rect.r1 - rect.r0 + 1).saturating_mul(rect.c1 - rect.c0 + 1) <= grid::MAX_PASTE_CELLS,
            "10万セルを超えています"
        );
        Ok(grid::rect_to_tsv(rect, |r, c| self.value(p, r, c)))
    }
    pub fn paste(&mut self, s: &State, text: &str) -> Result<Draft> {
        self.changes.clear();
        ensure!(
            self.revision == revision(s),
            "モデルが変更されました。表を開き直してください"
        );
        ensure!(!self.rows.is_empty(), "表示行がありません");
        let rect = self.grid.rect();
        let block = grid::checked_tile_block(
            &grid::parse_tsv(text),
            rect.r1 - rect.r0 + 1,
            rect.c1 - rect.c0 + 1,
        )
        .map_err(anyhow::Error::msg)?;
        let plan = grid::plan_paste(
            &block,
            CellRef {
                row: rect.r0,
                col: rect.c0,
            },
            self.rows.len(),
            self.grid.cols,
            |_, _, _| Ok(()),
        )
        .map_err(|e| anyhow!("{}", e.join("、")))?;
        ensure!(
            rect.r0 + plan.block_rows <= self.rows.len(),
            "表示行の末尾を越えています。行は自動追加しません"
        );
        let mut changes = BTreeMap::<usize, Vec<_>>::new();
        for (r, c, v) in plan.set {
            changes.entry(r).or_default().push((c, v));
        }
        self.preview_changes(s, changes)
    }

    fn preview_changes(
        &mut self,
        s: &State,
        changes: BTreeMap<usize, Vec<(usize, String)>>,
    ) -> Result<Draft> {
        let m = s.project.model();
        let mut d = Draft::default();
        let mut elastic = m
            .elastic_members
            .iter()
            .map(|a| (a.elem, *a))
            .collect::<BTreeMap<_, _>>();
        let mut materials = m.material_plan.clone();
        let stories = std::cell::LazyCell::new(|| m.node_stories());
        let mut details = Vec::new();
        let mut cells = 0;
        for (r, values) in changes {
            let row = self.rows[r];
            let mut coord = match row {
                Row::Node(n) => {
                    let [x, y, z] = m.nodes[n.index()].coord;
                    [x, y, z, 0., 0., 0.]
                }
                Row::Force(id, i) => force_values(&m.load_case(id).unwrap().member[i]),
                Row::Load(id, i) => m.load_case(id).unwrap().nodal[i].values,
                _ => [0.; 6],
            };
            let mut ends = if let Row::Member(id) = row {
                m.member_end_sections(id)
            } else {
                [None; 2]
            };
            let mut changed = false;
            for (c, raw) in values {
                let before = self.value(&s.project, r, c);
                let at = format!("{}行 {}列", r + 1, c + 1);
                if before == raw && before != "対象外" {
                    continue;
                }
                let mut apply = || -> Result<String> {
                    let v = raw.trim();
                    match row {
                        Row::Property(id) => properties::edit(m, id, c, v, &mut d),
                        Row::Rule(st) => {
                            let scope = material_scope(m, st, c);
                            if let Some(name) = &scope.floor {
                                ensure!(
                                    m.stories.iter().filter(|s| s.name == *name).count() == 1,
                                    "階名が重複しています"
                                );
                            }
                            materials.rules.retain(|r| r.scope != scope);
                            if v != "-" {
                                let material = material_id(m, v, |k| k == scope.category)?;
                                materials.rules.push(MaterialRule { scope, material });
                            }
                            Ok(v.into())
                        }
                        Row::Force(..) | Row::Node(_) | Row::Load(..) => {
                            coord[c] = calc(coord[c], v)?;
                            Ok(coord[c].to_string())
                        }
                        Row::Member(id) if self.page == Page::Factors => {
                            let a = elastic.entry(id).or_insert_with(|| ElasticMember::new(id));
                            let value = if v == "標準" || v == "-" {
                                1.
                            } else {
                                calc(a.factors[c], v)?
                            };
                            ensure!(value > 0., "剛性倍率は正の値が必要です");
                            a.factors[c] = value;
                            Ok(value.to_string())
                        }
                        Row::Member(id) if self.page == Page::Ends => {
                            let k = self.side(&s.project, id)?;
                            let a = elastic.entry(id).or_insert_with(|| ElasticMember::new(id));
                            a.rotations[k][c] = match v {
                                "継承" | "-" | "auto" => None,
                                "剛接" | "fix" => Some(EndCondition::Fixed),
                                "ピン" | "pin" => Some(EndCondition::Pinned),
                                _ => {
                                    let k_theta = v.parse::<f64>()?;
                                    ensure!(
                                        k_theta.is_finite() && k_theta > 0.,
                                        "半剛接は正の回転剛性 N·mm/rad が必要です"
                                    );
                                    Some(EndCondition::SemiRigid { k_theta })
                                }
                            };
                            Ok(frame::label(a.rotations[k][c]))
                        }
                        Row::Member(id) => {
                            let sid = section(m, id, &stories, v)?;
                            if c == 0 {
                                d.ops.push(Box::new(SetElementSection {
                                    elem: id,
                                    section: sid,
                                }));
                            } else {
                                ends[c - 1] = sid;
                            }
                            Ok(sid.map_or_else(|| "-".into(), |id| format!("#{}", id.0)))
                        }
                        Row::Material(id) => {
                            let sec = &m.sections[id.index()];
                            let role = SectionMaterialRole::ALL[c];
                            if role != SectionMaterialRole::Main && role.size(sec).is_none() {
                                ensure!(v == "対象外", "断面の配筋を確認してください");
                                return Ok(v.into());
                            }
                            if v == "標準" || v == "auto" {
                                let category = role
                                    .assigned(sec)
                                    .map(|i| m.materials[i.index()].category)
                                    .or_else(|| {
                                        let mut candidates = [
                                            MaterialCategory::Steel,
                                            MaterialCategory::Concrete,
                                            MaterialCategory::Rebar,
                                        ]
                                        .into_iter()
                                        .filter(|&k| role.accepts(sec, k));
                                        let first = candidates.next()?;
                                        candidates.next().is_none().then_some(first)
                                    })
                                    .ok_or_else(|| anyhow!("材料区分を確認してください"))?;
                                materials
                                    .links
                                    .retain(|l| l.section != id || l.role != role);
                                materials.links.push(MaterialLink {
                                    section: id,
                                    role,
                                    category,
                                });
                                Ok("標準".into())
                            } else {
                                let material = if v == "-" {
                                    None
                                } else {
                                    Some(material_id(m, v, |k| role.accepts(sec, k))?)
                                };
                                d.ops.push(Box::new(SetSectionMaterial {
                                    section: id,
                                    role,
                                    material,
                                }));
                                Ok(v.into())
                            }
                        }
                    }
                };
                let after = apply().map_err(|e| anyhow!("{at}　{e}"))?;
                if after != before {
                    changed = true;
                    cells += 1;
                    details.push(format!(
                        "{}　{}　{} → {}",
                        self.title(&s.project, r),
                        self.page.headers()[c],
                        before,
                        after
                    ));
                }
            }
            if !changed {
                continue;
            }
            match row {
                Row::Node(node) => d.ops.push(Box::new(SetNodeCoord {
                    node,
                    coord: [coord[0], coord[1], coord[2]],
                })),
                Row::Load(id, i) => {
                    let snapshot = m.load_case(id).unwrap().nodal[i].clone();
                    d.ops.push(Box::new(EditManualLoad {
                        lc: id,
                        name: snapshot.name.clone(),
                        input: ManualLoadInput::Nodal {
                            node: snapshot.node,
                            values: coord,
                        },
                        target: LoadEditTarget::ExistingNodal { index: i, snapshot },
                    }));
                }
                Row::Member(elem) => {
                    d.select.push(format!("#{}", elem.0));
                    if self.page == Page::Sections && ends != m.member_end_sections(elem) {
                        d.ops.push(Box::new(SetMemberEndSections {
                            elem,
                            sections: ends,
                        }));
                    }
                }
                Row::Property(id) => details.extend(properties::impact(&s.project, id)),
                Row::Rule(_) => (),
                Row::Force(id, i) => {
                    let snapshot = m.load_case(id).unwrap().member[i].clone();
                    let loading =
                        force_input(&snapshot, coord).map_err(|e| anyhow!("{}行　{e}", r + 1))?;
                    d.ops.push(Box::new(EditManualLoad {
                        lc: id,
                        name: snapshot.name.clone(),
                        input: ManualLoadInput::Member {
                            elem: snapshot.elem,
                            direction: MemberLoadDirection::Saved,
                            loading,
                        },
                        target: LoadEditTarget::ExistingMember { index: i, snapshot },
                    }));
                }
                Row::Material(_) => {
                    let users = self.linked(&s.project, r);
                    details.push(format!(
                        "共有先 {} 箇所　{}",
                        users.len(),
                        users
                            .iter()
                            .map(|&i| s.project.members[i].key.as_str())
                            .collect::<Vec<_>>()
                            .join("・")
                    ));
                }
            }
        }
        ensure!(cells > 0, "変更する値がありません");
        if materials != m.material_plan {
            d.ops.insert(0, Box::new(SetMaterialPlan(materials)));
        }
        if matches!(self.page, Page::Factors | Page::Ends) {
            let entries = elastic
                .into_values()
                .filter(|a| *a != ElasticMember::new(a.elem))
                .collect();
            d.ops.push(Box::new(SetElasticMembers(entries)));
        }
        let preview = s
            .project
            .session
            .preview_table_edits(d.ops, self.page == Page::Nodes)
            .map_err(anyhow::Error::msg)?;
        let candidate = preview.model;
        d.ops = preview.ops;
        if self.page == Page::Properties {
            for (old, new) in m
                .materials
                .iter()
                .zip(&candidate.materials)
                .filter(|(a, b)| a != b)
            {
                ImportMaterial(new.clone())
                    .validate_update(&candidate)
                    .map_err(anyhow::Error::msg)?;
                ensure!(new.category == old.category, "材料種別を確認してください");
            }
        }
        if matches!(self.page, Page::Materials | Page::Rules) {
            for (old, new) in m.sections.iter().zip(&candidate.sections) {
                for role in SectionMaterialRole::ALL {
                    if role.assigned(old) != role.assigned(new) {
                        details.push(format!(
                            "{}　{} {} → {}",
                            old.display_name(),
                            role.label(),
                            materials::name(m, role.assigned(old)),
                            materials::name(&candidate, role.assigned(new))
                        ));
                    }
                }
            }
        }
        d.text = format!("{}　{} セルを変更　表示行のみ", self.page.name(), cells);
        self.changes = details;
        Ok(d)
    }
}

fn force_values(l: &MemberLoad) -> [f64; 6] {
    let (a, b) = match l.kind {
        MemberLoadKind::Point { p, .. } => (p, 0.),
        MemberLoadKind::Distributed { w1, w2, .. } => (w1, w2),
    };
    [a, b, 0., 0., 0., 0.]
}
fn force_input(l: &MemberLoad, values: [f64; 6]) -> Result<MemberLoading> {
    let kind = match l.kind {
        MemberLoadKind::Point { a, .. } => MemberLoadKind::Point { a, p: values[0] },
        MemberLoadKind::Distributed { a, b, .. } => MemberLoadKind::Distributed {
            a,
            b,
            w1: values[0],
            w2: values[1],
        },
    };
    Ok(match &l.extent {
        MemberLoadExtent::FixedDistance => MemberLoading::Fixed(kind),
        MemberLoadExtent::Following { start, end } => MemberLoading::Following {
            start: start.clone(),
            end: end.clone(),
            kind,
        },
        MemberLoadExtent::FullLengthUniform => {
            ensure!(
                values[0] == values[1],
                "全長等分布荷重は始点・終点を同じ強度にしてください"
            );
            MemberLoading::FullLengthUniform {
                w_n_per_mm: values[0],
            }
        }
    })
}
fn material_id(
    m: &Model,
    v: &str,
    accepts: impl Fn(MaterialCategory) -> bool,
) -> Result<MaterialId> {
    let mut found = m
        .materials
        .iter()
        .filter(|a| a.name == v && accepts(a.category));
    let id = found
        .next()
        .ok_or_else(|| anyhow!("物件内の対象材料を指定してください"))?
        .id;
    ensure!(found.next().is_none(), "材料名が重複しています");
    Ok(id)
}
fn material_scope(m: &Model, story: Option<StoryId>, col: usize) -> MaterialScope {
    MaterialScope {
        floor: story.map(|id| m.stories[id.index()].name.clone()),
        category: [MaterialCategory::Steel, MaterialCategory::Concrete][col],
        role: SectionMaterialRole::Main,
        usage: None,
        size: None,
    }
}

fn calc(old: f64, v: &str) -> Result<f64> {
    let next = if let Some((op, number)) = v.split_once('=') {
        let value = number.parse::<f64>()?;
        ensure!(value.is_finite(), "有限の数値を入力してください");
        match op {
            "+" => old + value,
            "-" => old - value,
            "*" => old * value,
            "/" if value != 0. => old / value,
            "/" => bail!("0で割れません"),
            _ => bail!("+=、-=、*=、/= を指定してください"),
        }
    } else {
        v.parse::<f64>()?
    };
    ensure!(next.is_finite(), "有限の数値を入力してください");
    Ok(next)
}
fn section(
    m: &Model,
    id: ElemId,
    stories: &[Option<StoryId>],
    v: &str,
) -> Result<Option<SectionId>> {
    if v == "-" {
        return Ok(None);
    }
    if let Some(raw) = v.strip_prefix('#') {
        let id = SectionId(raw.parse()?);
        ensure!(m.section(id).is_some(), "断面番号がありません");
        return Ok(Some(id));
    }
    let story = m
        .input_member_story(&m.elements[id.index()], stories)
        .and_then(|i| m.stories.get(i.index()));
    for floor in [story.map(|st| st.name.as_str()), None] {
        let mut candidates = m
            .sections
            .iter()
            .filter(|s| s.name == v && s.floor.as_deref() == floor);
        if let Some(sec) = candidates.next() {
            ensure!(
                candidates.next().is_none(),
                "同じ符号の断面が複数あります。断面番号を指定してください"
            );
            return Ok(Some(sec.id));
        }
    }
    bail!("該当階・共通の断面符号がありません")
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::state::Selection;

    #[test]
    fn manual_load_paste_preserves_extent_direction_and_zero() {
        let mut s = State::default();
        let i = girders(&s)[0];
        s.select([i], Selection::Replace);
        let m = s.project.model();
        let e = &m.elements[s.project.members[i].element.unwrap()];
        let elem = e.id;
        let node = e.nodes[0];
        let lc = m
            .load_cases
            .iter()
            .find(|c| c.kind == LoadCaseKind::Live)
            .unwrap()
            .id;
        let load = |name: &str, input| -> Edit {
            Box::new(EditManualLoad {
                lc,
                target: LoadEditTarget::New,
                name: name.into(),
                input,
            })
        };
        let member = |loading| ManualLoadInput::Member {
            elem,
            direction: MemberLoadDirection::Global([0., 0., -1.]),
            loading,
        };
        s.project
            .commit(
                vec![
                    load(
                        "集中",
                        member(MemberLoading::Fixed(MemberLoadKind::Point {
                            a: 800.,
                            p: 600.,
                        })),
                    ),
                    load(
                        "全長",
                        member(MemberLoading::FullLengthUniform { w_n_per_mm: 1. }),
                    ),
                    load(
                        "節点",
                        ManualLoadInput::Nodal {
                            node,
                            values: [300., 0., -10., 0., 0., 0.],
                        },
                    ),
                ],
                "荷重",
            )
            .unwrap();
        let mut f = Sheet::default();
        for (page, name, text) in [
            (Page::Nodal, "節点", "0\t\t-=50"),
            (Page::Point, "集中", "*=2"),
            (Page::Distributed, "全長", "2\t2"),
        ] {
            f.reset(&s, page, true);
            let row = f
                .rows
                .iter()
                .position(|r| match *r {
                    Row::Force(id, k) => {
                        id == lc && s.project.model().load_case(id).unwrap().member[k].name == name
                    }
                    Row::Load(id, k) => {
                        id == lc && s.project.model().load_case(id).unwrap().nodal[k].name == name
                    }
                    _ => false,
                })
                .unwrap();
            f.grid.click(CellRef { row, col: 0 }, false);
            if page == Page::Distributed {
                assert!(f.paste(&s, "2\t3").is_err());
            }
            let d = f.paste(&s, text).unwrap();
            s.project.commit(d.ops, "表入力").unwrap();
        }
        let case = s.project.model().load_case(lc).unwrap();
        let point = case.member.iter().find(|l| l.name == "集中").unwrap();
        assert_eq!(point.kind, MemberLoadKind::Point { a: 800., p: 1200. });
        assert_eq!(point.dir, [0., 0., -1.]);
        let line = case.member.iter().find(|l| l.name == "全長").unwrap();
        assert_eq!(line.extent, MemberLoadExtent::FullLengthUniform);
        assert!(matches!(
            line.kind,
            MemberLoadKind::Distributed { w1: 2., w2: 2., .. }
        ));
        assert_eq!(
            case.nodal.iter().find(|l| l.name == "節点").unwrap().values,
            [0., 0., -60., 0., 0., 0.]
        );
    }

    #[test]
    fn 材料表は標準名と物性を保護し物件材料の入力検査と取消を行う() {
        let mut s = State::default();
        let mut sheet = Sheet::default();
        let mut v = s
            .project
            .model()
            .materials
            .iter()
            .find(|v| v.name == "SN400")
            .unwrap()
            .clone();
        v.name = "試験鋼".into();
        let original = v.young;
        s.project
            .commit(vec![Box::new(ImportMaterial(v))], "登録")
            .unwrap();
        sheet.reset(&s, Page::Properties, false);
        let row = |name: &str| {
            sheet.rows.iter().position(|row|matches!(row,Row::Property(id) if s.project.model().materials[id.index()].name==name)).unwrap()
        };
        let (standard, custom) = (row("SN400"), row("試験鋼"));
        let patch = |i, c, v: &str| BTreeMap::from([(i, vec![(c, v.to_string())])]);
        assert!(
            sheet
                .preview_changes(&s, patch(standard, 1, "123"))
                .is_err()
        );
        assert!(
            sheet
                .preview_changes(&s, patch(custom, 0, "SN490"))
                .is_err()
        );
        assert!(sheet.preview_changes(&s, patch(custom, 2, "0.5")).is_err());
        let d = sheet.preview_changes(&s, patch(custom, 1, "+=10")).unwrap();
        s.project.commit(d.ops, "材料表").unwrap();
        assert_eq!(s.project.model().materials[custom].young, original + 10.);
        s.project.history(false).unwrap();
        assert_eq!(s.project.model().materials[custom].young, original);
    }

    #[test]
    fn material_rules_distinguish_floor_building_and_direct_assignment() {
        let mut s = State::default();
        let i = girders(&s)[0];
        s.select([i], Selection::Replace);
        let mut f = Sheet::default();
        f.reset(&s, Page::Rules, false);
        assert!(f.paste(&s, "SN490\tSN400").is_err());
        let d = f.paste(&s, "SN490\nSN400").unwrap();
        s.project.commit(d.ops, "標準").unwrap();
        f.reset(&s, Page::Rules, false);
        assert_eq!(f.value(&s.project, 0, 0), "SN490");
        assert_eq!(f.value(&s.project, 1, 0), "SN400");
        f.reset(&s, Page::Materials, true);
        let Row::Material(id) = f.rows[0] else {
            panic!()
        };
        let d = f.paste(&s, "auto").unwrap();
        s.project.commit(d.ops, "標準参照").unwrap();
        assert_eq!(f.value(&s.project, 0, 0), "標準");
        assert!(
            s.project
                .model()
                .material_plan
                .link(id, SectionMaterialRole::Main)
                .is_some()
        );
        f.reset(&s, Page::Materials, true);
        let d = f.paste(&s, "SN400").unwrap();
        s.project.commit(d.ops, "個別").unwrap();
        assert_eq!(f.value(&s.project, 0, 0), "SN400");
        s.project.history(false).unwrap();
        assert_eq!(f.value(&s.project, 0, 0), "標準");
    }

    #[test]
    fn 連動中と個別の状態を保存し再読込後も基準階の変更を反映する() {
        let mut s = State::default();
        let index = s
            .project
            .members
            .iter()
            .position(|m| m.kind == "大梁" && m.story == Some(StoryId(1)))
            .unwrap();
        s.select([index], Selection::Replace);
        let mut f = Transfer {
            from: 1,
            to: BTreeSet::from([2, 3]),
            scoped: true,
            ..Default::default()
        };
        f.modes[1] = CopyMode::Link;
        let d = f.prepare(&s).unwrap();
        assert_eq!(s.project.model().story_links.len(), 0);
        s.project.commit(d.ops, "基準階").unwrap();
        let links = &s.project.model().story_links;
        assert_eq!(links.len(), 2);
        let (a, b, c) = (links[0].source, links[0].target, links[1].target);
        assert_eq!(f.link_rows(&s).len(), 2);
        for active in [false, true] {
            f.pick_link(&mut s, 0).unwrap();
            let draft = f.prepare(&s).unwrap();
            assert_eq!(f.details.iter().filter(|d| d.elem == Some(c)).count(), 0);
            s.project.commit(draft.ops, "個別・再連動").unwrap();
            assert_eq!(s.project.model().story_links[0].active, active);
            assert!(s.project.model().story_links[1].active);
        }
        let change = |p: &mut Project, id| {
            let mut list = p.model().elastic_members.clone();
            let mut e = p.model().elastic_member(id);
            e.rotations[0][2] = Some(EndCondition::Pinned);
            list.retain(|row| row.elem != id);
            list.push(e);
            p.commit(vec![Box::new(SetElasticMembers(list))], "回転条件")
                .unwrap();
        };
        change(&mut s.project, b);
        let path =
            std::env::temp_dir().join(format!("sepika-story-links-{}.ovika", std::process::id()));
        s.project.save(path.clone()).unwrap();
        let mut p = Project::open(path.clone()).unwrap();
        std::fs::remove_file(path).unwrap();
        assert_eq!(p.model().story_links, s.project.model().story_links);
        assert!(!p.model().story_links[0].active && p.model().story_links[1].active);
        change(&mut p, a);
        assert_eq!(
            p.model().elastic_member(c).rotations[0][2],
            Some(EndCondition::Pinned)
        );
        p.history(false).unwrap();
        assert_eq!(p.model().elastic_member(c).rotations[0][2], None);
        assert_eq!(
            p.model().elastic_member(b).rotations[0][2],
            Some(EndCondition::Pinned)
        );
    }

    #[test]
    fn filtered_stories_use_one_undo_entry_and_never_duplicate_member_loads() {
        let mut s = State::default();
        let i = s
            .project
            .members
            .iter()
            .position(|m| m.kind == "大梁" && m.story == Some(StoryId(1)))
            .unwrap();
        s.select([i], Selection::Replace);
        let elem = s.project.model().elements[s.project.members[i].element.unwrap()].id;
        let lc = s
            .project
            .model()
            .load_cases
            .iter()
            .find(|c| c.kind == LoadCaseKind::Live)
            .unwrap()
            .id;
        let input = ManualLoadInput::Member {
            elem,
            direction: MemberLoadDirection::Global([0., 0., -1.]),
            loading: MemberLoading::Fixed(MemberLoadKind::Point { a: 1100., p: 120. }),
        };
        s.project
            .commit(
                vec![Box::new(EditManualLoad {
                    lc,
                    target: LoadEditTarget::New,
                    name: "複製用".into(),
                    input,
                })],
                "荷重",
            )
            .unwrap();
        let mut f = Transfer {
            from: 1,
            to: BTreeSet::from([2, 3]),
            scoped: true,
            ..Default::default()
        };
        assert!(f.prepare(&s).is_err());
        f.modes[2] = CopyMode::Update;
        let d = f.prepare(&s).unwrap();
        assert_eq!(d.ops.len(), 1);
        let count = |s: &State| {
            s.project
                .model()
                .load_case(lc)
                .unwrap()
                .member
                .iter()
                .filter(|l| l.name == "複製用")
                .count()
        };
        assert_eq!(count(&s), 1);
        s.project.commit(d.ops, "階複製").unwrap();
        assert_eq!(count(&s), 3);
        assert!(f.prepare(&s).is_err());
        s.project.history(false).unwrap();
        assert_eq!(count(&s), 1);
        s.project.history(true).unwrap();
        assert_eq!(count(&s), 3);
    }

    #[test]
    fn node_coordinates_and_section_numbers_are_checked_before_history_changes() {
        let mut s = State::default();
        let i = girders(&s)[0];
        s.select([i], Selection::Replace);
        let mut f = Sheet::default();
        let before = revision(&s);
        f.reset(&s, Page::Sections, true);
        assert_eq!(f.rows.len(), 1);
        assert!(f.paste(&s, "#9999999").is_err());
        assert!(f.paste(&s, "未登録符号").is_err());
        f.reset(&s, Page::Nodes, true);
        assert_eq!(f.rows.len(), 2);
        let target = f.value(&s.project, 1, 0)
            + "\t"
            + &f.value(&s.project, 1, 1)
            + "\t"
            + &f.value(&s.project, 1, 2);
        assert!(f.paste(&s, &target).is_err());
        assert_eq!(revision(&s), before);
        assert!(f.changes.is_empty());
    }

    #[test]
    fn section_name_prefers_input_floor_before_preparation() {
        let mut model = sepika_app::geometry::frame_model(&FrameSpec::default()).unwrap();
        for n in &mut model.nodes {
            n.story = None;
        }
        let floor = model.stories[1].name.clone();
        let level = model.stories[1].sl_mm().unwrap();
        let id = model
            .elements
            .iter()
            .find(|e| {
                e.nodes
                    .iter()
                    .all(|n| model.nodes[n.index()].coord[2] == level)
            })
            .unwrap()
            .id;
        let common = model.sections[0].id;
        let mut local = model.sections[0].clone();
        local.floor = Some(floor);
        local.id = SectionId(model.sections.len() as u32);
        let name = local.name.clone();
        let target = local.id;
        model.sections[0].floor = None;
        model.sections.push(local);
        let stories = model.node_stories();
        assert_eq!(section(&model, id, &stories, &name).unwrap(), Some(target));
        model.sections.pop();
        assert_eq!(section(&model, id, &stories, &name).unwrap(), Some(common));
    }

    fn girders(s: &State) -> Vec<usize> {
        s.project
            .members
            .iter()
            .enumerate()
            .filter(|(_, m)| m.kind == "大梁")
            .map(|(i, _)| i)
            .take(3)
            .collect()
    }

    #[test]
    fn filtered_tile_changes_only_visible_cells_and_undo_is_atomic() {
        let mut s = State::default();
        let members = girders(&s);
        let ids: Vec<_> = members
            .iter()
            .map(|&i| s.project.model().elements[s.project.members[i].element.unwrap()].id)
            .collect();
        s.select([members[0], members[2]], Selection::Replace);
        let mut f = Sheet::default();
        f.reset(&s, Page::Factors, true);
        assert_eq!(f.rows.len(), 2);
        f.grid.click(CellRef { row: 0, col: 0 }, false);
        f.grid.click(CellRef { row: 1, col: 2 }, true);
        assert_eq!(
            f.tsv(&s.project).unwrap().replace('\r', ""),
            "1\t1\t1\n1\t1\t1"
        );
        let before = revision(&s);
        for text in ["2\n0", "3\n/=0", "4\nNaN", "2\n3\n4", "2\t2\t2\t2\t2\t2\t2"] {
            assert!(f.paste(&s, text).is_err(), "{text}");
            assert_eq!(revision(&s), before);
            assert!(f.changes.is_empty());
        }
        let d = f.paste(&s, "*=2\t\t1.25\r\n").unwrap();
        assert_eq!(f.changes.len(), 4);
        s.project.commit(d.ops, "表入力").unwrap();
        for i in [0, 2] {
            assert_eq!(
                s.project.model().elastic_member(ids[i]).factors,
                [2., 1., 1.25, 1., 1., 1.]
            );
        }
        assert_eq!(s.project.model().elastic_member(ids[1]).factors, [1.; 6]);
        assert!(f.paste(&s, "3").is_err());
        s.project.history(false).unwrap();
        for id in ids {
            assert_eq!(s.project.model().elastic_member(id).factors, [1.; 6]);
        }
    }

    #[test]
    fn physical_axis_pins_only_the_connected_end() {
        let mut s = State::default();
        let i = girders(&s)[0];
        s.select([i], Selection::Replace);
        let mut f = Sheet::default();
        f.reset(&s, Page::Ends, true);
        let Row::Member(id) = f.rows[0] else { panic!() };
        let m = s.project.model();
        let nodes = &m.elements[id.index()].nodes;
        let axis = s
            .project
            .axes
            .iter()
            .position(|a| {
                a.line.is_some()
                    && a.contains(m.nodes[nodes[1].index()].coord)
                    && !a.contains(m.nodes[nodes[0].index()].coord)
            })
            .unwrap();
        f.end = End::Axis(axis);
        f.grid.click(CellRef { row: 0, col: 2 }, false);
        let d = f.paste(&s, "pin").unwrap();
        s.project.commit(d.ops, "材端").unwrap();
        assert_eq!(
            s.project.model().elastic_member(id).rotations,
            [[None; 3], [None, None, Some(EndCondition::Pinned)]]
        );
    }
}
