//! 断面登録・規格選択・配筋の入力状態。変更の検査と履歴は物件の編集経路を使う。
use super::*;
use sepika_app::catalog::{self, CatalogShape};
mod shape;
#[cfg(any(windows, target_arch = "wasm32"))]
pub use shape::HOOPS;
pub use shape::Kind;
#[cfg(test)]
mod tests;

#[derive(Clone, Copy, PartialEq)]
pub enum Field {
    Mark,
    Search,
    Value(usize),
}
#[derive(Clone, Copy, PartialEq)]
pub enum Pick {
    Add,
    Change,
    Registered(SectionId),
    Use(FrameSectionUse),
    Floor(Option<usize>),
    Story(bool),
    Catalog(CatalogShape),
    Family(usize),
    Page(usize),
    Entry(usize),
    Shape(Kind),
    Focus(Field),
    Next(bool),
    Fill(&'static str),
    Bar(StandardRebar),
    Back,
}
pub const PAGE: usize = 7;
pub struct Form {
    pub revision: u64,
    pub source: Option<SectionId>,
    pub selected: Option<usize>,
    pub affected: Vec<usize>,
    pub locked_use: bool,
    pub usage: FrameSectionUse,
    pub floor: Option<usize>,
    pub story_only: bool,
    pub name: String,
    pub catalog: Option<CatalogShape>,
    pub family: usize,
    pub page: usize,
    pub query: String,
    pub entry: Option<usize>,
    pub kind: Kind,
    pub values: Vec<String>,
    pub focus: Field,
    pub replace: bool,
    pub preview: Option<Section>,
}
impl Draft {
    pub(super) fn mark_section_targets(
        &mut self,
        p: &Project,
        source: SectionId,
        story: Option<&StorySectionEdit>,
    ) -> Result<Vec<usize>> {
        let mut affected = Vec::new();
        for (i, m) in p.members.iter().enumerate() {
            let included = match story {
                Some(plan) => {
                    matches!(m.support,Some(SupportMemberId::Primary(e)) if plan.members.contains(&e))
                }
                None => m.sections.contains(&Some(source)),
            };
            if included {
                affected.push(i);
                self.lines.push(m.actual.clone());
            }
        }
        ensure!(
            story.is_none_or(|plan| affected.len() == plan.members.len()),
            "変更対象の全てを図面で確認できません"
        );
        Ok(affected)
    }

    pub(super) fn preview_section(&mut self, p: &Project, id: SectionId) -> Result<Section> {
        let preview = p
            .session
            .preview_section_edits(std::mem::take(&mut self.ops))
            .map_err(anyhow::Error::msg)?;
        self.ops = preview.ops;
        preview
            .model
            .section(id)
            .cloned()
            .ok_or_else(|| anyhow!("断面を登録できません。形状と用途を確認してください"))
    }
}

impl Form {
    pub fn new(s: &State, usage: Option<FrameSectionUse>) -> Self {
        let usage_type = usage.unwrap_or(FrameSectionUse::Girder);
        let kind = if usage_type == FrameSectionUse::Slab {
            Kind::Slab
        } else {
            Kind::H
        };
        Self {
            revision: batch::revision(s),
            source: None,
            selected: None,
            affected: vec![],
            locked_use: usage.is_some(),
            usage: usage_type,
            floor: None,
            story_only: false,
            name: if usage_type == FrameSectionUse::Brace {
                s.brace_marks.next(s)
            } else {
                String::new()
            },
            catalog: if kind == Kind::Slab {
                None
            } else {
                Some(CatalogShape::H)
            },
            family: 0,
            page: 0,
            entry: None,
            query: String::new(),
            kind,
            values: kind.blank(),
            focus: Field::Mark,
            replace: true,
            preview: None,
        }
    }
    pub fn change(s: &State) -> Result<Self> {
        let i = s
            .selected
            .filter(|_| s.selection.len() == 1)
            .ok_or_else(|| anyhow!("部材を一つ選んでください"))?;
        let sec = s
            .project
            .section(&s.project.members[i], 1)
            .ok_or_else(|| anyhow!("先に断面を割り当ててください"))?;
        let mut f = Self::registered(s, sec)?;
        f.selected = Some(i);
        f.story_only = story_resize_member(s).is_some();
        Ok(f)
    }
    fn registered(s: &State, sec: &Section) -> Result<Self> {
        let (kind, values) = Kind::from_shape(
            sec.shape
                .as_ref()
                .ok_or_else(|| anyhow!("形状が未登録です"))?,
        )?;
        let mut f = Self::new(s, Some(sec.registered_use().map_err(anyhow::Error::msg)?));
        f.name.clone_from(&sec.name);
        f.source = Some(sec.id);
        f.catalog = None;
        f.kind = kind;
        f.values = values;
        f.focus = Field::Value(0);
        Ok(f)
    }
    pub fn check(&self, s: &State) -> Result<()> {
        ensure!(
            self.revision == batch::revision(s)
                && self
                    .selected
                    .is_none_or(|i| s.selected == Some(i) && s.selection.len() == 1),
            "対象が変わりました。断面編集を開き直してください"
        );
        Ok(())
    }
    pub fn field(&self, f: Field) -> &str {
        match f {
            Field::Search => &self.query,
            Field::Mark => &self.name,
            Field::Value(i) => &self.values[i],
        }
    }
    pub fn sync(&mut self, input: &str) {
        match self.focus {
            Field::Mark => self.name = input.trim().into(),
            Field::Search => {
                if self.query != input {
                    self.query = input.into();
                    self.page = 0;
                    self.entry = None;
                }
            }
            Field::Value(i) => self.values[i] = input.trim().into(),
        }
    }
    pub fn pick(&mut self, s: &State, p: Pick, input: &mut String) -> Result<()> {
        self.check(s)?;
        self.sync(input);
        self.preview = None;
        match p {
            Pick::Registered(id) if !self.locked_use => {
                let sec = s
                    .project
                    .model()
                    .section(id)
                    .ok_or_else(|| anyhow!("断面を選び直してください"))?;
                *self = Self::registered(s, sec)?;
            }
            Pick::Use(u) if !self.locked_use => {
                ensure!(u != FrameSectionUse::Wall, "壁は壁入力で設定してください");
                self.usage = u;
                if !Kind::choices(u).contains(&self.kind) {
                    self.kind = Kind::choices(u)[0];
                    self.values = self.kind.blank();
                    self.catalog = None;
                    self.focus = Field::Mark;
                }
            }
            Pick::Floor(i) if self.source.is_none() => self.floor = i,
            Pick::Story(b) if self.source.is_some() => self.story_only = b,
            Pick::Catalog(shape) => {
                self.catalog = Some(shape);
                self.family = 0;
                self.query.clear();
                self.entry = None;
                self.page = 0;
                self.focus = Field::Search;
            }
            Pick::Family(i) => {
                self.family = i;
                self.page = 0;
                self.entry = None;
                self.focus = Field::Search;
            }
            Pick::Page(i) => self.page = i,
            Pick::Entry(i) => {
                self.entry = Some(i);
                if self.source.is_none() && self.name.is_empty() {
                    self.focus = Field::Mark;
                }
            }
            Pick::Shape(k) => {
                ensure!(
                    Kind::choices(self.usage).contains(&k),
                    "断面用途を確認してください"
                );
                self.catalog = None;
                if self.kind != k {
                    self.kind = k;
                    self.values = self
                        .source
                        .and_then(|id| s.project.model().section(id)?.shape.as_ref())
                        .and_then(|sh| Kind::from_shape(sh).ok())
                        .filter(|(kind, _)| *kind == k)
                        .map_or_else(|| k.blank(), |(_, v)| v);
                }
                self.focus = Field::Value(0);
            }
            Pick::Focus(f) => self.focus = f,
            Pick::Next(back) => {
                let mut fields = Vec::new();
                if self.source.is_none() {
                    fields.push(Field::Mark);
                }
                if self.catalog.is_some() {
                    fields.push(Field::Search);
                } else {
                    fields.extend((0..self.values.len()).map(Field::Value));
                }
                let at = fields
                    .iter()
                    .position(|&field| field == self.focus)
                    .unwrap_or(0);
                let step = if back { fields.len() - 1 } else { 1 };
                self.focus = fields[(at + step) % fields.len()];
            }
            Pick::Fill(value) => self.sync(value),
            Pick::Bar(size) => self.sync(&size.to_string()),
            _ => bail!("操作を選び直してください"),
        }
        *input = self.field(self.focus).into();
        self.replace = true;
        Ok(())
    }
    pub fn family_name(&self) -> Result<&'static str> {
        let shape = self
            .catalog
            .ok_or_else(|| anyhow!("形状を選んでください"))?;
        catalog::families(shape)
            .get(self.family)
            .copied()
            .ok_or_else(|| anyhow!("系列を選んでください"))
    }
    pub fn matches(&self, query: &str) -> Vec<(usize, &'static str)> {
        let (Some(shape), Ok(family)) = (self.catalog, self.family_name()) else {
            return vec![];
        };
        let words = query.to_lowercase().replace(['×', '＊', '*'], "x");
        catalog::entries_in(shape, family)
            .into_iter()
            .enumerate()
            .filter_map(|(i, e)| {
                let name = e.name.to_lowercase();
                words
                    .split_whitespace()
                    .all(|w| name.contains(w))
                    .then_some((i, e.name.as_str()))
            })
            .collect()
    }
    pub fn catalog_section(&self, id: SectionId) -> Result<Section> {
        let family = self.family_name()?;
        let e = self
            .entry
            .and_then(|i| catalog::entries_in(self.catalog?, family).get(i).copied())
            .ok_or_else(|| anyhow!("規格寸法を選んでください"))?;
        Ok(catalog::to_section(e, id))
    }
    pub fn prepare(&mut self, s: &State, input: &str) -> Result<Draft> {
        self.check(s)?;
        self.sync(input);
        let m = s.project.model();
        let mut d = Draft::default();
        let next = SectionId(m.sections.len() as u32);
        let id;
        let mut label = String::new();
        self.affected.clear();
        if let Some(src) = self.source {
            let old = m
                .section(src)
                .ok_or_else(|| anyhow!("断面を選び直してください"))?;
            let mut target = src;
            if self.story_only {
                let member =
                    story_resize_member(s).ok_or_else(|| anyhow!("所属階を確認してください"))?;
                let plan = StorySectionEdit::separate(m, member).map_err(anyhow::Error::msg)?;
                target = plan.target;
                self.affected = d.mark_section_targets(&s.project, src, Some(&plan))?;
                label = format!("{} のみ", plan.floor);
                if plan.created {
                    d.ops.push(Box::new(plan.command));
                }
            } else {
                self.affected = d.mark_section_targets(&s.project, src, None)?;
                label.push_str("共有先すべて");
            }
            id = target;
            if let Some(i) = self.selected {
                d.select.push(s.project.members[i].key.clone());
            }
            label.push_str(&format!(
                "　{}件　{}",
                d.lines.len(),
                old.shape.as_ref().unwrap().dimension_label()
            ));
            if self.catalog.is_some() {
                let section = self.catalog_section(id)?;
                label.push_str(&format!(" → {}　表値", section.name));
                d.ops.push(Box::new(EditCatalogSection { section }));
            } else {
                let new_shape = self.kind.parse(&self.values)?;
                ensure!(
                    old.shape
                        .as_ref()
                        .is_some_and(|sh| sh.is_steel() == new_shape.is_steel()),
                    "構造種別を確認してください"
                );
                ensure!(old.shape.as_ref() != Some(&new_shape), "変更がありません");
                d.ops.push(Box::new(EditSectionShape {
                    section: id,
                    new_shape,
                    frame_use: old.frame_use,
                }));
            }
        } else {
            id = next;
            ensure!(!self.name.trim().is_empty(), "符号を入力してください");
            let floor = self
                .floor
                .map(|i| {
                    m.stories
                        .get(i)
                        .map(|l| l.name.clone())
                        .ok_or_else(|| anyhow!("登録階を選び直してください"))
                })
                .transpose()?;
            ensure!(
                !section_key_taken(&m.sections, (&self.name, floor.as_deref()), None),
                "同じ符号と階が登録されています"
            );
            ensure!(
                self.usage != FrameSectionUse::Wall,
                "壁は壁入力で設定してください"
            );
            if self.catalog.is_some() {
                ensure!(
                    self.usage != FrameSectionUse::Slab,
                    "床板に鋼材は指定できません"
                );
                let mut section = self.catalog_section(id)?;
                label = format!("{}　表値", section.name);
                section.frame_use = Some(self.usage);
                section.floor = floor;
                section.name.clone_from(&self.name);
                d.ops.push(Box::new(AddCatalogSection { section }));
            } else {
                let shape = self.kind.parse(&self.values)?;
                d.ops.push(Box::new(AddSectionShape {
                    new_id: id,
                    shape,
                    frame_use: Some(self.usage),
                    floor,
                    name: self.name.clone(),
                }));
            }
        }
        let section = d.preview_section(&s.project, id)?;
        if let Some(src) = self.source {
            let old = m.section(src).unwrap();
            if old.panel_thickness.is_some() && section.panel_thickness.is_none() {
                label.push_str("　仕口パネル板厚の直接指定を解除");
            }
            ensure!(
                old.shape != section.shape
                    || old.property_basis != section.property_basis
                    || old.area != section.area
                    || old.iy != section.iy
                    || old.iz != section.iz
                    || old.j != section.j
                    || old.as_y != section.as_y
                    || old.as_z != section.as_z,
                "断面性能と形状に変更がありません"
            );
        }
        d.text = format!(
            "{}　{}　{}",
            self.usage.label(),
            section.display_name(),
            label
        );
        self.preview = Some(section);
        Ok(d)
    }
}
