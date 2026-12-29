use super::*;
use SectionMaterialRole as Role;
use sepika_app::units::{to_display::mass_density_t_per_m3, to_internal::mass_density_g_per_cm3};

#[derive(Clone, Copy, Default, PartialEq)]
pub enum Page {
    #[default]
    Sections,
    Rules,
    Library,
}
#[derive(Clone, Copy, Default, PartialEq)]
pub enum Choice {
    #[default]
    None,
    Follow,
    Assign(MaterialId),
    Clear,
    Diameter(StandardRebar),
    Separate,
    Preset(usize),
    User(usize),
    Custom,
    ApprovedRebar(MaterialId),
}
#[derive(Clone, Copy, PartialEq)]
pub enum Pick {
    Page(Page),
    Section(SectionId),
    Category(MaterialCategory),
    Role(Role),
    Usage(Option<FrameSectionUse>),
    Size(Option<StandardRebar>),
    Floor(Option<usize>),
    Choose(Choice),
    Save(MaterialId),
}
#[derive(Clone)]
pub struct Form {
    pub page: Page,
    pub section: Option<SectionId>,
    pub category: MaterialCategory,
    pub role: Role,
    pub usage: Option<FrameSectionUse>,
    pub size: Option<StandardRebar>,
    pub floors: Vec<usize>,
    pub choice: Choice,
    pub users: Vec<Material>,
    pub library_error: Option<String>,
}
impl Default for Form {
    fn default() -> Self {
        Self {
            page: Page::Sections,
            section: None,
            category: MaterialCategory::Steel,
            role: Role::Main,
            usage: None,
            size: None,
            floors: vec![],
            choice: Choice::None,
            users: vec![],
            library_error: None,
        }
    }
}
impl Form {
    pub fn begin(s: &State) -> Self {
        let mut f = Self::default();
        let m = s.project.model();
        if let Some(sec) = s
            .selected
            .and_then(|i| s.project.section(&s.project.members[i], 1))
            .or_else(|| m.sections.first())
        {
            f.select(m, sec);
        }
        f
    }
    fn select(&mut self, m: &Model, sec: &Section) {
        self.section = Some(sec.id);
        self.size = None;
        self.role = Role::Main;
        self.category = sec
            .material
            .and_then(|id| m.materials.get(id.index()))
            .map(|v| v.category)
            .unwrap_or_else(|| {
                if Role::Main.accepts(sec, MaterialCategory::Steel) {
                    MaterialCategory::Steel
                } else {
                    MaterialCategory::Concrete
                }
            });
    }
    pub fn pick(&mut self, m: &Model, p: Pick) -> Result<String> {
        self.choice = Choice::None;
        match p {
            Pick::Page(page) => {
                self.page = page;
                if page == Page::Library {
                    self.users.clear();
                    self.library_error = match sepika_app::app::App::user_materials() {
                        Ok(v) => {
                            self.users = v;
                            None
                        }
                        Err(e) => Some(e.to_string()),
                    };
                }
                if page == Page::Sections
                    && let Some(sec) = self.section.and_then(|id| m.section(id))
                {
                    self.select(m, sec);
                }
            }
            Pick::Section(id) => {
                self.select(m, m.section(id).ok_or_else(|| anyhow!("断面がありません"))?)
            }
            Pick::Category(c) => {
                self.category = c;
                self.role = if c == MaterialCategory::Rebar {
                    Role::Rebar
                } else {
                    Role::Main
                };
                self.size = None;
            }
            Pick::Role(r) => {
                if r == Role::Main {
                    if let Some(sec) = self.section.and_then(|id| m.section(id)) {
                        self.select(m, sec);
                    }
                } else {
                    self.category = MaterialCategory::Rebar;
                    self.role = r;
                }
            }
            Pick::Usage(u) => self.usage = u,
            Pick::Size(d) => self.size = d,
            Pick::Floor(None) => self.floors.clear(),
            Pick::Floor(Some(i)) => {
                if self.floors.contains(&i) {
                    self.floors.retain(|&j| j != i);
                } else {
                    self.floors.push(i);
                }
            }
            Pick::Choose(c) => self.choice = c,
            Pick::Save(id) => {
                let v = m
                    .materials
                    .get(id.index())
                    .ok_or_else(|| anyhow!("物件材料がありません"))?;
                self.users = sepika_app::app::App::save_user_material(v)?;
                return Ok(format!("{} をユーザー標準に保存しました", v.name));
            }
        }
        Ok("材料の入力条件を変更しました".into())
    }
}

pub fn standard(p: &MaterialPreset, id: MaterialId) -> Material {
    Material {
        id,
        name: p.name.into(),
        category: p.category,
        young: p.young,
        poisson: p.poisson,
        density: p.density,
        shear: None,
        fc: p.fc,
        fy: p.fy,
        concrete_class: Default::default(),
        approved_rebar: Default::default(),
        strength_factor: None,
    }
}
pub fn summary(v: &Material) -> String {
    let strength =
        v.fc.map(|x| format!("Fc {x}"))
            .or_else(|| v.fy.map(|x| format!("fy {x}")))
            .unwrap_or_default();
    let mut text = format!(
        "{}　{strength}\nE {:.1}　G {:.1} N/mm²\nν {}　ρ {:.4} t/m³",
        v.name,
        v.young,
        v.shear_modulus(),
        v.poisson,
        mass_density_t_per_m3(v.density)
    );
    if v.supports_approved_rebar_input() {
        let value = |v: Option<f64>| v.map_or_else(|| "未指定".into(), |x| x.to_string());
        text.push_str(&format!(
            "\n長期用F {}　短期用F {} N/mm²\n{}\n{}",
            value(v.approved_rebar.long_term_n_mm2),
            value(v.approved_rebar.short_term_n_mm2),
            sepika_app::check_view::approved_rebar_limits(v),
            sepika_app::check_view::APPROVED_REBAR_WARNING,
        ));
    }
    text
}
fn approved_strengths(values: &[&str]) -> Result<[Option<f64>; 2]> {
    let [long, short] = values else {
        bail!("長期用F,短期用F の順で入力してください。空欄は未指定です")
    };
    let parse = |v: &str| (!v.is_empty()).then(|| v.parse::<f64>()).transpose();
    Ok([parse(long)?, parse(short)?])
}
fn custom(category: MaterialCategory, input: &str) -> Result<Material> {
    let values = input.split([',', '、']).map(str::trim).collect::<Vec<_>>();
    let [name, e, nu, rho, strength, rest @ ..] = values.as_slice() else {
        bail!("材料名,E,ν,ρ,強度 の順で入力してください")
    };
    let concrete = category == MaterialCategory::Concrete;
    let strength = strength.parse::<f64>()?;
    ensure!(
        !material_presets().iter().any(|p| p.name == *name),
        "登録済みの標準名は SEPIKA 標準から選んでください"
    );
    let mut material = Material {
        id: MaterialId(0),
        name: name.to_string(),
        category,
        young: e.parse()?,
        poisson: nu.parse()?,
        density: mass_density_g_per_cm3(rho.parse()?),
        shear: None,
        fc: concrete.then_some(strength),
        fy: (!concrete).then_some(strength),
        concrete_class: Default::default(),
        approved_rebar: Default::default(),
        strength_factor: None,
    };
    if !rest.is_empty() {
        ensure!(
            material.supports_approved_rebar_input(),
            "指定書の基準強度を入力できない材種です"
        );
        [
            material.approved_rebar.long_term_n_mm2,
            material.approved_rebar.short_term_n_mm2,
        ] = approved_strengths(rest)?;
    }
    Ok(material)
}
pub fn name(m: &Model, id: Option<MaterialId>) -> &str {
    id.and_then(|id| m.materials.get(id.index()))
        .map_or("未設定", |v| v.name.as_str())
}
pub fn source(m: &Model, sec: &Section, role: Role) -> &'static str {
    if m.material_plan.link(sec.id, role).is_some() {
        "標準"
    } else if role.assigned(sec).is_some() {
        "個別"
    } else {
        "未設定"
    }
}
fn rule_edit(m: &Model, f: &Form) -> Result<(Edit, String)> {
    let mut plan = m.material_plan.clone();
    let value = match f.choice {
        Choice::Assign(id) => Some(id),
        Choice::Clear => None,
        _ => bail!("標準の材料または解除を選んでください"),
    };
    let mut floors = vec![];
    for &i in &f.floors {
        let floor = &m
            .stories
            .get(i)
            .ok_or_else(|| anyhow!("階がありません"))?
            .name;
        ensure!(
            m.stories.iter().filter(|s| s.name == *floor).count() == 1,
            "階名が重複しています"
        );
        floors.push(Some(floor.clone()));
    }
    if floors.is_empty() {
        floors.push(None);
    }
    let mut rows = vec![];
    for floor in floors {
        let scope = MaterialScope {
            floor,
            category: f.category,
            role: f.role,
            usage: f.usage,
            size: f.size.map(RebarSize::Standard),
        };
        let old = plan
            .rules
            .iter()
            .find(|r| r.scope == scope)
            .map(|r| r.material);
        if old == value {
            continue;
        }
        rows.push(format!(
            "{}　{} → {}",
            scope.floor.as_deref().unwrap_or("建物"),
            old.map_or("指定なし", |id| name(m, Some(id))),
            value.map_or("解除", |id| name(m, Some(id)))
        ));
        plan.rules.retain(|r| r.scope != scope);
        if let Some(material) = value {
            plan.rules.push(MaterialRule { scope, material });
        }
    }
    ensure!(!rows.is_empty(), "標準に変更がありません");
    Ok((Box::new(SetMaterialPlan(plan)), rows.join("\n")))
}
fn diameter(sec: &Section, role: Role, d: StandardRebar) -> Result<Edit> {
    let mut shape = sec
        .shape
        .clone()
        .ok_or_else(|| anyhow!("配筋のある断面を選んでください"))?;
    let main = role == Role::Rebar;
    ensure!(
        role.size(sec).is_some(),
        "主筋またはせん断補強筋を選んでください"
    );
    let size = RebarSize::Standard(d);
    match &mut shape {
        SectionShape::RcBeamRect { rebar, .. } => {
            if main {
                rebar.main_dia = size
            } else {
                rebar.stirrup.dia = size
            }
        }
        SectionShape::RcColumnRect { rebar, .. } => {
            if main {
                rebar.main_dia = size
            } else {
                rebar.hoop.dia = size
            }
        }
        SectionShape::RcColumnCircle { rebar, .. } => {
            if main {
                rebar.main_dia = size
            } else {
                rebar.hoop.dia = size
            }
        }
        SectionShape::RcWall { bars, .. } => {
            if main {
                bars.vertical.dia = d
            } else {
                bars.horizontal.dia = d
            }
        }
        _ => bail!("鉄筋径を変更できない断面です"),
    }
    Ok(Box::new(EditSectionShape {
        section: sec.id,
        new_shape: shape,
        frame_use: sec.frame_use,
    }))
}
fn section_edit(s: &State, f: &Form) -> Result<(Edit, String)> {
    let m = s.project.model();
    let sec = f
        .section
        .and_then(|id| m.section(id))
        .ok_or_else(|| anyhow!("断面を選んでください"))?;
    let role = f.role;
    let mut text = format!("{}　{}", sec.display_name(), role.label());
    let op: Edit = match f.choice {
        Choice::Follow => {
            let mut plan = m.material_plan.clone();
            plan.links.retain(|l| l.section != sec.id || l.role != role);
            plan.links.push(MaterialLink {
                section: sec.id,
                role,
                category: f.category,
            });
            text.push_str("　標準に従う");
            Box::new(SetMaterialPlan(plan))
        }
        Choice::Assign(_) | Choice::Clear => {
            let material = if let Choice::Assign(id) = f.choice {
                ensure!(
                    m.materials
                        .get(id.index())
                        .is_some_and(|v| role.accepts(sec, v.category)),
                    "材料区分が異なります"
                );
                Some(id)
            } else {
                None
            };
            text.push_str(&format!("　個別指定を変更 → {}", name(m, material)));
            Box::new(SetSectionMaterial {
                section: sec.id,
                role,
                material,
            })
        }
        Choice::Diameter(d) => {
            text.push_str(&format!(
                "　{} → {d}",
                role.size(sec).ok_or_else(|| anyhow!("径がありません"))?
            ));
            diameter(sec, role, d)?
        }
        Choice::Separate => {
            let member = story_resize_member(s)
                .ok_or_else(|| anyhow!("図で柱・大梁・ブレースを選んでください"))?;
            ensure!(
                m.element(member).and_then(|e| e.section) == Some(sec.id),
                "選択部材の中央断面を指定してください"
            );
            let plan = StorySectionEdit::separate(m, member).map_err(anyhow::Error::msg)?;
            ensure!(plan.created, "既に階別断面です");
            text = format!(
                "{} の {}　{} 本を階別断面に変更",
                plan.floor,
                sec.name,
                plan.members.len()
            );
            Box::new(plan.command)
        }
        _ => bail!("標準に従う、個別の材料、未設定のいずれかを選んでください"),
    };
    Ok((op, text))
}
pub fn edit(s: &State, f: &Form, input: &str) -> Result<Draft> {
    let m = s.project.model();
    let (op, mut text) = match f.page {
        Page::Library => {
            let material = match f.choice {
                Choice::Preset(i) => standard(
                    material_presets()
                        .get(i)
                        .ok_or_else(|| anyhow!("標準材料を選んでください"))?,
                    MaterialId(0),
                ),
                Choice::User(i) => f
                    .users
                    .get(i)
                    .ok_or_else(|| anyhow!("ユーザー標準を選んでください"))?
                    .clone(),
                Choice::Custom => custom(f.category, input)?,
                Choice::ApprovedRebar(id) => {
                    let values = input.split([',', '、']).map(str::trim).collect::<Vec<_>>();
                    let [long, short] = approved_strengths(&values)?;
                    let mut draft = Draft::default();
                    for (field, value) in [
                        (MaterialField::LongTermF, long),
                        (MaterialField::ShortTermF, short),
                    ] {
                        draft
                            .ops
                            .push(Box::new(SetMaterialField { id, field, value }));
                    }
                    let preview = draft.preview(&s.project)?;
                    draft.text = summary(&preview.materials[id.index()]);
                    return Ok(draft);
                }
                _ => bail!("物件に登録する材料を選んでください"),
            };
            let text = format!("物件に登録　{}", summary(&material));
            let mut draft = Draft {
                ops: vec![Box::new(ImportMaterial(material))],
                text,
                ..Default::default()
            };
            draft.preview(&s.project)?;
            return Ok(draft);
        }
        Page::Rules => rule_edit(m, f)?,
        Page::Sections => section_edit(s, f)?,
    };
    let sepika_app::app::EditPreview {
        model: preview,
        ops,
    } = s
        .project
        .session
        .preview_edits_preserving_assignments(vec![op])
        .map_err(anyhow::Error::msg)?;
    ensure!(
        m.sections != preview.sections || m.material_plan != preview.material_plan,
        "材料・指定方法に変更がありません"
    );
    let mut changed = std::collections::HashSet::new();
    for sec in &preview.sections {
        let old = m
            .section(sec.id)
            .or_else(|| f.section.and_then(|id| m.section(id)));
        let Some(old) = old else { continue };
        if old == sec && f.section != Some(sec.id) {
            continue;
        }
        for role in Role::ALL {
            let before = role.assigned(old);
            let after = role.assigned(sec);
            if before != after || source(m, old, role) != source(&preview, sec, role) {
                text.push_str(&format!(
                    "\n{} {}　{}（{}）→ {}（{}）",
                    sec.display_name(),
                    role.label(),
                    name(m, before),
                    source(m, old, role),
                    name(m, after),
                    source(&preview, sec, role)
                ));
                changed.insert(sec.id);
            }
        }
        if old != sec {
            changed.insert(sec.id);
        }
    }
    if f.page == Page::Rules && changed.is_empty() {
        text.push_str("\n採用値の変更なし");
    }
    let lines = s
        .project
        .members
        .iter()
        .filter(|member| {
            if f.choice == Choice::Separate {
                return member
                    .element
                    .and_then(|i| preview.element(ElemId(i as u32)))
                    .and_then(|e| e.section)
                    .is_some_and(|id| changed.contains(&id));
            }
            member
                .sections
                .iter()
                .flatten()
                .any(|id| changed.contains(id))
        })
        .map(|m| m.actual.clone())
        .collect();
    Ok(Draft {
        ops,
        text,
        lines,
        ..Default::default()
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    fn apply(s: &mut State, f: &Form, c: Choice) -> String {
        let form = Form {
            choice: c,
            ..f.clone()
        };
        let d = edit(s, &form, "").unwrap();
        if c == Choice::Separate {
            assert_eq!(d.lines.len(), 17);
        }
        s.project.commit(d.ops, "材料").unwrap();
        d.text
    }
    fn id(s: &State, n: &str) -> MaterialId {
        s.project
            .model()
            .materials
            .iter()
            .find(|v| v.name == n)
            .unwrap()
            .id
    }
    #[test]
    fn 三階の同符号だけを階別標準で変更して再読込後も検定できる() {
        let mut s = State::default();
        let i = s
            .project
            .members
            .iter()
            .position(|m| m.kind == "大梁" && s.project.story(m) == "3階")
            .unwrap();
        s.select([i], crate::state::Selection::Replace);
        let member = story_resize_member(&s).unwrap();
        let mut f = Form::begin(&s);
        let original = f.section.unwrap();
        let sn490 = id(&s, "SN490");
        let sn400 = id(&s, "SN400");
        f.page = Page::Rules;
        apply(&mut s, &f, Choice::Assign(sn490));
        f.floors = vec![2, 3];
        f.usage = Some(FrameSectionUse::Girder);
        apply(&mut s, &f, Choice::Assign(sn400));
        assert_eq!(s.project.model().material_plan.rules.len(), 3);
        f.page = Page::Sections;
        apply(&mut s, &f, Choice::Follow);
        let text = apply(&mut s, &f, Choice::Separate);
        assert!(
            text.contains("17 本") && text.contains("SN490") && text.contains("SN400"),
            "{text}"
        );
        let m = s.project.model();
        assert_eq!(m.section(original).unwrap().material, Some(sn490));
        let third = m.element_section(m.element(member).unwrap()).unwrap();
        assert_eq!(third.floor.as_deref(), Some("3階"));
        assert_eq!(third.material, Some(sn400));
        let target = third.id;
        s.project.history(false).unwrap();
        assert!(s.project.model().section(target).is_none());
        assert_eq!(s.project.model().material_plan.links.len(), 1);
        s.project.history(true).unwrap();
        let path =
            std::env::temp_dir().join(format!("sepika-materials-{}.ovika", std::process::id()));
        s.project.save(path.clone()).unwrap();
        let p = Project::open(path.clone()).unwrap();
        std::fs::remove_file(path).unwrap();
        assert_eq!(p.model().material_plan, s.project.model().material_plan);
        assert_eq!(
            p.model()
                .element_material(p.model().element(member).unwrap())
                .unwrap()
                .name,
            "SN400"
        );
        let v = p.session.ratio_preview_task()().unwrap();
        assert!(v.long.members.contains_key(&member) && v.short.members.contains_key(&member));
        f.section = Some(target);
        apply(&mut s, &f, Choice::Assign(sn400));
        f.page = Page::Rules;
        apply(&mut s, &f, Choice::Assign(sn490));
        assert_eq!(
            s.project.model().section(target).unwrap().material,
            Some(sn400)
        );
        s.project.history(false).unwrap();
        s.project.history(false).unwrap();
        assert_eq!(s.project.model().material_plan.links.len(), 2);
    }

    #[test]
    fn 階複製先では参照を引き直し競合や保存済み採用値の矛盾を拒否する() {
        let mut s = State::default();
        let i = s
            .project
            .members
            .iter()
            .position(|m| m.kind == "大梁" && s.project.story(m) == "3階")
            .unwrap();
        s.select([i], crate::state::Selection::Replace);
        let mut f = Form::begin(&s);
        let sn490 = id(&s, "SN490");
        let sn400 = id(&s, "SN400");
        apply(&mut s, &f, Choice::Separate);
        f.section = s.project.model().sections.last().map(|sec| sec.id);
        f.page = Page::Rules;
        apply(&mut s, &f, Choice::Assign(sn490));
        f.floors = vec![3];
        apply(&mut s, &f, Choice::Assign(sn400));
        f.page = Page::Sections;
        apply(&mut s, &f, Choice::Follow);
        let m = s.project.model();
        let op = CopyStory {
            from: m.stories[2].id,
            to: vec![m.stories[3].id],
            targets: CopyTargets {
                sections: true,
                ..Default::default()
            },
            overwrite: true,
        };
        let mut missing = m.clone();
        missing.material_plan.rules[0].scope.floor = Some("3階".into());
        missing.material_plan.rules.pop();
        missing.material_plan.validate(&missing).unwrap();
        assert!(
            op.preview(&missing)
                .rejection
                .unwrap()
                .contains("該当する標準がありません")
        );
        let mut copied = m.clone();
        let inv = op.apply(&mut copied);
        assert_eq!(inv.rejection(), None);
        let target = copied
            .sections
            .iter()
            .find(|s| s.name == "G1" && s.floor.as_deref() == Some("R階"))
            .unwrap()
            .id;
        assert_eq!(copied.sections[target.index()].material, Some(sn400));
        assert_eq!(copied.material_plan.links.len(), 2);
        let mut conflict = copied.material_plan.clone();
        conflict.rules.push(MaterialRule {
            material: sn490,
            scope: MaterialScope {
                usage: Some(FrameSectionUse::Girder),
                ..conflict.rules[0].scope.clone()
            },
        });
        let rejected = SetMaterialPlan(conflict).apply(&mut copied);
        assert!(rejected.rejection().unwrap().contains("競合"));
        assert_eq!(copied.material_plan.rules.len(), 2);
        copied.sections[target.index()].material = Some(sn490);
        assert!(
            copied
                .validate_for_project_load()
                .unwrap_err()
                .to_string()
                .contains("標準と一致")
        );
    }

    #[test]
    fn 壁縦筋の径変更で鋼種の変更を予告し横筋を保持する() {
        let mut s = State::default();
        let preset = material_presets()
            .iter()
            .position(|v| v.name == "SD345")
            .unwrap();
        let mut f = Form {
            page: Page::Library,
            category: MaterialCategory::Rebar,
            role: Role::Rebar,
            section: Some(SectionId(6)),
            ..Default::default()
        };
        apply(&mut s, &f, Choice::Preset(preset));
        let a = id(&s, "SD295");
        let b = id(&s, "SD345");
        f.page = Page::Rules;
        apply(&mut s, &f, Choice::Assign(a));
        f.size = Some(StandardRebar::D13);
        apply(&mut s, &f, Choice::Assign(b));
        f.page = Page::Sections;
        apply(&mut s, &f, Choice::Follow);
        let text = apply(&mut s, &f, Choice::Diameter(StandardRebar::D13));
        assert!(
            text.contains("D10 → D13") && text.contains("SD295") && text.contains("SD345"),
            "{text}"
        );
        let sec = &s.project.model().sections[6];
        assert_eq!(
            (sec.rebar_material, sec.shear_rebar_material),
            (Some(b), Some(a))
        );
        s.project.history(false).unwrap();
        assert_eq!(s.project.model().sections[6].rebar_material, Some(a));
        f.page = Page::Rules;
        f.size = None;
        f.choice = Choice::Clear;
        assert!(edit(&s, &f, "").is_err());
        f.page = Page::Sections;
        apply(&mut s, &f, Choice::Clear);
        assert_eq!(s.project.model().sections[6].rebar_material, None);
        assert!(s.project.model().material_plan.links.is_empty());
    }

    #[test]
    fn 認定主筋の登録と指定値変更で許容値と警告を確認する() {
        let mut s = State::default();
        let mut f = Form {
            page: Page::Library,
            category: MaterialCategory::Rebar,
            choice: Choice::Custom,
            ..Default::default()
        };
        for invalid in [
            "USD685A,205000,0.3,7.85,685,0,590",
            "USD685A,205000,0.3,7.85,685,292.5,NaN",
            "SD490,205000,0.3,7.85,490,292.5,590",
        ] {
            assert!(edit(&s, &f, invalid).is_err(), "{invalid}");
        }
        let draft = edit(&s, &f, "USD685A,205000,0.3,7.85,685,292.5,").unwrap();
        assert!(
            draft.text.contains("警告")
                && draft.text.contains("長期 195 N/mm²")
                && draft.text.contains("短期 未算定")
        );
        s.project.commit(draft.ops, "材料").unwrap();
        let id = id(&s, "USD685A");
        f.choice = Choice::ApprovedRebar(id);
        let draft = edit(&s, &f, ",590").unwrap();
        assert!(draft.text.contains("長期 未算定") && draft.text.contains("短期 590 N/mm²"));
        s.project.commit(draft.ops, "指定書の基準強度").unwrap();
        let m = &s.project.model().materials[id.index()];
        assert_eq!(m.fy, Some(685.0));
        assert_eq!(m.approved_rebar.long_term_n_mm2, None);
        assert_eq!(m.approved_rebar.short_term_n_mm2, Some(590.0));
        s.project.history(false).unwrap();
        let before = s.project.model().materials[id.index()].approved_rebar;
        assert_eq!(before.long_term_n_mm2, Some(292.5));
        assert_eq!(before.short_term_n_mm2, None);
    }

    #[test]
    fn ユーザー標準から取り込んだ物性は外部の変更で変化しない() {
        let mut s = State::default();
        let mut v = custom(MaterialCategory::Concrete, "試験用,25000,0.2,2.4,24").unwrap();
        v.shear = Some(10300.);
        let mut f = Form {
            page: Page::Library,
            choice: Choice::User(0),
            users: vec![v],
            ..Default::default()
        };
        let d = edit(&s, &f, "").unwrap();
        f.users[0].young = 30000.;
        s.project.commit(d.ops, "材料").unwrap();
        assert!(edit(&s, &f, "").is_err());
        let saved = s.project.model().materials.last().unwrap();
        assert_eq!(saved.young, 25000.);
        assert_eq!(saved.shear_modulus(), 10300.);
        assert_eq!(saved.fc, Some(24.));
        assert!((saved.density - 2.4e-9).abs() < 1e-20);
    }
}
