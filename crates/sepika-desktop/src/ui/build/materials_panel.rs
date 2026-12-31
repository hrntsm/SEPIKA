use super::*;
use materials::{Choice as C, Page, Pick as P};
use sepika_app::{
    edit::SectionMaterialRole as Role,
    model::{MaterialCategory as Category, StandardRebar, material_presets},
};

impl Controls<'_, '_> {
    pub(super) fn material_fields(&self) -> Div {
        let f = &self.editor.materials;
        let m = self.s.project.model();
        let btn = |label: &str, pick, on| {
            self.panel_button(label, Action::Build(Command::Materials(pick)), on)
                .min_h(px(26.))
                .px(px(6.))
                .my(px(2.))
        };
        let choice = |label: &str, v| btn(label, P::Choose(v), f.choice == v);
        let tip = |text: String| {
            div()
                .rounded(px(8.))
                .p(px(7.))
                .my(px(4.))
                .bg(rgb(self.c.rail))
                .child(text)
        };
        let mut p = div().child(
            row().children(
                [
                    ("断面", Page::Sections),
                    ("標準・階別", Page::Rules),
                    ("材料登録", Page::Library),
                ]
                .map(|(n, k)| btn(n, P::Page(k), k == f.page).flex_1()),
            ),
        );
        let categories = || {
            row().flex_wrap().children(
                [Category::Steel, Category::Concrete, Category::Rebar]
                    .map(|c| btn(c.label(), P::Category(c), f.category == c)),
            )
        };
        let mut grades = row().flex_wrap();
        for v in m.materials.iter().filter(|v| v.category == f.category) {
            grades = grades.child(choice(&v.name, C::Assign(v.id)));
        }
        if let C::Assign(id) = f.choice
            && let Some(v) = m.materials.get(id.index())
        {
            p = p.child(tip(materials::summary(v)));
        }
        match f.page {
            Page::Library => {
                p = p.child(categories()).child(bold("物件材料"));
                for v in m.materials.iter().filter(|v| v.category == f.category) {
                    p = p.child(tip(materials::summary(v)));
                    if v.supports_approved_rebar_input() {
                        p = p.child(choice("指定書の基準強度を変更", C::ApprovedRebar(v.id)));
                        if f.choice == C::ApprovedRebar(v.id) {
                            p = p.child(tip(
                                "長期用F,短期用F [N/mm²] の順に入力。空欄にした値は消去します。"
                                    .into(),
                            ));
                        }
                    }
                    if !cfg!(target_arch = "wasm32") && !f.users.iter().any(|u| u.name == v.name) {
                        p = p.child(btn("ユーザー標準に保存", P::Save(v.id), false));
                    }
                }
                if let Some(error) = &f.library_error {
                    p = p.child(tip(format!("ユーザー標準の読込エラー　{error}")));
                }
                if !cfg!(target_arch = "wasm32") {
                    p = p.child(bold("ユーザー標準から登録"));
                }
                let mut users = row().flex_wrap();
                for (i, v) in f
                    .users
                    .iter()
                    .enumerate()
                    .filter(|(_, v)| v.category == f.category)
                {
                    users = users.child(choice(&v.name, C::User(i)));
                }
                p = p.child(users).child(bold("SEPIKA 標準から登録"));
                let mut presets = row().flex_wrap();
                for (i, v) in material_presets()
                    .iter()
                    .enumerate()
                    .filter(|(_, v)| v.category == f.category)
                {
                    if !m.materials.iter().any(|a| a.name == v.name) {
                        presets = presets.child(choice(v.name, C::Preset(i)));
                    }
                }
                p = p
                    .child(presets)
                    .child(choice("物件固有の材料を入力", C::Custom));
                if f.choice == C::Custom {
                    p=p.child(tip("材料名,E,ν,ρ,強度 を入力\nρ は t/m³、E と Fc または fy は N/mm²。コンクリートは普通。規格外の名称は検定対象外になる場合があります。".into()));
                    if f.category == Category::Rebar {
                        p = p.child(tip("USD590系・USD685系の主筋は fy の後に ,長期用F,短期用F を追加。指定書の基準強度 [N/mm²] を確認してください。空欄は未指定です。".into()));
                    }
                }
            }
            Page::Rules => {
                p = p.child(categories());
                if f.category == Category::Rebar {
                    p = p.child(
                        row().flex_wrap().children(
                            [Role::Rebar, Role::ShearRebar]
                                .map(|r| btn(r.label(), P::Role(r), f.role == r)),
                        ),
                    );
                    p =
                        p.child(
                            row()
                                .flex_wrap()
                                .child(btn("全径", P::Size(None), f.size.is_none()))
                                .children(StandardRebar::ALL.map(|d| {
                                    btn(&d.to_string(), P::Size(Some(d)), f.size == Some(d))
                                })),
                        );
                }
                p = p.child(
                    row()
                        .flex_wrap()
                        .child(btn("全用途", P::Usage(None), f.usage.is_none()))
                        .children(
                            FrameSectionUse::ALL
                                .map(|u| btn(u.label(), P::Usage(Some(u)), f.usage == Some(u))),
                        ),
                );
                p = p
                    .child(bold("対象階　複数選択可"))
                    .child(btn("建物共通", P::Floor(None), f.floors.is_empty()).w_full())
                    .child(bold("鉛直材の下階 → 上階　／　水平材の床"));
                for (i, story) in m.stories.iter().enumerate().rev() {
                    let lower = i
                        .checked_sub(1)
                        .and_then(|j| m.stories.get(j))
                        .map_or("—", |s| s.name.as_str());
                    let n = &story.name;
                    p = p.child(
                        btn(
                            &format!("{lower} → {n}　／　{n}"),
                            P::Floor(Some(i)),
                            f.floors.contains(&i),
                        )
                        .w_full(),
                    );
                }
                p=p.child(bold("採用する物件材料")).child(grades).child(choice("この条件の標準を解除",C::Clear))
                    .child(tip("階・用途・径の指定が多い条件を優先。階指定なしの断面は建物共通だけを参照します。".into()))
                    .child(bold("登録済みの標準"));
                for r in &m.material_plan.rules {
                    let k = &r.scope;
                    let size = k.size.map_or_else(String::new, |v| v.to_string());
                    p = p.child(tip(format!(
                        "{}　{}　{} {}\n{}",
                        k.floor.as_deref().unwrap_or("共通"),
                        k.usage.map_or("全用途", |u| u.label()),
                        k.role.label(),
                        size,
                        materials::name(m, Some(r.material))
                    )));
                }
            }
            Page::Sections => {
                let mut sections = row().flex_wrap();
                for sec in &m.sections {
                    sections = sections.child(btn(
                        &sec.display_name(),
                        P::Section(sec.id),
                        f.section == Some(sec.id),
                    ));
                }
                p = p.child(sections);
                let Some(sec) = f.section.and_then(|id| m.section(id)) else {
                    return p.child(tip("断面がありません".into()));
                };
                if let Some(id) = editing::story_resize_member(self.s)
                    && m.element(id).and_then(|e| e.section) == Some(sec.id)
                {
                    p = p.child(choice("選択部材の階で断面を分ける", C::Separate));
                }
                for role in Role::ALL {
                    if role != Role::Main && role.size(sec).is_none() {
                        continue;
                    }
                    let size = role.size(sec).map_or_else(String::new, |d| d.to_string());
                    let v = materials::name(m, role.assigned(sec));
                    let source = materials::source(m, sec, role);
                    p = p.child(
                        btn(
                            &format!("{} {size}　{v}（{source}）", role.label()),
                            P::Role(role),
                            role == f.role,
                        )
                        .w_full(),
                    );
                }
                if sec.shape.is_none() && f.role == Role::Main {
                    p = p.child(
                        row().children(
                            [Category::Steel, Category::Concrete]
                                .map(|c| btn(c.label(), P::Category(c), f.category == c)),
                        ),
                    );
                }
                p = p
                    .child(
                        row()
                            .child(choice("標準に従う", C::Follow))
                            .child(choice("未設定", C::Clear)),
                    )
                    .child(bold("個別指定"))
                    .child(grades);
                if let Some(current) = f.role.size(sec) {
                    p = p.child(bold("鉄筋径を変更")).child(
                        row().flex_wrap().children(
                            StandardRebar::ALL
                                .into_iter()
                                .filter(|d| sepika_app::model::RebarSize::Standard(*d) != current)
                                .map(|d| choice(&d.to_string(), C::Diameter(d))),
                        ),
                    );
                }
            }
        }
        p
    }
}
