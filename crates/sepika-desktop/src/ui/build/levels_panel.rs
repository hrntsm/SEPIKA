use super::*;
use levels::{Field as F, Pick, value};
use sepika_app::{edit::LevelScope, model::StoryLevelKind};
impl Controls<'_, '_> {
    pub(super) fn level_fields(&self) -> Div {
        let f = &self.editor.levels;
        let m = self.s.project.model();
        let btn = |name: &str, pick, on| {
            self.panel_button(name, Action::Build(Command::Levels(pick)), on)
                .min_h(px(26.))
                .px(px(6.))
        };
        let field = |k: F| btn(k.label(), Pick::Field(k), k == f.field);
        let tip = |text: String| {
            div()
                .rounded(px(8.))
                .my(px(4.))
                .p(px(7.))
                .bg(rgb(self.c.rail))
                .child(text)
        };
        let mut p = div().child(bold("階　　FL　／　SL　／　ΔSL  (mm)"));
        for (i, s) in m.stories.iter().enumerate().rev() {
            let name = format!(
                "{}　{}　/　{}　/　{}",
                s.name,
                value(s.fl_mm()),
                value(s.sl_mm()),
                value(s.sl_offset_mm)
            );
            p = p.child(btn(&name, Pick::Story(i), f.index == i).w_full());
        }
        p = p.child(
            row()
                .flex_wrap()
                .children([F::Name, F::Add, F::Remove].map(field)),
        );
        let Some(story) = m.stories.get(f.index) else {
            return p.child(tip(F::Add.help().into()));
        };
        let id = story.id;
        let mut heights = row().flex_wrap();
        if let Some(lower) = f.index.checked_sub(1).and_then(|i| m.stories.get(i)) {
            let [fl, sl] = story.heights_from_mm(lower);
            p = p.child(tip(format!(
                "{} 層　{} → {}\n階高 {}　SL 間 {} mm",
                lower.name,
                lower.name,
                story.name,
                value(fl),
                value(sl)
            )));
            heights = heights.child(field(F::Height));
        }
        p = p.child(heights.children([F::Fl, F::Sl, F::Offset].map(field)));
        if f.field.level() {
            let mut scope = row().flex_wrap();
            for (label, k) in [
                ("上階全体", LevelScope::Above),
                ("対象階のみ", LevelScope::Only),
                ("階定義のみ", LevelScope::Definition),
            ] {
                scope = scope.child(btn(label, Pick::Scope(k), f.scope == k));
            }
            p = p.child(scope);
        }
        let kind = match story.level_kind {
            StoryLevelKind::Normal => "一般".to_owned(),
            StoryLevelKind::Basement { depth_mm } => format!("地下　深さ {depth_mm} mm"),
            StoryLevelKind::Penthouse { k } => format!("塔屋　k = {k}"),
        };
        p = p
            .child(tip(format!("{}　{kind}\n{}", story.name, f.field.help())))
            .child(
                row()
                    .flex_wrap()
                    .children([F::Normal, F::Basement, F::Roof].map(field)),
            )
            .child(
                row()
                    .flex_wrap()
                    .children([F::Aux, F::DropAux, F::Slab].map(field)),
            );
        let plan = m.story_plan(id);
        for level in plan.into_iter().flat_map(|v| &v.levels) {
            p = p.child(tip(format!(
                "@{}　SL {:+}　標高 {} mm",
                level.name,
                level.offset_mm,
                value(m.auxiliary_level_mm(&level.name))
            )));
        }
        let g = levels::groups(m, id);
        let mode = if plan.is_some_and(|p| p.groups.is_some()) {
            if g.is_empty() { "なし" } else { "個別" }
        } else if m.constraints.iter().any(|c| {
            matches!(c,sepika_app::model::Constraint::RigidDiaphragm{story,..} if *story==id)
                && !m.is_automatic_seismic_diaphragm(c)
        }) {
            "利用者剛床"
        } else {
            "自動"
        };
        let count = m.floor_nodes(id).len();
        p = p.child(bold(format!("剛床　{mode}　SL 面 {count} 点")));
        for (i, d) in g.iter().enumerate() {
            let w = d
                .weight_n
                .map_or_else(|| "自動集計".into(), |v| format!("{} kN", v / 1000.));
            p = p.child(
                btn(
                    &format!("D{}　{} 点　{w}", i + 1, d.nodes.len()),
                    Pick::Group(i),
                    f.group == i,
                )
                .w_full(),
            );
            if f.group == i {
                let ids = d
                    .nodes
                    .iter()
                    .take(16)
                    .map(|n| format!("N{}", n.0))
                    .collect::<Vec<_>>()
                    .join(" ");
                p = p.child(tip(format!(
                    "{ids}{}",
                    if d.nodes.len() > 16 { " …" } else { "" }
                )));
            }
        }
        if f.field.picking() {
            p = p.child(tip(format!(
                "図上選択 {} 点　{}",
                f.nodes.len(),
                f.field.help()
            )));
        }
        p.child(
            row()
                .flex_wrap()
                .children([F::Split, F::Combine, F::Assign, F::Release].map(field)),
        )
        .child(
            row()
                .flex_wrap()
                .children([F::Weight, F::Automatic, F::Free].map(field)),
        )
        .child(tip(
            "剛床の所属と階所属・床板は別です。重量と水平力は準備計算で再評価します。".into(),
        ))
    }
}
