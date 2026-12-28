use super::*;
use crate::editing::weights::{self, Mode, Operation, Pick, Range};
use sepika_app::model::{FireproofKind, KBraceWeightRule, WeightComponent, WeightScope};

impl Controls<'_, '_> {
    pub(super) fn weight_fields(&self, input: &str) -> Div {
        let form = &self.editor.weights;
        let s = self.s;
        let m = s.project.model();
        let settings = &m.weight_settings;
        let btn = |label: &str, pick, on| {
            self.button(label, Action::Build(Command::Weight(pick)), on)
                .min_h(px(27.))
                .px(px(6.))
        };
        let tip = |text: String| {
            div()
                .rounded(px(8.))
                .my(px(4.))
                .p(px(7.))
                .bg(rgb(self.c.rail))
                .child(text)
        };
        let mut panel = div()
            .child(
                row().flex_wrap().children(
                    weights::MODES
                        .into_iter()
                        .map(|k| btn(k.name(), Pick::Mode(k), form.mode == k)),
                ),
            )
            .child(tip(form.mode.help().into()));
        let mode = form.mode;
        if mode == Mode::Brace {
            let mut choices = row().flex_wrap();
            for k in [
                KBraceWeightRule::InternalNodes,
                KBraceWeightRule::BaseNodesOnly,
            ] {
                choices = choices.child(btn(
                    weights::brace_label(k),
                    Pick::Brace(k),
                    form.brace == k,
                ));
            }
            return panel.child(choices);
        }
        if mode == Mode::Ground {
            return panel.child(tip(input.to_owned()));
        }
        let factor = mode == Mode::Factor;
        let surface = matches!(mode, Mode::Coating | Mode::Finish);
        if mode == Mode::Coating {
            panel = panel.child(
                row().flex_wrap().children(
                    [
                        FireproofKind::Spray,
                        FireproofKind::Board,
                        FireproofKind::None,
                    ]
                    .into_iter()
                    .map(|k| {
                        btn(
                            weights::coating_label(k),
                            Pick::Coating(k),
                            form.coating == k,
                        )
                    }),
                ),
            );
        }
        if !factor {
            panel = panel.child(bold("仕様リスト"));
            for (i, (name, &v)) in settings
                .specs
                .iter()
                .enumerate()
                .filter(|(_, (_, v))| weights::mode(**v) == mode)
            {
                panel = panel.child(
                    btn(
                        &format!("{name}　{}", weights::value_text(v)),
                        Pick::Spec(i),
                        form.spec == Some(i),
                    )
                    .w_full(),
                );
            }
            let mut ops = row()
                .flex_wrap()
                .child(btn(
                    "直接入力",
                    Pick::Mode(mode),
                    form.spec.is_none() && form.operation == Operation::Assign,
                ))
                .child(btn(
                    "仕様登録",
                    Pick::Operation(Operation::Save),
                    form.operation == Operation::Save,
                ));
            if form.spec.is_some() {
                ops = ops.child(btn(
                    "登録削除",
                    Pick::Operation(Operation::RemoveSpec),
                    form.operation == Operation::RemoveSpec,
                ));
            }
            panel = panel.child(ops);
            if form.operation == Operation::Save {
                return panel
                    .child(tip(
                        "符号と数値を空白で区切ります。登録後に割当先を選びます。".into(),
                    ))
                    .child(tip(input.into()));
            }
            if form.operation == Operation::RemoveSpec {
                return panel;
            }
        }
        let mut ranges = row().flex_wrap();
        for (name, r, on) in [
            ("建物共通", Range::Building, factor),
            ("階別", Range::Story, factor || surface),
            ("部材種別", Range::Kind, factor),
            ("符号別", Range::Mark, factor || surface),
            ("個別", Range::Member, mode != Mode::Point),
            ("節点", Range::Node, mode == Mode::Point),
        ] {
            if on {
                ranges = ranges.child(btn(name, Pick::Range(r), form.range == r));
            }
        }
        panel = panel.child(bold("適用範囲")).child(ranges);
        if form.range == Range::Story {
            panel = panel.child(
                row().flex_wrap().children(
                    m.stories
                        .iter()
                        .map(|st| btn(&st.name, Pick::Story(st.id), form.story == Some(st.id))),
                ),
            );
        }
        if form.range == Range::Kind || form.range == Range::Story && !factor {
            let mut usages = row().flex_wrap();
            for u in [
                FrameSectionUse::Column,
                FrameSectionUse::Girder,
                FrameSectionUse::Beam,
                FrameSectionUse::Brace,
                FrameSectionUse::Post,
            ] {
                if mode == Mode::Coating
                    && matches!(u, FrameSectionUse::Brace | FrameSectionUse::Post)
                {
                    continue;
                }
                usages = usages.child(btn(u.label(), Pick::Usage(u), form.usage == Some(u)));
            }
            panel = panel.child(usages);
        }
        if matches!(form.range, Range::Member | Range::Mark) {
            panel = panel.child(tip(if s.selection.is_empty() {
                "図面で部材を選択してから開始してください".to_string()
            } else {
                s.summary()
            }));
        }
        if mode == Mode::Point {
            panel = panel.child(tip(form.node.map_or_else(
                || "図面で節点をスナップしてください".into(),
                |n| format!("節点 N{}", n.0),
            )));
        }
        if form.spec.is_none() {
            panel = panel.child(tip(input.into()));
            if !factor {
                panel = panel.child(tip(
                    "数値の後に空白と名称を入力できます。同じ範囲で同名の付加重量は置換します。"
                        .into(),
                ));
            }
        }
        if let Some(target) = s
            .selection
            .first()
            .and_then(|&i| s.project.members[i].support)
        {
            let mut text = weights::describe(m, &WeightScope::Member(target));
            for k in [
                WeightComponent::Factor,
                WeightComponent::Coating,
                WeightComponent::Finish,
            ] {
                if k != WeightComponent::Finish && !m.weight_is_steel(target) {
                    continue;
                }
                match m.weight_assignment(target, k) {
                    Ok(Some(a)) => text.push_str(&format!(
                        "\n{}　{} {}",
                        weights::describe(m, &a.scope),
                        a.name,
                        weights::value_text(a.value)
                    )),
                    Ok(None) if k == WeightComponent::Factor => {
                        if let Ok(factor) = m.member_steel_factor(target) {
                            text.push_str(&format!("\n建物共通 × {factor}"));
                        }
                    }
                    Ok(None) => {}
                    Err(e) => text.push_str(&format!("\n{e}")),
                }
            }
            if let Ok(extra) = settings.extra_line_n_mm(target)
                && extra > 0.
            {
                text.push_str(&format!("\n付加線重量 {extra} kN/m"));
            }
            if let Some(cfg) = &m.load_cfg
                && let sepika_app::model::SupportMemberId::Primary(e) = target
            {
                if let Some((_, w)) = cfg.extra_line_weight.iter().find(|(id, _)| *id == e) {
                    text.push_str(&format!("\n従来の付加線重量 {w} kN/m（別途加算）"));
                }
                if let Some((_, q)) = cfg.finish_area_weight.iter().find(|(id, _)| *id == e) {
                    text.push_str(&format!("\n従来の仕上げ {} kN/m²", q * 1e3));
                }
                if let Some(d) = cfg.dampers.iter().find(|d| d.elem == e) {
                    text.push_str(&format!(
                        "\nダンパー総重量 {} kN で置換",
                        d.total_weight / 1e3
                    ));
                }
            }
            if let Some(st) = m
                .weight_story(target)
                .and_then(|id| m.stories.get(id.index()))
            {
                if st.fireproof.steel_kind != FireproofKind::None
                    && m.weight_is_steel(target)
                    && let Some(usage) = m.weight_usage(target)
                    && matches!(
                        usage,
                        FrameSectionUse::Column | FrameSectionUse::Girder | FrameSectionUse::Beam
                    )
                {
                    let q = if usage == FrameSectionUse::Column {
                        st.fireproof.steel_column_area_weight
                    } else {
                        st.fireproof.steel_beam_area_weight
                    };
                    text.push_str(&format!(
                        "\n{} 階共通 {} {} kN/m²",
                        st.name,
                        weights::coating_label(st.fireproof.steel_kind),
                        q * 1e3
                    ));
                }
                if m.weight_usage(target) == Some(FrameSectionUse::Column)
                    && !m.weight_is_steel(target)
                    && st.column_finish_area_weight > 0.
                {
                    text.push_str(&format!(
                        "\n{} RC柱仕上げ {} kN/m²",
                        st.name,
                        st.column_finish_area_weight * 1e3
                    ));
                }
            }
            panel = panel.child(tip(text));
        }
        for (n, (i, a)) in settings
            .assignments
            .iter()
            .enumerate()
            .filter(|(_, a)| weights::mode(a.value) == mode)
            .enumerate()
        {
            if n == 0 {
                panel = panel.child(bold("割当済み　選んで解除"))
            }
            panel = panel.child(
                btn(
                    &format!("解除　{}", weights::summary(m, a)),
                    Pick::Operation(Operation::Remove(i)),
                    form.operation == Operation::Remove(i),
                )
                .w_full(),
            );
        }
        panel
    }
}
