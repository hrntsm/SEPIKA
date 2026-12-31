use super::*;

impl Controls<'_, '_> {
    pub(super) fn candidates(&self, m: &Mobile, a: &Frame, w: f32) -> Div {
        let c = self.c;
        let owner = self.cx.entity();
        let height = a.bottom - a.top;
        at(w - a.inspector, a.top, a.inspector, height)
            .bg(rgb(c.paper))
            .overflow_hidden()
            .child(
                row()
                    .h(px(48.))
                    .px(px(8.))
                    .child(bold(format!("選択候補　{}件", m.candidates.len())))
                    .child(spacer())
                    .child(self.toggle("取消", Toggle::Page(Page::Closed), false)),
            )
            .child(
                gpui::uniform_list(
                    "touch-candidates",
                    m.candidates.len(),
                    move |range, _, cx| {
                        let sh = owner.read(cx);
                        let s = &sh.state;
                        range
                            .filter_map(|index| {
                                let &id = sh.mobile.candidates.get(index)?;
                                let member = s.project.members.get(id)?;
                                let target = owner.clone();
                                Some(
                                    div()
                                        .px(px(12.))
                                        .py(px(7.))
                                        .h(px(58.))
                                        .border_b_1()
                                        .border_color(rgb(c.line))
                                        .when(s.selection.contains(&id), |d| d.bg(rgb(c.mint)))
                                        .child(bold(s.describe(id)).truncate())
                                        .child(div().truncate().child(format!(
                                            "{}　{}",
                                            s.project.grid(member),
                                            s.project.size(member, 1)
                                        )))
                                        .on_mouse_down(MouseButton::Left, move |_, _, cx| {
                                            target.update(cx, |sh, cx| {
                                                if sh.loading
                                                    || sh.mobile.candidates.get(index) != Some(&id)
                                                {
                                                    return;
                                                }
                                                let mode = sh
                                                    .mobile
                                                    .candidate_mode
                                                    .unwrap_or(Selection::Replace);
                                                sh.mobile.dismiss_candidates();
                                                sh.choose(id, mode, cx);
                                            })
                                        }),
                                )
                            })
                            .collect()
                    },
                )
                .h(px((height - 48.).max(0.)))
                .w_full(),
            )
    }
    pub(super) fn sections(&self, sh: &Shell, a: &Frame, w: f32) -> Div {
        let owner = self.cx.entity();
        let c = self.c;
        let height = a.bottom - a.top;
        at(w - a.inspector, a.top, a.inspector, height)
            .bg(rgb(c.paper))
            .overflow_hidden()
            .child(
                row()
                    .px(px(8.))
                    .h(px(48.))
                    .child(bold("断面リスト"))
                    .child(spacer())
                    .child(self.toggle("編集", Toggle::Page(Page::Details), false))
                    .child(self.toggle("部材情報", Toggle::Page(Page::Member), false)),
            )
            .child(
                gpui::uniform_list(
                    "touch-sections",
                    self.s.project.members.len(),
                    move |range, _, cx| {
                        let s = &owner.read(cx).state;
                        let p = &s.project;
                        range
                            .filter_map(|i| {
                                let m = p.members.get(i)?;
                                let [id, floor, section, start, middle, end, material] =
                                    table::section_cells(p, m);
                                let target = owner.clone();
                                Some(
                                    div()
                                        .px(px(10.))
                                        .py(px(6.))
                                        .h(px(94.))
                                        .border_b_1()
                                        .border_color(rgb(c.line))
                                        .when(s.selection.contains(&i), |d| d.bg(rgb(c.mint)))
                                        .child(
                                            bold(format!(
                                                "{floor}　{}　{section}　{id}　{material}",
                                                m.kind
                                            ))
                                            .truncate(),
                                        )
                                        .child(div().truncate().child(format!("i端　 {start}")))
                                        .child(div().truncate().child(format!("中央　{middle}")))
                                        .child(div().truncate().child(format!("j端　 {end}")))
                                        .on_mouse_down(MouseButton::Left, move |_, _, cx| {
                                            target.update(cx, |sh, cx| {
                                                if !sh.loading && sh.preedit.is_none() {
                                                    sh.choose(i, Selection::Replace, cx);
                                                    sh.state.detail = false;
                                                    sh.mobile.member();
                                                }
                                            })
                                        }),
                                )
                            })
                            .collect()
                    },
                )
                .track_scroll(&sh.table_scroll)
                .h(px((height - 48.).max(0.)))
                .w_full(),
            )
    }
}
