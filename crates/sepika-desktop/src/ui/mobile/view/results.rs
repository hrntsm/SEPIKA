use super::*;

impl Controls<'_, '_> {
    pub(super) fn back_to_results(&self) -> Div {
        self.toggle("計算に戻る", Toggle::Page(Page::Results), false)
    }

    pub(super) fn ranking(&self, m: &Mobile, a: &Frame, w: f32) -> Div {
        let height = a.bottom - a.top;
        let c = self.c;
        let mut panel = at(w - a.inspector, a.top, a.inspector, height)
            .bg(rgb(c.paper))
            .overflow_hidden();
        let Some(rank) = &m.ranking else {
            return panel.child(self.back_to_results());
        };
        let owner = self.cx.entity();
        let mut filters = row().h(px(48.)).gap(px(4.));
        for (name, filter) in [
            ("全件", RankFilter::All),
            ("超過", RankFilter::Exceeded),
            ("未検定あり", RankFilter::Incomplete),
        ] {
            filters = filters.child(self.toggle(name, Toggle::Rank(filter), m.filter == filter));
        }
        panel = panel
            .child(
                row()
                    .h(px(48.))
                    .child(self.back_to_results())
                    .child(spacer())
                    .child(bold(format!(
                        "{}　検定比順　{}本",
                        self.s.check_period(),
                        rank.ids.len()
                    ))),
            )
            .child(filters)
            .child(div().h(px(24.)).text_size(px(12.)).child(format!(
                "超過 {} 本　未検定あり {} 本（重複可）",
                rank.exceeded, rank.incomplete
            )));
        if rank.ids.is_empty() {
            return panel.child("該当する部材はありません");
        }
        panel.child(
            gpui::uniform_list(
                ("ratio-ranking", m.filter as usize),
                rank.ids.len(),
                move |range, _, cx| {
                    let sh = owner.read(cx);
                    let s = &sh.state;
                    range
                        .filter_map(|r| {
                            let &i = sh.mobile.ranking.as_ref()?.ids.get(r)?;
                            let item = &s.member_ratios(i)?.peak;
                            let target = owner.clone();
                            Some(
                                div()
                                    .h(px(80.))
                                    .px(px(9.))
                                    .py(px(5.))
                                    .border_b_1()
                                    .border_color(rgb(c.line))
                                    .when(s.selected == Some(i), |d| d.bg(rgb(c.mint)))
                                    .child(
                                        row()
                                            .child(bold(s.describe(i)).flex_1().truncate())
                                            .child(ratios::value(item)),
                                    )
                                    .child(
                                        div()
                                            .truncate()
                                            .child(format!("{}　{}", item.combination, item.item)),
                                    )
                                    .child(
                                        div()
                                            .text_color(rgb(if item.incomplete {
                                                HOT
                                            } else {
                                                c.ink
                                            }))
                                            .child(if item.incomplete {
                                                format!("未検定あり　{}", item.verdict)
                                            } else {
                                                item.verdict.to_string()
                                            }),
                                    )
                                    .on_mouse_down(MouseButton::Left, move |_, _, cx| {
                                        target.update(cx, |sh, cx| {
                                            if !sh.loading
                                                && sh
                                                    .mobile
                                                    .ranking
                                                    .as_ref()
                                                    .and_then(|v| v.ids.get(r))
                                                    == Some(&i)
                                            {
                                                sh.choose(i, Selection::Replace, cx);
                                                sh.mobile.ranking = None;
                                                sh.mobile.member();
                                            }
                                        })
                                    }),
                            )
                        })
                        .collect()
                },
            )
            .w_full()
            .h(px((height - 120.).max(0.))),
        )
    }

    pub(super) fn plot_controls(&self) -> Div {
        let s = self.s;
        let mut reactions = row().flex_wrap().child("反力");
        for i in 0..6 {
            let plot = Plot::Reaction(i);
            reactions = reactions.child(self.key_button(
                plot.label(),
                Action::Plot(plot),
                s.active_plot() == Some(plot),
            ));
        }
        div()
            .child(reactions)
            .when_some(s.active_plot(), |d, plot| {
                let scale = 2_f64.powi(s.plot_step.into());
                d.child(bold(format!(
                    "{}　{}（{}）",
                    s.result_label(),
                    plot.label(),
                    plot.unit()
                )))
                .child(
                    row()
                        .flex_wrap()
                        .child(self.toggle("荷重・包絡図", Toggle::Page(Page::Loads), false))
                        .child(self.key_button("－", Action::PlotScale(-1), false))
                        .child(self.key_button(&format!("×{scale}"), Action::PlotScale(0), false))
                        .child(self.key_button("＋", Action::PlotScale(1), false))
                        .child(self.key_button("数値", Action::PlotValues, s.plot_values)),
                )
            })
    }

    pub(super) fn notices(&self) -> Div {
        let mut d = div()
            .child(self.back_to_results())
            .child(bold("一括検定・計算記録の診断"));
        let report = match &self.s.project.ratios {
            Some(Ok(report)) => report,
            Some(Err(e)) => return d.child(div().text_color(rgb(HOT)).child(e.clone())),
            None => return d.child("一括検定または記録の読込が必要です"),
        };
        for (label, period) in [("長期", &report.long), ("短期", &report.short)] {
            let incomplete = period
                .members
                .values()
                .filter(|m| m.peak.incomplete)
                .count();
            d = d.child(div().mt(px(10.)).bg(rgb(self.c.mint)).child(format!(
                "{label}　未検定の組合せ {} 件　未検定あり {incomplete} 本",
                period.failures.len()
            )));
            for msg in &period.failures {
                d = d.child(
                    div()
                        .py(px(6.))
                        .text_color(rgb(HOT))
                        .child(format!("Error　{msg}")),
                );
            }
        }
        d.child(bold(format!("計算中の診断　{}件", report.notices.len())))
            .children(
                report
                    .notices
                    .iter()
                    .map(|(level, msg)| div().py(px(6.)).child(diagnostic_text(*level, msg))),
            )
    }

    pub(super) fn messages(&self, sh: &Shell) -> Div {
        let level = sh.mobile.messages;
        let mut filters =
            row()
                .flex_wrap()
                .child(self.toggle("全件", Toggle::Messages(None), level.is_none()));
        for severity in [
            DiagSeverity::Error,
            DiagSeverity::Warning,
            DiagSeverity::Info,
        ] {
            filters = filters.child(self.toggle(
                severity_label(severity),
                Toggle::Messages(Some(severity)),
                level == Some(severity),
            ));
        }
        let mut panel = div().child(self.history_controls(sh)).child(filters);
        let mut count = 0;
        for (index, text) in sh.history.iter().enumerate() {
            if let Some(severity) = level
                && !text.starts_with(severity_label(severity))
            {
                continue;
            }
            count += 1;
            panel = panel.child(
                div()
                    .py(px(6.))
                    .border_b_1()
                    .border_color(rgb(self.c.line))
                    .child(text.clone())
                    .child(self.key_button(
                        "問合せ",
                        Action::Contact(contact::Source::Message(index)),
                        false,
                    )),
            );
        }
        panel.when(count == 0, |d| d.child("該当する履歴はありません"))
    }
}
