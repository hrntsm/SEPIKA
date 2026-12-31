use super::*;
use sepika_app::{app::App, design::LoadDuration};

impl Shell {
    pub(super) fn switch_source(&mut self, index: Option<usize>, cx: &mut Context<Self>) {
        let Some(current) = self.state.project.linear.as_ref() else {
            return;
        };
        let (name, reason) = if let Some(i) = index {
            let Some(source) = current.single.sources.get(i) else {
                return;
            };
            (source.name.clone(), source.unavailable())
        } else {
            (
                "短期 ± 包絡".into(),
                current
                    .single
                    .signed_short
                    .as_ref()
                    .err()
                    .map(String::as_str),
            )
        };
        if let Some(reason) = reason {
            self.log(format!("Error　{name}　{reason}　表示を維持します"));
            cx.notify();
            return;
        }
        if index == current.envelope.is_none().then_some(current.single.active) {
            cx.notify();
            return;
        }
        let preview = self.state.project.linear.take().unwrap();
        self.loading = true;
        self.sheets.clear();
        self.dirty = true;
        self.log(format!("荷重切替中　{name}"));
        let solve = App::linear_selection_task(preview, index);
        let task = cx.background_executor().spawn(async move { solve() });
        cx.spawn(async move |this, cx| {
            let (preview, status) = task.await;
            let _ = this.update(cx, |shell, cx| {
                shell.loading = false;
                if preview.envelope.is_some() && !matches!(shell.state.plot, Plot::Force(_)) {
                    shell.state.plot = Plot::Force(if shell.state.weak_axis {
                        ForceComponent::My
                    } else {
                        ForceComponent::Mz
                    });
                }
                shell.state.project.linear = Some(preview);
                let label = shell.state.result_label();
                shell.log(match status {
                    Ok(()) => format!("解析結果　{label}"),
                    Err(e) => format!("Error　{name}　{e}　表示中　{label}"),
                });
                shell.sheets.clear();
                shell.dirty = true;
                cx.notify();
            });
        })
        .detach();
        cx.notify();
    }
}

impl Controls<'_, '_> {
    pub(super) fn source_list(&self) -> Option<Div> {
        let preview = self.s.project.linear.as_ref()?;
        let c = self.c;
        let mut list = div().p(px(8.));
        let envelope = preview.envelope.is_some();
        let preview = &preview.single;
        let targets = match &preview.signed_short {
            Ok(indices) => indices
                .iter()
                .map(|&i| preview.sources[i].name.as_str())
                .collect::<Vec<_>>()
                .join(" ／ "),
            Err(reason) => format!("×　{reason}"),
        };
        list = list.child(
            self.button("", Action::Source(None), envelope)
                .h_auto()
                .py(px(6.))
                .flex_col()
                .items_start()
                .w_full()
                .child(bold(if envelope {
                    "✓ 短期 ± 包絡図　最大・最小"
                } else {
                    "短期 ± 包絡図　最大・最小"
                }))
                .child(
                    div()
                        .text_size(px(12.))
                        .whitespace_normal()
                        .when(preview.signed_short.is_err(), |d| d.text_color(rgb(HOT)))
                        .child(targets),
                ),
        );
        for (title, duration) in [
            ("長期", Some(LoadDuration::Long)),
            ("短期", Some(LoadDuration::Short)),
            ("未判定", None),
        ] {
            for combination in [true, false] {
                let rows = preview
                    .sources
                    .iter()
                    .enumerate()
                    .filter(|(_, s)| s.duration == duration && s.combination == combination);
                for (j, (index, item)) in rows.enumerate() {
                    if j == 0 {
                        list = list.child(
                            bold(format!(
                                "{title}　{}",
                                if combination {
                                    "荷重組合せ"
                                } else {
                                    "単独ケース"
                                }
                            ))
                            .text_color(rgb(c.bar))
                            .mt(px(5.))
                            .px(px(6.))
                            .text_size(px(12.)),
                        );
                    }
                    let active = !envelope && index == preview.active;
                    let reason = item.unavailable();
                    let mut entry = self
                        .button("", Action::Source(Some(index)), active)
                        .h_auto()
                        .py(px(5.))
                        .my(px(1.))
                        .flex_col()
                        .items_start()
                        .gap(px(1.))
                        .w_full()
                        .child(
                            row()
                                .child(if active {
                                    "✓"
                                } else if reason.is_some() {
                                    "×"
                                } else {
                                    "　"
                                })
                                .child(bold(item.name.clone())),
                        );
                    if let Some(reason) = reason {
                        entry = entry.child(
                            div()
                                .text_size(px(11.))
                                .text_color(rgb(HOT))
                                .child(reason.to_owned()),
                        );
                    } else if !item.formula.is_empty() {
                        entry = entry.child(div().text_size(px(12.)).child(item.formula.clone()));
                    }
                    list = list.child(entry);
                }
            }
        }
        Some(list)
    }

    pub(super) fn sources(&self, w: f32, h: f32) -> Option<Div> {
        let c = self.c;
        let width = 408.;
        let list = div()
            .id("sources")
            .overflow_y_scroll()
            .max_h(px(h - HEADER - 52.))
            .child(self.source_list()?);
        let popup = div()
            .absolute()
            .right(px(16.))
            .top(px(HEADER - 4.))
            .w(px(width))
            .occlude()
            .bg(rgb(WHITE))
            .rounded(px(9.))
            .border_1()
            .border_color(rgb(c.line))
            .shadow_lg()
            .child(
                row()
                    .h(px(36.))
                    .px(px(9.))
                    .bg(rgb(c.mint))
                    .child(bold("荷重ケース・荷重組合せ"))
                    .child(spacer())
                    .child(self.button("閉じる", Action::Sources, false)),
            )
            .child(list);
        Some(
            at(0., 0., w, h)
                .child(at(0., 0., w, h).occlude().on_mouse_down(
                    MouseButton::Left,
                    self.cx.listener(|s, _, _, cx| s.run(Action::Sources, cx)),
                ))
                .child(popup),
        )
    }
}
