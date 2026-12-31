use super::*;
use Choice::*;

// 例題の柱芯を投影する。履歴の表示のために物件ファイルを読み込まない。
fn frame_art(c: Colors, width: f32) -> Div {
    use std::fmt::Write;
    let mut lines = String::new();
    let spec = sepika_app::frame_input::initial::office_spec();
    let coords = |spans: Vec<f64>| {
        let mut v = vec![0.];
        for span in spans {
            v.push(v.last().unwrap() + span / 1000.);
        }
        v
    };
    let (xs, ys, zs) = (
        coords(spec.x_spans),
        coords(spec.y_spans),
        coords(spec.story_heights),
    );
    let pt = |x: f64, y: f64, z: f64| {
        format!(
            "{:.1} {:.1}",
            29. + 11. * x + 8. * y,
            209. + 3.5 * x - 5. * y - 12.5 * z
        )
    };
    for &x in &xs {
        for &y in &ys {
            let _ = write!(lines, "M{}L{}", pt(x, y, 0.), pt(x, y, zs[zs.len() - 1]));
        }
    }
    for &z in &zs[1..] {
        for &x in &xs {
            let _ = write!(lines, "M{}L{}", pt(x, 0., z), pt(x, ys[ys.len() - 1], z));
        }
        for &y in &ys {
            let _ = write!(lines, "M{}L{}", pt(0., y, z), pt(xs[xs.len() - 1], y, z));
        }
    }
    let height = width * 0.77;
    let path = |d: &str, size: u8, color| {
        svg().absolute().size_full().text_color(rgb(color)).data(
        format!(r#"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 384 296"><path d="{d}" fill="none" stroke="black" stroke-width="{size}" stroke-linecap="round"/></svg>"#).as_bytes()
    )
    };
    div()
        .relative()
        .w(px(width))
        .h(px(height))
        .child(path(&lines, 5, c.bar))
        .child(path(&lines, 2, c.mint))
        .child(path(
            &format!("M{}L{}", pt(6., 0., 3.6), pt(15., 0., 3.6)),
            7,
            ORANGE,
        ))
        .child(
            at(width * 0.38, height * 0.72, 32., 20.)
                .rounded(px(6.))
                .bg(rgb(ORANGE))
                .text_color(rgb(WHITE))
                .text_center()
                .child(bold("G1")),
        )
}

impl Shell {
    pub(in crate::ui) fn start_view(
        &self,
        w: f32,
        h: f32,
        cx: &Context<Self>,
    ) -> impl IntoElement + use<> {
        let c = Colors::new(&self.state);
        let start = &self.start;
        let choices = self.choices();
        let focus = choices.get(start.focus % choices.len().max(1)).copied();
        let narrow = w < 724.;
        let width = if narrow {
            (w - 24.).max(0.)
        } else {
            (w - 54.).min(1080.)
        };
        let panel = || {
            div()
                .flex()
                .flex_col()
                .rounded(px(13.))
                .bg(rgb(c.paper))
                .border_1()
                .border_color(rgb(c.line))
                .overflow_hidden()
        };
        let hit = |choice: Choice| {
            row()
                .gap(px(11.))
                .cursor_pointer()
                .rounded(px(9.))
                .px(px(14.))
                .border_1()
                .border_color(rgb(if focus == Some(choice) {
                    ORANGE
                } else {
                    c.line
                }))
                .bg(rgb(c.paper))
                .hover(move |d| d.bg(rgb(c.mint)))
                .on_mouse_down(
                    MouseButton::Left,
                    cx.listener(move |s, _: &MouseDownEvent, _, cx| s.start_choice(choice, cx)),
                )
        };
        let button =
            |choice, label: &str| hit(choice).h(px(36.)).justify_center().child(bold(label));
        let primary = |choice, label: &str| {
            button(choice, label)
                .bg(rgb(c.accent))
                .text_color(rgb(WHITE))
                .hover(move |d| d.bg(rgb(c.bar)))
        };
        let field = |hint: &str| {
            row()
                .relative()
                .flex_1()
                .min_w(px(100.))
                .bg(rgb(WHITE))
                .border_1()
                .border_color(rgb(c.line))
                .rounded(px(7.))
                .h(px(36.))
                .px(px(10.))
                .child(self.command_input(cx))
                .child(div().truncate().text_ellipsis_start().child(
                    if self.command.is_empty() && self.preedit.is_none() {
                        hint.to_string()
                    } else {
                        format!("{}{}│", self.command, self.preedit.as_deref().unwrap_or(""))
                    },
                ))
        };
        let top = row()
            .h(px(52.))
            .flex_shrink_0()
            .w_full()
            .px(px(20.))
            .gap(px(14.))
            .bg(rgb(c.bar))
            .text_color(rgb(WHITE))
            .child(
                div().size(px(34.)).rounded(px(8.)).bg(rgb(c.mint)).child(
                    svg()
                        .size(px(34.))
                        .data(crate::icons::squid())
                        .text_color(rgb(c.bar)),
                ),
            )
            .child(bold("S E P I K A").text_size(px(18.)))
            .when(!narrow, |d| d.child("　│　スタート"))
            .child(spacer())
            .when(!narrow, |d| {
                d.child(button(Contact, "お問い合わせ").text_color(rgb(c.bar)))
            })
            .when(start.returning && start.page == Page::Home, |d| {
                d.child(button(Back, "作業に戻る").text_color(rgb(c.bar)))
            })
            .when(!narrow, |d| {
                d.child(
                    button(Theme, &format!("配色　{}", THEMES[self.state.theme]))
                        .text_color(rgb(c.bar)),
                )
            });
        let mut body = div().flex().flex_col().gap(px(18.)).w(px(width));
        #[cfg(windows)]
        if let Some(Guard::Recover(copy)) = &self.editor.guard {
            body = body.child(
                row()
                    .gap(px(10.))
                    .rounded(px(12.))
                    .p(px(16.))
                    .bg(rgb(PEACH))
                    .child(bold("前回の作業を復元"))
                    .child(div().flex_1().truncate().child(copy.title().to_owned()))
                    .child(button(Later, "あとで"))
                    .child(primary(Recover, "復元する")),
            );
        }
        if self.loading || !start.message.is_empty() {
            body = body.child(div().bg(rgb(PEACH)).text_color(rgb(HOT)).p(px(10.)).child(
                if self.loading {
                    "物件を開いています…".into()
                } else {
                    start.message.clone()
                },
            ));
        }
        let compact = width < 920.;
        let menu = |b: bool| {
            let mut items = div().flex().flex_col().gap(px(12.)).w(px(if narrow {
                width
            } else if b || compact {
                226.
            } else {
                322.
            }));
            for (action, image, name, detail) in [
                (New, "plus", "新規作成", "階と通り芯から入力"),
                (Open, "folder", "物件を開く", "OVIKA ファイルを選択"),
                (Sample, "cube", "例題を開く", "青葉事務所"),
                (Help, "book", "操作ガイド", "図の操作と入力の手順"),
            ] {
                if !b && action == Sample {
                    continue;
                }
                let on = b && action == New;
                items = items.child(
                    hit(action)
                        .h(px(if b || narrow {
                            54.
                        } else if compact {
                            84.
                        } else {
                            106.
                        }))
                        .when(on, |d| {
                            d.bg(rgb(c.accent))
                                .text_color(rgb(WHITE))
                                .hover(move |d| d.bg(rgb(c.bar)))
                        })
                        .child(
                            row()
                                .justify_center()
                                .rounded(px(10.))
                                .size(px(if b { 32. } else { 42. }))
                                .bg(rgb(c.mint))
                                .child(icon(image, 23.).text_color(rgb(c.accent))),
                        )
                        .child(
                            div()
                                .child(bold(name).text_size(px(16.)))
                                .when(!b && !compact, |d| {
                                    d.child(div().mt(px(5.)).text_size(px(13.)).child(detail))
                                }),
                        )
                        .child(spacer())
                        .child(icon("right", 16.)),
                );
            }
            items
        };
        let contents = match start.page {
            Page::Home if narrow => {
                let mut stack = div().flex().flex_col().gap(px(12.)).child(
                    row()
                        .justify_between()
                        .p(px(14.))
                        .rounded(px(14.))
                        .bg(rgb(c.paper))
                        .child(
                            div()
                                .flex()
                                .flex_col()
                                .gap(px(10.))
                                .child(bold("青葉事務所").text_size(px(21.)))
                                .child("S造　地上3階")
                                .child(primary(Sample, "例題を開く").h(px(44.))),
                        )
                        .child(frame_art(c, (width * 0.44).min(220.))),
                );
                if !start.recent.is_empty() {
                    stack = stack.child(
                        row()
                            .child(bold("最近の物件"))
                            .child(field("物件名で検索"))
                            .child(button(Clear, "消去")),
                    );
                    for &choice in &choices {
                        if let File(i) = choice {
                            let item = &start.recent[i];
                            stack = stack.child(
                                hit(choice).h(px(54.)).child(icon("report", 19.)).child(
                                    div()
                                        .flex_1()
                                        .overflow_hidden()
                                        .child(bold(item.name.clone()).truncate())
                                        .child(div().truncate().child(item.detail.clone())),
                                ),
                            );
                        }
                    }
                }
                stack.child(menu(false)).child(
                    row()
                        .justify_between()
                        .child(button(Theme, "配色"))
                        .child(button(Contact, "お問い合わせ")),
                )
            }
            Page::Home if start.recent.is_empty() => {
                let art = (width - if compact { 500. } else { 630. }).clamp(156., 388.);
                let card = row()
                    .flex_1()
                    .justify_between()
                    .px(px(if compact { 18. } else { 30. }))
                    .rounded(px(14.))
                    .border_1()
                    .border_color(rgb(c.line))
                    .bg(rgb(c.paper))
                    .h(px(if compact { 276. } else { 342. }))
                    .child(
                        div()
                            .flex()
                            .flex_col()
                            .items_start()
                            .gap(px(15.))
                            .child(
                                row()
                                    .px(px(10.))
                                    .py(px(4.))
                                    .rounded(px(7.))
                                    .bg(rgb(c.mint))
                                    .child(icon("cube", 17.))
                                    .child(bold("例題")),
                            )
                            .child(bold("青葉事務所").text_size(px(27.)).line_height(px(36.)))
                            .child("S造　地上3階　3 × 2 スパン")
                            .child("梁の断面を変えて、\n検定比の変化を確認します。")
                            .child(primary(Sample, "例題を開く　〉").h(px(43.))),
                    )
                    .child(frame_art(c, art));
                row().gap(px(20.)).child(card).child(menu(false))
            }
            Page::Home => {
                let mut items = div()
                    .id("recent-projects")
                    .track_scroll(&start.scroll)
                    .flex()
                    .flex_col()
                    .overflow_y_scroll()
                    .h(px((h - 292.).clamp(225., 457.)));
                let mut count = 0;
                for &choice in &choices {
                    if let File(i) = choice {
                        count += 1;
                        let item = &start.recent[i];
                        items = items.child(
                            hit(choice)
                                .h(px(55.))
                                .flex_shrink_0()
                                .rounded_none()
                                .border_0()
                                .when(focus == Some(choice), |d| {
                                    d.bg(rgb(c.mint)).border_l_2().border_color(rgb(ORANGE))
                                })
                                .child(icon("report", 19.).text_color(rgb(c.accent)))
                                .child(
                                    div()
                                        .flex_1()
                                        .overflow_hidden()
                                        .child(bold(item.name.clone()).truncate())
                                        .child(
                                            div()
                                                .text_size(px(12.))
                                                .truncate()
                                                .child(item.detail.clone()),
                                        ),
                                )
                                .child(icon("right", 16.)),
                        );
                    }
                }
                if count == 0 {
                    items = items.child(div().p(px(20.)).child("該当する物件はありません"))
                }
                let title = if cfg!(windows) {
                    "最近使用した物件"
                } else {
                    "ブラウザ内の物件"
                };
                let list = panel()
                    .flex_1()
                    .child(
                        row()
                            .gap(px(14.))
                            .p(px(14.))
                            .bg(rgb(c.mint))
                            .child(bold(title).text_size(px(16.)))
                            .child(field("物件名で検索")),
                    )
                    .child(items);
                let mut side = menu(true);
                if !compact && h > 700. {
                    side = side
                        .child(
                            div()
                                .mt(px(12.))
                                .pt(px(12.))
                                .border_t_1()
                                .border_color(rgb(c.line))
                                .child(bold("前回の物件")),
                        )
                        .child(
                            hit(File(0))
                                .h(px(56.))
                                .child(icon("folder", 20.))
                                .child(bold(start.recent[0].name.clone()).truncate()),
                        );
                }
                row().items_start().gap(px(22.)).child(side).child(list)
            }
            Page::Help => panel()
                .p(px(20.))
                .gap(px(12.))
                .child(
                    row()
                        .gap(px(8.))
                        .when(!narrow, |d| d.child(bold("操作ガイド").text_size(px(20.))))
                        .child(field("操作やコマンドを検索"))
                        .child(button(Back, "戻る")),
                )
                .child(
                    div()
                        .id("guide")
                        .overflow_y_scroll()
                        .h(px((h - 300.).max(200.)))
                        .children(super::super::dock::guide(&self.command)),
                ),
            Page::New(mode) => {
                let mut modes = row().flex_wrap().gap(px(8.));
                for (i, name) in ["架構", "柱のみ", "通り芯のみ", "空の建物"]
                    .into_iter()
                    .enumerate()
                {
                    modes = modes.child(if i == mode {
                        primary(Mode(i), name)
                    } else {
                        button(Mode(i), name)
                    });
                }
                panel()
                    .p(px(if narrow { 12. } else { 26. }))
                    .gap(px(18.))
                    .child(bold("新規物件").text_size(px(21.)))
                    .child(modes)
                    .child(
                        "X方向スパン / Y方向スパン / 階高 （mm）　複数の値はカンマで区切ります。",
                    )
                    .child(
                        row()
                            .child(field("例　6000,6000 / 6000 / 3600"))
                            .when(narrow, |d| d.child(button(Clear, "消去"))),
                    )
                    .child(if narrow {
                        "作成後に伏図で階・通り芯を編集できます。"
                    } else {
                        "Ctrl＋A で入力欄をクリア　　作成後に伏図で階・通り芯を編集できます。"
                    })
                    .child(
                        row()
                            .child(spacer())
                            .child(button(Back, "戻る"))
                            .child(primary(Create, "作成する")),
                    )
            }
        };
        let hint = if cfg!(windows) {
            "Windows版"
        } else {
            "Web版　このブラウザに自動保存"
        };
        div()
            .w_full()
            .h(px(h))
            .flex()
            .flex_col()
            .track_focus(&self.focus)
            .on_key_down(cx.listener(Self::key))
            .font_family(UI_FONT)
            .text_size(px(14.))
            .line_height(px(20.))
            .text_color(rgb(c.ink))
            .bg(rgb(c.rail))
            .child(top)
            .child(
                div().id("start-page").flex_1().overflow_y_scroll().child(
                    div()
                        .min_h(px((h - 91.).max(350.)))
                        .flex()
                        .flex_col()
                        .items_center()
                        .justify_center()
                        .py(px(16.))
                        .child(body.child(contents)),
                ),
            )
            .child(
                row()
                    .flex_shrink_0()
                    .w_full()
                    .bg(rgb(c.paper))
                    .px(px(20.))
                    .h(px(39.))
                    .child(hint)
                    .when(!narrow, |d| {
                        d.child("　　 Tab　選択　　 Enter　決定　　 F1　操作ガイド")
                    })
                    .child(spacer()),
            )
    }
}
