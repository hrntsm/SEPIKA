use super::*;

impl Form {
    pub(in crate::ui) fn view(&self, shell: &Shell, w: f32, h: f32, cx: &Context<Shell>) -> Div {
        let c = Colors::new(&shell.state);
        let narrow = w < 920.;
        let button = |title: &str, op: Op, active: bool| {
            row()
                .px(px(if narrow { 6. } else { 12. }))
                .h(px(32.))
                .rounded(px(8.))
                .cursor_pointer()
                .bg(rgb(if active { c.accent } else { WHITE }))
                .text_color(rgb(if active { WHITE } else { c.ink }))
                .hover(move |d| d.bg(rgb(if active { c.bar } else { c.mint })))
                .on_mouse_down(
                    MouseButton::Left,
                    cx.listener(move |sh, _: &MouseDownEvent, _, cx| sh.contact_op(op, cx)),
                )
                .child(bold(title))
        };
        let width = if narrow {
            (w - 20.).max(0.)
        } else {
            (w - 48.).min(1080.)
        };
        let card = || {
            div()
                .flex()
                .flex_col()
                .gap(px(9.))
                .p(px(18.))
                .rounded(px(12.))
                .bg(rgb(c.paper))
        };
        let side_width = if narrow { width } else { width * 0.39 };
        let content = || {
            card()
                .w(px(if narrow {
                    width
                } else {
                    width - side_width - 16.
                }))
                .min_w(px(0.))
        };
        let mut main = row()
            .when(narrow, |d| d.flex_col())
            .w_full()
            .items_start()
            .gap(px(16.));
        let mut footer = row().w(px(width)).gap(px(9.));
        if self.preview {
            let issue = self.draft.issue();
            let long = issue.link().1;
            let instruction = "長文のため件名だけを開き、本文をコピーします。GitHub の本文欄に貼り付けてください。";
            main = main.child(
                content()
                    .child(bold("GitHub に渡す内容").text_color(rgb(c.accent)))
                    .when(long, |d| {
                        d.child(div().bg(rgb(PEACH)).p(px(10.)).child(instruction))
                    })
                    .child(bold(issue.title).text_size(px(18.)))
                    .child(div().child(issue.body)),
            );
            footer = footer
                .child(button(
                    if narrow { "戻る" } else { "編集に戻る" },
                    Op::Preview,
                    false,
                ))
                .child(spacer())
                .child(button(
                    if long {
                        "本文をコピー"
                    } else {
                        "内容をコピー"
                    },
                    Op::Copy,
                    false,
                ))
                .child(button(
                    if narrow {
                        "GitHub へ"
                    } else if long {
                        "本文をコピーして GitHub を開く"
                    } else {
                        "GitHub で確認"
                    },
                    Op::Open,
                    true,
                ));
        } else {
            let mut edit = content()
                .child(bold("種類").text_color(rgb(c.accent)))
                .child(
                    row().flex_wrap().gap(px(6.)).children(
                        KINDS
                            .iter()
                            .enumerate()
                            .map(|(i, k)| button(k, Op::Select(i), i == self.draft.kind)),
                    ),
                );
            for (i, label) in LABELS.iter().enumerate() {
                let active = i == self.field;
                let value = &self.draft.fields[i];
                let placeholder = [
                    "例　腰壁が付く区間の剛性について",
                    "どの条件で何が起きましたか。ご自身の言葉でお書きください。",
                    "単位、荷重組合せ、架空の入力例、規準の版・条項など",
                ];
                let selected = active && self.select_all && shell.preedit.is_none();
                let contents = if selected {
                    value.clone()
                } else if active {
                    self.composing(&format!("{}│", shell.preedit.as_deref().unwrap_or("")))
                } else if value.is_empty() {
                    placeholder[i].into()
                } else {
                    value.clone()
                };
                edit = edit.child(bold(*label).mt(px(5.))).child(
                    div()
                        .relative()
                        .w_full()
                        .bg(rgb(if selected { c.mint } else { WHITE }))
                        .min_h(px(if i == 0 { 40. } else { 92. }))
                        .rounded(px(7.))
                        .border_1()
                        .border_color(rgb(if active { c.accent } else { c.line }))
                        .p(px(9.))
                        .cursor_text()
                        .text_color(rgb(if !active && value.is_empty() {
                            0x64756f
                        } else {
                            c.ink
                        }))
                        .on_mouse_down(
                            MouseButton::Left,
                            cx.listener(move |sh, _: &MouseDownEvent, _, cx| {
                                sh.contact_op(Op::Focus(i), cx)
                            }),
                        )
                        .when(active, |d| d.child(shell.command_input(cx)))
                        .child(contents),
                );
            }
            main = main.child(
                edit.child(
                    div()
                        .text_size(px(12.))
                        .child("Tab　入力欄の移動　　Enter　改行　　Ctrl＋Enter　内容を確認"),
                ),
            );
            footer = footer
                .child(button("閉じる", Op::Close, false))
                .child(spacer())
                .child(button("内容をコピー", Op::Copy, false))
                .child(button("内容を確認", Op::Preview, true));
        }
        let mut side = card().w(px(side_width)).min_w(px(0.));
        if !self.preview {
            side = side
                .child(bold("報告に含める情報").text_color(rgb(c.accent)))
                .child("計算条件や診断は選んだ項目だけを含めます。");
            for (i, e) in self.draft.evidence.iter().enumerate() {
                side = side.child(
                    div()
                        .rounded(px(7.))
                        .bg(rgb(if e.included { c.mint } else { WHITE }))
                        .p(px(9.))
                        .cursor_pointer()
                        .on_mouse_down(
                            MouseButton::Left,
                            cx.listener(move |sh, _: &MouseDownEvent, _, cx| {
                                sh.contact_op(Op::Include(i), cx)
                            }),
                        )
                        .child(
                            bold(format!(
                                "{}　{}",
                                if e.included { "☑" } else { "□" },
                                e.label
                            ))
                            .text_color(rgb(c.accent)),
                        )
                        .child(div().mt(px(4.)).text_size(px(12.)).child(e.text.clone())),
                );
            }
        }
        if !self.preview || self.image.is_some() {
            side = side.child(
                bold("画面の添付（任意）")
                    .mt(px(6.))
                    .text_color(rgb(c.accent)),
            );
        }
        if let Some(image) = &self.image {
            let help = "画像は自動送信されません。GitHub で本文を確認した後に画像をコピーし、貼り付けてください。";
            side = side
                .child(
                    gpui::img(image.clone())
                        .object_fit(gpui::ObjectFit::Contain)
                        .w_full()
                        .h(px(182.)),
                )
                .child(help)
                .child(
                    row()
                        .child(button("画像をコピー", Op::CopyImage, false))
                        .child(button("除外", Op::Remove, false)),
                );
        } else if !self.preview {
            side=side.child("必要な範囲を切り取ってから開き、下のボタンで PNG を確認できます。Windows は Win＋Shift＋S。")
                .child(button("クリップボードの画像を確認",Op::Image,false));
        }
        let warning = "公開権限のない他社資料・画面や実物件の情報は含めないでください。脆弱性は公開せず管理者へご連絡ください。";
        side = side.child(
            div()
                .bg(rgb(PEACH))
                .p(px(10.))
                .rounded(px(7.))
                .child(bold("投稿は一般公開されます").text_color(rgb(HOT)))
                .child(div().mt(px(4.)).child(warning)),
        );
        if self.preview {
            side = side.child("GitHub を開くと入力内容が URL に含まれ、履歴に残る場合があります。ログイン後、GitHub で投稿を確定します。");
        }
        div()
            .size_full()
            .flex()
            .flex_col()
            .items_center()
            .bg(rgb(c.rail))
            .text_color(rgb(c.ink))
            .font_family(UI_FONT)
            .text_size(px(14.))
            .line_height(px(21.))
            .track_focus(&shell.focus)
            .on_key_down(cx.listener(Shell::key))
            .child(
                row()
                    .h(px(54.))
                    .w_full()
                    .px(px(24.))
                    .bg(rgb(c.bar))
                    .text_color(rgb(WHITE))
                    .child(
                        bold(if narrow {
                            "お問い合わせ"
                        } else {
                            "S E P I K A　│　ご意見・お問い合わせ"
                        })
                        .text_size(px(17.)),
                    )
                    .child(spacer())
                    .child(if self.preview {
                        "2 / 2　公開前の確認"
                    } else {
                        "1 / 2　内容の入力"
                    }),
            )
            .child(
                div()
                    .id(if self.preview {
                        "contact-review"
                    } else {
                        "contact-edit"
                    })
                    .h(px((h - 144.).max(0.)))
                    .w_full()
                    .overflow_y_scroll()
                    .child(
                        div()
                            .w(px(width))
                            .mx_auto()
                            .py(px(16.))
                            .child(main.child(side)),
                    ),
            )
            .child(
                div()
                    .h(px(27.))
                    .w(px(width))
                    .text_color(rgb(HOT))
                    .child(self.note.clone()),
            )
            .child(footer)
    }
}
