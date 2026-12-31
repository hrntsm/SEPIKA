use super::*;

mod grid;
mod lists;
mod results;
mod tools;
pub(super) use grid::GridView;

#[derive(Clone, Copy)]
enum Toggle {
    Page(Page),
    Pair,
    Rectangle,
    Selection(Selection),
    Erase,
    Keypad,
    Settings,
    Grid(grid::Nav),
    Digit(&'static str),
    ClearSelection,
    Rank(RankFilter),
    Messages(Option<DiagSeverity>),
}

impl Controls<'_, '_> {
    fn toggle(&self, label: &str, op: Toggle, on: bool) -> Div {
        let c = self.c;
        row()
            .h(px(42.))
            .px(px(6.))
            .rounded(px(9.))
            .cursor_pointer()
            .justify_center()
            .bg(rgb(if on { c.accent } else { c.rail }))
            .text_color(rgb(if on { WHITE } else { c.ink }))
            .child(bold(label))
            .on_mouse_down(
                MouseButton::Left,
                self.cx.listener(move |sh, _: &MouseDownEvent, window, cx| {
                    if sh.preedit.is_some() {
                        return;
                    }
                    let m = &mut sh.mobile;
                    match op {
                        Toggle::Page(p) => {
                            m.dismiss_candidates();
                            m.ranking = None;
                            m.page = if m.page == p { Page::Closed } else { p };
                            if m.page == Page::Review {
                                sh.state.dock = Dock::Review;
                                sh.review.show_findings();
                            } else if sh.state.dock == Dock::Review && m.page != Page::Closed {
                                sh.state.dock = Dock::Command;
                            }
                        }
                        Toggle::Rank(filter) => {
                            if sh.loading || sh.state.ratios().is_none() {
                                return;
                            }
                            let mut rank = ratios::Ranking::new(&sh.state);
                            rank.ids.retain(|&i| {
                                sh.state.member_ratios(i).is_some_and(|r| match filter {
                                    RankFilter::All => true,
                                    RankFilter::Exceeded => ratios::exceeded(&r.peak),
                                    RankFilter::Incomplete => r.peak.incomplete,
                                })
                            });
                            m.filter = filter;
                            m.ranking = Some(rank);
                            m.page = Page::Ranking;
                        }
                        Toggle::Messages(level) => m.messages = level,
                        Toggle::Pair => m.single = !m.single,
                        Toggle::Rectangle => {
                            m.rectangle = !m.rectangle;
                            m.close();
                        }
                        Toggle::ClearSelection => {
                            if sh.loading || sh.editor.tool.is_some() {
                                return;
                            }
                            m.selection = None;
                            m.rectangle = false;
                            m.dismiss_candidates();
                            sh.waiting = None;
                            sh.picking = None;
                            sh.state.commit_pick();
                            sh.state.select([], Selection::Replace);
                            sh.changed(cx);
                            return;
                        }
                        Toggle::Selection(mode) => m.selection = (!on).then_some(mode),
                        Toggle::Grid(nav) => m.grid.navigate(nav),
                        Toggle::Settings => {
                            m.settings = !m.settings && !m.keypad;
                            m.keypad = false;
                        }
                        Toggle::Keypad => {
                            m.keypad = !m.keypad;
                            if m.keypad {
                                window.dismiss_virtual_keyboard();
                            }
                        }
                        Toggle::Digit(digit) => {
                            if m.keypad && sh.keypad_available() {
                                sh.commit_text(None, digit);
                            }
                        }
                        Toggle::Erase => {
                            if !sh.loading && sh.preedit.is_none() {
                                sh.editor.backspace(&mut sh.command);
                            }
                        }
                    }
                    sh.dirty = true;
                    cx.notify();
                }),
            )
    }
    fn key_button(&self, label: &str, a: Action, on: bool) -> Div {
        self.button(label, a, on)
            .h(px(42.))
            .when(!on, |d| d.bg(rgb(self.c.rail)))
    }
    pub(in crate::ui) fn mobile_view(
        &self,
        mut root: Div,
        sh: &Shell,
        f: &Frame,
        panel: Panel,
        w: f32,
    ) -> Div {
        let c = self.c;
        let s = self.s;
        let m = &sh.mobile;
        let mut top = at(0., 0., w, TOP)
            .flex()
            .items_center()
            .px(px(6.))
            .gap(px(4.))
            .bg(rgb(c.bar))
            .child(
                svg()
                    .size(px(27.))
                    .data(crate::icons::squid())
                    .text_color(rgb(WHITE)),
            );
        if w > 610. {
            top = top.child(
                bold(s.project.title.clone())
                    .text_color(rgb(WHITE))
                    .truncate()
                    .flex_1(),
            );
        }
        for v in View::ALL {
            top = top.child(
                self.key_button(v.title(), Action::View(v), s.view == v)
                    .when(w <= 610., |d| d.flex_1()),
            );
        }
        if w >= 700. && (panel.page == Page::Closed || w - panel.area.inspector >= 700.) {
            top = top.child(self.toggle("二図", Toggle::Pair, !m.single));
        }
        if sh.editor.tool.is_none() && sh.editor.guard.is_none() {
            top = top.child(self.toggle(
                "編集",
                Toggle::Page(Page::Details),
                panel.page == Page::Details,
            ));
            top = top.child(self.toggle(
                "作図",
                Toggle::Page(Page::Tools),
                panel.page == Page::Tools,
            ));
        }
        top = top.child(self.key_button("全体", Action::Fit, false));
        if panel.page == Page::Conditions {
            top = at(0., 0., w, TOP)
                .flex()
                .items_center()
                .px(px(12.))
                .bg(rgb(c.bar))
                .text_color(rgb(WHITE))
                .child(bold("地震力条件　標準 EX・EY 共通"));
        } else if sh.editor.tool == Some(Tool::Grid) && sh.editor.guard.is_none() {
            top = self.grid_toolbar(sh, w);
        } else if sh.detail_editor() && w < SIDE_WIDTH && sh.editor.guard.is_none() {
            top = at(0., 0., w, TOP)
                .flex()
                .items_center()
                .px(px(12.))
                .bg(rgb(c.bar))
                .text_color(rgb(WHITE))
                .child(bold(sh.editor.tool.unwrap().name()))
                .child(spacer())
                .child(div().truncate().child(s.summary()));
        }
        root = root.child(top);
        for ((v, _), sheet) in f.panes.iter().zip(&sh.sheets) {
            root = root.child(self.plane(*v, sheet, sh.picking.as_ref()));
        }
        let status = if let Err(err) = &sh.renderer {
            format!("Error　{err}")
        } else if sh.loading {
            "処理中…".to_string()
        } else if m.rectangle
            && panel.page == Page::Closed
            && !sh
                .history
                .first()
                .is_some_and(|s| s.starts_with("Error") || s.starts_with("Warn"))
        {
            "矩形選択　右へ 完全包含 ／ 左へ 交差".into()
        } else {
            sh.history.first().cloned().unwrap_or_else(|| s.summary())
        };
        let mut bottom = f.bottom;
        if let Some(t) = panel.drawing {
            root = root.child(self.drawing_bar(t, &panel, bottom, w));
            bottom += DRAW_BAR;
        }
        root = root.child(
            at(0., bottom, w, STATUS)
                .px(px(8.))
                .py(px(3.))
                .bg(rgb(c.mint))
                .text_color(rgb(
                    if status.starts_with("Error") || status.starts_with("Warn") {
                        HOT
                    } else {
                        c.ink
                    },
                ))
                .truncate()
                .child(status.replace('\n', "　")),
        );
        let mut bar = at(0., bottom + STATUS, w, BAR)
            .flex()
            .items_center()
            .gap(px(4.))
            .px(px(4.))
            .bg(rgb(c.paper));
        let numeric = sh.keypad_available() && panel.area.bottom - panel.area.top >= 180.;
        if panel.page == Page::Conditions {
            bar = bar
                .child(self.key_button("取消", Action::Cancel, false).flex_1())
                .child(
                    self.key_button("適用・再計算", Action::Submit, true)
                        .flex_1(),
                );
        } else if panel.page == Page::Drawing && sh.editor.tool == Some(Tool::Grid) {
            bar = bar.child(self.toggle("表に戻る", Toggle::Grid(grid::Nav::Diagram), true));
        } else if matches!(panel.page, Page::Edit | Page::Drawing) {
            if sh.editor.guard.is_none() {
                bar = bar
                    .child(
                        row()
                            .relative()
                            .flex_1()
                            .min_w(px(0.))
                            .h(px(40.))
                            .bg(rgb(c.mint))
                            .px(px(6.))
                            .on_mouse_down(
                                MouseButton::Left,
                                self.cx.listener(|sh, _: &MouseDownEvent, window, cx| {
                                    sh.mobile.keypad = false;
                                    window.request_virtual_keyboard();
                                    cx.notify();
                                }),
                            )
                            .child(sh.command_input(self.cx))
                            .child(div().truncate().text_ellipsis_start().child(format!(
                                "{}{}│",
                                sh.command,
                                sh.preedit.as_deref().unwrap_or("")
                            ))),
                    )
                    .when(numeric, |d| {
                        d.child(self.toggle("123", Toggle::Keypad, m.keypad))
                    })
                    .child(self.toggle(
                        if w < 440. { "一字" } else { "一字消去" },
                        Toggle::Erase,
                        false,
                    ))
                    .child(if sh.detail_editor() && !sh.editor.draft.ops.is_empty() {
                        self.key_button("修正", Action::Build(Build::Revise), false)
                    } else {
                        self.key_button("消去", Action::Build(Build::Clear), false)
                    })
                    .child(self.key_button(
                        if panel.drawing.is_some_and(Tool::line) && !sh.command.is_empty() {
                            "入力"
                        } else if !sh.editor.draft.ops.is_empty()
                            || (panel.drawing.is_none() && sh.editor.in_progress())
                        {
                            "確定"
                        } else {
                            "確認"
                        },
                        Action::Submit,
                        true,
                    ));
            }
            bar = bar.child(self.key_button(
                if panel.drawing.is_some() {
                    "終了"
                } else {
                    "戻る"
                },
                Action::Build(Build::Cancel),
                false,
            ));
        } else {
            for (label, page) in [
                ("図面", Page::Closed),
                ("部材", Page::Member),
                ("計算", Page::Results),
                ("履歴", Page::Log),
                ("物件", Page::Project),
            ] {
                bar = bar.child(
                    if page == Page::Closed && panel.page == Page::Closed && m.rectangle {
                        self.toggle("矩形終了", Toggle::Rectangle, true)
                    } else {
                        self.toggle(label, Toggle::Page(page), panel.page == page)
                    }
                    .flex_1(),
                );
            }
        }
        root = root.child(bar);
        let mut a = panel.area;
        if panel.page == Page::Edit && numeric && m.keypad {
            a.bottom -= 144.;
            root = root.child(self.numeric_pad(w, &a, sh.editor.tool));
        }
        match panel.page {
            Page::Closed | Page::Drawing => root,
            Page::Member => root.child(self.detail(&a, w)),
            Page::Sections => root.child(self.sections(sh, &a, w)),
            Page::Candidates => root.child(self.candidates(m, &a, w)),
            Page::Ranking => root.child(self.ranking(m, &a, w)),
            Page::Edit if sh.editor.tool == Some(Tool::Grid) && sh.editor.guard.is_none() => {
                root.child(self.touch_grid(sh, &a))
            }
            Page::Edit => root.child(self.build_panel(&a, w, &sh.command)),
            page => {
                let content = match page {
                    Page::Results => self.results(sh),
                    Page::Review => div()
                        .child(self.back_to_results())
                        .child(self.compact_review(sh, a.bottom - a.top)),
                    Page::Notices => self.notices(),
                    Page::Loads => div()
                        .child(self.back_to_results())
                        .child(self.s.result_label())
                        .children(self.source_list()),
                    Page::Project => self.project_menu(sh),
                    Page::Tools => self.drawing_tools(sh),
                    Page::Details => self.detail_tools(sh),
                    Page::Conditions => self.compact_review(sh, a.bottom - a.top),
                    Page::Run | Page::Report => div()
                        .child(self.toggle("計算に戻る", Toggle::Page(Page::Results), false))
                        .child(if page == Page::Run {
                            self.calculation_rows(sh)
                        } else {
                            self.output_rows()
                        }),
                    Page::Log => self.messages(sh),
                    _ => unreachable!(),
                };
                root.child(
                    at(w - a.inspector, a.top, a.inspector, a.bottom - a.top)
                        .id(if page == Page::Review {
                            sh.review.compact_scroll_key()
                        } else {
                            ("mobile-panel", page as usize)
                        })
                        .overflow_y_scroll()
                        .bg(rgb(c.paper))
                        .p(px(10.))
                        .child(content),
                )
            }
        }
    }

    fn numeric_pad(&self, w: f32, a: &Frame, tool: Option<Tool>) -> Div {
        let mut pad = at(w - a.inspector, a.bottom, a.inspector, 144.)
            .flex()
            .flex_col()
            .gap(px(4.))
            .p(px(5.))
            .bg(rgb(self.c.paper));
        for (keys, prefix, operator) in [
            (["7", "8", "9", "-", "/"], "@", "+="),
            (["4", "5", "6", ".", ","], "#", "-="),
            (["1", "2", "3", "0", "00"], "uv ", "*="),
        ] {
            let mut line = row().gap(px(4.));
            for key in keys {
                line = line.child(self.toggle(key, Toggle::Digit(key), false).flex_1());
            }
            if tool == Some(Tool::Grid) {
                line = line.child(
                    self.toggle(operator, Toggle::Digit(operator), false)
                        .flex_1(),
                );
            } else if tool.is_some_and(Tool::line) {
                line = line.child(self.toggle(prefix, Toggle::Digit(prefix), false).flex_1());
            }
            pad = pad.child(line);
        }
        pad
    }
    fn history_controls(&self, sh: &Shell) -> Div {
        let mut buttons = row().gap(px(8.));
        for (label, redo) in [("元に戻す", false), ("やり直し", true)] {
            let button = if !sh.loading && self.s.project.can_history(redo) {
                self.key_button(label, Action::Build(Build::History(redo)), false)
            } else {
                row().h(px(42.)).justify_center().child(label).opacity(0.45)
            };
            buttons = buttons.child(button.flex_1());
        }
        buttons
    }
    fn results(&self, sh: &Shell) -> Div {
        let s = self.s;
        let line = || row().flex_wrap();
        let mut plots = line().child(self.key_button("DLを計算", Action::Tool("応力解析"), false));
        use ForceComponent::{My, Mz, N, Qy, Qz};
        for plot in [
            Plot::Force(Mz),
            Plot::Force(Qy),
            Plot::Force(My),
            Plot::Force(Qz),
            Plot::Force(N),
            Plot::Deformation,
        ] {
            plots = plots.child(self.key_button(
                plot.label(),
                Action::Plot(plot),
                s.stage == 3 && s.plot == plot,
            ));
        }
        let period = line()
            .child(self.key_button("一括検定", Action::Check, true))
            .child(self.key_button(
                "長期",
                Action::Period(false),
                s.stage == 4 && !s.short_checks,
            ))
            .child(self.key_button("短期", Action::Period(true), s.stage == 4 && s.short_checks))
            .child(self.key_button("詳細図", Action::Detail(true), s.detail));
        let records = line()
            .child(self.toggle("計算実行・記録", Toggle::Page(Page::Run), false))
            .child(self.toggle("計算書・図面", Toggle::Page(Page::Report), false));
        let note = "表示用の検定比図と応力図は計算書に収録されません。記録の更新は「計算実行・記録」から行います。";
        div()
            .flex()
            .flex_col()
            .gap(px(9.))
            .child(bold("検定比図"))
            .child(period)
            .children(self.lesson_rows(sh))
            .when(s.ratios().is_some(), |d| {
                d.child(
                    line()
                        .child(self.toggle("検定比一覧", Toggle::Rank(RankFilter::All), false))
                        .child(self.toggle("超過", Toggle::Rank(RankFilter::Exceeded), false))
                        .child(self.toggle(
                            "未検定あり",
                            Toggle::Rank(RankFilter::Incomplete),
                            false,
                        )),
                )
            })
            .child(
                line()
                    .child(self.toggle("モデル診断・層応答", Toggle::Page(Page::Review), false))
                    .when(s.project.ratios.is_some(), |d| {
                        d.child(self.toggle("検定の診断", Toggle::Page(Page::Notices), false))
                    }),
            )
            .child(bold("応力・変形・反力図"))
            .child(plots)
            .child(self.plot_controls())
            .child(records)
            .child(note)
    }

    fn project_menu(&self, sh: &Shell) -> Div {
        let s = self.s;
        let m = &sh.mobile;
        let line = || row().flex_wrap();
        let files = line()
            .child(self.key_button("スタート", Action::Home, false))
            .child(self.key_button("OVIKA保存", Action::Build(Build::Save(false)), true))
            .child(self.key_button(
                "お問い合わせ",
                Action::Contact(contact::Source::Screen),
                false,
            ));
        let select = line()
            .child(self.toggle("矩形", Toggle::Rectangle, m.rectangle))
            .child(self.key_button("貫通", Action::Through, s.through))
            .child(self.toggle(
                "追加",
                Toggle::Selection(Selection::Add),
                matches!(m.selection, Some(Selection::Add)),
            ))
            .child(self.toggle(
                "除外",
                Toggle::Selection(Selection::Remove),
                matches!(m.selection, Some(Selection::Remove)),
            ));
        let layers = line()
            .child(self.key_button("建物入力", Action::Stage(0), s.stage == 0))
            .child(self.key_button("寸法線", Action::Dimensions, s.dimensions))
            .child(self.key_button("符号", Action::Labels, s.labels));
        let guide = "タップで選択、長押しで部材情報。1本指で移動・立体図の回転、2本指で移動・拡大縮小。ダブルタップで拡大。";
        div()
            .flex()
            .flex_col()
            .gap(px(9.))
            .child(bold(s.project.title.clone()))
            .child(files)
            .child(bold("選択"))
            .child(select.child(self.toggle("選択解除", Toggle::ClearSelection, false)))
            .child(guide)
            .child(layers)
            .child(self.key_button("断面リスト", Action::Dock(Dock::Sections), false))
            .child(bold(s.summary()))
            .when(s.selected.is_some(), |d| {
                d.child(self.key_button(
                    "断面寸法を変更",
                    Action::Build(Build::Begin(Tool::Resize)),
                    false,
                ))
            })
    }
}
