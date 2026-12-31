use super::*;
use crate::editing::batch::Pick;

const CHANGE_ROWS: usize = 20;

#[derive(Default)]
pub(in crate::ui::mobile) struct GridView {
    options: bool,
    extend: bool,
    column: usize,
    change: usize,
    pub(in crate::ui::mobile) diagram: bool,
}

#[derive(Clone, Copy)]
pub(super) enum Nav {
    Options,
    Extend,
    Column(usize),
    Change(usize),
    Diagram,
}

impl GridView {
    pub(super) fn navigate(&mut self, nav: Nav) {
        match nav {
            Nav::Options => self.options = !self.options,
            Nav::Extend => self.extend = !self.extend,
            Nav::Column(i) => self.column = i,
            Nav::Change(i) => self.change = i,
            Nav::Diagram => self.diagram = !self.diagram,
        }
    }
}

impl Mobile {
    pub(in crate::ui) fn follow_column(&mut self, col: usize) {
        self.grid.column = col;
    }

    pub(in crate::ui) fn grid_pick(&mut self, op: Pick) {
        let g = &mut self.grid;
        g.change = 0;
        g.extend = false;
        match op {
            Pick::Page(_) | Pick::Filter => *g = GridView::default(),
            Pick::Cell(_, col, _) | Pick::Column(col) => g.column = col,
            Pick::End(_) => {}
            Pick::Row(..) => {
                g.diagram = true;
                self.keypad = false;
            }
            _ => g.options = false,
        }
    }
}

impl Controls<'_, '_> {
    pub(super) fn grid_toolbar(&self, sh: &Shell, w: f32) -> Div {
        let f = &sh.editor.sheet;
        let g = &sh.mobile.grid;
        let bar = at(0., 0., w, TOP)
            .flex()
            .items_center()
            .px(px(5.))
            .gap(px(4.))
            .bg(rgb(self.c.bar));
        let nav = |s: &str, n, on| self.toggle(s, Toggle::Grid(n), on);
        if g.diagram {
            return bar
                .child(nav("表に戻る", Nav::Diagram, false))
                .child(self.key_button("全体", Action::Fit, false))
                .child(
                    div()
                        .flex_1()
                        .truncate()
                        .text_color(rgb(WHITE))
                        .child(self.s.summary()),
                );
        }
        if !sh.editor.draft.ops.is_empty() {
            let page = g
                .change
                .min(f.changes.len().saturating_sub(1) / CHANGE_ROWS);
            let pages = f.changes.len().div_ceil(CHANGE_ROWS).max(1);
            return bar
                .child(
                    bold(format!("変更前 → 変更後　{} / {pages}", page + 1)).text_color(rgb(WHITE)),
                )
                .child(spacer())
                .when(page > 0, |d| {
                    d.child(nav("前", Nav::Change(page - 1), false))
                })
                .when(page + 1 < pages, |d| {
                    d.child(nav("次", Nav::Change(page + 1), false))
                });
        }
        if f.rows.is_empty() {
            return bar.child(bold("表設定").text_color(rgb(WHITE)));
        }
        let bar = bar.child(nav(
            if g.options {
                "表に戻る"
            } else {
                "表設定"
            },
            Nav::Options,
            g.options,
        ));
        if g.options {
            return bar.child(bold(f.page.name()).text_color(rgb(WHITE)));
        }
        let cols = batch::visible_columns(w, f.grid.cols, g.column);
        bar.child(nav("範囲", Nav::Extend, g.extend))
            .child(self.key_button("現値", Action::Build(Build::Grid(Pick::Edit)), false))
            .child(nav("図面", Nav::Diagram, false))
            .child(spacer())
            .when(cols.start > 0, |d| {
                d.child(nav(
                    "前列",
                    Nav::Column(cols.start.saturating_sub(cols.len())),
                    false,
                ))
            })
            .when(cols.end < f.grid.cols, |d| {
                d.child(nav("次列", Nav::Column(cols.end), false))
            })
    }

    pub(super) fn touch_grid(&self, sh: &Shell, a: &Frame) -> impl IntoElement + use<> {
        let f = &sh.editor.sheet;
        let g = &sh.mobile.grid;
        let h = a.bottom - a.top;
        let panel = at(0., a.top, a.inspector, h)
            .bg(rgb(self.c.paper))
            .overflow_hidden();
        if !sh.editor.draft.ops.is_empty() {
            let page = g
                .change
                .min(f.changes.len().saturating_sub(1) / CHANGE_ROWS);
            return panel
                .id(("touch-changes", page))
                .overflow_y_scroll()
                .p(px(10.))
                .child(bold(sh.editor.draft.text.clone()).text_color(rgb(HOT)))
                .children(
                    f.changes
                        .iter()
                        .skip(page * CHANGE_ROWS)
                        .take(CHANGE_ROWS)
                        .map(|text| {
                            div()
                                .p(px(8.))
                                .border_b_1()
                                .border_color(rgb(self.c.line))
                                .child(text.clone())
                        }),
                );
        }
        if g.options || f.rows.is_empty() {
            return panel
                .id("touch-table-options")
                .overflow_y_scroll()
                .p(px(10.))
                .when(f.rows.is_empty(), |d| {
                    d.child(bold(
                        "対象行がありません。表の種類または絞り込みを変更してください。",
                    ))
                })
                .child(self.grid_fields());
        }
        let p = &self.s.project;
        let r = f.grid.rect();
        let (rows, cols) = (r.r1 - r.r0 + 1, r.c1 - r.c0 + 1);
        let headers = f.page.headers();
        let label = if rows == 1 && cols == 1 {
            format!(
                "{}　{}　{}　{}",
                f.page.name(),
                f.title(p, r.r0),
                headers[r.c0],
                f.value(p, r.r0, r.c0)
            )
        } else {
            format!(
                "{}　{}行 × {}列　{} ～ {}",
                f.page.name(),
                rows,
                cols,
                headers[r.c0],
                headers[r.c1]
            )
        };
        let visible = batch::visible_columns(a.inspector, f.grid.cols, g.column);
        let outside = r.c1 < visible.start || r.c0 >= visible.end;
        panel
            .id("touch-table")
            .child(
                row()
                    .h(px(32.))
                    .px(px(7.))
                    .bg(rgb(self.c.mint))
                    .when(outside, |d| {
                        d.child(bold("選択は表示外　").text_color(rgb(HOT)))
                    })
                    .child(div().truncate().child(label)),
            )
            .child(self.table_rows(sh, h - 32., visible, g.extend))
    }
}
