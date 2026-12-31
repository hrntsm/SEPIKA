use super::*;
use crate::editing::batch::{self as edit, End, Page, Pick as P};
use anyhow::{Result, ensure};
use gpui::{ClipboardItem, uniform_list};
use sepika_app::grid::CellRef;

const TOUCH_LABEL_WIDTH_PX: f32 = 135.;

#[cfg(any(test, target_arch = "wasm32"))]
pub(super) fn visible_columns(width_px: f32, total: usize, start: usize) -> std::ops::Range<usize> {
    let count = (((width_px - TOUCH_LABEL_WIDTH_PX) / 120.) as usize).max(1);
    let first = (start.min(total.saturating_sub(1)) / count) * count;
    first..total.min(first + count)
}

impl Shell {
    fn edit_grid_cell(&mut self) {
        self.editor.reset_draft();
        let f = &mut self.editor.sheet;
        let cell = f.grid.anchor;
        self.command = f.value(&self.state.project, cell.row, cell.col);
        f.editing = true;
    }

    pub(super) fn grid_pick(&mut self, pick: P, cx: &mut Context<Self>) -> Result<String> {
        self.editor.reset_draft();
        self.command.clear();
        self.state.dock = Dock::Command;
        let f = &mut self.editor.sheet;
        f.editing = false;
        if f.revision != edit::revision(&self.state) {
            f.reset(&self.state, f.page, f.filtered);
            return Ok("モデルが変わったため表示を更新しました".into());
        }
        #[cfg(target_arch = "wasm32")]
        if self.mobile.active {
            self.mobile.grid_pick(pick);
        }
        match pick {
            P::Page(page) => {
                f.reset(&self.state, page, f.filtered);
                self.table_scroll = Default::default();
            }
            P::Filter => {
                f.reset(&self.state, f.page, !f.filtered);
                self.table_scroll = Default::default();
            }
            P::Edit => {
                ensure!(!f.rows.is_empty(), "表示行がありません");
                self.edit_grid_cell();
            }
            P::End(end) => f.end = end,
            P::Cell(row, col, extend) => f.grid.click(CellRef { row, col }, extend),
            P::All => f.grid.select_all(),
            P::Column(i) => f.grid.select_col(i, false),
            P::Row(i, shift, ctrl) => {
                let ids = f.linked(&self.state.project, i);
                let first = ids.first().copied();
                self.state.select(ids, Selection::modifiers(shift, ctrl));
                if let Some(j) = first {
                    self.state.locate(j);
                }
                self.sheets.clear();
            }
            P::CopyList => {
                let text = f.keyed_tsv(&self.state)?;
                cx.write_to_clipboard(ClipboardItem::new_string(text));
                return Ok("選択範囲を階・符号・断面位置・部材番号付きでコピーしました。割当断面列を編集してください".into());
            }
            P::ImportList => {
                let text = cx
                    .read_from_clipboard()
                    .and_then(|v| v.text())
                    .ok_or_else(|| anyhow::anyhow!("クリップボードに一覧がありません"))?;
                self.editor.draft = f.import_list(&self.state, &text)?;
                return Ok(format!("{}　Enter で一括確定", self.editor.draft.text));
            }
            P::Reference => {
                ensure!(!f.rows.is_empty(), "表示行がありません");
                f.reference = Some(f.grid.anchor.row);
                return Ok("参照行を記録しました。反映先のセル範囲を選択してください".into());
            }
            P::Fill => {
                let r = f
                    .reference
                    .ok_or_else(|| anyhow::anyhow!("参照行を選んでください"))?;
                let rect = f.grid.rect();
                let text = (rect.c0..=rect.c1)
                    .map(|c| f.value(&self.state.project, r, c))
                    .collect::<Vec<_>>()
                    .join("\t");
                self.editor.draft = f.paste(&self.state, &text)?;
                return Ok(self.editor.draft.text.clone());
            }
        }
        Ok(String::new())
    }

    pub(super) fn grid_key(&mut self, e: &KeyDownEvent, cx: &mut Context<Self>) -> bool {
        if self.loading {
            return true;
        }
        let k = &e.keystroke;
        let key = k.key.as_str();
        let ctrl = k.modifiers.control;
        let f = &self.editor.sheet;
        if f.revision != edit::revision(&self.state) {
            self.run(Action::Build(Build::Grid(P::Page(f.page))), cx);
            return true;
        }
        if ctrl {
            match key {
                "c" => match f.tsv(&self.state.project) {
                    Ok(text) => cx.write_to_clipboard(ClipboardItem::new_string(text)),
                    Err(e) => self.log(format!("Error　{e}")),
                },
                "v" => {
                    if let Some(text) = cx.read_from_clipboard().and_then(|v| v.text()) {
                        self.editor.reset_draft();
                        self.command.clear();
                        match self.editor.sheet.paste(&self.state, &text) {
                            Ok(d) => {
                                self.log(format!("Info　{}　Enter で確定", d.text));
                                self.editor.draft = d;
                            }
                            Err(e) => self.log(format!("Error　{e}")),
                        }
                    }
                }
                "a" if self.command.is_empty() => self.run(Action::Build(Build::Grid(P::All)), cx),
                _ => return false,
            }
        } else {
            match key {
                "f2" if !f.rows.is_empty() => self.run(Action::Build(Build::Grid(P::Edit)), cx),
                "escape" if !self.command.is_empty() || self.editor.in_progress() => {
                    self.editor.reset_draft();
                    self.editor.sheet.editing = false;
                    self.command.clear();
                }
                "enter"
                    if self.command.is_empty()
                        && !self.editor.in_progress()
                        && !f.rows.is_empty() =>
                {
                    self.edit_grid_cell();
                }
                "tab" if !self.command.is_empty() || self.editor.in_progress() => {
                    self.run(Action::Submit, cx);
                }
                "left" | "right" | "up" | "down" | "tab" => {
                    let (dr, dc) = match key {
                        "left" => (0, -1),
                        "up" => (-1, 0),
                        "down" => (1, 0),
                        "tab" if k.modifiers.shift => (0, -1),
                        _ => (0, 1),
                    };
                    self.command.clear();
                    self.editor.reset_draft();
                    let f = &mut self.editor.sheet;
                    f.editing = false;
                    f.grid.active = true;
                    f.grid
                        .move_cursor(dr, dc, key != "tab" && k.modifiers.shift);
                    #[cfg(target_arch = "wasm32")]
                    self.mobile.follow_column(f.grid.cursor.col);
                    self.table_scroll
                        .scroll_to_item(f.grid.cursor.row, gpui::ScrollStrategy::Center);
                }
                _ => {
                    if self.editor.sheet.editing && (key == "backspace" || k.key_char.is_some()) {
                        self.editor.sheet.editing = false;
                        self.command.clear();
                    }
                    return false;
                }
            }
        }
        self.dirty = true;
        cx.notify();
        true
    }
}
impl Controls<'_, '_> {
    pub(super) fn transfer_fields(&self) -> Div {
        let f = &self.editor.transfer;
        let btn = |name: &str, action, on| {
            self.button(name, Action::Build(action), on)
                .px(px(5.))
                .my(px(2.))
        };
        let mut p = div()
            .child(bold(format!("{} から複製", self.s.project.level(f.from))))
            .child(
                row()
                    .child(btn("階全体", Build::CopyScoped(false), !f.scoped))
                    .child(btn("図上の選択範囲", Build::CopyScoped(true), f.scoped)),
            )
            .child(bold("複製先（複数可）"));
        let mut levels = row().flex_wrap();
        for (i, story) in self.s.project.model().stories.iter().enumerate() {
            if i != f.from {
                levels = levels.child(btn(&story.name, Build::CopyTo(i), f.to.contains(&i)));
            }
        }
        p = p
            .child(levels)
            .child(
                row()
                    .flex_wrap()
                    .child(btn("既存へ反映", Build::CopyPlacement(false), !f.placement))
                    .child(btn("配置を複製", Build::CopyPlacement(true), f.placement)),
            )
            .child(if f.placement {
                "新設候補を緑で表示します。一覧で選んだ候補は橙色です。新設材の断面は下で選択します。"
            } else {
                "柱・大梁の配置を維持し、選択した項目だけ反映します。"
            });
        let links = f.link_rows(self.s);
        if !links.is_empty() {
            p = p.child(bold(format!("連動の影響範囲　{} 件", links.len())));
            if links.len() > 30 {
                p = p.child("先頭30件を表示。図上で部材を選ぶと絞り込めます。");
            }
            for (i, text) in links.into_iter().take(30) {
                let action = if self.s.project.model().story_links[i].active {
                    "個別にする"
                } else {
                    "再連動"
                };
                p = p.child(
                    div()
                        .child(text)
                        .child(btn(action, Build::CopyLink(i), false)),
                );
            }
        }
        for (k, label) in edit::ITEMS.iter().enumerate() {
            p = p.child(bold(*label).mt(px(6.))).child(
                row().flex_wrap().children(
                    [
                        "対象外",
                        "空きだけ",
                        "値を更新",
                        "元に揃える",
                        "連動・再連動",
                        "個別にする",
                    ]
                    .into_iter()
                    .take(if k < 3 { 6 } else { 4 })
                    .enumerate()
                    .map(|(i, name)| {
                        btn(name, Build::CopyMode(k, i), f.modes[k] == edit::MODES[i])
                    }),
                ),
            );
        }
        if f.modes[5..8].iter().any(|m| *m != edit::MODES[0]) {
            p = p.child(bold("選択外にも使う断面")).child(
                row().flex_wrap().children(
                    ["保留", "使用箇所全体", "別符号"]
                        .into_iter()
                        .enumerate()
                        .map(|(i, label)| btn(label, Build::CopyShared(i), f.shared == i)),
                ),
            );
            if f.shared == 2 {
                p = p.child("コマンド欄に新しい符号を入力します。");
            }
        }
        p.child("連動は主架構の断面割当・個別回転・部材荷重が対象です。元に揃えた後、先で変更した項目だけ個別になります。")
        .child("範囲指定では小梁・床板、間柱・壁版を領域単位で扱います。外周の柱梁は別途選択します。支持不足は領域ごと保留します。")
    }
    pub(super) fn grid_fields(&self) -> Div {
        let f = &self.editor.sheet;
        let btn = |name: &str, pick, on| {
            self.panel_button(name, Action::Build(Build::Grid(pick)), on)
                .my(px(2.))
        };
        let mut p =
            div()
                .child(row().flex_wrap().children(
                    Page::ALL.map(|page| btn(page.name(), P::Page(page), page == f.page)),
                ))
                .child(
                    row()
                        .child(btn(
                            if f.filtered {
                                "全行を表示"
                            } else {
                                "図の選択で絞る"
                            },
                            P::Filter,
                            f.filtered,
                        ))
                        .child(format!("　{} 行", f.rows.len())),
                );
        if f.page == Page::Ends {
            let mut ends = row()
                .flex_wrap()
                .child(btn("i 端", P::End(End::I), f.end == End::I))
                .child(btn("j 端", P::End(End::J), f.end == End::J));
            for (i, axis) in self
                .s
                .project
                .axes
                .iter()
                .enumerate()
                .filter(|(_, a)| a.line.is_some())
            {
                ends = ends.child(btn(
                    &format!("{}端", axis.name),
                    P::End(End::Axis(i)),
                    f.end == End::Axis(i),
                ));
            }
            p = p.child(ends);
        }
        if f.page == Page::Sections && !self.compact {
            p = p
                .child(
                    row()
                        .child(btn("一覧コピー", P::CopyList, false))
                        .child(btn("一覧取込", P::ImportList, false)),
                )
                .child(div().child(
                    "選択範囲をキー付きでコピー。取込は表の行順に関係なく表示行に照合します。",
                ));
        }
        let help = match f.page {
            Page::Nodes => {
                "局所的な移動量は +=100 などで指定。単位 mm。自動生成した取付節点は対象外です。"
            }
            Page::Sections => {
                "断面番号 #12 または符号。符号は所属階を優先。- で解除、端部は中央に追従します。"
            }
            Page::Ends => "fix（剛接）、pin（ピン）、正の回転ばね値 N·mm/rad、auto（継承）。",
            Page::Factors => "曲げ・せん断・軸・ねじりの順。正の倍率、- で 1 に戻す。",
            Page::Properties => {
                "標準材料は参照のみ。自作材料の物性は共有先すべてに反映します。指定書の基準強度は対象鉄筋のみ、- で解除。"
            }
            Page::Materials => {
                "物件内の材料名。auto で標準に戻す。- で解除。共有断面の全使用箇所に反映します。"
            }
            Page::Rules => {
                "建物・階ごとの主材料の標準。物件内の材料名、- で解除。用途別指定は維持します。"
            }
            Page::Point => "手入力の集中荷重の大きさ N。方向と載荷位置は保持します。",
            Page::Distributed => {
                "手入力の分布強度 N/mm。全長等分布は両列に同じ値を入力してください。"
            }
            Page::Nodal => "登録済みの手入力荷重のみ。力は N、モーメントは N·mm。",
        };
        p = p.child(div().my(px(5.)).child(help));
        if !f.rows.is_empty() {
            let r = f.grid.rect();
            let value = f.value(&self.s.project, r.r0, r.c0);
            let mixed = (r.r0..=r.r1)
                .any(|i| (r.c0..=r.c1).any(|j| f.value(&self.s.project, i, j) != value));
            p = p.child(bold(format!(
                "{}行 × {}列　{}",
                r.r1 - r.r0 + 1,
                r.c1 - r.c0 + 1,
                if mixed { "混在" } else { &value }
            )));
        }
        p = p.child(
            row()
                .child(btn("参照行にする", P::Reference, false))
                .child(btn("選択欄に複写", P::Fill, false)),
        );
        if let Some(i) = f.reference {
            p = p.child(format!("参照元　{}", f.title(&self.s.project, i)));
        }
        p.child(if self.compact { "セルを選び「範囲」で終点まで選択。列名で列全体、対象名で図面上の部材を選択します。数値欄の +=、-=、*=、/= は現在値に適用します。" } else { "Ctrl+C / V で TSV。空欄は維持。数値欄の +=、-=、*=、/= は現在値に適用します。" })
    }

    pub(super) fn input_rows(&self, shell: &Shell, height: f32) -> Div {
        self.table_rows(shell, height, 0..shell.editor.sheet.grid.cols, false)
    }

    pub(super) fn table_rows(
        &self,
        shell: &Shell,
        height: f32,
        columns: std::ops::Range<usize>,
        extend: bool,
    ) -> Div {
        let compact = self.compact;
        let header_h = if compact { 44. } else { 27. };
        let label_w = if compact { TOUCH_LABEL_WIDTH_PX } else { 155. };
        let c = self.c;
        let owner = self.cx.entity();
        let sheet = &shell.editor.sheet;
        let copy = shell.editor.tool == Some(Tool::Copy);
        let preview = !sheet.changes.is_empty();
        let count = if copy {
            shell.editor.transfer.details.len()
        } else if preview {
            sheet.changes.len()
        } else {
            sheet.rows.len()
        };
        let header = if copy {
            row().children(
                ["階", "通り", "部材", "項目", "変更前", "変更後", "理由"]
                    .map(|v| bold(v).flex_1()),
            )
        } else if preview {
            row().child(bold("変更前 → 変更後　Enter で一括確定 ／ Esc で戻る"))
        } else {
            row()
                .child(
                    self.panel_button(
                        if compact { "全選択" } else { "対象" },
                        Action::Build(Build::Grid(P::All)),
                        false,
                    )
                    .w(px(label_w)),
                )
                .children(columns.clone().map(|i| {
                    self.panel_button(
                        sheet.page.headers()[i],
                        Action::Build(Build::Grid(P::Column(i))),
                        false,
                    )
                    .flex_1()
                    .min_w(px(0.))
                    .when(compact, |d| d.px(px(2.)).text_size(px(12.)))
                }))
        };
        let mut out = div().child(header.h(px(header_h)).bg(rgb(c.rail)));
        let error = shell
            .history
            .first()
            .filter(|v| !compact && v.starts_with("Error"));
        if let Some(msg) = error {
            out = out.child(div().text_color(rgb(HOT)).child(msg.clone()));
        }
        out.child(
            uniform_list("batch-rows", count, move |range, _, cx| {
                let sh = owner.read(cx);
                let p = &sh.state.project;
                let f = &sh.editor.sheet;
                range
                    .filter_map(|r| {
                        let mut line = row()
                            .h(px(if compact { 44. } else { 26. }))
                            .w_full()
                            .border_b_1()
                            .border_color(rgb(c.line));
                        if copy {
                            let v = sh.editor.transfer.details.get(r)?;
                            let m = v.elem.and_then(|id| {
                                p.members.iter().find(|m| m.element == Some(id.index()))
                            });
                            let cols = [
                                p.level(v.story.index()).to_owned(),
                                m.map(|m| p.grid(m)).unwrap_or_default(),
                                m.map(|m| m.key.clone()).unwrap_or_default(),
                                v.item.clone(),
                                v.before.clone(),
                                v.after.clone(),
                                v.reason.clone(),
                            ];
                            let o = owner.clone();
                            return Some(
                                line.children(cols.map(|v| div().flex_1().truncate().child(v)))
                                    .when(sh.editor.transfer.highlighted == Some(r), |l| {
                                        l.bg(rgb(c.mint))
                                    })
                                    .when(v.notice == sepika_app::edit::CopyNotice::Removal, |l| {
                                        l.bg(rgb(PEACH))
                                    })
                                    .cursor_pointer()
                                    .hover(move |d| d.bg(rgb(c.mint)))
                                    .on_mouse_down(MouseButton::Left, move |_, _, cx| {
                                        o.update(cx, |s, cx| {
                                            s.run(Action::Build(Build::LocateCopy(r)), cx)
                                        })
                                    }),
                            );
                        }
                        if preview {
                            return Some(line.child(f.changes.get(r)?.clone()));
                        }
                        f.rows.get(r)?;
                        let o = owner.clone();
                        line = line.child(
                            div()
                                .w(px(label_w))
                                .when(compact, |d| d.h_full().pt(px(11.)).px(px(5.)))
                                .truncate()
                                .cursor_pointer()
                                .bg(rgb(c.rail))
                                .child(f.title(p, r))
                                .on_mouse_down(MouseButton::Left, move |e, _, cx| {
                                    o.update(cx, |s, cx| {
                                        s.run(
                                            Action::Build(Build::Grid(P::Row(
                                                r,
                                                e.modifiers.shift,
                                                e.modifiers.control,
                                            ))),
                                            cx,
                                        )
                                    })
                                }),
                        );
                        for col in columns.clone() {
                            let o = owner.clone();
                            line = line.child(
                                div()
                                    .flex_1()
                                    .h_full()
                                    .when(compact, |d| d.pt(px(11.)))
                                    .truncate()
                                    .cursor_pointer()
                                    .px(px(6.))
                                    .border_l_1()
                                    .border_color(rgb(c.line))
                                    .when(f.grid.rect().contains(r, col), |d| {
                                        d.bg(rgb(PEACH)).text_color(rgb(HOT))
                                    })
                                    .hover(move |d| d.bg(rgb(c.mint)))
                                    .child(f.value(p, r, col))
                                    .on_mouse_down(MouseButton::Left, move |e, _, cx| {
                                        o.update(cx, |s, cx| {
                                            s.run(
                                                Action::Build(Build::Grid(P::Cell(
                                                    r,
                                                    col,
                                                    extend || e.modifiers.shift,
                                                ))),
                                                cx,
                                            )
                                        })
                                    }),
                            );
                        }
                        Some(line)
                    })
                    .collect()
            })
            .h(px((height
                - if error.is_some() { 54. } else { header_h + 1. })
            .max(28.)))
            .track_scroll(&shell.table_scroll),
        )
    }
}

pub(super) fn layout(f: &mut Frame, w: f32, h: f32, table: bool, compare: bool) {
    if f.panes.is_empty() {
        return;
    }
    if table {
        let height = (h * 0.24)
            .clamp(130., 280.)
            .min((h - FOOT - DOCK_TAB - HEADER - SHEET_HEADER - 145.).max(32.));
        f.reserve_dock(h, height);
    }
    if compare {
        let width = (w - f.nav - f.inspector) * 0.5;
        let rect = crate::state::Rect {
            w: width - 2.,
            ..f.panes[0].1
        };
        f.panes = vec![
            (View::Plan, rect),
            (
                View::Plan,
                crate::state::Rect {
                    x: rect.x + width,
                    ..rect
                },
            ),
        ];
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn 表示幅が変わっても指定列を含め末尾の空列を作らない() {
        assert_eq!(visible_columns(390., 7, 0), 0..2);
        assert_eq!(visible_columns(390., 7, 6), 6..7);
        assert_eq!(visible_columns(320., 7, 3), 3..4);
        assert_eq!(visible_columns(1024., 7, 6), 0..7);
        assert_eq!(visible_columns(390., 2, 6), 0..2);
        assert_eq!(visible_columns(320., 0, 0), 0..0);
    }
    #[test]
    fn comparison_and_table_share_minimum_window() {
        let s = State::default();
        let mut f = s.frame(960., 640.);
        layout(&mut f, 960., 640., true, true);
        let [(View::Plan, left), (View::Plan, right)] = f.panes[..] else {
            panic!()
        };
        assert_eq!(left.w, right.w);
        assert!(left.x + left.w < right.x);
        assert_eq!(left.y + left.h, f.bottom);
        assert!(640. - f.bottom - DOCK_TAB - FOOT >= 130.);
    }
}
