use super::*;

impl Controls<'_, '_> {
    pub(super) fn plane(&self, view: View, sheet: &Sheet, drag: Option<&WindowPick>) -> Div {
        let c = self.c;
        let s = self.s;
        let r = sheet.rect;
        let compare =
            self.editor.tool == Some(Tool::Copy) && self.editor.transfer.comparison().is_some();
        let mut bar = row()
            .absolute()
            .top(px(0.))
            .w_full()
            .px(px(7.))
            .h(px(SHEET_HEADER))
            .border_b_1()
            .border_color(rgb(c.line))
            .bg(rgb(WHITE))
            .child(
                bold(match view {
                    View::Plan if compare => format!(
                        "{}　{} 伏図",
                        if sheet.key.level == self.editor.transfer.from {
                            "複製元"
                        } else {
                            "複製先"
                        },
                        s.project.level(sheet.key.level)
                    ),
                    View::Plan => format!("{}　伏図", s.project.level(s.level)),
                    View::Orbit => "立体図".into(),
                    View::Elevation => format!("{}　軸組図", s.project.axis(s.axis)),
                })
                .text_color(rgb(c.bar)),
            );
        let steps = match view {
            View::Plan if compare => None,
            View::Plan => Some((
                s.level,
                s.project.model().stories.len(),
                Action::Level as fn(usize) -> Action,
            )),
            View::Elevation => Some((
                s.axis,
                s.project.axes.len(),
                Action::Axis as fn(usize) -> Action,
            )),
            _ => None,
        };
        if let Some((n, len, change)) = steps
            && len > 1
            && r.w > 170.
        {
            bar = bar
                .child(
                    self.button(
                        if cfg!(windows) { "−" } else { "－" },
                        change(n.saturating_sub(1)),
                        false,
                    )
                    .bg(rgb(c.rail)),
                )
                .child(
                    self.button("＋", change((n + 1).min(len - 1)), false)
                        .bg(rgb(c.rail)),
                );
        }
        if !self.compact && r.w > 720. && !compare {
            for item in View::ALL {
                bar = bar.child(self.button(item.title(), Action::View(item), view == item));
            }
        }
        bar = bar.child(spacer());
        if view == View::Orbit && r.w > 202. {
            let perspective = s.cameras[view as usize].perspective;
            bar = bar.child(self.button(
                if perspective { "透視" } else { "平行" },
                Action::Perspective(None),
                perspective,
            ));
        }
        if r.w > 255.
            && s.prepared().is_none()
            && s.active_plot().is_none()
            && s.stage != 4
            && s.view_layer() != Layer::Input
        {
            let style = s.styles[view as usize];
            bar = bar.child(self.button(
                style.label(),
                Action::Profiles(Some(view)),
                style != MemberStyle::Axis,
            ))
        }
        if r.w > 430. {
            for layer in [Layer::Building, Layer::Input, Layer::Overlay] {
                bar = bar.child(self.button(
                    layer.label(),
                    Action::Layer(layer),
                    s.view_layer() == layer,
                ));
            }
        }
        let center = r.center();
        let mut canvas = at(0., SHEET_HEADER, r.w, r.h)
            .id((
                "sheet",
                if compare {
                    sheet.key.level + 3
                } else {
                    view as usize
                },
            ))
            .overflow_hidden()
            .bg(rgb(c.paper))
            .on_scroll(self.cx.listener(move |shell, e: &ScrollEvent, _, cx| {
                if shell.picking.is_some() {
                    return;
                }
                let delta = match e.delta {
                    ScrollDelta::Lines(d) => d.y,
                    ScrollDelta::Pixels(d) => f32::from(d.y) / 28.,
                };
                shell.state.cameras[view as usize].scale_at(
                    offset(xy(e.position), center),
                    delta.clamp(-10., 10.) * 0.12,
                );
                shell.dirty = true;
                cx.notify();
            }))
            .on_mouse_down(
                MouseButton::Right,
                self.cx.listener(move |shell, e: &MouseDownEvent, _, _| {
                    let start = xy(e.position);
                    shell.drag = Some(Drag {
                        view,
                        start,
                        last: start,
                        center,
                        moved: false,
                    });
                }),
            )
            .on_mouse_down(
                MouseButton::Left,
                self.cx.listener(move |shell, e: &MouseDownEvent, _, cx| {
                    let start = xy(e.position);
                    if shell.loading
                        || shell.editor.guard.is_some()
                        || shell.editor.tool == Some(Tool::Sections)
                    {
                        return;
                    }
                    if shell.editor.drawing() {
                        let result = shell.draw_click(view, start);
                        shell.note_build(result, cx);
                        return;
                    }
                    #[cfg(target_arch = "wasm32")]
                    {
                        shell.waiting = None;
                        shell.hover_wait = None;
                    }
                    shell.picking = Some(WindowPick {
                        view,
                        start,
                        end: start,
                        mode: Selection::modifiers(e.modifiers.shift, e.modifiers.control),
                        #[cfg(target_arch = "wasm32")]
                        open_member: false,
                    });
                    cx.notify();
                }),
            );
        if self.editor.tool.is_some_and(Tool::line) {
            let name = crate::cad::active(s, view).map_or_else(|_| "未設定".into(), |v| v.0);
            canvas = canvas.child(
                at(7., r.h - 27., r.w.min(260.) - 8., 22.)
                    .text_size(px(12.))
                    .text_color(rgb(c.bar))
                    .child(format!("作業平面　{name}")),
            );
            if let (Some(q), Some(mode)) = (self.editor.hover, self.editor.hover_mode) {
                let [x, y] = sheet.map(q.mm);
                if r.contains([x, y]) {
                    canvas = canvas.child(
                        at(
                            (x - r.x + 12.).min(r.w - 112.).max(0.),
                            (y - r.y - 29.).max(0.),
                            108.,
                            22.,
                        )
                        .rounded(px(5.))
                        .bg(rgb(c.bar))
                        .text_color(rgb(WHITE))
                        .text_size(px(12.))
                        .px(px(5.))
                        .child(mode.label()),
                    )
                }
            }
        }
        for note in &sheet.notes {
            let selected = note.member.is_some_and(|id| s.selection.contains(&id));
            let w = if note.axis {
                (note.name.chars().count() as f32 * 8. + 7.).max(24.)
            } else if note.splice {
                (note.name.chars().count() as f32 * 11. + 8.).clamp(60., 130.)
            } else if s.prepared().is_some() {
                (note.name.chars().count() as f32 * 8. + 14.).max(42.)
            } else if selected {
                42.
            } else {
                40.
            };
            let h = if note.axis { 24. } else { 18. };
            canvas = canvas.child(
                at(
                    note.point[0] - r.x - w / 2.,
                    note.point[1] - r.y - h / 2.,
                    w,
                    h,
                )
                .flex()
                .items_center()
                .justify_center()
                .text_size(px(11.5))
                .when(note.splice, |d| {
                    d.rounded(px(5.)).bg(rgb(c.paper)).text_color(rgb(0xb65c2e))
                })
                .when(selected, |d| {
                    d.rounded(px(5.)).bg(rgb(ORANGE)).text_color(rgb(WHITE))
                })
                .when(note.axis, |d| {
                    d.rounded(px(12.))
                        .border_1()
                        .border_color(rgb(c.accent))
                        .bg(rgb(WHITE))
                })
                .truncate()
                .child(note.name.clone()),
            );
        }
        for (point, text, ink) in &sheet.values {
            canvas = canvas.child(
                at(point[0] - r.x - 29., point[1] - r.y - 9., 58., 18.)
                    .text_size(px(11.))
                    .text_center()
                    .rounded(px(5.))
                    .bg(rgb(WHITE))
                    .text_color(rgb(*ink))
                    .child(text.clone()),
            );
        }
        let input_axes = s.stage == 2 && s.view_layer() == Layer::Input;
        if matches!(s.stage, 3 | 4) || s.prepared().is_some() || input_axes {
            let legend = if input_axes {
                "入力時の接続　基準線と節点".to_owned()
            } else if s.stage == 4 && s.ratios().is_none() {
                "検定比図　結果なし".to_owned()
            } else if s.stage == 3 && s.project.linear.is_none() {
                "未計算　DLを計算 または solve ケース名".to_owned()
            } else {
                sheet.legend.clone()
            };
            canvas = canvas.child(
                at(8., 6., (r.w - 16.).clamp(1., 360.), 21.)
                    .bg(rgb(c.mint))
                    .text_color(rgb(c.bar))
                    .text_size(px(11.5))
                    .px(px(6.))
                    .rounded(px(6.))
                    .truncate()
                    .child(legend),
            );
        }
        if let Some(d) = drag.filter(|d| d.view == view && r.contains(d.start) && d.moved()) {
            let box_ = pick::region(d.start, d.end);
            let cross = d.end[0] < d.start[0];
            let color = if cross { 0x187451 } else { 0x3471ab };
            canvas = canvas
                .child(
                    at(box_.x - r.x, box_.y - r.y, box_.w, box_.h)
                        .border_1()
                        .border_color(rgb(color))
                        .bg(gpui::rgba((color << 8) | 27)),
                )
                .child(
                    at(8., 8., 120., 23.)
                        .px(px(6.))
                        .rounded(px(7.))
                        .bg(rgb(color))
                        .text_color(rgb(WHITE))
                        .child(format!(
                            "{}{}",
                            if s.through { "貫通・" } else { "" },
                            if cross {
                                "交差選択"
                            } else {
                                "完全包含"
                            }
                        )),
                );
        }
        if sheet.shapes.is_empty() && !sheet.key.moving && !self.editor.drawing() {
            canvas = canvas.child(
                at(8., r.h / 2. - 12., r.w - 16., 24.)
                    .text_center()
                    .child("表示対象がありません"),
            );
        }
        if !self.compact {
            canvas = self.handles(view, sheet, canvas);
        }
        if !self.editor.drawing() {
            canvas = canvas.child(at(10., r.h - 21., 165., 20.).text_size(px(11.)).child(
                if s.through {
                    "貫通選択"
                } else {
                    "通常選択"
                },
            ));
        }
        at(r.x, r.y - SHEET_HEADER, r.w, r.h + SHEET_HEADER)
            .child(bar)
            .child(canvas)
    }
}
