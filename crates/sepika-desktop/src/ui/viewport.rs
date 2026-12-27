use super::*;

impl Controls<'_, '_> {
    pub(super) fn plane(&self, view: View, sheet: &Sheet) -> Div {
        let c = self.c;
        let s = self.s;
        let r = sheet.rect;
        let mut bar = row()
            .absolute()
            .top(px(0.))
            .w_full()
            .px(px(7.))
            .h(px(SHEET_HEADER))
            .border_b_1()
            .border_color(rgb(c.line))
            .bg(rgb(WHITE))
            .child(bold(format!("{}　{}", LEVELS[s.level], view.title())).text_color(rgb(c.bar)));
        if r.w > 530. {
            bar = bar
                .child(
                    self.button("−", Action::Level(s.level.saturating_sub(1)), false)
                        .bg(rgb(c.rail)),
                )
                .child(
                    self.button("＋", Action::Level((s.level + 1).min(2)), false)
                        .bg(rgb(c.rail)),
                );
        }
        if r.w > 630. {
            for item in View::ALL {
                bar = bar.child(self.button(item.title(), Action::View(item), view == item));
            }
        }
        bar = bar.child(spacer());
        if r.w > 335. {
            for (i, name) in ["建物", "解析", "重ね表示"].into_iter().enumerate() {
                bar = bar.child(self.button(name, Action::Layer(i), s.layer == i));
            }
        }
        let center = r.center();
        let mut canvas = at(0., SHEET_HEADER, r.w, r.h)
            .id(("sheet", view as usize))
            .overflow_hidden()
            .bg(rgb(c.paper))
            .on_scroll(self.cx.listener(move |shell, e: &ScrollEvent, _, cx| {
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
                    if let Some((i, part)) = shell.sheets.iter().find_map(|s| s.hit(xy(e.position)))
                    {
                        shell.run(Action::Select(i), cx);
                        if e.modifiers.control && e.modifiers.shift {
                            shell.run(Action::Part(part), cx);
                        }
                    } else {
                        shell.state.select(None);
                        shell.dirty = true;
                        cx.notify();
                    }
                }),
            );
        for note in &sheet.notes {
            let w = if note.axis {
                24.
            } else if note.selected {
                74.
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
                .when(note.selected, |d| {
                    d.rounded(px(5.)).bg(rgb(ORANGE)).text_color(rgb(WHITE))
                })
                .when(note.axis, |d| {
                    d.rounded(px(12.))
                        .border_1()
                        .border_color(rgb(c.accent))
                        .bg(rgb(WHITE))
                })
                .child(note.name.clone()),
            );
        }
        canvas = canvas.child(
            at(10., r.h - 21., 165., 20.)
                .text_size(px(11.))
                .child(format!("作業面　{} SL", LEVELS[s.level])),
        );
        at(r.x, HEADER, r.w, r.h + SHEET_HEADER)
            .child(bar)
            .child(canvas)
    }
}
