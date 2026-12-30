use super::*;
use gpui::{Bounds, UniformListScrollHandle, WindowBounds, WindowOptions, size, uniform_list};
pub(super) fn contents(
    s: &State,
    dock: Dock,
    entity: Entity<Shell>,
    height: f32,
    scroll: &UniformListScrollHandle,
    preview: Option<&crate::editing::profile::Preview>,
) -> Div {
    let c = Colors::new(s);
    if dock == Dock::Sections && s.section_drawing {
        return schedule::drawing(s, entity, height, preview);
    }
    let cells = |values: Vec<String>| {
        values
            .into_iter()
            .map(|v| div().flex_1().truncate().child(v))
    };
    let headings = if dock == Dock::Members {
        [
            "部材番号",
            "種別",
            "階",
            "符号",
            "通り",
            "全長 (mm)",
            "断面 (mm)",
        ]
    } else {
        [
            "部材番号",
            "所属階",
            "符号（断面階）",
            "i 端 (mm)",
            "中央 (mm)",
            "j 端 (mm)",
            "材料",
        ]
    };
    div()
        .child(
            row()
                .h(px(26.))
                .bg(rgb(c.rail))
                .children(cells(headings.map(String::from).to_vec()))
                .when(dock == Dock::Sections, |d| {
                    d.child(schedule::control(
                        &entity,
                        "＋ 断面登録",
                        Action::Build(Build::Library(crate::editing::sections::Pick::Add)),
                        c,
                    ))
                    .child(schedule::control(
                        &entity,
                        "詳細編集",
                        Action::Build(Build::Library(crate::editing::sections::Pick::Change)),
                        c,
                    ))
                    .child(
                        schedule::control(&entity, "図面形式", Action::SectionView(true), c)
                            .w(px(80.)),
                    )
                }),
        )
        .child(
            uniform_list(
                "member-rows",
                s.project.members.len(),
                move |range, _, cx| {
                    let s = &entity.read(cx).state;
                    let p = &s.project;
                    range
                        .filter_map(|i| {
                            let m = p.members.get(i)?;
                            let data = if dock == Dock::Members {
                                vec![
                                    m.key.clone(),
                                    m.kind.into(),
                                    p.story(m).into(),
                                    p.mark(m).into(),
                                    p.grid(m),
                                    m.length(),
                                    p.size(m, 1),
                                ]
                            } else {
                                let end = |j| {
                                    if m.plate() {
                                        "—".into()
                                    } else {
                                        p.size(m, j)
                                    }
                                };
                                vec![
                                    m.key.clone(),
                                    p.story(m).into(),
                                    p.section(m, 1)
                                        .map_or_else(|| "—".to_string(), |sec| sec.display_name()),
                                    end(0),
                                    p.size(m, 1),
                                    end(2),
                                    p.material(m).into(),
                                ]
                            };
                            let owner = entity.clone();
                            Some(
                                row()
                                    .h(px(26.))
                                    .w_full()
                                    .border_b_1()
                                    .border_color(rgb(c.line))
                                    .cursor_pointer()
                                    .when(s.selection.contains(&i), |d| {
                                        d.bg(rgb(PEACH)).text_color(rgb(HOT))
                                    })
                                    .hover(move |d| d.bg(rgb(c.mint)))
                                    .on_mouse_down(
                                        MouseButton::Left,
                                        move |e: &MouseDownEvent, _, cx| {
                                            owner.update(cx, |shell, cx| {
                                                let mode = Selection::modifiers(
                                                    e.modifiers.shift,
                                                    e.modifiers.control,
                                                );
                                                shell.choose(i, mode, cx);
                                                if dock == Dock::Sections
                                                    && e.click_count == 2
                                                    && mode == Selection::Replace
                                                    && shell.state.selected == Some(i)
                                                {
                                                    shell.run(
                                                        Action::Build(Build::Begin(Tool::Resize)),
                                                        cx,
                                                    )
                                                }
                                            })
                                        },
                                    )
                                    .children(cells(data))
                                    .when(dock == Dock::Sections, |d| {
                                        let owner = entity.clone();
                                        let mut cell = div().w(px(80.));
                                        if m.kind == "大梁" {
                                            let active = p.profile_ends(m) != [None; 2];
                                            cell = cell
                                                .text_color(rgb(if active {
                                                    HOT
                                                } else {
                                                    c.accent
                                                }))
                                                .child(if active {
                                                    "端部・編集"
                                                } else {
                                                    "端部長…"
                                                })
                                                .on_mouse_down(
                                                    MouseButton::Left,
                                                    move |_, _, cx| {
                                                        cx.stop_propagation();
                                                        owner.update(cx, |shell, cx| {
                                                            shell.choose(i, Selection::Replace, cx);
                                                            shell.run(
                                                                Action::Build(Build::Begin(
                                                                    Tool::Profile,
                                                                )),
                                                                cx,
                                                            );
                                                        })
                                                    },
                                                );
                                        }
                                        d.child(cell)
                                    }),
                            )
                        })
                        .collect()
                },
            )
            .track_scroll(scroll)
            .h(px((height - 27.).max(26.)))
            .w_full(),
        )
}

pub(super) fn open(cx: &mut Context<Shell>, dock: Dock) {
    let entity = cx.entity();
    let mut options = WindowOptions {
        window_bounds: Some(WindowBounds::Windowed(Bounds::centered(
            None,
            size(px(920.), px(392.)),
            cx,
        ))),
        window_min_size: Some(size(px(720.), px(180.))),
        ..Default::default()
    };
    if let Some(t) = options.titlebar.as_mut() {
        t.title = Some(
            if dock == Dock::Members {
                "SEPIKA | 部材表"
            } else {
                "SEPIKA | 断面リスト"
            }
            .into(),
        );
    }
    let owner = entity.clone();
    let open = cx.open_window(options, move |_, cx| {
        cx.new(|cx: &mut Context<Table>| {
            cx.observe(&entity, |_, _, cx| cx.notify()).detach();
            let main = entity.downgrade();
            cx.on_release(move |_, cx| {
                let _ = main.update(cx, |shell, cx| {
                    shell.detached = false;
                    shell.run(Action::Dock(dock), cx);
                });
            })
            .detach();
            Table {
                entity,
                dock,
                scroll: Default::default(),
                selected: None,
            }
        })
    });
    cx.spawn(async move |_, cx| {
        if let Err(e) = open.await {
            owner.update(cx, |shell, cx| {
                shell.detached = false;
                shell.log(format!("表を開けませんでした　{e}"));
                cx.notify();
            });
        }
        anyhow::Ok(())
    })
    .detach_and_log_err(cx);
}

struct Table {
    entity: Entity<Shell>,
    dock: Dock,
    scroll: UniformListScrollHandle,
    selected: Option<usize>,
}
impl Render for Table {
    fn render(&mut self, window: &mut Window, cx: &mut Context<Self>) -> impl IntoElement {
        let s = &self.entity.read(cx).state;
        let c = Colors::new(s);
        if self.selected != s.selected {
            self.selected = s.selected;
            if let Some(i) = s.selected {
                self.scroll.scroll_to_item(i, gpui::ScrollStrategy::Center)
            }
        }
        div()
            .font_family(super::UI_FONT)
            .text_size(px(13.))
            .size_full()
            .bg(rgb(WHITE))
            .text_color(rgb(c.ink))
            .child(
                row()
                    .p(px(10.))
                    .bg(rgb(c.mint))
                    .child(bold(s.project.title.clone()))
                    .child(s.summary())
                    .child(spacer())
                    .child(
                        bold("元の画面に戻す")
                            .cursor_pointer()
                            .on_mouse_down(MouseButton::Left, |_, w, _| w.remove_window()),
                    ),
            )
            .child(div().p(px(10.)).child(contents(
                s,
                self.dock,
                self.entity.clone(),
                f32::from(window.viewport_size().height) - 64.,
                &self.scroll,
                self.entity.read(cx).editor.profile_preview.as_ref(),
            )))
    }
}
