use super::*;
use gpui::{Bounds, WindowBounds, WindowOptions, size};
pub(super) fn contents(s: &State, dock: Dock, entity: Entity<Shell>) -> Div {
    let c = Colors::new(s);
    let mut area = div();
    let data = |values: Vec<String>, sel: Option<usize>| {
        let mut r = row()
            .w_full()
            .h(px(26.))
            .border_b_1()
            .border_color(rgb(c.line));
        if let Some(i) = sel {
            let entity = entity.clone();
            r = r
                .cursor_pointer()
                .when(s.selected == Some(i), |d| {
                    d.bg(rgb(PEACH)).text_color(rgb(HOT))
                })
                .hover(move |d| d.bg(rgb(c.mint)))
                .on_mouse_down(MouseButton::Left, move |_: &MouseDownEvent, _, cx| {
                    entity.update(cx, |shell, cx| shell.run(Action::Select(i), cx))
                });
        }
        r.children(values.into_iter().map(|v| div().flex_1().child(v)))
    };
    if dock == Dock::Members {
        area = area.child(data(
            [
                "部材番号",
                "階",
                "符号",
                "通り",
                "範囲",
                "全長 (mm)",
                "断面（中央）",
            ]
            .map(String::from)
            .to_vec(),
            None,
        ));
        for (i, axis) in AXES.iter().enumerate() {
            area = area.child(data(
                vec![
                    format!("#{}", s.member(i)),
                    LEVELS[s.level].into(),
                    "G1".into(),
                    axis.to_string(),
                    "X2 – X3".into(),
                    "9,000".into(),
                    "H-500×200".into(),
                ],
                Some(i),
            ));
        }
    } else {
        for values in [
            ["階", "符号", "X2端", "中央", "X3端", "鋼材"],
            [
                LEVELS[s.level],
                "G1",
                "H-600×200",
                "H-500×200",
                "H-500×200",
                "SN490B",
            ],
        ] {
            area = area.child(data(values.map(String::from).to_vec(), None));
        }
        area = area.child(
            div()
                .mt(px(8.))
                .child("表示例　同一階の G1 に共通の断面です。"),
        );
    }
    area
}

pub(super) fn open(cx: &mut Context<Shell>, dock: Dock) {
    let entity = cx.entity();
    let mut options = WindowOptions {
        window_bounds: Some(WindowBounds::Windowed(Bounds::centered(
            None,
            size(px(850.), px(254.)),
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
            Table { entity, dock }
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
}
impl Render for Table {
    fn render(&mut self, _: &mut Window, cx: &mut Context<Self>) -> impl IntoElement {
        let s = &self.entity.read(cx).state;
        let c = Colors::new(s);
        div()
            .font_family("Yu Gothic UI")
            .text_size(px(13.))
            .size_full()
            .bg(rgb(WHITE))
            .text_color(rgb(c.ink))
            .child(
                row()
                    .p(px(10.))
                    .bg(rgb(c.mint))
                    .child(bold(LEVELS[s.level]))
                    .child("表示例")
                    .child(spacer())
                    .child(
                        bold("元の画面に戻す")
                            .cursor_pointer()
                            .on_mouse_down(MouseButton::Left, |_, w, _| w.remove_window()),
                    ),
            )
            .child(
                div()
                    .p(px(10.))
                    .child(contents(s, self.dock, self.entity.clone())),
            )
    }
}
