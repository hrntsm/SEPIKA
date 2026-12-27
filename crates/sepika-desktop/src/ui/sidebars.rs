use super::*;

impl Controls<'_, '_> {
    pub(super) fn nav(&self, f: &Frame) -> impl IntoElement + use<> {
        let c = self.c;
        let s = self.s;
        let title = |t: &'static str| bold(t).text_color(rgb(c.bar)).mb(px(5.)).mt(px(8.));
        let mut tree = at(0., f.top, f.nav, f.bottom - f.top)
            .id("tree")
            .overflow_y_scroll()
            .px(px(10.))
            .py(px(5.))
            .bg(rgb(c.rail))
            .border_r_1()
            .border_color(rgb(c.line))
            .child(title("●　建物構成"))
            .child(div().px(px(7.)).mb(px(6.)).child("⌄　青葉事務所"));
        for i in (0..3).rev() {
            tree = tree.child(
                self.button("", Action::Level(i), false)
                    .h(px(33.))
                    .when(i == s.level, |d| {
                        d.bg(rgb(c.mint)).border_1().border_color(rgb(c.line))
                    })
                    .child(icon("story", 17.).text_color(rgb(c.bar)))
                    .child(bold(LEVELS[i]))
                    .child(spacer())
                    .child(["±0", "+3,600", "+7,200"][i]),
            );
        }
        tree = tree.child(
            title("●　図面")
                .border_t_1()
                .border_color(rgb(c.line))
                .pt(px(10.)),
        );
        for v in View::ALL {
            tree = tree.child(
                self.button("", Action::View(v), false)
                    .h(px(32.))
                    .justify_start()
                    .when(s.view == v, |d| d.bg(rgb(c.mint)))
                    .child(icon(["plan", "cube", "brace"][v as usize], 17.).text_color(rgb(c.bar)))
                    .child(v.title()),
            );
        }
        tree = tree.child(
            title("●　大梁　X方向")
                .border_t_1()
                .border_color(rgb(c.line))
                .pt(px(10.)),
        );
        for (i, axis) in AXES.iter().enumerate() {
            tree = tree.child(
                self.button(
                    format!("G1　{axis}"),
                    Action::Select(i),
                    s.selected == Some(i),
                )
                .h(px(31.))
                .child(spacer())
                .child(format!("#{}", s.member(i))),
            );
        }
        tree
    }

    pub(super) fn inspector(&self, f: &Frame, w: f32) -> impl IntoElement + use<> {
        let c = self.c;
        let s = self.s;
        let mut box_ = at(w - f.inspector, f.top, f.inspector, f.bottom - f.top)
            .id("props")
            .overflow_y_scroll()
            .bg(rgb(WHITE))
            .px(px(10.))
            .py(px(10.))
            .border_l_1()
            .border_color(rgb(c.line))
            .child(
                row()
                    .child(bold("部材情報"))
                    .child(spacer())
                    .child(self.button("閉じる", Action::Inspector, false)),
            );
        let Some(i) = s.selected else {
            return box_.child(div().mt(px(20.)).child("図または部材表で G1 を選択"));
        };
        box_ = box_
            .child(
                row()
                    .my(px(4.))
                    .child(bold("G1　大梁").text_size(px(17.)))
                    .child(spacer())
                    .child(format!("#{}", s.member(i))),
            )
            .child(format!("{}　X2–X3　{}", LEVELS[s.level], AXES[i]))
            .child(
                row()
                    .my(px(7.))
                    .rounded(px(10.))
                    .bg(rgb(c.rail))
                    .p(px(3.))
                    .children(["全体", "区間 A", "区間 B"].into_iter().enumerate().map(
                        |(i, t)| {
                            self.button(t, Action::Part(i), i == s.part)
                                .flex_1()
                                .px(px(1.))
                        },
                    )),
            )
            .child(
                row().mb(px(6.)).children(
                    ["属性", "断面", "検定範囲"]
                        .into_iter()
                        .enumerate()
                        .map(|(i, t)| {
                            self.button(t, Action::Tab(i), i == s.tab)
                                .flex_1()
                                .px(px(1.))
                        }),
                ),
            );
        let fields = match s.tab {
            0 => vec![
                ("種別", "鉄骨大梁"),
                ("符号", "G1"),
                ("階", LEVELS[s.level]),
                ("通り", AXES[i]),
                ("長さ", "9,000 mm"),
                ("方向", "X2 → X3"),
            ],
            1 => {
                box_ = box_.child(
                    row()
                        .gap(px(15.))
                        .px(px(8.))
                        .py(px(6.))
                        .child(icon("sect", 46.).text_color(rgb(c.accent)))
                        .child(
                            div()
                                .child(bold("H-500×200").text_size(px(14.)))
                                .child("×10×16　SN490B"),
                        ),
                );
                vec![
                    ("中央", "H-500×200"),
                    ("X2端", "H-600×200"),
                    ("端部断面長", "1,200 mm"),
                    ("ハンチ長", "900 mm"),
                    ("継手仕様", "断面に従う"),
                ]
            }
            _ => vec![
                ("検定対象", "G1 全長"),
                ("区間 A", "0 – 4,500"),
                ("区間 B", "4,500 – 9,000"),
                ("単位", "mm"),
                ("検定状態", "未検定"),
            ],
        };
        for (k, v) in fields {
            box_ = box_.child(
                row()
                    .h(px(28.))
                    .border_b_1()
                    .border_color(rgb(c.line))
                    .child(div().w(px(90.)).p(px(4.)).bg(rgb(c.rail)).child(k))
                    .child(spacer())
                    .child(bold(v)),
            );
            if k == "X2端" {
                let diagram=br#"<svg xmlns="http://www.w3.org/2000/svg" width="180" height="36" viewBox="0 0 180 36"><path d="M2 5H178V19H80L46 29H2Z M46 5V34 M80 5V29" fill="none" stroke="black" stroke-width="2"/></svg>"#;
                box_ = box_.child(
                    svg()
                        .data(diagram)
                        .w_full()
                        .h(px(36.))
                        .mt(px(3.))
                        .text_color(rgb(c.accent)),
                );
            }
        }
        box_.child(
            self.button("断面リストを開く", Action::Dock(Dock::Sections), false)
                .mt(px(9.))
                .h(px(32.))
                .bg(rgb(c.mint))
                .shadow_sm(),
        )
    }
}
