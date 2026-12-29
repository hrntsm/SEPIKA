use super::*;

impl Editor {
    pub(in crate::ui) fn base_point(&self) -> Option<Coord> {
        self.plane_points
            .as_ref()
            .and_then(|v| v.first().copied())
            .or_else(|| self.first.map(|q| q.mm))
    }
}
impl Shell {
    pub(in crate::ui) fn cad_command(&mut self, text: &str) -> Result<String> {
        let result = cad::command(&mut self.state, text)?;
        if text.split_whitespace().next() == Some("plane") {
            self.editor.face_side = None;
        }
        self.editor.hover = None;
        self.editor.hover_mode = None;
        Ok(result)
    }
}

impl Controls<'_, '_> {
    pub(super) fn drawing_controls(&self) -> Div {
        use Command::*;
        let s = self.s;
        let btn = |label: &str, cmd, on| {
            self.button(label, Action::Build(cmd), on)
                .px(px(5.))
                .min_h(px(25.))
        };
        let name = cad::active(s, s.view).map_or_else(|_| "未設定".into(), |v| v.0);
        let mut panel = div()
            .my(px(6.))
            .p(px(6.))
            .bg(rgb(self.c.rail))
            .rounded(px(8.))
            .text_size(px(12.))
            .child(bold(format!("作業平面　{} · {name}", s.view.title())))
            .child(
                row()
                    .flex_wrap()
                    .child(btn("自動", Cad("plane auto"), false))
                    .child(btn("階", Cad("plane floor"), false))
                    .child(btn("通り", Cad("plane axis"), false))
                    .child(btn("3点", PickPlane, self.editor.plane_points.is_some()))
                    .child(btn(
                        "面内限定",
                        Cad(if s.cad.restrict {
                            "plane unlock"
                        } else {
                            "plane lock"
                        }),
                        s.cad.restrict,
                    )),
            )
            .child(
                row().flex_wrap().child("部材面").children(
                    ["+y", "-y", "+z", "-z"]
                        .into_iter()
                        .map(|side| btn(side, PickFace(side), self.editor.face_side == Some(side))),
                ),
            )
            .when(self.editor.face_side.is_some(), |panel| {
                panel.child(bold("基準になる線材をクリック").text_color(rgb(HOT)))
            })
            .child("登録 plane save 名前");
        let mut saved = row().flex_wrap();
        for (i, name) in s.cad.saved.keys().enumerate() {
            saved = saved.child(btn(name, Recall(i), false))
        }
        panel = panel.child(saved);
        if let Some(points) = &self.editor.plane_points {
            panel = panel.child(
                bold(["原点を指定", "U軸正方向の点を指定", "V軸の正側の点を指定"][points.len()])
                    .text_color(rgb(HOT)),
            )
        }
        let mut modes = row().flex_wrap();
        for (mode, label, _) in Mode::ITEMS {
            modes = modes.child(btn(label, SnapMode(mode), s.cad.mode == mode))
        }
        panel.child(bold("スナップ").mt(px(5.))).child(modes)
    }
}
