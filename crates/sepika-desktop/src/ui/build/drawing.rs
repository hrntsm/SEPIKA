use super::*;

impl Editor {
    pub(in crate::ui) fn can_back_point(&self) -> bool {
        self.plane_points.is_some()
            || self.face_side.is_some()
            || (self.first.is_some() && !matches!(self.tool, Some(Tool::Transform(_))))
    }

    pub(super) fn back_point(&mut self) {
        self.hover = None;
        self.hover_mode = None;
        if let Some(points) = &mut self.plane_points {
            if points.pop().is_none() {
                self.plane_points = None;
            }
        } else if self.face_side.take().is_none() && self.can_back_point() {
            // 伏図の単独柱は上下端を一度の指定で生成する。
            if self.end.take().is_some()
                && !(self.tool == Some(Tool::Column)
                    && self.mode == 0
                    && self.source == Some(View::Plan))
            {
                self.draft = Draft::default();
            } else if self.second_start.take().is_none() {
                self.reset_draft();
            }
        }
    }

    #[cfg(target_arch = "wasm32")]
    pub(in crate::ui) fn drawing_tool(&self) -> Option<Tool> {
        self.tool
            .filter(|t| self.guard.is_none() && self.library.is_none() && (t.line() || t.area()))
    }

    #[cfg(target_arch = "wasm32")]
    pub(in crate::ui) fn drawing_hint(&self, t: Tool, s: &State) -> String {
        if let Some(q) = self.hover {
            let [x, y, z] = q.mm;
            return format!(
                "{}　{x:.1}, {y:.1}, {z:.1}",
                self.hover_mode.map_or("候補", Mode::label)
            );
        }
        let prompt = if let Some(points) = &self.plane_points {
            ["原点", "U軸の向き", "V軸の正側"][points.len()]
        } else if self.face_side.is_some() {
            "基準材"
        } else if !self.draft.ops.is_empty() {
            "案を確認"
        } else if t.area() {
            "領域を指定"
        } else if !self.drawing() {
            "対象を選択"
        } else if self.second_start.is_some() {
            "取付点"
        } else if self.first.is_some() && t == Tool::Brace && (2..=5).contains(&self.mode) {
            "もう一方の始点"
        } else if self.first.is_some() {
            "終点"
        } else if t == Tool::Column && self.mode == 0 && s.view == View::Plan {
            "柱位置"
        } else {
            "始点"
        };
        let mark = s
            .project
            .model()
            .sections
            .iter()
            .find(|sec| Some(sec.id) == self.section)
            .map(|sec| sec.display_name())
            .unwrap_or_default();
        format!("{} {mark}　{prompt}", t.name())
    }

    pub(in crate::ui) fn base_point(&self) -> Option<Coord> {
        self.plane_points
            .as_ref()
            .and_then(|v| v.first().copied())
            .or_else(|| self.first.map(|q| q.mm))
    }
}
impl Shell {
    pub(super) fn drawing_preview(&self) -> String {
        let more = if self.editor.tool == Some(Tool::Transform(Transform::Copy)) {
            "次の複写先を指定、または "
        } else {
            ""
        };
        let confirm = if self.compact() {
            "「確定」をタップ"
        } else {
            "Enter で確定"
        };
        format!("{}　{more}{confirm}", self.editor.draft.text)
    }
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
            self.panel_button(label, Action::Build(cmd), on)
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
                panel.child(bold("基準になる線材を指定").text_color(rgb(HOT)))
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

#[cfg(test)]
mod tests {
    use super::*;

    fn grid(x: f64) -> Snap {
        let mm = [x, 0., 0.];
        Snap {
            point: SnapPoint::Grid(mm),
            mm,
        }
    }

    #[test]
    fn converging_brace_keeps_both_starts_when_replacing_the_attachment() {
        let mut e = Editor {
            tool: Some(Tool::Brace),
            mode: 2,
            first: Some(grid(0.)),
            second_start: Some((grid(6000.), None)),
            end: Some(grid(3000.)),
            source: Some(View::Elevation),
            ..Default::default()
        };
        e.draft.text = "配置案".into();
        e.back_point();
        assert!(e.end.is_none() && e.draft.text.is_empty());
        assert_eq!(e.second_start.as_ref().unwrap().0.mm[0], 6000.);
        e.back_point();
        assert!(e.second_start.is_none());
        assert_eq!(e.base_point(), Some([0.; 3]));
        e.back_point();
        assert!(!e.in_progress() && e.source.is_none());
    }

    #[test]
    fn single_plan_column_has_only_one_input_point() {
        let mut e = Editor {
            tool: Some(Tool::Column),
            source: Some(View::Plan),
            first: Some(grid(0.)),
            end: Some(Snap {
                mm: [0., 0., 3500.],
                point: SnapPoint::Node(NodeId(1)),
            }),
            ..Default::default()
        };
        e.back_point();
        assert!(e.first.is_none() && e.end.is_none() && !e.can_back_point());
    }

    #[test]
    fn plane_steps_back_to_origin_before_leaving_plane_selection() {
        let mut e = Editor {
            tool: Some(Tool::Girder),
            plane_points: Some(vec![[0.; 3], [1., 0., 0.]]),
            ..Default::default()
        };
        e.back_point();
        assert_eq!(e.plane_points.as_deref(), Some([[0.; 3]].as_slice()));
        e.back_point();
        assert!(e.plane_points.as_ref().unwrap().is_empty());
        e.back_point();
        assert!(!e.in_progress());
    }
}
