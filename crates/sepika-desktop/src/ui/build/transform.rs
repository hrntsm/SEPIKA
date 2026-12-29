use super::*;
use crate::editing::transform::{self as edit, Kind};
use sepika_app::geometry::vec3::midpoint;

impl Shell {
    pub(super) fn transform_point(&mut self, k: Kind, q: Snap, view: View) -> Result<String> {
        let e = &mut self.editor;
        ensure!(e.transform.ready, "先に対象を選択してください");
        ensure!(
            k == Kind::Copy || e.draft.ops.is_empty(),
            "Enter で確定するか入力を解除してください"
        );
        if let Kind::End(i) = k {
            e.first = Some(edit::endpoint(&self.state, i)?)
        }
        let Some(base) = e.first else {
            e.first = Some(q);
            e.source = Some(view);
            return Ok(if k == Kind::Rotate {
                "回転角（度）または作業平面上の方向を指定してください"
            } else {
                "移動先を指定してください"
            }
            .into());
        };
        let plane = e.source.unwrap_or(view);
        e.draft = e.transform.prepare(&self.state, k, plane, base.mm, q.mm)?;
        e.end = (k != Kind::Copy).then_some(q);
        e.source = None;
        Ok(format!(
            "{}　{}Enter で確定",
            e.draft.text,
            if k == Kind::Copy {
                "次の複写先を指定、または "
            } else {
                ""
            }
        ))
    }

    pub(super) fn submit_transform(&mut self, k: Kind) -> Result<Option<String>> {
        let e = &mut self.editor;
        if !e.transform.ready {
            e.first = e.transform.arm(&self.state, k)?;
            return Ok(Some(
                "対象を決定しました。図上のハンドルまたは座標で指定してください".into(),
            ));
        }
        let raw = self.command.trim();
        if let Kind::End(i) = k
            && e.first.is_none()
            && !raw.is_empty()
        {
            e.first = Some(edit::endpoint(&self.state, i)?);
        }
        if k == Kind::Array
            && let Some(text) = raw.strip_prefix("count ")
        {
            let (u, v) = text.split_once(',').unwrap_or((text, "1"));
            let counts = [u.trim().parse::<usize>()?, v.trim().parse::<usize>()?];
            ensure!(
                counts.iter().all(|n| (1..=1000).contains(n))
                    && (2..=1000).contains(&counts[0].saturating_mul(counts[1])),
                "元を含めて2～1000組で指定してください"
            );
            e.transform.counts = Some(counts);
            self.command.clear();
            return Ok(Some(format!("配列　{} × {} 組", counts[0], counts[1])));
        }
        if k == Kind::Rotate
            && let Some(a) = e.first
            && let Ok(deg) = raw.parse::<f64>()
        {
            let view = e.source.unwrap_or(self.state.view);
            let mm = edit::angle_point(&self.state, view, a.mm, deg)?;
            let point = Snap {
                mm,
                point: SnapPoint::Grid(mm),
            };
            let msg = self.transform_point(k, point, view)?;
            self.command.clear();
            return Ok(Some(msg));
        }
        Ok(None)
    }

    fn start_handle(
        &mut self,
        k: Kind,
        view: View,
        base: Coord,
        start: [f32; 2],
        cx: &mut Context<Self>,
    ) -> Result<String> {
        ensure!(
            !self.loading && self.editor.guard.is_none(),
            "ファイル操作中です"
        );
        if self.editor.tool != Some(Tool::Transform(k)) {
            self.build_action(Command::Begin(Tool::Transform(k)), cx)?;
        }
        self.state.view = view;
        self.repeat_tool = Some(Tool::Transform(k));
        let e = &mut self.editor;
        e.first = Some(if let Kind::End(i) = k {
            edit::endpoint(&self.state, i)?
        } else {
            Snap {
                mm: base,
                point: SnapPoint::Grid(base),
            }
        });
        e.source = Some(view);
        e.handle_drag = Some((view, start));
        self.command.clear();
        Ok(format!("{}　ドラッグまたは点を指定してください", k.name()))
    }
}

impl Controls<'_, '_> {
    pub(super) fn transform_controls(&self, t: Tool) -> Div {
        let e = self.editor;
        let cmd =
            |label: &str, action, on| self.button(label, Action::Build(action), on).px(px(5.));
        let mut choices =
            row()
                .flex_wrap()
                .child(cmd("節点移動", Command::Begin(Tool::Move), t == Tool::Move));
        for k in Kind::ALL {
            choices = choices.child(cmd(
                k.name(),
                Command::Begin(Tool::Transform(k)),
                t == Tool::Transform(k),
            ))
        }
        let mut panel = div().text_size(px(12.)).child(choices);
        let Tool::Transform(k) = t else { return panel };
        if !e.transform.ready {
            return panel.child("図上で対象を選択して Enter。Shift で追加、Ctrl で除外。");
        }
        panel = panel.child(
            row()
                .child(format!("選択 {} 本", self.s.selection.len()))
                .child(spacer())
                .child(cmd("選び直す", Command::Reselect, false)),
        );
        if k.copies() {
            let count = edit::members(self.s).map_or(0, |ids| edit::load_count(self.s, &ids));
            if count > 0 {
                panel = panel
                    .child(bold(format!("手入力部材荷重 {count} 件")))
                    .child(
                        row()
                            .child(cmd(
                                "複写する",
                                Command::CopyLoads(true),
                                e.transform.loads == Some(true),
                            ))
                            .child(cmd(
                                "複写しない",
                                Command::CopyLoads(false),
                                e.transform.loads == Some(false),
                            )),
                    )
            }
            panel = panel.child("断面・材端条件を継承。新設節点は支点・節点荷重なし。");
        }
        if k == Kind::Array {
            let mut counts = row();
            for (axis, n) in e.transform.counts().into_iter().enumerate() {
                counts = counts
                    .child(["U", "V"][axis])
                    .child(cmd("−", Command::ArrayCount(axis, -1), false))
                    .child(n.to_string())
                    .child(cmd("＋", Command::ArrayCount(axis, 1), false));
            }
            panel = panel.child("元を含む組数　count 3,2").child(counts);
        }
        panel.child(match k {
            Kind::Translate => "基点 → 移動先。中央のハンドルも使えます。",
            Kind::End(_) => "移動先を指定。接続する他の部材も変わります。",
            Kind::Rotate => {
                "中心 → 角度（度）または方向点。+U から +V が正。節点位置だけを回転します。"
            }
            Kind::Copy => "基点 → 複写先を順に指定。Enter で一括確定。",
            Kind::Array => "基点 → 1組分の間隔。V が1なら任意方向、2以上なら U・V 別の間隔。",
        })
    }

    pub(in crate::ui) fn handles(
        &self,
        view: View,
        sheet: &Sheet,
        mut canvas: gpui::Stateful<Div>,
    ) -> gpui::Stateful<Div> {
        let e = self.editor;
        let s = self.s;
        if e.guard.is_some()
            || s.stage != 0
            || s.pick_active()
            || e.in_progress()
            || !matches!(e.tool, None | Some(Tool::Transform(_)))
            || (e.tool.is_some() && !e.transform.ready)
        {
            return canvas;
        }
        let Some(index) = s.selected.or_else(|| s.selection.first().copied()) else {
            return canvas;
        };
        let m = &s.project.members[index];
        if !m.element.is_some_and(|j| {
            matches!(
                s.project.model().elements[j].kind,
                sepika_app::model::ElementKind::Beam | sepika_app::model::ElementKind::Brace
            )
        }) || !s.visible(m, view)
        {
            return canvas;
        }
        let [a, b] = m.reference[..] else {
            return canvas;
        };
        let center = midpoint(a, b);
        let r = sheet.rect;
        let handle = |q: Coord, dx: f32, dy: f32, width: f32, label: &'static str, k: Kind| {
            let [x, y] = sheet.map(q);
            at(x - r.x + dx, y - r.y + dy, width, 21.)
                .rounded(px(6.))
                .bg(rgb(if e.tool == Some(Tool::Transform(k)) {
                    self.c.accent
                } else {
                    self.c.bar
                }))
                .text_color(rgb(WHITE))
                .text_size(px(11.))
                .text_center()
                .cursor_pointer()
                .hover(|d| d.bg(rgb(HOT)))
                .child(label)
                .on_mouse_down(
                    MouseButton::Left,
                    self.cx
                        .listener(move |shell, event: &MouseDownEvent, _, cx| {
                            cx.stop_propagation();
                            let result = shell.start_handle(k, view, q, xy(event.position), cx);
                            shell.note_build(result, cx)
                        }),
                )
        };
        if s.selection.len() == 1 {
            canvas = canvas
                .child(handle(a, -21., -11., 20., "i", Kind::End(0)))
                .child(handle(b, 1., -11., 20., "j", Kind::End(1)));
        }
        for (i, (name, k)) in [
            ("移動", Kind::Translate),
            ("回転", Kind::Rotate),
            ("複写", Kind::Copy),
            ("配列", Kind::Array),
        ]
        .into_iter()
        .enumerate()
        {
            canvas = canvas.child(handle(center, i as f32 * 36. - 72., -34., 34., name, k));
        }
        canvas
    }
}
