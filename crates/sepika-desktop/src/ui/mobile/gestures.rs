use super::*;

#[wasm_bindgen]
extern "C" {
    #[wasm_bindgen(js_namespace=globalThis,js_name=nextDiagramGesture)]
    async fn next_gesture() -> JsValue;
}
#[derive(serde::Deserialize)]
#[serde(rename_all = "lowercase")]
enum Kind {
    Cancel,
    Begin,
    Move,
    End,
    Tap,
    Hold,
    Pinch,
    Zoom,
    Drag,
}

#[derive(serde::Deserialize)]
struct Gesture {
    kind: Kind,
    point: [f32; 2],
    delta: [f32; 2],
    anchor: [f32; 2],
    zoom: f32,
}

impl Shell {
    pub(in crate::ui) fn listen_gestures(&self, cx: &mut Context<Self>) {
        cx.spawn(async move |this, cx| {
            loop {
                let event = next_gesture().await.as_string().unwrap_or_default();
                if let Ok(g) = serde_json::from_str(&event)
                    && this.update(cx, |shell, cx| shell.gesture(g, cx)).is_err()
                {
                    break;
                }
            }
        })
        .detach();
    }

    fn gesture(&mut self, g: Gesture, cx: &mut Context<Self>) {
        use Kind::*;
        if matches!(g.kind, Cancel) {
            self.picking = None;
            cx.notify();
            return;
        }
        if !self.mobile.active
            || self.start.visible
            || self.contact.is_some()
            || self.editor.guard.is_some()
        {
            return;
        }
        let p = g.point;
        if matches!(g.kind, End | Move) {
            if matches!(g.kind, End) {
                self.finish_pick(p, cx);
            } else if let Some(pick) = &mut self.picking {
                pick.end = p;
                cx.notify();
            }
            return;
        }
        let Some(&(view, r)) = self.mobile.panes.iter().find(|(_, r)| r.contains(p)) else {
            return;
        };
        let camera = &mut self.state.cameras[view as usize];
        match g.kind {
            Pinch | Zoom => {
                camera.scale_at(offset(g.anchor, r.center()), g.zoom);
                camera.drag(view, g.delta, true, false, [0.; 2]);
            }
            Drag => camera.drag(view, g.delta, false, false, [0.; 2]),
            Begin | Tap | Hold => {
                if self.loading || self.editor.tool == Some(Tool::Sections) {
                    return;
                }
                if self.editor.drawing() {
                    if matches!(g.kind, Tap) {
                        let result = self.draw_click(view, p);
                        self.note_build(result, cx);
                    }
                    return;
                }
                self.waiting = None;
                self.hover_wait = None;
                self.picking = Some(WindowPick {
                    view,
                    start: p,
                    end: p,
                    mode: self.mobile.selection.unwrap_or(Selection::Replace),
                    open_member: matches!(g.kind, Hold),
                });
                if !matches!(g.kind, Begin) {
                    self.finish_pick(p, cx);
                }
            }
            Cancel | Move | End => return,
        }
        self.dirty = true;
        cx.notify();
    }
}
