use super::*;
use wasm_bindgen::prelude::*;

mod gestures;
mod view;

#[wasm_bindgen]
extern "C" {
    #[wasm_bindgen(js_namespace=globalThis,js_name=sepikaCoarse)]
    fn coarse() -> bool;
    #[wasm_bindgen(js_namespace=globalThis,js_name=sepikaTouchBounds)]
    fn bounds(panes: &str, rectangle: bool);
}

pub(super) fn clear_bounds() {
    bounds("[]", false);
}

const TOP: f32 = 50.;
const BAR: f32 = 48.;
const STATUS: f32 = 26.;
const STORAGE: f32 = 40.;

#[derive(Default, Clone, Copy, PartialEq)]
enum Page {
    #[default]
    Closed,
    Member,
    Results,
    Project,
    Log,
    Run,
    Report,
    Edit,
}

#[derive(Default)]
pub(super) struct Mobile {
    pub(super) active: bool,
    page: Page,
    single: bool,
    rectangle: bool,
    selection: Option<Selection>,
    panes: Vec<(View, Rect)>,
}
impl Mobile {
    pub(super) fn member(&mut self) {
        self.page = Page::Member;
    }
    pub(super) fn close(&mut self) {
        self.page = Page::Closed;
    }
}

pub(super) struct Panel {
    page: Page,
    area: Frame,
}

impl Shell {
    pub(super) fn mobile_layout(&mut self, f: &mut Frame, w: f32, h: f32) -> Option<Panel> {
        let m = &mut self.mobile;
        m.active = w < 1080. || h < 600. || coarse();
        if !m.active {
            if !m.panes.is_empty() {
                m.panes.clear();
                clear_bounds();
                self.dirty = true;
            }
            return None;
        }
        let page = if self.editor.guard.is_some() || self.editor.tool.is_some() {
            Page::Edit
        } else {
            m.page
        };
        let bottom = (h - BAR - STORAGE - STATUS).max(TOP);
        let open = page != Page::Closed;
        let side = open && w >= 720.;
        let width = if side { (w * 0.4).clamp(350., 430.) } else { w };
        let top = if side || h < 530. {
            TOP
        } else {
            TOP + (bottom - TOP) * 0.44
        };
        let area = Frame {
            panes: Vec::new(),
            top,
            bottom,
            inspector: width,
            nav: 0.,
        };
        let right = if side { w - width } else { w };
        let edge = if open && !side { top } else { bottom };
        let y = TOP + SHEET_HEADER;
        *f = Frame {
            panes: Vec::new(),
            top: TOP,
            bottom,
            nav: 0.,
            inspector: 0.,
        };
        if edge - y >= 64. && right >= 160. {
            let primary = self.state.view;
            let pair = !m.single && right >= 700.;
            let r = Rect {
                x: 0.,
                y,
                w: if pair { (right - 2.) * 0.5 } else { right },
                h: edge - y,
            };
            f.panes.push((primary, r));
            if pair {
                let secondary = if primary == View::Orbit {
                    View::Plan
                } else {
                    View::Orbit
                };
                f.panes.push((secondary, Rect { x: r.w + 2., ..r }));
            }
        }
        if m.panes != f.panes {
            self.dirty = true;
            self.picking = None;
            self.drag = None;
            self.waiting = None;
            self.hover_wait = None;
            m.panes.clone_from(&f.panes);
        }
        // 端末の画素密度によらず、図面とポインターを同じ CSS ピクセルで扱う。
        let boxes: Vec<_> = f
            .panes
            .iter()
            .map(|(v, r)| (r.x, r.y, r.w, r.h, *v as u8))
            .collect();
        bounds(
            &serde_json::to_string(&boxes).unwrap_or_default(),
            m.rectangle,
        );
        Some(Panel { page, area })
    }
}
