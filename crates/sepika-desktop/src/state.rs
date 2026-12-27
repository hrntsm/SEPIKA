#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct Camera {
    pub pan: [f32; 2],
    pub turn: f32,
    pub tilt: f32,
    pub zoom_log: f32,
}

impl Camera {
    pub fn zoom(&self) -> f32 {
        self.zoom_log.exp()
    }

    pub fn scale_at(&mut self, anchor: [f32; 2], amount: f32) {
        let old = self.zoom();
        self.zoom_log = (self.zoom_log + amount).clamp(-1.8, 2.8);
        let k = self.zoom() / old;
        for (v, a) in self.pan.iter_mut().zip(anchor) {
            *v = a + (*v - a) * k;
        }
    }

    pub fn drag(&mut self, view: View, delta: [f32; 2], shift: bool, ctrl: bool, anchor: [f32; 2]) {
        if ctrl {
            self.scale_at(anchor, -delta[1] * 0.01);
        } else if view == View::Orbit && !shift {
            self.turn += delta[0] * 0.012;
            self.tilt = (self.tilt + delta[1] * 0.008).clamp(-0.36, 0.92);
        } else {
            self.pan[0] += delta[0];
            self.pan[1] += delta[1];
        }
    }
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum View {
    Plan,
    Orbit,
    Elevation,
}
impl View {
    pub const ALL: [Self; 3] = [Self::Plan, Self::Orbit, Self::Elevation];
    pub fn title(self) -> &'static str {
        ["伏図", "立体図", "軸組図"][self as usize]
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Layout {
    Standard,
    Orbit,
    Pair,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Dock {
    Command,
    Members,
    Messages,
    Sections,
    Palette,
    Help,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Rect {
    pub x: f32,
    pub y: f32,
    pub w: f32,
    pub h: f32,
}
impl Rect {
    pub fn center(self) -> [f32; 2] {
        [self.x + self.w / 2., self.y + self.h / 2.]
    }
    pub fn contains(self, p: [f32; 2]) -> bool {
        p[0] >= self.x && p[0] < self.x + self.w && p[1] >= self.y && p[1] < self.y + self.h
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct Frame {
    pub panes: Vec<(View, Rect)>,
    pub top: f32,
    pub bottom: f32,
    pub nav: f32,
    pub inspector: f32,
}

pub const SHEET_HEADER: f32 = 38.;
pub const HEADER: f32 = 148.;
pub const FOOT: f32 = 58.;
pub const DOCK_TAB: f32 = 32.;
pub const LEVELS: [&str; 3] = ["1階", "2階", "3階"];
pub const THEMES: [&str; 3] = ["若葉", "藍", "胡桃"];
pub const STAGES: [&str; 6] = ["建物入力", "荷重", "解析", "解析結果", "断面算定", "出力"];

#[derive(Debug)]
pub struct State {
    pub theme: usize,
    pub paper: usize,
    pub grid: usize,
    pub ink: usize,
    pub layout: Layout,
    pub view: View,
    pub dual: bool,
    pub nav: bool,
    pub inspect: bool,
    pub dock: Dock,
    pub expanded: bool,
    pub stage: usize,
    pub level: usize,
    pub layer: usize,
    pub cameras: [Camera; 3],
    pub selected: Option<usize>,
    pub part: usize,
    pub tab: usize,
    pub labels: bool,
    pub dimensions: bool,
}

impl Default for State {
    fn default() -> Self {
        Self {
            theme: 0,
            paper: 0,
            grid: 0,
            ink: 0,
            layout: Layout::Standard,
            view: View::Plan,
            dual: false,
            nav: true,
            inspect: true,
            dock: Dock::Command,
            expanded: false,
            stage: 0,
            level: 2,
            layer: 0,
            cameras: [Camera::default(); 3],
            selected: Some(0),
            part: 0,
            tab: 1,
            labels: true,
            dimensions: true,
        }
    }
}

impl State {
    pub fn set_layout(&mut self, l: Layout) {
        self.layout = l;
        self.view = if l == Layout::Orbit {
            View::Orbit
        } else {
            View::Plan
        };
        self.dual = l == Layout::Pair;
        self.nav = l != Layout::Orbit;
        self.inspect = true;
        self.expanded = false;
        self.dock = if self.dual {
            Dock::Members
        } else {
            Dock::Command
        };
    }

    pub fn frame(&self, w: f32, h: f32) -> Frame {
        let nav = if self.nav {
            if w >= 1160. { 166. } else { 137. }
        } else {
            0.
        };
        let inspector = if self.inspect {
            if w >= 1160. { 233. } else { 208. }
        } else {
            0.
        };
        let bottom = if self.expanded {
            HEADER
        } else {
            h - FOOT
                - DOCK_TAB
                - match self.dock {
                    Dock::Command => 32.,
                    Dock::Members | Dock::Sections => 110.,
                    Dock::Help | Dock::Palette => 88.,
                    Dock::Messages => 66.,
                }
        };
        let mut panes = Vec::new();
        if !self.expanded {
            let width = (w - nav - inspector) / if self.dual { 2. } else { 1. };
            let rect = Rect {
                x: nav + 1.,
                y: HEADER + SHEET_HEADER,
                w: width - 2.,
                h: bottom - HEADER - SHEET_HEADER,
            };
            panes.push((self.view, rect));
            if self.dual {
                let other = if self.view == View::Orbit {
                    View::Plan
                } else {
                    View::Orbit
                };
                panes.push((
                    other,
                    Rect {
                        x: rect.x + width,
                        ..rect
                    },
                ));
            }
        }
        Frame {
            panes,
            top: HEADER,
            bottom,
            nav,
            inspector,
        }
    }

    pub fn member(&self, row: usize) -> usize {
        (self.level + 1) * 100 + row * 3 + 1
    }
    pub fn select(&mut self, row: Option<usize>) {
        self.selected = row;
        self.part = 0;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn 最小画面でも二図が重ならず部材表が収まる() {
        let mut s = State::default();
        s.set_layout(Layout::Pair);
        let f = s.frame(960., 640.);
        let [(v, a), (u, b)] = f.panes[..] else {
            panic!()
        };
        assert_eq!((v, u, s.dock), (View::Plan, View::Orbit, Dock::Members));
        assert!(a.h >= 250. && a.x + a.w < b.x && b.x + b.w < 960. - f.inspector);
        assert_eq!(a.y + a.h, 440.);
        s.expanded = true;
        assert!(s.frame(960., 640.).panes.is_empty());
    }
    #[test]
    fn 右ドラッグは伏図と軸組図で移動し立体図で回転する() {
        for v in View::ALL {
            let mut c = Camera::default();
            c.drag(v, [12., 2.], false, false, [0.; 2]);
            if v == View::Orbit {
                assert_ne!(c.turn, 0.);
                assert_eq!(c.pan, [0.; 2]);
            } else {
                assert_eq!(c.turn, 0.);
                assert_eq!(c.pan, [12., 2.]);
            }
            c.drag(v, [1., 3.], true, false, [0.; 2]);
            assert_eq!(
                c.pan,
                if v == View::Orbit {
                    [1., 3.]
                } else {
                    [13., 5.]
                }
            );
        }
    }
    #[test]
    fn 拡大してもカーソル直下の点が動かない() {
        let mut c = Camera {
            pan: [10., 5.],
            ..Default::default()
        };
        c.scale_at([50., 25.], 2_f32.ln());
        assert_eq!(c.pan, [-30., -15.]);
        assert_eq!(c.zoom(), 2.);
    }
}
