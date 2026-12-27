//! 画面の操作確認用の三階建て架構。実物件の入力・解析結果とは別に扱う。
use crate::state::*;

pub type Point = [f32; 2];
pub const ORANGE: u32 = 0xd65b20;
pub const AXES: [&str; 3] = ["Y3", "Y2", "Y1"];
pub struct Line(Point, Point, f32, u32, f32, bool);
impl Line {
    pub fn vertices(&self, size: Point) -> [f32; 12] {
        let Self([x, y], [u, v], width, c, a, dot) = *self;
        let f = |shift: u32| ((c >> shift) & 255) as f32 / 255.;
        [
            x,
            y,
            u,
            v,
            size[0],
            size[1],
            width,
            if dot { 1. } else { 0. },
            f(16),
            f(8),
            f(0),
            a,
        ]
    }
}
pub struct Note {
    pub point: Point,
    pub name: String,
    pub selected: bool,
    pub axis: bool,
}
pub struct Sheet {
    pub rect: Rect,
    pub lines: Vec<Line>,
    pub notes: Vec<Note>,
    pub hits: Vec<(usize, Point, Point)>,
}

impl Sheet {
    pub fn hit(&self, p: Point) -> Option<(usize, usize)> {
        if !self.rect.contains(p) {
            return None;
        }
        self.hits.iter().rev().find_map(|&(i, a, b)| {
            let dx = b[0] - a[0];
            let dy = b[1] - a[1];
            let t = (((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / (dx * dx + dy * dy)).clamp(0., 1.);
            ((p[0] - a[0] - dx * t).hypot(p[1] - a[1] - dy * t) < 9.)
                .then_some((i, if t < 0.5 { 1 } else { 2 }))
        })
    }
    fn line(&mut self, a: Point, b: Point, w: f32, c: u32, alpha: f32) {
        if a != b {
            self.lines.push(Line(a, b, w, c, alpha, false));
        }
    }
    fn note(&mut self, p: Point, name: impl Into<String>, axis: bool, selected: bool) {
        self.notes.push(Note {
            point: p,
            name: name.into(),
            axis,
            selected,
        })
    }

    pub fn new(s: &State, view: View, rect: Rect, beam: u32) -> Self {
        let mut sheet = Self {
            rect,
            lines: vec![],
            notes: vec![],
            hits: vec![],
        };
        let [cx, cy] = rect.center();
        let guide = 0x86a29a;
        if s.grid == 0 {
            sheet.lines.push(Line(
                [rect.x, cy],
                [rect.x + rect.w, cy],
                rect.h,
                guide,
                0.45,
                true,
            ));
        } else if s.grid == 1 {
            for i in 0..=(rect.w / 20.) as usize {
                let x = rect.x + i as f32 * 20.;
                sheet.line([x, rect.y], [x, rect.y + rect.h], 0.7, guide, 0.22);
            }
            for i in 0..=(rect.h / 20.) as usize {
                let y = rect.y + i as f32 * 20.;
                sheet.line([rect.x, y], [rect.x + rect.w, y], 0.7, guide, 0.22);
            }
        }
        let camera = s.cameras[view as usize];
        let orbit = view == View::Orbit;
        let elevation = view == View::Elevation;
        let unit = if orbit {
            ((rect.w - 66.) / 26.).min((rect.h - 42.) / 22.)
        } else {
            ((rect.w - 116.) / 21.).min((rect.h - 141.) / if elevation { 10.8 } else { 12. })
        } * camera.zoom();
        let (sin, cos) = (0.63 + camera.turn).sin_cos();
        let (st, ct) = (0.5 + camera.tilt).sin_cos();
        let pos = |x: f32, y: f32, z: f32| {
            let (x, y, z) = (x - 10.5, y - 6., z - 5.4);
            let (u, v) = match view {
                View::Plan => (x, y),
                View::Elevation => (x, -z),
                View::Orbit => (x * cos - y * sin, (x * sin + y * cos) * st - z * ct),
            };
            [
                cx + camera.pan[0] + unit * u,
                cy + camera.pan[1] + unit * v + if orbit { 0. } else { 6. },
            ]
        };
        let xs = [0., 6., 15., 21.];
        let top = s.level as f32 * 3.6;
        let zmin = if orbit || elevation { 0 } else { s.level };
        let heavy = if s.layer == 1 {
            1.8
        } else if orbit {
            4.
        } else {
            7.
        };
        let level_count = if orbit || elevation { 3 } else { s.level };
        if !orbit {
            let [x0, y0] = pos(0., 0., 10.8);
            let [x1, y1] = pos(21., 12., 0.);
            for (i, x) in xs.into_iter().enumerate() {
                let x = pos(x, 0., 0.)[0];
                sheet.line([x, y0 - 43.], [x, y1 + 14.], 1., guide, 0.9);
                sheet.note([x, y1 + 27.], format!("X{}", i + 1), true, false);
                if s.dimensions && i < 3 {
                    let end = pos(xs[i + 1], 0., 0.)[0];
                    let m = (end + x) / 2.;
                    if end - x > 45. {
                        sheet.line([x, y0 - 39.], [m - 19., y0 - 39.], 1., guide, 1.);
                        sheet.line([m + 19., y0 - 39.], [end, y0 - 39.], 1., guide, 1.);
                        sheet.note(
                            [m, y0 - 39.],
                            if i == 1 { "9,000" } else { "6,000" },
                            false,
                            false,
                        );
                    }
                }
            }
            for i in 0..if elevation { 4 } else { 3 } {
                let y = pos(0., i as f32 * 6., (3 - i) as f32 * 3.6)[1];
                sheet.note(
                    [x0 - 27., y],
                    if elevation {
                        if i == 0 {
                            "RF".to_string()
                        } else {
                            format!("{}F", 4 - i)
                        }
                    } else {
                        format!("Y{}", i + 1)
                    },
                    true,
                    false,
                );
                sheet.line([x0 - 14., y], [x1 + 22., y], 1., guide, 0.9);
                if s.dimensions && i > 0 {
                    let half = if elevation { 1.8 } else { 3. } * unit;
                    let x = x1 + 23.;
                    sheet.note(
                        [x, y - half],
                        if elevation { "3,600" } else { "6,000" },
                        false,
                        false,
                    );
                    if half > 14. {
                        sheet.line([x, y - half * 2.], [x, y - half - 10.], 1., guide, 1.);
                        sheet.line([x, y - half + 10.], [x, y], 1., guide, 1.);
                    }
                }
            }
            if !elevation && s.layer != 1 {
                sheet.line(
                    [x0, cy + camera.pan[1] + 6.],
                    [x1, cy + camera.pan[1] + 6.],
                    y1 - y0,
                    beam,
                    0.075,
                );
                for x in [3., 10.5, 18.] {
                    // 上層の小梁が下層の符号を隠さないように、文字の範囲だけ線を切る。
                    let show_note = s.labels && (unit > 14. || (x == 10.5 && unit > 8.));
                    for y in [0., 6.] {
                        let start = pos(x, y, top);
                        let end = pos(x, y + 6., top);
                        if show_note {
                            sheet.line(start, [end[0], end[1] - 27.], 3., beam, 0.38);
                            sheet.line([end[0], end[1] - 7.], end, 3., beam, 0.38);
                        } else {
                            sheet.line(start, end, 3., beam, 0.38);
                        }
                    }
                }
            }
        }
        for k in zmin..=level_count {
            let z = k as f32 * 3.6;
            let opacity = if k == s.level { 1. } else { 0.53 };
            for x in xs {
                if !elevation {
                    sheet.line(pos(x, 0., z), pos(x, 12., z), heavy, beam, opacity * 0.85);
                }
                if k > 0 && (orbit || elevation) {
                    for y in [0., 6., 12.] {
                        sheet.line(pos(x, y, z), pos(x, y, z - 3.6), heavy + 1., beam, 0.86);
                        if elevation {
                            break;
                        }
                    }
                }
            }
            for i in 0..if elevation { 1 } else { 3 } {
                let row = if elevation {
                    s.selected.unwrap_or(0)
                } else {
                    i
                };
                let y = 12. - i as f32 * 6.;
                let sel = s.selected == Some(row) && k == s.level;
                let a = pos(6., y, z);
                let b = pos(15., y, z);
                sheet.line(pos(0., y, z), pos(21., y, z), heavy + 1., beam, opacity);
                if k == s.level {
                    sheet.hits.push((row, a, b));
                }
                if sel {
                    let mid = pos(10.5, y, z);
                    sheet.line(
                        if s.part == 2 { mid } else { a },
                        if s.part == 1 { mid } else { b },
                        heavy + 3.,
                        ORANGE,
                        1.,
                    );
                }
                if s.layer != 0 {
                    sheet.line(pos(0., y, z), pos(21., y, z), 1.4, 0x6085af, 1.);
                }
                if s.labels && !orbit && unit > 8. {
                    let [x, y1] = pos(10.5, y, z);
                    let id = s.member(row);
                    sheet.note(
                        [x, y1 - 17.],
                        if sel {
                            format!("G1  #{id}")
                        } else {
                            "G1".to_owned()
                        },
                        false,
                        sel,
                    );
                    if !orbit && unit > 14. {
                        for x in [3., 18.] {
                            sheet.note([pos(x, y, z)[0], y1 - 17.], "G2", false, false);
                        }
                    }
                }
                for x in xs {
                    let [x, y] = pos(x, y, z);
                    let t = if orbit { 3. } else { 6. };
                    sheet.line([x - t, y], [x + t, y], t * 2., beam, 1.);
                    sheet.line([x - 2., y], [x + 2., y], 4., 0xffffff, 1.);
                }
            }
        }
        sheet
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn 三階を選ぶと軸組図の二段目に表示する() {
        let state = State::default();
        let rect = Rect {
            x: 0.,
            y: 0.,
            w: 800.,
            h: 540.,
        };
        let sheet = Sheet::new(&state, View::Elevation, rect, 0);
        let y = |text: &str| sheet.notes.iter().find(|n| n.name == text).unwrap().point[1];
        assert_eq!(sheet.hits[0].1[1], y("3F"));
        assert!(y("RF") < y("3F"));
    }
    #[test]
    fn 二図でも選択位置を各図の内側に限定する() {
        let mut state = State::default();
        state.set_layout(Layout::Pair);
        let frame = state.frame(1280., 800.);
        let rect = frame.panes[0].1;
        let sheet = Sheet::new(&state, View::Plan, rect, 0);
        let [x, y] = rect.center();
        assert_eq!(sheet.hit([x - 20., y + 6.]), Some((1, 1)));
        assert_eq!(sheet.hit([x + 20., y + 6.]), Some((1, 2)));
        assert_eq!(sheet.hit(frame.panes[1].1.center()), None);
    }
}
