use super::*;
use sepika_app::{
    analysis::LocalFrame,
    deformation::{beam_display_curve, max_translation_mm},
    model::ElementKind,
    units::to_display::{force_kn, moment_kn_m},
};
use sepika_app::{app::ratio_preview::Reading, check_view::RatioBand};

pub(crate) const MAX_MIN: [u32; 2] = [PLUS, MINUS];
const PLUS: u32 = 0x1764b4;
const MINUS: u32 = 0xc04c34;
const MOVED: u32 = 0x8341af;
pub(crate) const RATIO_LEGEND: [(&str, u32); 4] = [
    ("0.80 以下", 0x148366),
    ("0.80 超～1.00", 0xb47609),
    ("1.00 超", 0xc33c36),
    ("未検定", 0x788491),
];

pub(crate) fn ratio_ink(r: &Reading) -> u32 {
    RATIO_LEGEND[match r.ratio.map(RatioBand::for_ratio) {
        Some(RatioBand::Good) => 0,
        Some(RatioBand::Caution) => 1,
        Some(RatioBand::Exceeded) => 2,
        None => 3,
    }]
    .1
}

pub(crate) fn ratio_value(v: f64) -> String {
    let mut text = if v >= 1000. || (v > 0. && v < 0.0005) {
        format!("{v:.1e}")
    } else {
        format!("{v:.3}")
    };
    if (text == "1.000" && RatioBand::for_ratio(v) == RatioBand::Exceeded)
        || (text == "0.800" && RatioBand::for_ratio(v) == RatioBand::Caution)
    {
        text.insert(0, '>');
    }

    text
}

pub(crate) fn ratio_text(r: &Reading) -> String {
    match r.ratio {
        None => r.verdict.to_string(),
        Some(v) => {
            let text = ratio_value(v);
            if r.incomplete {
                format!("{text}※")
            } else {
                text
            }
        }
    }
}
pub(crate) fn color(v: f64) -> u32 {
    if v < 0. { MINUS } else { PLUS }
}
#[test]
fn 丸めて境界に見える検定比を超過側の表示と区別する() {
    let show = |ratio: f64| {
        let r = Reading {
            ratio: Some(ratio),
            verdict: "".into(),
            incomplete: false,
            combination: String::new(),
            item: "".into(),
            detail: String::new(),
            xi: None,
            moment_sides_nmm: None,
            force_sides_n: None,
        };
        (ratio_text(&r), ratio_ink(&r))
    };
    assert_eq!(show(0.8), ("0.800".into(), RATIO_LEGEND[0].1));
    assert_eq!(show(0.80001), (">0.800".into(), RATIO_LEGEND[1].1));
    assert_eq!(show(1.), ("1.000".into(), RATIO_LEGEND[1].1));
    assert_eq!(show(1.00001), (">1.000".into(), RATIO_LEGEND[2].1));
}
#[test]
fn 自重時の軸組図で水平梁の正曲げは青で下向きに負曲げは朱で上向きに描く() {
    let mut s = State::default();
    s.project.linear = Some(s.project.session.linear_preview_task("DL".into())().unwrap());
    let rect = Rect {
        x: 0.,
        y: 0.,
        w: 800.,
        h: 600.,
    };
    let mut sheet = Sheet::new(&s, Key::new(&s, View::Elevation, rect, 0), 0);
    let mut beams = std::mem::take(&mut sheet.shapes);
    beams.retain(|shape| shape.edges().any(|(a, b)| a[1] == b[1] && a[0] != b[0]));
    sheet.lines.clear();
    sheet.draw_results(&s, &beams, Plot::Force(ForceComponent::Mz), 1., false);

    let mut colors = std::collections::HashSet::new();
    for &Line(a, b, _, ink, ..) in &sheet.lines {
        if a[0] == b[0] && a[1] != b[1] {
            assert_eq!(ink, if b[1] > a[1] { PLUS } else { MINUS });
            colors.insert(ink);
        }
    }
    assert_eq!(colors.len(), 2);
}

fn along(p: Point, dir: Point, t: f32) -> Point {
    [p[0] + dir[0] * t, p[1] + dir[1] * t]
}
fn diff(p: Point, q: Point) -> Point {
    [p[0] - q[0], p[1] - q[1]]
}
fn unit(p: Point) -> Option<Point> {
    let n = p[0].hypot(p[1]);
    (n > 1e-4).then(|| p.map(|v| v / n))
}
fn mix(a: Point, b: Point, t: f32) -> Point {
    along(a, diff(b, a), t)
}
fn number(v: f64) -> String {
    if v == 0. {
        "0".into()
    } else if v.abs() < 0.005 || v.abs() >= 100000. {
        format!("{v:.1e}")
    } else {
        format!("{v:.2}")
    }
}

impl Sheet {
    fn vector(&self, v: Coord) -> Point {
        [
            dot(v, self.projection.horizontal) as f32,
            dot(v, self.projection.vertical) as f32,
        ]
    }

    fn value(&mut self, p: Point, v: f64, color: u32) {
        self.value_text(p, number(v), color);
    }

    fn value_text(&mut self, p: Point, text: String, color: u32) {
        if self.values.len() >= 150
            || !self.rect.contains(p)
            || p[1] - self.rect.y < 35.
            || self.notes.iter().any(|note| {
                (p[0] - note.point[0]).abs() < 40. && (p[1] - note.point[1]).abs() < 20.
            })
            || self
                .values
                .iter()
                .any(|(q, _, _)| (p[0] - q[0]).abs() < 57. && (p[1] - q[1]).abs() < 18.)
        {
            return;
        }
        self.values.push((p, text, color));
    }

    pub(super) fn draw_ratios(&mut self, s: &State, shapes: &[Shape]) {
        let Some(period) = s.ratios() else { return };
        self.legend = format!(
            "{} 検定比　{}組　部材最大",
            s.check_period(),
            period.combinations.len()
        );
        for shape in shapes {
            let Some(member) = s.member_ratios(shape.id) else {
                continue;
            };
            let peak = &member.peak;
            let ink = ratio_ink(peak);
            self.stroke(shape, ink, if self.rect.w < 340. { -0.7 } else { 1.5 });
            let [a, b] = shape.points[..] else { continue };
            let middle = mix(a, b, 0.5);
            let normal = unit(diff(b, a)).map(|[x, y]| [y, -x]);
            let length = (a[0] - b[0]).hypot(a[1] - b[1]);
            if length > 65. {
                for station in &member.stations {
                    let p = mix(a, b, station.xi as f32);
                    self.line(
                        [p[0] - 3., p[1]],
                        [p[0] + 3., p[1]],
                        6.,
                        ratio_ink(&station.peak),
                        1.,
                    );
                }
            }
            if s.plot_values && (length > 58. || (normal.is_none() && self.rect.w > 340.)) {
                let dir = normal.unwrap_or([1., 0.]);
                let distance = if dir[0].abs() > 0.6 { 36. } else { 15. };
                let point = along(middle, dir, distance);
                if point[0] >= self.rect.x + 29. && point[0] <= self.rect.x + self.rect.w - 29. {
                    self.value_text(point, ratio_text(peak), ink);
                }
            }
        }
    }

    pub(super) fn draw_results(
        &mut self,
        s: &State,
        shapes: &[Shape],
        plot: Plot,
        gain: f32,
        values: bool,
    ) {
        let Some(preview) = &s.project.linear else {
            return;
        };
        let response = &preview.single.response;
        let envelope = preview.envelope.is_some();
        if envelope && !matches!(plot, Plot::Force(_)) {
            return;
        }
        let title = format!("{}　{}", s.result_label(), plot.label());
        let size = (self.rect.w.min(self.rect.h) * 0.095).clamp(20., 60.) * gain;
        if let Plot::Reaction(axis) = plot {
            let Some(supports) = &response.support_reactions else {
                self.legend = format!("{title}　反力未記録");
                return;
            };
            let convert = if axis < 3 { force_kn } else { moment_kn_m };
            let peak = supports
                .nodes
                .iter()
                .map(|(_, r)| r[axis].abs())
                .fold(0., f64::max);
            let frame = match self.key.view {
                View::Plan => s.plan.as_ref(),
                View::Elevation => s.elevation.as_ref(),
                View::Orbit => None,
            };
            let mut count = 0;
            let mut vector = [0.; 3];
            vector[axis % 3] = 1.;
            let projected = self.vector(vector);
            for &(id, r) in &supports.nodes {
                let center = s
                    .project
                    .model()
                    .foundations
                    .at(id)
                    .map_or(id, |site| site.center);
                if frame.is_some_and(|f| !f.node_on.get(center.index()).copied().unwrap_or(false)) {
                    continue;
                }
                let Some(n) = s.project.model().node(id) else {
                    continue;
                };
                let p = self.map(n.coord);
                let v = r[axis];
                count += 1;
                let ink = if v == 0. { 0x798b89 } else { color(v) };
                let ratio = if peak > 0. {
                    (v / peak).abs() as f32
                } else {
                    0.
                };
                let label = self.component_marker(
                    p,
                    projected,
                    v.signum() as f32,
                    size * ratio,
                    ink,
                    axis >= 3,
                );
                if values {
                    self.value(label, convert(v), ink);
                }
            }
            self.legend = if count == 0 {
                format!("{title}　支点のある階・立体図で確認")
            } else {
                format!(
                    "{title} ({})　{}支点　{}",
                    plot.unit(),
                    count,
                    if axis >= 3 {
                        "右ねじ正"
                    } else if unit(projected).is_none() {
                        "面外　符号で表示"
                    } else {
                        "全体座標"
                    }
                )
            };
            return;
        }
        let scale = match plot {
            Plot::Force(c) => {
                let peak = response
                    .members
                    .iter()
                    .flat_map(|(&id, rows)| {
                        (0..rows.len()).flat_map(move |j| preview.traces(id, j))
                    })
                    .flatten()
                    .map(|(_, v)| v[c.force_index()].abs())
                    .fold(0., f64::max);
                self.legend = if envelope {
                    format!("短期包絡 {} ({}) 青最大 朱最小", c.label(), plot.unit())
                } else {
                    format!(
                        "{title} ({})　全体 |最大| {}　青 ＋　朱 −",
                        plot.unit(),
                        number(peak * c.display_scale())
                    )
                };
                if peak == 0. {
                    return;
                }
                f64::from(size) / peak
            }
            Plot::Deformation => {
                let peak = max_translation_mm(&response.disp);
                let factor = if peak > 0. && self.projection.scale > 0. {
                    f64::from(size) / (peak * self.projection.scale)
                } else {
                    f64::from(gain)
                };
                self.legend = format!("{title}　節点補間 ×{}　数値 Uz (mm)", number(factor));
                factor
            }
            _ => unreachable!(),
        };
        let mut labelled = std::collections::HashSet::new();
        for shape in shapes {
            let m = &s.project.members[shape.id];
            let Some(index) = m.element else { continue };
            let elem = &s.project.model().elements[index];
            let Some(rows) = response.members.get(&elem.id) else {
                continue;
            };
            for (j, row) in rows.iter().enumerate() {
                let Some(ends) = s.project.segment_line(m, j, s.view_layer() != Layer::Input)
                else {
                    continue;
                };
                let [a, b] = ends.map(|q| self.map(q));
                if let Plot::Force(c) = plot {
                    for (bound, samples) in preview.traces(elem.id, j).iter().enumerate() {
                        let ink = |v| if envelope { MAX_MIN[bound] } else { color(v) };
                        let compare = |a: &f64, b: &f64| match (envelope, bound) {
                            (true, 0) => a.total_cmp(b),
                            (true, _) => b.total_cmp(a),
                            _ => a.abs().total_cmp(&b.abs()),
                        };
                        let Some(axis) = unit(diff(b, a)) else {
                            if c == ForceComponent::N
                                && let Some(v) = samples.iter().map(|(_, f)| f[0]).max_by(compare)
                                && v != 0.
                            {
                                let label = self.component_marker(
                                    a,
                                    [0.; 2],
                                    v.signum() as f32,
                                    (v.abs() * scale) as f32,
                                    ink(v),
                                    false,
                                );
                                if values {
                                    self.value(label, force_kn(v), ink(v));
                                }
                            }
                            continue;
                        };
                        let Some([u, v]) = s.project.segment_line(m, j, true) else {
                            continue;
                        };
                        let Ok(frame) = LocalFrame::from_nodes(u, v, elem.local_axis.ref_vector)
                        else {
                            continue;
                        };
                        let out = self.vector(c.plane().axis(frame.rot));
                        let dir = c.screen_normal(axis, out);
                        let mut last: Option<(Point, f64)> = None;
                        let mut largest = (a, 0., 0.);
                        for &(xi, force) in samples {
                            let val = force[c.force_index()];
                            let foot = mix(a, b, xi as f32);
                            let tip = along(foot, dir, (val * scale) as f32);
                            if last.is_none() || compare(&val, &largest.1).is_gt() {
                                largest = (tip, val, xi);
                            }
                            if let Some((prev, pv)) = last {
                                if envelope {
                                    self.line(
                                        prev,
                                        tip,
                                        if bound == 0 { 3. } else { 1.8 },
                                        ink(val),
                                        1.,
                                    );
                                } else if pv.is_sign_negative() != val.is_sign_negative()
                                    && pv != 0.
                                    && val != 0.
                                {
                                    let zero = mix(prev, tip, (pv / (pv - val)) as f32);
                                    self.line(prev, zero, 2.2, color(pv), 1.);
                                    self.line(zero, tip, 2.2, color(val), 1.);
                                } else if pv != 0. || val != 0. {
                                    self.line(
                                        prev,
                                        tip,
                                        2.2,
                                        color(if val == 0. { pv } else { val }),
                                        1.,
                                    );
                                }
                            }
                            self.line(
                                foot,
                                tip,
                                if xi == 0. || xi == 1. { 1.6 } else { 1. },
                                ink(val),
                                if xi == 0. || xi == 1. { 0.92 } else { 0.25 },
                            );
                            last = Some((tip, val));
                        }
                        if values && (largest.1 * scale).abs() > 1. {
                            self.value(
                                along(
                                    along(largest.0, dir, 13. * largest.1.signum() as f32),
                                    axis,
                                    if largest.2 == 0. {
                                        24.
                                    } else if largest.2 == 1. {
                                        -24.
                                    } else {
                                        0.
                                    },
                                ),
                                largest.1 * c.display_scale(),
                                ink(largest.1),
                            );
                        }
                    }
                } else {
                    let mut part = elem.clone();
                    part.nodes = row.segment.nodes.into_iter().collect();
                    if s.view_layer() == Layer::Input {
                        part.end_offsets_mm = [[0.; 3]; 2];
                    }
                    let Some(curve) = beam_display_curve(&part, ends, &response.disp) else {
                        continue;
                    };
                    let points = curve.polyline(
                        scale,
                        if elem.kind == ElementKind::Beam {
                            16
                        } else {
                            1
                        },
                    );
                    for pair in points.windows(2) {
                        self.line(self.map(pair[0]), self.map(pair[1]), 2.7, MOVED, 1.);
                    }
                    for (k, node) in row.segment.nodes.into_iter().enumerate() {
                        if !labelled.insert(node) {
                            continue;
                        }
                        let p = curve.point_at(k as f64, scale);
                        self.line(self.map(ends[k]), self.map(p), 1., MOVED, 0.45);
                        self.marker(p, 5., MOVED);
                        if values {
                            self.value(
                                along(self.map(p), [1.9, 1.], 14.),
                                response.disp[node.index()][2],
                                MOVED,
                            );
                        }
                    }
                }
            }
        }
    }

    fn component_marker(
        &mut self,
        p: Point,
        projected: Point,
        sign: f32,
        length: f32,
        ink: u32,
        moment: bool,
    ) -> Point {
        let radius = if moment {
            8. + length * 0.28
        } else {
            6. + length * 0.15
        };
        if length > 0.
            && !moment
            && let Some(dir) = unit(projected)
        {
            let dir = dir.map(|v| v * sign);
            let tip = along(p, dir, 10. + length);
            self.line(p, tip, 2.6, ink, 1.);
            for side in [-1., 1.] {
                self.line(
                    tip,
                    along(along(tip, dir, -8.), [dir[1], -dir[0]], side * 4.),
                    2.5,
                    ink,
                    1.,
                );
            }
            return along(along(tip, dir, 14.), [dir[1], -dir[0]], 26.);
        }
        for i in 0..24 {
            let vertex = |k: f32| {
                let (y, x) = (k * std::f32::consts::TAU / 24.).sin_cos();
                along(p, [x, y], radius)
            };
            self.line(vertex(i as f32), vertex(i as f32 + 1.), 2., ink, 1.);
        }
        if length > 0. {
            self.line([p[0] - 4., p[1]], [p[0] + 4., p[1]], 2., ink, 1.);
            if sign > 0. {
                self.line([p[0], p[1] - 4.], [p[0], p[1] + 4.], 2., ink, 1.);
            }
        }
        [p[0] + radius + 24., p[1] - 16.]
    }
}
