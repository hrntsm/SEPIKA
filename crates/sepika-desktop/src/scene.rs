use crate::{
    pick::Shape,
    project::{Coord, Member},
    state::*,
};

pub type Point = [f32; 2];
pub const ORANGE: u32 = 0xd65b20;
pub const INTERMEDIATE: u32 = 0x008171;
pub const RECEIVER: u32 = 0x1966af;
fn drawing_bounds(s: &State) -> impl Iterator<Item = Coord> + '_ {
    let m = s.project.model();
    let grid = sepika_app::geometry::space_grid(m);
    let mut corners = Vec::new();
    if let (Some(x0), Some(x1), Some(y0), Some(y1)) = (
        grid.x_lines.first(),
        grid.x_lines.last(),
        grid.y_lines.first(),
        grid.y_lines.last(),
    ) {
        let mut zs = m.stories.iter().filter_map(|story| story.sl_mm());
        let z0 = zs.next().unwrap_or(0.);
        let z1 = zs.next_back().unwrap_or(z0);
        for x in [x0.coord, x1.coord] {
            for y in [y0.coord, y1.coord] {
                corners.extend([[x, y, z0], [x, y, z1]]);
            }
        }
    }
    m.nodes.iter().map(|n| n.coord).chain(corners)
}

fn wall_layer(g: &sepika_app::model::WallDiagram, point: Coord, reference: bool) -> Coord {
    if reference {
        std::array::from_fn(|k| point[k] - g.offset_mm * g.normal[k])
    } else {
        point
    }
}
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
fn project_point([x, y]: Point, [a, b]: Point, [c, d]: Point) -> Option<(f32, f32)> {
    let (u, v) = (c - a, d - b);
    let den = u * u + v * v;
    if den < 1. {
        return None;
    }
    let t = (((x - a) * u + (y - b) * v) / den).clamp(0., 1.);
    Some(((x - a - t * u).hypot(y - b - t * v), t))
}

mod prepared;
pub(crate) mod results;
mod selection;
mod snapping;
pub mod solid;

pub struct Note {
    pub splice: bool,
    pub point: Point,
    pub name: String,
    pub member: Option<usize>,
    pub axis: bool,
}

#[derive(PartialEq)]
pub struct Key {
    pub moving: bool,
    view: View,
    rect: Rect,
    camera: Camera,
    pub level: usize,
    axis: usize,
    plot: Option<(Plot, i8, bool)>,
    source: Option<Option<usize>>,
    checks: Option<(bool, bool)>,
    constraints: bool,
    supports: bool,
    style: (usize, Layer, bool, bool, MemberStyle, u32),
}
impl Key {
    fn solid(&self) -> bool {
        self.view == View::Orbit
            && self.style.4 == MemberStyle::Solid
            && self.plot.is_none()
            && self.checks.is_none()
            && matches!(self.style.1, Layer::Building | Layer::Overlay)
    }
    pub fn new(s: &State, view: View, rect: Rect, beam: u32) -> Self {
        Self {
            view,
            rect,
            moving: false,
            camera: s.cameras[view as usize],
            checks: s.ratios().map(|_| (s.short_checks, s.plot_values)),
            level: if view == View::Plan { s.level } else { 0 },
            axis: if view == View::Elevation { s.axis } else { 0 },
            plot: s
                .active_plot()
                .map(|plot| (plot, s.plot_step, s.plot_values)),
            source: s.active_plot().and_then(|_| {
                s.project
                    .linear
                    .as_ref()
                    .map(|p| p.envelope.is_none().then_some(p.single.active))
            }),
            constraints: s.prepared().is_some() && s.show_constraints,
            supports: s.prepared().is_some() && s.show_supports,
            style: (
                s.grid,
                s.view_layer(),
                s.labels,
                s.dimensions,
                s.styles[view as usize],
                beam,
            ),
        }
    }
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum FaceHighlight {
    Hover,
    Selected,
}

pub struct Sheet {
    pub solid: Option<std::sync::Arc<solid::Geometry>>,
    #[cfg(any(windows, target_arch = "wasm32"))]
    pub gpu: crate::gpu::SheetCache,
    pub face_highlights: Vec<(usize, FaceHighlight)>,
    targets: snapping::Targets,
    pub key: Key,
    pub rect: Rect,
    pub lines: Vec<Line>,
    pub notes: Vec<Note>,
    pub values: Vec<(Point, String, u32)>,
    pub legend: String,
    pub shapes: Vec<Shape>,
    unresolved: Vec<Shape>,
    pub base: usize,
    pub background: usize,
    base_notes: usize,
    projection: Projection,
    pub sites: Vec<crate::editing::Snap>,
}

#[derive(Clone, Copy)]
struct Projection {
    horizontal: Coord,
    vertical: Coord,
    depth: Coord,
    center: Coord,
    radius_mm: f64,
    perspective: f64,
    scale: f64,
    screen: Point,
}
fn dot(a: Coord, b: Coord) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
impl Projection {
    fn new(s: &State, key: &Key) -> Self {
        let c = key.camera;
        let (horizontal, vertical, depth) = match key.view {
            View::Plan => ([1., 0., 0.], [0., -1., 0.], [0., 0., 1.]),
            View::Elevation => {
                let [x, y, _] = s.elevation.as_ref().map_or([0., 1., 0.], |f| f.normal);
                let sign = if y < 0. || (y.abs() < 1e-6 && x > 0.) {
                    -1.
                } else {
                    1.
                };
                (
                    [y * sign, -x * sign, 0.],
                    [0., 0., -1.],
                    [-x * sign, -y * sign, 0.],
                )
            }
            View::Orbit => {
                let [right, down, depth] =
                    sepika_app::diagram_view::orbit_axes(c.turn.into(), c.tilt.into());
                (right, down, depth)
            }
        };
        let mut min = [f64::INFINITY; 3];
        let mut max = [f64::NEG_INFINITY; 3];
        let view_coords = |p| [dot(p, horizontal), dot(p, vertical), dot(p, depth)];
        let include = |p| {
            let point_mm = if key.view == View::Orbit {
                p
            } else {
                view_coords(p)
            };
            for (i, v) in point_mm.into_iter().enumerate() {
                min[i] = min[i].min(v);
                max[i] = max[i].max(v);
            }
        };
        if key.solid() && !solid::geometry(&s.project).bounds.is_empty() {
            solid::geometry(&s.project)
                .bounds
                .iter()
                .copied()
                .for_each(include);
        } else {
            drawing_bounds(s)
                .chain(
                    s.project
                        .members
                        .iter()
                        .flat_map(|m| m.actual.iter().copied()),
                )
                .for_each(include);
        }
        if !min[0].is_finite() {
            min = [0.; 3];
            max = [1.; 3];
        }
        let r = key.rect;
        let margin = if key.checks.is_some() {
            (r.w * 0.30).clamp(64., 128.)
        } else if key.plot.is_some() {
            (r.h.min(r.w) * 0.36).clamp(70., 212.)
        } else {
            128.
        };
        let header = if key.plot.is_some() || key.checks.is_some() || s.prepared().is_some() {
            44.
        } else {
            10.
        };
        let perspective: f64 = if key.view == View::Orbit && c.perspective {
            0.4
        } else {
            0.
        };
        let radius_mm = (0.5
            * (max[0] - min[0])
                .hypot(max[1] - min[1])
                .hypot(max[2] - min[2]))
        .max(1.);
        let midpoint_mm = std::array::from_fn(|i| (min[i] + max[i]) * 0.5);
        let (center, width_mm, height_mm) = if key.view == View::Orbit {
            // 投影後の外接矩形に合わせると回転のたびに倍率と回転中心が変わる。
            let diameter_mm = 2. * radius_mm / (1. - perspective * perspective).sqrt();
            (view_coords(midpoint_mm), diameter_mm, diameter_mm)
        } else {
            (
                midpoint_mm,
                (max[0] - min[0]).max(1.),
                (max[1] - min[1]).max(1.),
            )
        };
        let scale = ((r.w - margin).max(20.) as f64 / width_mm)
            .min((r.h - margin - header).max(20.) as f64 / height_mm)
            * c.zoom() as f64;
        let screen = std::array::from_fn(|i| r.center()[i] + c.pan[i]);
        Self {
            radius_mm,
            perspective,
            horizontal,
            vertical,
            depth,
            scale,
            center,
            screen,
        }
    }
    fn weight(&self, p: Coord) -> f64 {
        (1. - self.perspective * (dot(p, self.depth) - self.center[2]) / self.radius_mm).max(0.05)
    }
    fn map(&self, p: Coord) -> Point {
        std::array::from_fn(|i| {
            self.screen[i]
                + ((dot(p, [self.horizontal, self.vertical][i]) - self.center[i]) * self.scale
                    / self.weight(p)) as f32
        })
    }
}
pub fn focus_selection(s: &mut State, view: View, rect: Rect) {
    let points: Vec<_> = s
        .selection
        .iter()
        .map(|&i| &s.project.members[i])
        .filter(|member| s.visible(member, view))
        .flat_map(|m| m.reference.iter().chain(&m.actual).copied())
        .collect();
    focus_points(s, view, rect, &points);
}
pub fn focus_points(s: &mut State, view: View, rect: Rect, points: &[Coord]) {
    let mut key = Key::new(s, view, rect, 0);
    key.camera.pan = [0.; 2];
    key.camera.zoom_log = 0.;
    let projection = Projection::new(s, &key);
    let mut min = [f32::INFINITY; 2];
    let mut max = [f32::NEG_INFINITY; 2];
    for &p in points {
        let xy = projection.map(p);
        for k in 0..2 {
            min[k] = min[k].min(xy[k]);
            max[k] = max[k].max(xy[k]);
        }
    }
    if !min[0].is_finite() {
        return;
    }
    let scale = ((rect.w - 64.).max(20.) / (max[0] - min[0]).max(1.))
        .min((rect.h - 64.).max(20.) / (max[1] - min[1]).max(1.));
    let camera = &mut s.cameras[view as usize];
    camera.zoom_log = scale.ln().clamp(-1.8, 2.8);
    camera.pan =
        std::array::from_fn(|k| (rect.center()[k] - (min[k] + max[k]) * 0.5) * camera.zoom());
}

impl Sheet {
    fn line(&mut self, a: Point, b: Point, w: f32, c: u32, alpha: f32) {
        if a != b {
            self.lines.push(Line(a, b, w, c, alpha, false));
        }
    }
    pub fn note(&mut self, p: Point, name: impl Into<String>, axis: bool, member: Option<usize>) {
        self.notes.push(Note {
            splice: false,
            point: p,
            name: name.into(),
            axis,
            member,
        })
    }

    pub fn new(s: &State, key: Key, beam: u32) -> Self {
        let rect = key.rect;
        let view = key.view;
        let proj = Projection::new(s, &key);
        let mut sheet = Self {
            solid: key.solid().then(|| solid::geometry(&s.project).clone()),
            #[cfg(any(windows, target_arch = "wasm32"))]
            gpu: Default::default(),
            face_highlights: vec![],
            targets: Default::default(),
            key,
            rect,
            lines: vec![],
            notes: vec![],
            values: Vec::new(),
            legend: String::new(),
            shapes: vec![],
            unresolved: vec![],
            base: 0,
            background: 0,
            base_notes: 0,
            projection: proj,
            sites: vec![],
        };
        let [_, cy] = rect.center();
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

        sheet.background = sheet.lines.len();
        if sheet.key.moving && sheet.solid.as_ref().is_some_and(|g| !g.incomplete) {
            sheet.base = sheet.background;
            return sheet;
        }
        let other_plan;
        let frame = match view {
            View::Plan if sheet.key.level != s.level => {
                other_plan = s.project.plan(sheet.key.level);
                &other_plan
            }
            View::Plan => &s.plan,
            View::Elevation => &s.elevation,
            View::Orbit => &None,
        };
        let level = sheet.key.level;
        if view != View::Orbit {
            sheet.guides(s, view, &proj)
        }
        if let Some(prepared) = s.prepared() {
            sheet.draw_prepared(s, prepared, frame);
            sheet.base = sheet.lines.len();
            sheet.base_notes = sheet.notes.len();
            return sheet;
        }
        for (id, m) in s
            .project
            .members
            .iter()
            .enumerate()
            .filter(|(_, m)| s.visible_in(m, view, frame, level))
        {
            let coords = if s.view_layer() == Layer::Input {
                &m.reference
            } else {
                &m.actual
            };
            let mut points = coords.iter().map(|&p| proj.map(p)).collect::<Vec<_>>();
            let mut contours = vec![];
            if let Some(id) = m.wall
                && let Some(g) = &s.project.walls[id.index()].diagram
            {
                let model = s.project.model();
                let rectangle = |r| {
                    g.rectangle(r)
                        .map(|pt| proj.map(wall_layer(g, pt, s.view_layer() == Layer::Input)))
                };
                if let Some(layout) = model.wall_layout(id)
                    && let Some((first, rest)) = layout.rectangles_mm.split_first()
                {
                    points = rectangle(*first).to_vec();
                    contours.extend(rest.iter().map(|&r| rectangle(r)));
                } else if let Some(w) = model.wall_plate(id) {
                    contours.extend(w.openings.iter().filter_map(|o| o.rect()).map(rectangle));
                }
            }
            let depth =
                coords.iter().map(|&p| dot(p, proj.depth)).sum::<f64>() / coords.len() as f64;
            let width = if m.plate() {
                1.6
            } else if m.kind == "小梁" || m.kind == "ブレース" {
                2.2
            } else if view == View::Orbit {
                2.8
            } else {
                4.
            };
            sheet.shapes.push(Shape {
                id,
                points,
                contours,
                width,
                depth,
                plate: m.plate(),
            });
        }
        // 伏図で梁の両端と重なる柱も、位置記号の中心をクリックして選べるようにする。
        let symbol =
            |shape: &Shape| view == View::Plan && matches!(shape.points.as_slice(),[a,b] if a==b);
        sheet.shapes.sort_by(|a, b| {
            b.plate
                .cmp(&a.plate)
                .then_with(|| symbol(a).cmp(&symbol(b)))
                .then_with(|| a.depth.total_cmp(&b.depth))
        });
        let shapes = std::mem::take(&mut sheet.shapes);
        let mut labels: Vec<Point> = sheet.notes.iter().map(|n| n.point).collect();
        let mut candidates = 0;
        for shape in &shapes {
            let m = &s.project.members[shape.id];
            let color = if m.plate() {
                0x75a29e
            } else if s.view_layer() == Layer::Input {
                0x506fa3
            } else if m.kind == "柱" {
                0x325466
            } else {
                beam
            };
            if shape.plate && view != View::Orbit {
                sheet.hatch(shape, color);
            }
            if sheet.key.checks.is_some() {
                sheet.stroke(shape, 0xb5c4c0, -0.8);
                continue;
            }
            if sheet.key.plot.is_some() {
                sheet.stroke(shape, 0x91aaa8, -0.8);
                continue;
            }
            if !sheet.has_faces(shape.id) {
                sheet.stroke(shape, color, 0.);
            }
            if let Some(index) = m.edge {
                let edge = &s.project.edges[index];
                let slab = &s.project.model().edge_slabs[index];
                sheet.trace(&edge.free_tip, 0x207594, 2.5);
                for support in &edge.supports {
                    let model = s.project.model();
                    let elem = &model.elements[support.beam.index()];
                    let Ok([a, b]) = model.member_axis_coords(elem) else {
                        continue;
                    };
                    let point = |x: f64| -> Coord {
                        std::array::from_fn(|k| {
                            a[k] + (b[k] - a[k]) * x / model.member_length(elem)
                        })
                    };
                    sheet.trace(&support.range_mm.map(point), 0x27856f, 4.);
                    for gap in &support.gaps_mm {
                        sheet.trace(&gap.map(point), ORANGE, 4.5);
                    }
                }
                if view == View::Orbit
                    && let sepika_app::model::EdgeTip::Upstand { height_mm, .. } = slab.tip
                {
                    let top: Vec<_> = edge
                        .free_tip
                        .iter()
                        .map(|&[x, y, z]| [x, y, z + height_mm])
                        .collect();
                    sheet.trace(&top, 0x207594, 2.5);
                    for (&base, &end) in edge.free_tip.iter().zip(&top) {
                        sheet.trace(&[base, end], 0x207594, 1.5);
                    }
                }
                if s.labels {
                    let center = std::array::from_fn(|k| {
                        shape.points.iter().map(|p| p[k]).sum::<f32>() / shape.points.len() as f32
                    });
                    sheet.note(center, m.key.clone(), false, Some(shape.id));
                }
            }
            if let Some(id) = m.wall
                && let Some(g) = &s.project.walls[id.index()].diagram
            {
                let at = |pt| wall_layer(g, pt, s.view_layer() == Layer::Input);
                for slit in &g.slits {
                    sheet.trace(&slit.map(at), ORANGE, 4.);
                }
                if view != View::Plan && s.labels {
                    let model = s.project.model();
                    for part in &g.parts {
                        let mut text = s.project.mark(m).to_owned();
                        if part.name != "壁版" {
                            text.push_str(part.name);
                        }
                        sheet.note(proj.map(at(part.label)), text, false, Some(shape.id));
                    }
                    if let Some(w) = model.wall_plate(id) {
                        for (i, o) in w.openings.iter().enumerate() {
                            let Some([x, z, r, t]) = o.rect() else {
                                continue;
                            };
                            let mark = model
                                .wall_layout(id)
                                .and_then(|l| l.openings.get(i))
                                .map(|a| a.mark.as_str())
                                .unwrap_or("");
                            let label = if mark.is_empty() {
                                format!("開口{}", i + 1)
                            } else {
                                mark.to_owned()
                            };
                            sheet.note(
                                proj.map(at(g.point((x + r) / 2., (z + t) / 2.))),
                                label,
                                false,
                                Some(shape.id),
                            );
                        }
                    }
                }
            }
            if sheet.key.style.4 == MemberStyle::Outline && s.view_layer() != Layer::Input {
                sheet.profile(s, shape.id, color)
            }
            if s.view_layer() != Layer::Input
                && let Some(sepika_app::model::SupportMemberId::Primary(id)) = m.support
                && let Some(Ok(xs)) = s.project.splice_mm.get(&id)
                && let [a, b] = m.actual[..]
            {
                let len = sepika_app::geometry::vec3::dist(a, b);
                let [u, v] = proj.map(a);
                let [r, t] = proj.map(b);
                let dl = (r - u).hypot(t - v);
                if dl > 1. {
                    let (dx, dy) = ((r - u) / dl, (t - v) / dl);
                    for &x in xs {
                        let [px, py] = proj.map(sepika_app::geometry::vec3::lerp(a, b, x / len));
                        for step in [-2.2, 2.2] {
                            let (cx, cy) = (px + step * dx, py + step * dy);
                            sheet.line(
                                [cx - 6. * dy, cy + 6. * dx],
                                [cx + 6. * dy, cy - 6. * dx],
                                2.,
                                0xb65c2e,
                                1.,
                            );
                        }
                        if s.labels && view != View::Orbit {
                            let label = crate::editing::splice::label(&s.project, m, x);
                            for side in [1., -1.] {
                                let at = [px + dy * 18. * side, py - dx * 18. * side];
                                if labels.iter().any(|q| {
                                    (at[0] - q[0]).abs() < 62. && (at[1] - q[1]).abs() < 19.
                                }) {
                                    continue;
                                }
                                sheet.notes.push(Note {
                                    point: at,
                                    name: format!("継 {label}"),
                                    axis: false,
                                    member: Some(shape.id),
                                    splice: true,
                                });
                                labels.push(at);
                                break;
                            }
                        }
                    }
                }
            }
            if s.view_layer() == Layer::Overlay {
                for pair in m.reference.windows(2) {
                    sheet.line(proj.map(pair[0]), proj.map(pair[1]), 1.4, 0x5a83db, 1.)
                }
            }
            if s.labels
                && s.project.mark(m) != "—"
                && candidates < 350
                && let [a, b] = shape.points[..]
            {
                let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
                let len = dx.hypot(dy);
                if len > if view == View::Orbit { 80. } else { 45. } {
                    candidates += 1;
                    let half_width = (s.project.mark(m).chars().count() as f32 * 4. + 4.).min(22.);
                    // 線は文字の上に合成されるので、材軸をまたぐ位置には符号を置かない。
                    for side in [1., -1.] {
                        let at = [
                            (a[0] + b[0]) / 2. + dy * 16. * side / len,
                            (a[1] + b[1]) / 2. - dx * 16. * side / len,
                        ];
                        let area = Rect {
                            x: at[0] - half_width,
                            y: at[1] - 9.,
                            w: 2. * half_width,
                            h: 18.,
                        };
                        if rect.contains(at)
                            && !shapes.iter().any(|other| {
                                other
                                    .edges()
                                    .any(|(p, q)| crate::pick::clip(p, q, area).is_some())
                            })
                            && !labels.iter().any(|p: &Point| {
                                (p[0] - at[0]).abs() < 42. && (p[1] - at[1]).abs() < 19.
                            })
                        {
                            labels.push(at);
                            sheet.note(at, s.project.mark(m), false, Some(shape.id));
                            break;
                        }
                    }
                }
            }
        }
        if let Some((plot, step, values)) = sheet.key.plot {
            sheet.draw_results(s, &shapes, plot, Plot::scale(step) as f32, values);
        }
        if s.ratios().is_some() {
            sheet.draw_ratios(s, &shapes);
        }
        if sheet.solid.as_ref().is_some_and(|g| g.incomplete) {
            sheet.unresolved = shapes
                .iter()
                .filter(|sh| !sheet.has_faces(sh.id))
                .cloned()
                .collect();
        }
        sheet.shapes = shapes;
        let model = s.project.model();
        let mut dedicated = std::collections::HashSet::new();
        for f in &model.foundations.sites {
            if f.rigid() {
                dedicated.insert(f.support);
            }
            let Some(n) = model.node(f.center) else {
                continue;
            };
            if frame.as_ref().is_some_and(|frame| {
                !frame
                    .node_on
                    .get(f.center.index())
                    .copied()
                    .unwrap_or(false)
            }) {
                continue;
            }
            let a = proj.map(n.coord);
            let b = proj.map(f.position_mm(n.coord));
            if !rect.contains(b) {
                continue;
            }
            let ink = if f.rigid() { 0x406fba } else { 0x218278 };
            if a != b {
                sheet.line(a, b, 1.7, ink, 1.);
            }
            let [x, y] = b;
            let shape = match f.kind {
                sepika_app::model::FoundationKind::Pile => vec![
                    [x, y - 8.],
                    [x + 8., y],
                    [x, y + 8.],
                    [x - 8., y],
                    [x, y - 8.],
                ],
                sepika_app::model::FoundationKind::Spread => vec![
                    [x - 7., y - 7.],
                    [x + 7., y - 7.],
                    [x + 7., y + 7.],
                    [x - 7., y + 7.],
                    [x - 7., y - 7.],
                ],
                sepika_app::model::FoundationKind::Support => {
                    vec![[x, y - 5.], [x + 7., y + 6.], [x - 7., y + 6.], [x, y - 5.]]
                }
            };
            for pair in shape.windows(2) {
                sheet.line(pair[0], pair[1], 1.7, ink, 1.)
            }
            if s.labels {
                sheet.note([x + 13., y - 13.], f.mark.clone(), false, None);
            }
        }
        sheet.base = sheet.lines.len();
        sheet.base_notes = sheet.notes.len();
        for (i, n) in s.project.model().nodes.iter().enumerate() {
            if dedicated.contains(&n.id) {
                continue;
            }
            if frame.as_ref().is_none_or(|f| f.node_on[i]) && rect.contains(proj.map(n.coord)) {
                sheet.sites.push(crate::editing::Snap {
                    point: sepika_app::edit::SnapPoint::Node(n.id),
                    mm: n.coord,
                });
            }
        }
        if view != View::Orbit {
            let grid = sepika_app::geometry::space_grid(s.project.model());
            for q in grid.points() {
                let on = if view == View::Plan {
                    s.project
                        .model()
                        .stories
                        .get(level)
                        .and_then(|l| l.sl_mm())
                        .is_some_and(|z| (z - q[2]).abs() < 1.)
                } else {
                    s.project.axes.get(s.axis).is_some_and(|a| a.contains(q))
                };
                if on && rect.contains(proj.map(q)) {
                    sheet.sites.push(crate::editing::Snap {
                        point: sepika_app::edit::SnapPoint::Grid(q),
                        mm: q,
                    });
                }
            }
        }
        sheet
    }
    fn hatch(&mut self, shape: &Shape, color: u32) {
        let mut y = shape
            .vertices()
            .map(|p| p[1])
            .fold(f32::INFINITY, f32::min)
            .max(self.rect.y)
            + 4.;
        let bottom = shape
            .vertices()
            .map(|p| p[1])
            .fold(f32::NEG_INFINITY, f32::max)
            .min(self.rect.y + self.rect.h);
        let mut cuts = Vec::new();
        while y < bottom {
            cuts.clear();
            for (a, b) in shape.edges() {
                if (a[1] <= y) != (b[1] <= y) {
                    cuts.push(a[0] + (b[0] - a[0]) * ((y - a[1]) / (b[1] - a[1])));
                }
            }
            cuts.sort_by(f32::total_cmp);
            for &[x1, x2] in cuts.as_chunks::<2>().0 {
                self.line([x1, y], [x2, y], 1.6, color, 0.18);
            }
            y += 8.;
        }
    }
    fn stroke(&mut self, shape: &Shape, color: u32, extra: f32) {
        for (a, b) in shape.edges() {
            let w = shape.width + extra;
            if (a[0] - b[0]).hypot(a[1] - b[1]) < 1. {
                let d = w + 2.;
                self.line([a[0] - d, a[1]], [a[0] + d, a[1]], 2. * d, color, 1.);
            } else {
                self.line(a, b, w, color, 0.95);
            }
        }
    }
    pub fn map(&self, p: Coord) -> Point {
        self.projection.map(p)
    }
    pub fn nearest_part(&self, s: &State, index: usize, p: Point) -> usize {
        let m = &s.project.members[index];
        (0..s.segment_count(m))
            .filter_map(|i| {
                let [a, b] = s.displayed_segment(m, i)?;
                let (distance, _) = project_point(p, self.map(a), self.map(b))?;
                Some((distance, i))
            })
            .min_by(|a, b| a.0.total_cmp(&b.0))
            .map_or(0, |(_, i)| i)
    }
    pub fn snap(&self, p: Point) -> Option<crate::editing::Snap> {
        self.snap_where(p, |_| true)
    }
    pub fn snap_where(
        &self,
        p: Point,
        accept: impl Fn(&crate::editing::Snap) -> bool,
    ) -> Option<crate::editing::Snap> {
        self.snap_among(p, self.sites.iter().copied().filter(accept))
    }
    fn snap_among(
        &self,
        p: Point,
        sites: impl Iterator<Item = crate::editing::Snap>,
    ) -> Option<crate::editing::Snap> {
        sites
            .filter_map(|s| {
                let [x, y] = self.map(s.mm);
                let len = (x - p[0]).hypot(y - p[1]);
                (len <= 10.).then_some((s, len))
            })
            .min_by(|(a, da), (b, db)| {
                let grid = |s: &crate::editing::Snap| {
                    matches!(s.point, sepika_app::edit::SnapPoint::Grid(_))
                };
                grid(a)
                    .cmp(&grid(b))
                    .then_with(|| da.total_cmp(db))
                    .then_with(|| {
                        dot(b.mm, self.projection.depth)
                            .total_cmp(&dot(a.mm, self.projection.depth))
                    })
            })
            .map(|(s, _)| s)
    }
    pub fn marker(&mut self, p: Coord, width: f32, color: u32) {
        let [x, y] = self.map(p);
        self.line([x - width / 2., y], [x + width / 2., y], width, color, 1.);
    }
    pub fn trace(&mut self, points: &[Coord], color: u32, width: f32) {
        for pair in points.windows(2) {
            self.line(self.map(pair[0]), self.map(pair[1]), width, color, 0.95)
        }
        if points.len() > 2 {
            self.line(
                self.map(points[0]),
                self.map(*points.last().unwrap()),
                width,
                color,
                0.95,
            )
        }
    }
    pub fn highlight(&mut self, s: &State) {
        self.face_highlights.clear();
        if self.solid.is_some() {
            if let Some(id) = s.hover
                && !s.selection.contains(&id)
            {
                self.face_highlights.push((id, FaceHighlight::Hover));
            }
            self.face_highlights
                .extend(s.selection.iter().map(|&id| (id, FaceHighlight::Selected)));
        }
        self.lines.truncate(self.base);
        self.notes.truncate(self.base_notes);
        let shapes = std::mem::take(&mut self.shapes);
        let route = s.gravity_trace();
        for sh in &shapes {
            let m = &s.project.members[sh.id];
            let parts = s.project.segments(m);
            if let Some(path) = route {
                use sepika_app::model::SupportMemberId::{Primary, Secondary};
                match m.support {
                    Some(Primary(id)) if path.members_n.contains_key(&id) => {
                        self.stroke(sh, RECEIVER, 2.)
                    }
                    Some(Secondary(id))
                        if path.ends.binary_search_by_key(&id, |e| e.sender).is_ok() =>
                    {
                        self.stroke(sh, INTERMEDIATE, 2.)
                    }
                    _ if m.is_source(path.source) => {
                        if m.plate() {
                            self.hatch(sh, INTERMEDIATE)
                        } else {
                            self.stroke(sh, INTERMEDIATE, 2.)
                        }
                    }
                    _ => {}
                }
            }
            if s.selection.contains(&sh.id) {
                if s.segment
                    && s.selection.len() == 1
                    && s.segment_count(m) > 1
                    && let Some(line) = s.displayed_segment(m, s.part)
                {
                    self.trace(&line, ORANGE, sh.width + 3.);
                } else if !self.has_faces(sh.id) || s.through {
                    self.stroke(sh, ORANGE, 3.)
                }
            }
            if s.prepared().is_none() && parts.len() > 1 {
                for part in &parts[1..] {
                    let n = part.nodes[0];
                    self.marker(s.project.topology.nodes_mm[n.index()], 9., 0x0b6bba);
                }
            }
            if matches!(s.view_layer(), Layer::Input | Layer::Overlay)
                && !parts.is_empty()
                && let [a, b] = m.reference[..]
            {
                for q in [a, b] {
                    self.marker(q, 5., 0x506fa3)
                }
            }
            if s.selected == Some(sh.id)
                && let Some(frame) = s.prepared()
            {
                self.prepared_labels(s, frame, m);
            }
            if s.hover == Some(sh.id) && !self.has_faces(sh.id) {
                self.stroke(sh, 0xe7aa27, 1.5)
            }
            if (s.hover == Some(sh.id) || s.selection.contains(&sh.id))
                && let Some(check) = s.member_ratios(sh.id)
            {
                self.stroke(sh, results::ratio_ink(&check.peak), -0.8);
            }
        }
        self.shapes = shapes;
        if let (Some(frame), Some(index)) = (s.prepared(), s.mpc)
            && let Some(row) = frame.mpcs.get(index)
        {
            self.highlight_mpc(s, frame, row);
        }
    }
    #[cfg(any(windows, target_arch = "wasm32"))]
    pub fn camera_vectors(&self, [w, h]: Point, anchor: Coord) -> [[f32; 4]; 5] {
        let p = self.projection;
        let row = |[a, b, c]: Coord, center: f64, f: f64| {
            [a * f, b * f, c * f, (center - dot(anchor, [a, b, c])) * f].map(|v| v as f32)
        };
        let color = self.key.style.5;
        let channel = |s: u32| ((color >> s) & 255) as f32 / 255.;
        [
            row(p.horizontal, p.center[0], 1.),
            row(p.vertical, p.center[1], 1.),
            row(p.depth, p.center[2], 1. / p.radius_mm),
            [
                2. * p.screen[0] / w - 1.,
                1. - 2. * p.screen[1] / h,
                2. * p.scale as f32 / w,
                -2. * p.scale as f32 / h,
            ],
            [channel(16), channel(8), channel(0), p.perspective as f32],
        ]
    }
    fn has_faces(&self, id: usize) -> bool {
        self.solid.as_ref().is_some_and(|g| !g.parts[id].is_empty())
    }
    fn profile(&mut self, s: &State, id: usize, color: u32) {
        let geometry = solid::geometry(&s.project);
        for part in &geometry.parts[id] {
            let mesh = &geometry.meshes[part.mesh];
            for &[a, b] in &mesh.edges {
                let point = |i: usize| self.map(part.world(mesh.vertices[i]));
                self.line(point(a), point(b), 1., color, 0.85);
            }
        }
    }
    fn guides(&mut self, s: &State, view: View, proj: &Projection) {
        let p = &s.project;
        if p.model().nodes.is_empty() && p.axes.is_empty() {
            return;
        }
        let mut lo = [f32::INFINITY; 2];
        let mut hi = [f32::NEG_INFINITY; 2];
        for coord in drawing_bounds(s) {
            let pt = proj.map(coord);
            for i in 0..2 {
                lo[i] = lo[i].min(pt[i]);
                hi[i] = hi[i].max(pt[i]);
            }
        }
        if !lo[0].is_finite() {
            return;
        }
        let tick_gap = if self.key.plot.is_some() {
            (self.rect.h.min(self.rect.w) * 0.135).clamp(36., 80.)
        } else {
            36.
        };
        let mut ticks: [Vec<f32>; 2] = Default::default();
        let guide = 0x85a89c;
        let mut add = |i: usize, v: f32, name: &str| {
            if ticks[i].iter().any(|t| (t - v).abs() < 1.) {
                return;
            }
            let xy = |a, b| if i == 0 { [a, b] } else { [b, a] };
            let start = xy(v, lo[1 - i] - tick_gap);
            self.line(start, xy(v, hi[1 - i] + 13.), 1., guide, 0.7);
            if !ticks[i].iter().any(|t| (t - v).abs() < 27.) {
                self.note(start, name, true, None);
            }
            ticks[i].push(v);
        };
        for axis in &p.axes {
            let Some(([x, y], d)) = axis.line else {
                continue;
            };
            if view == View::Plan {
                let pt = proj.map([x * d, y * d, 0.]);
                if x.abs() < 1e-6 {
                    add(1, pt[1], &axis.name)
                } else if y.abs() < 1e-6 {
                    add(0, pt[0], &axis.name)
                }
            } else if let Some(([u, v], b)) = p.axes.get(s.axis).and_then(|a| a.line) {
                let det = x * v - y * u;
                if det.abs() > 1e-6 {
                    add(
                        0,
                        proj.map([(d * v - b * y) / det, (x * b - u * d) / det, 0.])[0],
                        &axis.name,
                    )
                }
            }
        }
        if view == View::Elevation {
            for story in &p.model().stories {
                if let Some(z) = story.fl_mm() {
                    add(1, proj.map([0., 0., z])[1], &story.name)
                }
            }
        }
        if !s.dimensions || self.key.plot.is_some() {
            return;
        }
        for (i, values) in ticks.iter_mut().enumerate() {
            values.sort_by(f32::total_cmp);
            let xy = |a, b| if i == 0 { [a, b] } else { [b, a] };
            let base = hi[1 - i] + 16.;
            for pair in values.windows(2) {
                let (a, b) = (pair[0], pair[1]);
                self.line(xy(a, base), xy(b, base), 1., guide, 1.);
                for t in [a, b] {
                    self.line(xy(t - 3., base + 3.), xy(t + 3., base - 3.), 1., guide, 1.)
                }
                if b - a > if i == 0 { 38. } else { 19. } {
                    self.note(
                        xy((a + b) / 2., base + if i == 0 { 12. } else { 18. }),
                        format!("{:.0}", (b - a) as f64 / proj.scale),
                        false,
                        None,
                    )
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn 立体図は拡大後に旋回や俯仰をしても倍率と視点距離を保つ() {
        let mut s = State::default();
        let rect = Rect {
            x: 0.,
            y: 0.,
            w: 1200.,
            h: 800.,
        };
        let view = View::Orbit;
        for style in [MemberStyle::Axis, MemberStyle::Outline, MemberStyle::Solid] {
            s.styles[view as usize] = style;
            for perspective in [false, true] {
                let mut key = Key::new(&s, view, rect, 0);
                key.camera.perspective = perspective;
                let initial = Projection::new(&s, &key);
                key.camera.scale_at([20., -10.], 2_f32.ln());
                for delta in [[80., 0.], [0., 42.], [-150., -70.]] {
                    key.camera.drag(view, delta, false, false, [0.; 2]);
                    let rotated = Projection::new(&s, &key);
                    assert_eq!(rotated.scale, 2. * initial.scale);
                    assert_eq!(rotated.radius_mm, initial.radius_mm);
                    if style == MemberStyle::Axis {
                        assert_eq!(rotated.map([10500., 6000., 5400.]), [580., 410.]);
                    }
                }
            }
        }
    }
}
