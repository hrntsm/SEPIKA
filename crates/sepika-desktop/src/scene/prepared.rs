use super::*;
use sepika_app::{app::frame_review::PreparedFrame, geometry::vec3::add, model::Dof6Mask};
use std::collections::BTreeMap;

const FLOOR: u32 = 0x9061a8;
const LINK: u32 = 0xb66925;
const WALL: u32 = 0x357e76;

impl Sheet {
    pub(super) fn draw_prepared(
        &mut self,
        s: &State,
        frame: &PreparedFrame,
        slice: &Option<sepika_app::geometry::Frame>,
    ) {
        let view = self.key.view;
        let mut nodes = BTreeMap::new();
        for (id, m) in s.project.members.iter().enumerate() {
            if !s.visible_in(m, view, slice, self.key.level) {
                continue;
            }
            if let Some(wall) = m.wall.and_then(|id| frame.walls.get(&id)) {
                let corners = wall.nodes.map(|n| {
                    nodes.entry(n).or_insert(false);
                    let p = frame.nodes_mm[n.index()];
                    let q = add(p, wall.arm_mm);
                    self.arm(p, q);
                    q
                });
                self.shapes.push(Shape {
                    id,
                    points: corners.map(|p| self.map(p)).to_vec(),
                    depth: corners
                        .iter()
                        .map(|&p| dot(p, self.projection.depth))
                        .sum::<f64>()
                        / 4.,
                    width: 2.,
                    contours: vec![],
                    plate: true,
                });
                continue;
            }
            let Some(parts) = s.prepared_parts(m) else {
                continue;
            };
            let mut points = Vec::with_capacity(parts.len() + 1);
            let mut depth = 0.;
            for (j, part) in parts.iter().enumerate() {
                let ends = frame.axis_mm(part);
                for (k, node) in part.segment.nodes.into_iter().enumerate() {
                    let interior = !part.segment.original_ends[k];
                    *nodes.entry(node).or_insert(false) |= interior;
                    if j == 0 || k == 1 {
                        let mm = ends[k];
                        self.arm(frame.nodes_mm[node.index()], mm);
                        depth += dot(mm, self.projection.depth);
                        points.push(self.map(mm));
                    }
                }
            }
            self.shapes.push(Shape {
                id,
                depth: depth / points.len() as f64,
                width: if view == View::Orbit { 2.4 } else { 3.2 },
                points,
                contours: vec![],
                plate: false,
            });
        }
        let mut shapes = std::mem::take(&mut self.shapes);
        shapes.sort_by(|a, b| {
            b.plate
                .cmp(&a.plate)
                .then_with(|| a.depth.total_cmp(&b.depth))
        });
        for shape in &shapes {
            if shape.plate {
                self.hatch(shape, WALL);
                self.stroke(shape, WALL, 0.);
            } else {
                self.stroke(shape, 0x476985, 0.);
            }
        }
        self.shapes = shapes;
        self.draw_constraints(s, frame, slice);
        for (id, middle) in nodes {
            let p = frame.nodes_mm[id.index()];
            if frame.panels.contains_key(&id) {
                let [x, y] = self.map(p);
                let corners = [
                    [x - 6., y - 6.],
                    [x + 6., y - 6.],
                    [x + 6., y + 6.],
                    [x - 6., y + 6.],
                ];
                for i in 0..4 {
                    self.line(corners[i], corners[(i + 1) % 4], 1.8, 0x654787, 1.);
                }
            }
            if middle {
                self.marker(p, 9., 0x087f88);
            } else {
                self.marker(p, 5., 0x506fa3);
            }
        }
        self.legend = "青緑 中間節点・壁　◇ 剛床　茶 剛体接続".into();
        if !frame.panels.is_empty() {
            self.legend.push_str("　□ 仕口パネル");
        }
        if self.key.supports {
            self.legend.push_str("　△ 支点");
            self.draw_supports(s, frame, slice.as_ref());
        }
    }

    pub(crate) fn story_response(&mut self, s: &State, dir: sepika_app::analysis::SeismicDir) {
        if self.key.view != View::Plan || s.prepared().is_none() {
            return;
        }
        let Some(Ok(data)) = s.project.review.as_ref().and_then(|r| r.seismic.as_ref()) else {
            return;
        };
        let Some(Ok(rows)) = data.response(dir) else {
            return;
        };
        let Some(d) = rows
            .iter()
            .find(|r| r.record.top.index() == self.key.level)
            .and_then(|r| r.record.drift.as_ref().ok()?.as_ref())
        else {
            return;
        };
        let [x, y] = d.member.pos;
        let p = [x, y, 0.];
        self.marker(p, 11., WALL);
        let [x, y] = self.map(p);
        let delta_mm = d.member.drift;
        let reading = if delta_mm > 0. && delta_mm < 0.00005 {
            format!("{delta_mm:.3e}")
        } else {
            format!("{delta_mm:.4}")
        };
        self.note(
            [x + 14., y + 10.],
            format!("E{dir:?}　Δ {reading} mm"),
            false,
            None,
        );
    }

    pub(crate) fn seismic_loads(&mut self, s: &State, dir: sepika_app::analysis::SeismicDir) {
        use sepika_app::{analysis::SeismicDir, units::to_display::force_kn};
        let Some(frame) = s.prepared() else {
            return;
        };
        if self.key.view != View::Plan {
            return;
        }
        let Some(floor) = s.project.seismic_floor(self.key.level) else {
            return;
        };
        let [dx, dy] = match dir {
            SeismicDir::X => [1., 0.],
            SeismicDir::Y => [0., -1.],
        };
        for &(node, load_n) in &floor.loads_n {
            let p = frame.nodes_mm[node.index()];
            let [x, y] = self.map(p);
            self.marker(p, 8., ORANGE);
            if load_n > 0. {
                let tip = [x + dx * 32., y + dy * 32.];
                self.line([x, y], tip, 2.8, ORANGE, 1.);
                for side in [-5., 5.] {
                    self.line(
                        tip,
                        [x + dx * 24. + dy * side, y + dy * 24. - dx * side],
                        2.6,
                        ORANGE,
                        1.,
                    );
                }
            }
            if s.labels {
                self.note(
                    [x + dx * 38. + 6., y + dy * 38. - 8.],
                    format!("E{dir:?} #{}  {:.3} kN", node.0, force_kn(load_n)),
                    false,
                    None,
                );
            }
        }
    }

    fn draw_supports(
        &mut self,
        s: &State,
        frame: &PreparedFrame,
        slice: Option<&sepika_app::geometry::Frame>,
    ) {
        for (&id, support) in &frame.supports {
            let center = support.foundation.as_ref().map_or(id, |f| f.center);
            if slice.is_some_and(|f| f.node_on.get(center.index()) != Some(&true)) {
                continue;
            }
            let [x, y] = self.map(frame.nodes_mm[id.index()]);
            if !self.rect.contains([x, y]) {
                continue;
            }
            let ink = 0x107164;
            let triangle = [[x, y], [x - 8., y + 11.], [x + 8., y + 11.], [x, y]];
            for edge in triangle.windows(2) {
                self.line(edge[0], edge[1], 1.8, ink, 1.);
            }
            if support.spring != [0.; 6] {
                let spring = [
                    [x, y + 11.],
                    [x - 4., y + 14.],
                    [x + 4., y + 17.],
                    [x, y + 20.],
                ];
                for edge in spring.windows(2) {
                    self.line(edge[0], edge[1], 1.6, ink, 1.);
                }
            }
            if s.labels {
                self.note([x + 15., y + 11.], format!("支点#{}", id.0), false, None);
            }
        }
    }

    fn draw_constraints(
        &mut self,
        s: &State,
        frame: &PreparedFrame,
        slice: &Option<sepika_app::geometry::Frame>,
    ) {
        let view = self.key.view;
        if self.key.constraints {
            for link in &frame.links {
                let master = frame.nodes_mm[link.master.index()];
                for target in &link.slaves {
                    if target.adopted == Dof6Mask::FREE {
                        continue;
                    }
                    let n = target.node;
                    let slave = frame.nodes_mm[n.index()];
                    let site = frame
                        .supports
                        .get(&link.master)
                        .and_then(|support| support.foundation.as_ref());
                    let visible = if site.is_some_and(|f| f.rigid() && f.center == n) {
                        slice
                            .as_ref()
                            .is_none_or(|f| f.node_on.get(n.index()) == Some(&true))
                    } else {
                        match view {
                            View::Orbit => true,
                            View::Plan => slice.as_ref().is_none_or(|f| {
                                [link.master, n]
                                    .iter()
                                    .all(|id| f.node_on.get(id.index()) == Some(&true))
                            }),
                            View::Elevation => s
                                .project
                                .axes
                                .get(s.axis)
                                .is_none_or(|a| a.contains(master) && a.contains(slave)),
                        }
                    };
                    if visible {
                        self.line(self.map(master), self.map(slave), 2.5, LINK, 1.);
                        self.marker(master, 6., LINK);
                        self.marker(slave, 6., LINK);
                    }
                }
            }
        }
        for d in &frame.diaphragms {
            let mm = frame.nodes_mm[d.master.index()];
            let axis = s.project.axes.get(s.axis);
            let visible = match view {
                View::Plan => s
                    .project
                    .model()
                    .stories
                    .get(self.key.level)
                    .is_some_and(|l| l.id == d.story),
                View::Elevation => axis.is_none_or(|a| a.contains(mm)),
                View::Orbit => true,
            };
            if !visible {
                continue;
            }
            let [x, y] = self.map(mm);
            if self.key.constraints {
                for slave in &d.slaves {
                    if slave.adopted == Dof6Mask::FREE {
                        continue;
                    }
                    let q = frame.nodes_mm[slave.node.index()];
                    if view != View::Elevation || axis.is_none_or(|a| a.contains(q)) {
                        self.line([x, y], self.map(q), 1.35, FLOOR, 0.55);
                        self.marker(q, 7., FLOOR);
                    }
                }
            }
            if !self.rect.contains([x, y]) {
                continue;
            }
            let ring = [
                [x, y - 6.],
                [x + 6., y],
                [x, y + 6.],
                [x - 6., y],
                [x, y - 6.],
            ];
            for pair in ring.windows(2) {
                self.line(pair[0], pair[1], 2., FLOOR, 1.);
            }
            if s.labels {
                self.note(
                    [x + 24., y - 13.],
                    format!("代表#{}", d.master.0),
                    false,
                    None,
                );
            }
        }
    }

    pub(super) fn highlight_mpc(
        &mut self,
        s: &State,
        frame: &PreparedFrame,
        row: &sepika_app::app::frame_review::PreparedMpc,
    ) {
        const BLUE: u32 = 0x1466bc;
        let view = self.key.view;
        let level = self.key.level;
        let other = (view == View::Plan && level != s.level).then(|| s.project.plan(level));
        let visible = |n: sepika_app::ids::NodeId| match view {
            View::Orbit => true,
            View::Elevation => s
                .project
                .axes
                .get(s.axis)
                .is_some_and(|axis| axis.contains(frame.nodes_mm[n.index()])),
            View::Plan => {
                if let Some(d) = frame.diaphragms.iter().find(|d| d.master == n) {
                    return s
                        .project
                        .model()
                        .stories
                        .get(level)
                        .is_some_and(|l| l.id == d.story);
                }
                other
                    .as_ref()
                    .unwrap_or(&s.plan)
                    .as_ref()
                    .is_some_and(|f| f.node_on.get(n.index()) == Some(&true))
            }
        };
        if !visible(row.target) {
            return;
        }
        let p = self.map(frame.nodes_mm[row.target.index()]);
        let mut last = None;
        for &(n, _, _) in &row.reduced {
            if last == Some(n) || n == row.target || !visible(n) {
                continue;
            }
            last = Some(n);
            let q = frame.nodes_mm[n.index()];
            let [x, y] = self.map(q);
            self.line(p, [x, y], 2.8, BLUE, 0.95);
            self.marker(q, 9., BLUE);
            if s.labels && self.rect.contains([x, y]) {
                self.note([x, y + 17.], format!("参照#{}", n.0), false, None);
            }
        }
        let [x, y] = p;
        let corners = [
            [x - 7., y - 7.],
            [x + 7., y - 7.],
            [x + 7., y + 7.],
            [x - 7., y + 7.],
            [x - 7., y - 7.],
        ];
        for pair in corners.windows(2) {
            self.line(pair[0], pair[1], 2.5, BLUE, 1.);
        }
        if self.rect.contains(p) {
            self.note(
                [x, y + 17.],
                format!("対象#{} {:?}", row.target.0, row.dof),
                false,
                None,
            );
        }
    }

    fn arm(&mut self, from: Coord, to: Coord) {
        if from != to {
            self.line(self.map(from), self.map(to), 3., LINK, 1.);
        }
    }

    fn rigid_arms(&mut self, ends: [Point; 2], length_mm: f64, arms_mm: [[f64; 2]; 2]) {
        let dx = ends[1][0] - ends[0][0];
        let dy = ends[1][1] - ends[0][1];
        let span = dx.hypot(dy);
        if span < 1. {
            return;
        }
        for ((offset, color), arms) in [(-4., 0x1460b0), (4., 0xb13472)].into_iter().zip(arms_mm) {
            let shift = [-dy * offset / span, dx * offset / span];
            for (end, arm_mm) in arms.into_iter().enumerate() {
                if arm_mm > 0. {
                    let t = (arm_mm / length_mm) as f32;
                    let start: Point = std::array::from_fn(|k| ends[end][k] + shift[k]);
                    let tip =
                        std::array::from_fn(|k| start[k] + (ends[1 - end][k] - ends[end][k]) * t);
                    self.line(start, tip, 3., color, 1.);
                }
            }
        }
    }

    pub(super) fn prepared_labels(&mut self, s: &State, frame: &PreparedFrame, m: &Member) {
        if let Some(parts) = s.prepared_parts(m) {
            for (j, part) in parts.iter().enumerate() {
                if (!s.segment || s.part == j)
                    && let Some(beam) = &part.beam
                {
                    let ends = frame.axis_mm(part).map(|p| self.map(p));
                    self.rigid_arms(ends, beam.length_mm, beam.arms_mm);
                }
            }
        }
        let mut occupied: Vec<Point> = vec![];
        let rect = self.rect;
        let proj = self.projection;
        let mut label = |point: Point, text: String| {
            if rect.contains(point)
                && !occupied
                    .iter()
                    .any(|q| (q[0] - point[0]).abs() < 76. && (q[1] - point[1]).abs() < 20.)
            {
                self.note(point, text, false, s.selected);
                occupied.push(point);
            }
        };
        if let Some(wall) = m.wall.and_then(|id| frame.walls.get(&id)) {
            let mut center = [0.; 2];
            for n in wall.nodes {
                let p = frame.nodes_mm[n.index()];
                let [x, y] = proj.map(p);
                label([x, y - 15.], format!("#{}", n.0));
                for (v, c) in center.iter_mut().zip(proj.map(add(p, wall.arm_mm))) {
                    *v += c / 4.;
                }
            }
            label(center, format!("壁要素#{}", wall.id.0));
        } else if let Some(parts) = s.prepared_parts(m) {
            for (j, part) in parts.iter().enumerate() {
                if s.segment && s.part != j {
                    continue;
                }
                for n in part.segment.nodes {
                    let [x, y] = proj.map(frame.nodes_mm[n.index()]);
                    label([x, y - 15.], format!("#{}", n.0));
                }
                let [a, b] = frame.axis_mm(part).map(|p| proj.map(p));
                label(
                    [(a[0] + b[0]) / 2., (a[1] + b[1]) / 2. + 15.],
                    format!("要素#{}", part.id.0),
                );
            }
        }
    }
}
