use super::*;
use sepika_app::app::frame_review::PreparedFrame;
use std::collections::BTreeMap;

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
            let Some(parts) = s.prepared_parts(m) else {
                continue;
            };
            if !s.visible_in(m, view, slice, self.key.level) {
                continue;
            }
            let mut points = Vec::with_capacity(parts.len() + 1);
            let mut depth = 0.;
            for (j, part) in parts.iter().enumerate() {
                for (k, node) in part.segment.nodes.into_iter().enumerate() {
                    let interior = !part.segment.original_ends[k];
                    *nodes.entry(node).or_insert(false) |= interior;
                    if j == 0 || k == 1 {
                        let mm = frame.nodes_mm[node.index()];
                        depth += dot(mm, self.projection.depth);
                        points.push(self.map(mm));
                    }
                }
            }
            let shape = Shape {
                id,
                depth: depth / points.len() as f64,
                width: if view == View::Orbit { 2.4 } else { 3.2 },
                points,
                contours: vec![],
                plate: false,
            };
            self.shapes.push(shape);
        }
        let mut shapes = std::mem::take(&mut self.shapes);
        shapes.sort_by(|a, b| a.depth.total_cmp(&b.depth));
        for shape in &shapes {
            self.stroke(shape, 0x476985, 0.);
        }
        self.shapes = shapes;
        for (id, middle) in nodes {
            let p = frame.nodes_mm[id.index()];
            if middle {
                self.marker(p, 9., 0x087f88);
            } else {
                self.marker(p, 5., 0x506fa3);
            }
        }
        for &(story, master) in &frame.masters {
            let mm = frame.nodes_mm[master.index()];
            let visible = match view {
                View::Plan => s
                    .project
                    .model()
                    .stories
                    .get(self.key.level)
                    .is_some_and(|l| l.id == story),
                View::Elevation => s.project.axes.get(s.axis).is_none_or(|a| a.contains(mm)),
                View::Orbit => true,
            };
            let [x, y] = self.map(mm);
            if !visible || !self.rect.contains([x, y]) {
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
                self.line(pair[0], pair[1], 2., 0x9061a8, 1.);
            }
            if s.labels {
                self.note(
                    [x + 24., y - 13.],
                    format!("代表#{}", master.0),
                    false,
                    None,
                );
            }
        }
        self.legend = "準備後の軸材　青緑は中間節点　◇ 剛床の代表節点".into();
    }

    pub(super) fn prepared_labels(&mut self, s: &State, frame: &PreparedFrame, m: &Member) {
        let Some(parts) = s.prepared_parts(m) else {
            return;
        };
        let mut occupied: Vec<Point> = vec![];
        for (j, part) in parts.iter().enumerate() {
            if s.segment && s.part != j {
                continue;
            }
            let [i, end] = part.segment.nodes;
            let [a, b] = [i, end].map(|n| self.map(frame.nodes_mm[n.index()]));
            for (point, text) in [
                ([a[0], a[1] - 15.], format!("#{}", i.0)),
                ([b[0], b[1] - 15.], format!("#{}", end.0)),
                (
                    [(a[0] + b[0]) / 2., (a[1] + b[1]) / 2. + 15.],
                    format!("要素#{}", part.id.0),
                ),
            ] {
                if self.rect.contains(point)
                    && !occupied
                        .iter()
                        .any(|q| (q[0] - point[0]).abs() < 76. && (q[1] - point[1]).abs() < 20.)
                {
                    self.note(point, text, false, s.selected);
                    occupied.push(point);
                }
            }
        }
    }
}
