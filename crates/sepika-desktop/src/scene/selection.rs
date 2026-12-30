use super::{Coord, Point, Projection, Rect, Sheet, dot, solid::Geometry};
use crate::pick;
use sepika_app::geometry::vec3::{add, scale};
use std::collections::BTreeSet;

// 画面の四辺を空間の半平面に戻す。境界をまたぐ箱だけを三角形まで調べる。
struct Plane {
    normal: Coord,
    offset: f64,
}
fn planes(p: Projection, r: Rect) -> [Plane; 4] {
    let side = |i: usize, edge: f32, sign: f64| {
        let u = f64::from(edge - p.screen[i]);
        let d = p.perspective * u / p.radius_mm;
        let axis = [p.horizontal, p.vertical][i];
        Plane {
            normal: scale(add(scale(axis, p.scale), scale(p.depth, d)), sign),
            offset: sign * (p.center[i] * p.scale + u + d * p.center[2]),
        }
    };
    [
        side(0, r.x, 1.),
        side(0, r.x + r.w, -1.),
        side(1, r.y, 1.),
        side(1, r.y + r.h, -1.),
    ]
}
fn classify(planes: &[Plane; 4], [a, b]: [Coord; 2]) -> Option<bool> {
    let mut inside = true;
    for plane in planes {
        let normal = plane.normal;
        let near = std::array::from_fn(|i| if normal[i] >= 0. { b[i] } else { a[i] });
        if dot(normal, near) < plane.offset - 0.001 {
            return Some(false);
        }
        let far = std::array::from_fn(|i| if normal[i] >= 0. { a[i] } else { b[i] });
        inside &= dot(normal, far) > plane.offset + 0.001;
    }
    inside.then_some(true)
}

fn contains(rect: Rect, [x, y]: Point) -> bool {
    x >= rect.x && x <= rect.x + rect.w && y >= rect.y && y <= rect.y + rect.h
}

impl Sheet {
    pub fn pick(&self, a: Point, b: Option<Point>, through: bool) -> BTreeSet<usize> {
        let lines = |shapes: &[pick::Shape]| match b {
            Some(b) => pick::rectangle(shapes, a, b, through),
            None => pick::point(shapes, a, through),
        };
        let Some(geometry) = &self.solid else {
            return lines(&self.shapes);
        };
        let mut hits = BTreeSet::new();
        if !self.unresolved.is_empty() {
            hits = lines(&self.unresolved);
            if !through && b.is_none() && !hits.is_empty() {
                return hits;
            }
        }
        let window = b.filter(|p| p[0] >= a[0]).map(|p| pick::region(a, p));
        // ID面には隠れた部材が残らない。貫通では同じメッシュを投影し、穴と凹部を除く。
        if !through {
            #[cfg(any(windows, target_arch = "wasm32"))]
            hits.extend(
                self.gpu
                    .visible_ids(a, b)
                    .into_iter()
                    .filter(|&id| window.is_none_or(|r| self.enclosed(geometry, id, r))),
            );
            return hits;
        }
        let rect = pick::region(a, b.unwrap_or(a));
        let bounds = planes(self.projection, rect);
        let mut points = vec![];
        for (id, parts) in geometry.parts.iter().enumerate() {
            if parts.is_empty() {
                continue;
            }
            if let Some(inside) = classify(&bounds, geometry.boxes[id]) {
                if inside {
                    hits.insert(id);
                }
                continue;
            }
            if let Some(r) = window {
                if self.enclosed(geometry, id, r) {
                    hits.insert(id);
                }
                continue;
            }
            for part in parts {
                let mesh = &geometry.meshes[part.mesh];
                points.clear();
                points.extend(mesh.vertices.iter().map(|&v| self.map(part.world(v))));
                if mesh.triangles.iter().any(|tri| {
                    let face = tri.map(|i| points[i]);
                    if pick::polygon_contains(&face, a) {
                        return true;
                    }
                    if b.is_none() {
                        return false;
                    }
                    (0..3).any(|i| pick::clip(face[i], face[(i + 1) % 3], rect).is_some())
                }) {
                    hits.insert(id);
                    break;
                }
            }
        }
        hits
    }

    fn enclosed(&self, g: &Geometry, id: usize, r: Rect) -> bool {
        g.parts[id].iter().all(|part| {
            g.meshes[part.mesh]
                .vertices
                .iter()
                .all(|&p| contains(r, self.map(part.world(p))))
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        scene::Key,
        state::{MemberStyle, State, View},
    };
    use std::sync::Arc;
    #[test]
    fn 立体の面から選択した梁は伏図の輪郭と軸組図の芯線でも同じ部材になる() {
        use crate::state::{Layout, Selection};
        let mut s = State::default();
        s.set_layout(Layout::Triple);
        s.styles = [MemberStyle::Outline, MemberStyle::Solid, MemberStyle::Axis];
        s.cameras[1].perspective = true;
        let id = s.selected.unwrap();
        s.select([], Selection::Replace);
        let frame = s.frame(1600., 900.);
        let rect = frame
            .panes
            .iter()
            .find(|(v, _)| *v == View::Orbit)
            .unwrap()
            .1;
        let orbit = Sheet::new(&s, Key::new(&s, View::Orbit, rect, 0), 0);
        let p = orbit.map([9200., 12000., 7200.]);
        let picked = orbit.pick(p, None, true);
        assert!(picked.contains(&id));
        s.select(picked, Selection::Replace);
        s.locate(id);
        for (v, r) in frame.panes {
            let mut sh = Sheet::new(&s, Key::new(&s, v, r, 0), 0);
            let n = sh.lines.len();
            sh.highlight(&s);
            assert!(sh.shapes.iter().any(|m| m.id == id));
            if v == View::Orbit {
                assert!(Arc::ptr_eq(
                    sh.solid.as_ref().unwrap(),
                    orbit.solid.as_ref().unwrap()
                ));
            } else {
                assert!(sh.solid.is_none());
                assert!(sh.lines.len() > n);
            }
        }
    }

    #[test]
    fn 描画前の通常選択で奥の部材を拾わず選択中は候補色を優先しない() {
        use crate::scene::FaceHighlight;
        let mut s = State::default();
        s.styles[1] = MemberStyle::Solid;
        let rect = Rect {
            x: 0.,
            y: 0.,
            w: 1200.,
            h: 850.,
        };
        let mut sh = Sheet::new(&s, Key::new(&s, View::Orbit, rect, 0), 0);
        let id = s.selected.unwrap();
        let p = sh.map([9200., 12000., 7200.]);
        assert!(sh.pick(p, None, false).is_empty());
        assert!(sh.pick([0., 0.], Some([1200., 850.]), false).is_empty());
        assert!(sh.pick(p, None, true).contains(&id));
        s.hover = Some(id);
        sh.highlight(&s);
        assert_eq!(sh.face_highlights, [(id, FaceHighlight::Selected)]);
        s.selection.clear();
        sh.highlight(&s);
        assert_eq!(sh.face_highlights, [(id, FaceHighlight::Hover)]);
        s.hover = None;
        sh.highlight(&s);
        assert!(sh.face_highlights.is_empty());
    }
    #[test]
    fn 貫通の候補絞り込みは全三角形の判定と一致する() {
        let mut s = State::default();
        s.styles[1] = MemberStyle::Solid;
        let rect = Rect {
            x: 12.,
            y: 20.,
            w: 1120.,
            h: 840.,
        };
        let mut all = Geometry::build(&s.project);
        all.boxes.fill([[-1.0e8; 3], [1.0e8; 3]]);
        let all = Arc::new(all);
        for perspective in [false, true] {
            s.cameras[1].perspective = perspective;
            s.cameras[1].pan = [13., -24.];
            let mut sh = Sheet::new(&s, Key::new(&s, View::Orbit, rect, 0), 0);
            let p = sh.map([9200., 12000., 7200.]);
            let queries = [
                (p, None),
                ([750., 560.], Some([290., 250.])),
                ([120., 50.], Some([900., 620.])),
            ];
            let optimized = queries.map(|(a, b)| sh.pick(a, b, true));
            assert!(optimized.iter().all(|ids| !ids.is_empty()));
            sh.solid = Some(all.clone());
            for ((a, b), expected) in queries.into_iter().zip(optimized) {
                assert_eq!(sh.pick(a, b, true), expected);
            }
        }
    }
}
