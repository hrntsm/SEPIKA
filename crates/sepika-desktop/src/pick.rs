use crate::{scene::Point, state::Rect};
use std::collections::BTreeSet;

pub fn polygon_contains(points: &[Point], [x, y]: Point) -> bool {
    points
        .iter()
        .zip(points.iter().cycle().skip(1))
        .filter(|&(&[u, v], &[a, b])| (v > y) != (b > y) && x < u + (a - u) * (y - v) / (b - v))
        .count()
        % 2
        == 1
}
#[derive(Clone)]
pub struct Shape {
    pub id: usize,
    pub points: Vec<Point>,
    pub contours: Vec<[Point; 4]>,
    pub width: f32,
    pub depth: f64,
    pub plate: bool,
}
impl Shape {
    pub fn edges(&self) -> impl Iterator<Item = (Point, Point)> + '_ {
        self.points
            .iter()
            .copied()
            .zip(self.points.iter().copied().cycle().skip(1))
            .take(if self.plate {
                self.points.len()
            } else {
                self.points.len().saturating_sub(1)
            })
            .chain(
                self.contours
                    .iter()
                    .flat_map(|c| (0..4).map(move |i| (c[i], c[(i + 1) % 4]))),
            )
    }
    pub fn vertices(&self) -> impl Iterator<Item = &Point> {
        self.points.iter().chain(self.contours.iter().flatten())
    }
    fn inside(&self, p: Point) -> bool {
        self.plate
            && self
                .contours
                .iter()
                .fold(polygon_contains(&self.points, p), |inside, c| {
                    inside ^ polygon_contains(c, p)
                })
    }
    fn touches(&self, p: Point, tol: f32) -> bool {
        self.edges().any(|(a, b)| {
            let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
            let t = (((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / (dx * dx + dy * dy).max(0.0001))
                .clamp(0., 1.);
            (p[0] - a[0] - dx * t).hypot(p[1] - a[1] - dy * t) <= tol + self.width / 2.
        })
    }
}

pub fn clip(a: Point, b: Point, r: Rect) -> Option<(Point, Point)> {
    let (mut lo, mut hi) = (0_f32, 1_f32);
    for (u, v, min, max) in [(a[0], b[0], r.x, r.x + r.w), (a[1], b[1], r.y, r.y + r.h)] {
        if u == v {
            if u < min || u > max {
                return None;
            }
        } else {
            let (s, t) = ((min - u) / (v - u), (max - u) / (v - u));
            lo = lo.max(s.min(t));
            hi = hi.min(s.max(t));
        }
    }
    let at = |t| [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t];
    (lo <= hi).then(|| (at(lo), at(hi)))
}

pub fn point(shapes: &[Shape], p: Point, through: bool) -> BTreeSet<usize> {
    let mut hits = BTreeSet::new();
    for s in shapes.iter().rev() {
        if (s.touches(p, 4.) || s.inside(p)) && hits.insert(s.id) && !through {
            break;
        }
    }
    hits
}

pub fn region(a: Point, b: Point) -> Rect {
    Rect {
        x: a[0].min(b[0]),
        y: a[1].min(b[1]),
        w: (b[0] - a[0]).abs(),
        h: (b[1] - a[1]).abs(),
    }
}

pub fn rectangle(shapes: &[Shape], a: Point, b: Point, through: bool) -> BTreeSet<usize> {
    let r = region(a, b);
    let crossing = b[0] < a[0];
    let mut result = BTreeSet::new();
    let stride = r.w.ceil() as usize + 1;
    let mut covered = if through {
        vec![]
    } else {
        vec![false; stride * (r.h.ceil() as usize + 1)]
    };
    let mut visit = |x: f32, y: f32| {
        let i = ((x - r.x).round() as usize).min(stride - 1);
        let j = ((y - r.y).round() as usize).min(r.h.ceil() as usize);
        !std::mem::replace(&mut covered[j * stride + i], true)
    };
    for s in shapes.iter().rev() {
        let include = crossing
            || s.vertices()
                .all(|&[x, y]| x >= r.x && x <= r.x + r.w && y >= r.y && y <= r.y + r.h);
        let mut edges = s.edges().filter_map(|(a, b)| clip(a, b, r)).peekable();
        if edges.peek().is_none() && !s.inside(r.center()) {
            continue;
        }
        if through {
            if include {
                result.insert(s.id);
            }
            continue;
        }
        // 完全包含の候補から外れた線も、手前にあれば奥の線を隠す。
        let mut visible = false;
        for (p, q) in edges {
            let (dx, dy) = (q[0] - p[0], q[1] - p[1]);
            let steps = dx.abs().max(dy.abs()).ceil().max(1.) as usize;
            for k in 0..=steps {
                let t = k as f32 / steps as f32;
                visible |= visit(p[0] + t * dx, p[1] + t * dy);
            }
        }
        if s.plate {
            let mut cuts = Vec::new();
            for row in 0..=r.h as usize {
                let y = r.y + row as f32;
                cuts.clear();
                for ([u, v], [a, b]) in s.edges() {
                    if (v > y) != (b > y) {
                        cuts.push(u + (a - u) * (y - v) / (b - v))
                    }
                }
                cuts.sort_by(f32::total_cmp);
                for span in cuts.as_chunks::<2>().0 {
                    let x0 = (span[0].max(r.x) - r.x).ceil() as i32;
                    let x1 = (span[1].min(r.x + r.w) - r.x).floor() as i32;
                    for x in x0..=x1 {
                        visible |= visit(r.x + x as f32, y)
                    }
                }
            }
        }
        if include && visible {
            result.insert(s.id);
        }
    }
    result
}

#[cfg(test)]
mod tests {
    use super::*;
    fn line(id: usize) -> Shape {
        Shape {
            id,
            points: vec![[10., 10.], [60., 10.]],
            contours: vec![],
            width: 3.,
            depth: 0.,
            plate: false,
        }
    }
    #[test]
    fn 軸材の区間列は始点と終点を結ぶ架空の辺を選択しない() {
        let mut shape = line(3);
        shape.points = vec![[10., 10.], [10., 60.], [60., 60.]];
        let shapes = [shape];
        assert!(point(&shapes, [35., 35.], true).is_empty());
        assert!(rectangle(&shapes, [40., 30.], [30., 40.], true).is_empty());
        assert!(point(&shapes, [10., 35.], true).contains(&3));
    }

    #[test]
    fn 開口内部だけのクリックと交差窓は奥の部材を隠さない() {
        let shapes = [Shape {
            id: 3,
            plate: true,
            width: 1.,
            depth: 0.,
            points: vec![[0., 0.], [100., 0.], [100., 80.], [0., 80.]],
            contours: vec![[[20., 20.], [80., 20.], [80., 60.], [20., 60.]]],
        }];
        assert!(point(&shapes, [50., 40.], false).is_empty());
        assert!(rectangle(&shapes, [60., 30.], [40., 50.], true).is_empty());
        assert_eq!(point(&shapes, [20., 40.], false), [3].into());
        assert_eq!(point(&shapes, [10., 40.], false), [3].into());
    }
    #[test]
    fn 床板は内部のクリックと交差窓でも選べる() {
        let floor = |id| Shape {
            id,
            plate: true,
            contours: vec![],
            points: vec![[0., 0.], [100., 0.], [100., 50.], [0., 50.]],
            width: 1.,
            depth: 0.,
        };
        let s = [floor(1), floor(2)];
        assert_eq!(point(&s, [50., 25.], false), [2].into());
        assert_eq!(rectangle(&s, [60., 10.], [40., 40.], false), [2].into());
        assert_eq!(rectangle(&s, [60., 10.], [40., 40.], true), [1, 2].into());
        assert!(rectangle(&s, [40., 10.], [60., 40.], true).is_empty());
    }
    #[test]
    fn 左から完全包含で右から交差() {
        let s = [line(1)];
        assert!(rectangle(&s, [20., 0.], [50., 20.], false).is_empty());
        assert_eq!(rectangle(&s, [50., 0.], [20., 20.], false), [1].into());
        assert_eq!(rectangle(&s, [0., 0.], [60., 20.], false), [1].into());
        assert!(rectangle(&s, [80., 0.], [70., 20.], true).is_empty());
    }
    #[test]
    fn 同じ投影の奥は貫通時だけ選べる() {
        let s = [line(2), line(4)];
        for through in [true, false] {
            let expected = if through { [2, 4].into() } else { [4].into() };
            assert_eq!(point(&s, [29., 11.], through), expected);
            assert_eq!(rectangle(&s, [0., 0.], [70., 20.], through), expected);
        }
    }
}
