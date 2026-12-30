//! 実断面の輪郭・面・選択に共通の局所形状と実配置。
use crate::project::{Coord, Member, Project};
use sepika_app::{
    geometry::{
        polygon::triangulate_simple,
        vec3::{add, scale, sub},
    },
    ids::SectionId,
    model::Section,
    section_view::{section_inner_outline, section_outline},
};
use std::{collections::HashMap, sync::Arc};

#[derive(Default)]
pub struct Mesh {
    pub vertices: Vec<Coord>,
    pub edges: Vec<[usize; 2]>,
    pub triangles: Vec<[usize; 3]>,
}

#[derive(Clone)]
struct Outline {
    outer: Vec<[f64; 2]>,
    inner: Vec<[f64; 2]>,
}

impl Outline {
    fn new(section: &Section) -> Option<Self> {
        Some(Self {
            outer: section_outline(section)?,
            inner: section_inner_outline(section).unwrap_or_default(),
        })
    }
}

impl Mesh {
    fn quad(&mut self, [a, b, c, d]: [usize; 4]) {
        self.triangles.extend([[a, b, c], [a, c, d]]);
    }

    fn sweep(start: &Outline, end: &Outline) -> Option<Self> {
        let mut mesh = Self::default();
        let n = start.outer.len();
        let stride = n + start.inner.len();
        if end.outer.len() != n || end.inner.len() != start.inner.len() {
            return None;
        }
        for (k, ring) in [start, end].into_iter().enumerate() {
            let base = k * stride;
            mesh.vertices.extend(
                ring.outer
                    .iter()
                    .chain(&ring.inner)
                    .map(|&[y, z]| [k as f64, y, z]),
            );
            if ring.inner.is_empty() {
                mesh.triangles.extend(
                    triangulate_simple(&ring.outer)
                        .ok()?
                        .into_iter()
                        .map(|tri| tri.map(|i| base + i)),
                );
            } else {
                if ring.inner.len() != n {
                    return None;
                }
                for i in 0..n {
                    let a = base + i;
                    let b = base + (i + 1) % n;
                    mesh.quad([a, b, b + n, a + n]);
                }
            }
        }
        for (base, count) in [(0, n), (n, stride - n)] {
            for i in 0..count {
                let a = base + i;
                let b = base + (i + 1) % count;
                mesh.edges
                    .extend([[a, b], [a + stride, b + stride], [a, a + stride]]);
                mesh.quad([a, b, b + stride, a + stride]);
            }
        }
        Some(mesh)
    }

    fn unit_box() -> Self {
        let outline = Outline {
            outer: vec![[0., 0.], [1., 0.], [1., 1.], [0., 1.]],
            inner: vec![],
        };
        Self::sweep(&outline, &outline).unwrap()
    }
}

#[derive(Clone, Copy)]
pub struct Part {
    pub mesh: usize,
    pub origin: Coord,
    pub axes: [Coord; 3],
}
impl Part {
    pub fn world(&self, [u, v, w]: Coord) -> Coord {
        let [x, y, z] = self.axes;
        add(self.origin, add(scale(x, u), add(scale(y, v), scale(z, w))))
    }
}

pub struct Geometry {
    pub boxes: Vec<[Coord; 2]>,
    pub bounds: Vec<Coord>,
    pub incomplete: bool,
    pub kinds: Vec<u32>,
    pub meshes: Vec<Mesh>,
    pub parts: Vec<Vec<Part>>,
}
pub fn geometry(p: &Project) -> &Arc<Geometry> {
    p.solids.get_or_init(|| Arc::new(Geometry::build(p)))
}
impl Geometry {
    pub(crate) fn build(p: &Project) -> Self {
        let kinds = p
            .members
            .iter()
            .map(|m| {
                if m.plate() {
                    2
                } else if m.kind == "柱" {
                    1
                } else {
                    0
                }
            })
            .collect();
        let mut result = Self {
            boxes: vec![],
            bounds: vec![],
            incomplete: false,
            kinds,
            meshes: vec![Mesh::unit_box()],
            parts: Vec::with_capacity(p.members.len()),
        };
        let mut cache = HashMap::new();
        for m in &p.members {
            let parts = if m.plate() {
                result.plate(p, m)
            } else {
                result.member(p, m, &mut cache)
            };
            let parts = parts.unwrap_or_default();
            result.incomplete |= parts.is_empty();
            result.parts.push(parts);
        }
        result.update_bounds(p);
        result
    }
    pub(crate) fn update_bounds(&mut self, p: &Project) {
        let mut lo = [f64::INFINITY; 3];
        let mut hi = [f64::NEG_INFINITY; 3];
        self.boxes = self
            .parts
            .iter()
            .map(|parts| {
                let mut a = [f64::INFINITY; 3];
                let mut b = [f64::NEG_INFINITY; 3];
                for part in parts {
                    for &vertex in &self.meshes[part.mesh].vertices {
                        let point = part.world(vertex);
                        for i in 0..3 {
                            a[i] = a[i].min(point[i]);
                            b[i] = b[i].max(point[i]);
                        }
                    }
                }
                [a, b]
            })
            .collect();
        self.bounds.clear();
        for point in self
            .boxes
            .iter()
            .filter(|[a, _]| a[0].is_finite())
            .flatten()
            .copied()
            .chain(p.members.iter().flat_map(|m| m.actual.iter().copied()))
            .chain(p.model().nodes.iter().map(|n| n.coord))
        {
            for i in 0..3 {
                lo[i] = lo[i].min(point[i]);
                hi[i] = hi[i].max(point[i]);
            }
        }
        if lo[0].is_finite() {
            self.bounds = (0..8)
                .map(|j| std::array::from_fn(|i| if j & (1 << i) == 0 { lo[i] } else { hi[i] }))
                .collect();
        }
    }
    fn push(&mut self, mesh: Mesh) -> usize {
        let index = self.meshes.len();
        self.meshes.push(mesh);
        index
    }
    fn member(
        &mut self,
        p: &Project,
        m: &Member,
        cache: &mut HashMap<SectionId, usize>,
    ) -> Option<Vec<Part>> {
        let place = p.model().beam_placement(m.support?).ok()?;
        let [a, b] = place.actual_ends;
        let [_, y, z] = place.axes;
        let sec = p.section(m, 1)?;
        let pieces = profile(p, m)?;
        if !pieces.is_empty() {
            return pieces
                .into_iter()
                .map(|piece| {
                    let [lo, hi] = piece.range_mm;
                    let x = place.axes[0];
                    let mesh = Mesh::sweep(&piece.rings[0], &piece.rings[1])?;
                    Some(Part {
                        mesh: self.push(mesh),
                        origin: add(a, scale(x, lo)),
                        axes: [scale(x, hi - lo), y, z],
                    })
                })
                .collect();
        }
        let mesh = if let Some(&id) = cache.get(&sec.id) {
            id
        } else {
            let ring = Outline::new(sec)?;
            let id = self.push(Mesh::sweep(&ring, &ring)?);
            cache.insert(sec.id, id);
            id
        };
        Some(vec![Part {
            mesh,
            origin: a,
            axes: [sub(b, a), y, z],
        }])
    }
    fn plate(&mut self, p: &Project, m: &Member) -> Option<Vec<Part>> {
        let model = p.model();
        if let Some(id) = m.wall {
            let wall = p.walls[id.index()].diagram.as_ref()?;
            let thickness = model.wall_plate_thickness(model.wall_plate(id)?)?;
            let normal = scale(wall.normal, thickness);
            return Some(
                wall.material_faces_mm()
                    .map(|[a, b, _, d]| Part {
                        mesh: 0,
                        origin: sub(a, scale(normal, 0.5)),
                        axes: [normal, sub(b, a), sub(d, a)],
                    })
                    .collect(),
            );
        }
        let thickness = if m.slab.is_some() {
            m.slab_depth_mm?
        } else {
            m.edge?;
            p.section(m, 1)?.thickness.filter(|t| *t > 0.)?
        };
        let top = &m.actual;
        let down = [0., 0., -thickness];
        if let &[a, b, c, d] = top.as_slice()
            && sepika_app::geometry::vec3::dist(sub(b, a), sub(c, d)) < 1e-6
        {
            return Some(vec![Part {
                mesh: 0,
                origin: a,
                axes: [down, sub(b, a), sub(d, a)],
            }]);
        }
        let origin = top[0];
        let outline = Outline {
            outer: top
                .iter()
                .map(|&q| {
                    let [x, y, _] = sub(q, origin);
                    [x, y]
                })
                .collect(),
            inner: vec![],
        };
        let mut mesh = Mesh::sweep(&outline, &outline)?;
        for (i, v) in mesh.vertices.iter_mut().enumerate() {
            *v = add(sub(top[i % top.len()], origin), scale(down, v[0]));
        }
        Some(vec![Part {
            mesh: self.push(mesh),
            origin,
            axes: [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]],
        }])
    }
}

pub(super) struct Piece {
    pub range_mm: [f64; 2],
    rings: [Outline; 2],
}
impl Piece {
    pub fn tops_mm(&self) -> [f64; 2] {
        self.rings.each_ref().map(|ring| {
            ring.outer
                .iter()
                .map(|p| p[0])
                .fold(f64::NEG_INFINITY, f64::max)
        })
    }
}
impl Outline {
    fn depth_mm(&self) -> Option<f64> {
        let (lo, hi) = self
            .outer
            .iter()
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(l, h), v| {
                (l.min(v[0]), h.max(v[0]))
            });
        ((hi + lo).abs() < 1e-6).then_some(hi - lo)
    }
    fn blend(&self, other: &Self, t: f64) -> Option<Self> {
        if t == 0. {
            return Some(self.clone());
        }
        if t == 1. {
            return Some(other.clone());
        }
        let mix = |a: &[[f64; 2]], b: &[[f64; 2]]| {
            (a.len() == b.len()).then(|| {
                a.iter()
                    .zip(b)
                    .map(|(u, v)| std::array::from_fn(|i| u[i] + t * (v[i] - u[i])))
                    .collect()
            })
        };
        Some(Self {
            outer: mix(&self.outer, &other.outer)?,
            inner: mix(&self.inner, &other.inner)?,
        })
    }
}

// 端部は一本材の外端で決め、入力材の境界ではハンチの途中の輪郭を共有する。
pub(super) fn profile(p: &Project, m: &Member) -> Option<Vec<Piece>> {
    let mut pieces = vec![];
    let Some(sepika_app::model::SupportMemberId::Primary(id)) = m.support else {
        return Some(pieces);
    };
    if p.profiles.is_empty() || !p.model().is_girder(id) {
        return Some(pieces);
    }
    let span = p.model().girder_profile_span(id, &p.profiles);
    if span.ends == [None; 2] {
        return Some(pieces);
    }
    let center = Outline::new(p.section(m, 1)?)?;
    let depth = center.depth_mm()?;
    let start = span.start_mm;
    let finish = start + p.model().member_length(&p.model().elements[id.index()]);
    let mut add_piece = |a: f64, b: f64, first: &Outline, last: &Outline| -> Option<()> {
        let lo = a.min(b).max(start);
        let hi = a.max(b).min(finish);
        if hi - lo > 1e-7 {
            let at = |x: f64| first.blend(last, ((x - a) / (b - a)).clamp(0., 1.));
            pieces.push(Piece {
                range_mm: [lo - start, hi - start],
                rings: [at(lo)?, at(hi)?],
            })
        }
        Some(())
    };
    let mut middle = [0., span.length_mm];
    for (k, end) in span.ends.into_iter().enumerate() {
        let Some(end) = end else { continue };
        let rule = &p.model().girder_profiles[end.rule];
        let mut sec = p.section(p.profile_member(m, 2 * k), 2 * k)?.clone();
        if let Some(shape) = &rule.shape {
            sec.shape = Some(shape.clone())
        }
        let mut outer = Outline::new(&sec)?;
        let d = outer.depth_mm()?;
        let offset =
            (depth - d) / 2. - crate::editing::profile::levels(d, depth, rule.alignment)[0];
        for q in outer.outer.iter_mut().chain(&mut outer.inner) {
            q[0] += offset
        }
        let origin = middle[k];
        let sign = if k == 0 { 1. } else { -1. };
        let bend = origin + sign * (end.origin_mm + end.constant_mm);
        middle[k] = origin + sign * end.extent_mm();
        add_piece(origin, bend, &outer, &outer)?;
        add_piece(bend, middle[k], &outer, &center)?;
    }
    if middle[0] > middle[1] + 1e-7 {
        return None;
    }
    add_piece(middle[0], middle[1], &center, &center)?;
    pieces.sort_by(|a, b| a.range_mm[0].total_cmp(&b.range_mm[0]));
    Some(pieces)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{editing, state::State};
    #[test]
    fn 角形鋼管の中央開口を両端とも塞がない() {
        let ring = Outline {
            outer: vec![[-150., -150.], [150., -150.], [150., 150.], [-150., 150.]],
            inner: vec![[-140., -140.], [140., -140.], [140., 140.], [-140., 140.]],
        };
        let mesh = Mesh::sweep(&ring, &ring).unwrap();
        let mut caps = [0.; 2];
        for &tri in &mesh.triangles {
            let [a, b, c] = tri.map(|i| mesh.vertices[i]);
            if a[0] == b[0] && b[0] == c[0] {
                caps[a[0] as usize] +=
                    sepika_app::geometry::vec3::cross(sub(b, a), sub(c, a))[0].abs() * 0.5;
            }
        }
        assert_eq!(caps, [11600.; 2]);
    }
    #[test]
    fn 端部一定区間とハンチの実形状を編集時に再生成() {
        let mut s = State::default();
        let id = s.selected.unwrap();
        let before = geometry(&s.project).clone();
        assert_eq!(before.parts[id].len(), 1);
        let (draft, _) =
            editing::profile::edit(&s, 0, false, 1, "900 600 700,200,10,16,13").unwrap();
        s.project.commit(draft.ops, "端部").unwrap();
        let after = geometry(&s.project);
        assert!(!Arc::ptr_eq(&before, after));
        let pieces = &after.parts[id];
        assert_eq!(pieces.len(), 3);
        let haunch = pieces[1];
        assert_eq!(haunch.origin, [6900., 12000., 7200.]);
        assert_eq!(haunch.axes[0], [600., 0., 0.]);
        let mesh = &after.meshes[haunch.mesh];
        let heights = mesh
            .vertices
            .iter()
            .map(|&p| haunch.world(p)[2])
            .collect::<Vec<_>>();
        assert_eq!(heights[0], 7550.);
        assert_eq!(heights[12], 7450.);
    }
}
