use super::{Coord, Member, Point, Projection, Sheet, State, project_point};
use crate::{
    cad::{self, Mode, Plane},
    editing::{self, Snap},
};
use anyhow::{Result, anyhow, ensure};
use sepika_app::{
    edit::SnapPoint,
    geometry::{
        NodeAdjacency, girder_column_faces,
        vec3::{add, cross, dist, dot, lerp, midpoint, scale, sub},
    },
    model::SupportMemberId,
};
use std::cell::OnceCell;

type Segment = [Coord; 2];

fn point_filter(s: &State, plane: &Result<(String, Plane)>) -> impl Fn(Coord) -> bool + use<> {
    let restrict = s.cad.restrict;
    let current = plane.as_ref().ok().map(|(_, p)| *p);
    move |q| !restrict || current.is_some_and(|pl| pl.offset_mm(q).abs() < 1e-5)
}

#[cfg(test)]
mod tests;

impl Projection {
    fn unproject(&self, plane: Plane, p: Point) -> Option<Coord> {
        let [h, v] =
            std::array::from_fn(|i| self.center[i] + f64::from(p[i] - self.screen[i]) / self.scale);
        let base = add(scale(self.horizontal, h), scale(self.vertical, v));
        let denom = dot(plane.normal(), self.depth);
        (denom.abs() > 1e-6).then(|| add(base, scale(self.depth, -plane.offset_mm(base) / denom)))
    }
}

fn foot([a, b]: Segment, p: Coord) -> Option<Coord> {
    let ab = sub(b, a);
    let t = dot(sub(p, a), ab) / dot(ab, ab);
    (0. ..=1.).contains(&t).then(|| lerp(a, b, t))
}

fn crossing([a, b]: Segment, [c, d]: Segment) -> Option<Coord> {
    let (u, v, w) = (sub(b, a), sub(d, c), sub(c, a));
    let n = cross(u, v);
    let den = dot(n, n);
    if den <= 1e-20 * dot(u, u) * dot(v, v) {
        return None;
    }
    let t = dot(cross(w, v), n) / den;
    let r = dot(cross(w, u), n) / den;
    if !(0. ..=1.).contains(&t) || !(0. ..=1.).contains(&r) {
        return None;
    }
    let q = lerp(a, b, t);
    (dist(q, lerp(c, d, r)) <= 1e-6).then_some(q)
}

#[derive(Default)]
pub(super) struct Targets {
    orbit_grid: OnceCell<Vec<Snap>>,
    faces: OnceCell<Vec<Coord>>,
    tops: OnceCell<Vec<Segment>>,
    splices: OnceCell<Vec<Coord>>,
}

fn beam_tops(s: &State, m: &Member, out: &mut Vec<Segment>) -> Option<()> {
    if !matches!(m.kind, "大梁" | "小梁") {
        return None;
    }
    let p = &s.project;
    let place = p.model().beam_placement(m.support?).ok()?;
    let [a, b] = place.actual_ends;
    let x = place.axes[0];
    let ends = [
        p.profile_ends(p.profile_member(m, 0))[0],
        p.profile_ends(p.profile_member(m, 2))[1],
    ];
    if ends == [None; 2] {
        let cuts = place.top_surface_breaks_mm().ok()?;
        for pair in cuts.windows(2) {
            let interval = [pair[0], pair[1]];
            if let Ok(z) = place.top_surface_on_interval_mm(interval) {
                out.push(std::array::from_fn(|i| {
                    let mut q = add(a, scale(x, interval[i]));
                    q[2] = z[i];
                    q
                }))
            }
        }
        return Some(());
    }
    // 断面リストの上下縁を鉛直に読めない向きには転用しない。
    if (place.axes[1][2] - 1.).abs() > 1e-9 {
        return None;
    }
    let depth = |j: usize, rule: Option<usize>| {
        let mut sec = p.section(p.profile_member(m, j), j)?.clone();
        if let Some(i) = rule
            && let Some(shape) = &p.model().girder_profiles[i].shape
        {
            sec.shape = Some(shape.clone())
        }
        let ring = super::section_outline(&sec)?;
        let (lo, hi) = ring
            .iter()
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(l, h), q| {
                (l.min(q[0]), h.max(q[0]))
            });
        ((hi + lo).abs() < 1e-6).then_some(hi - lo)
    };
    let center = depth(1, None)?;
    let outer = [
        *p.profile_member(m, 0).actual.first()?,
        *p.profile_member(m, 2).actual.last()?,
    ];
    let mut inner = outer.map(|q| add(q, [0., 0., center / 2.]));
    let mut pieces = vec![];
    for (k, end) in ends.into_iter().enumerate() {
        let Some(e) = end else { continue };
        let d = depth(2 * k, Some(e.rule))?;
        let top =
            editing::profile::levels(d, center, p.model().girder_profiles[e.rule].alignment)[0];
        let axis = scale(x, if k == 0 { 1. } else { -1. });
        let start = sub(inner[k], [0., 0., top]);
        let bend = add(start, scale(axis, e.origin_mm + e.constant_mm));
        inner[k] = add(inner[k], scale(axis, e.extent_mm()));
        pieces.push([start, bend]);
        if e.haunch_mm > 0. {
            pieces.push([bend, inner[k]])
        }
    }
    pieces.push(inner);
    let length_mm = dist(a, b);
    for [u, v] in pieces {
        let start = dot(sub(u, a), x);
        let end = dot(sub(v, a), x);
        if start.min(end) > length_mm || start.max(end) < 0. || start == end {
            continue;
        }
        let point = |at: f64| {
            add(
                u,
                scale(sub(v, u), (at.clamp(0., length_mm) - start) / (end - start)),
            )
        };
        out.push([point(start), point(end)]);
    }
    Some(())
}

impl Sheet {
    fn members<'a>(&'a self, s: &'a State) -> impl Iterator<Item = &'a Member> {
        self.shapes
            .iter()
            .map(|sh| &s.project.members[sh.id])
            .filter(|m| m.support.is_some() && m.reference.len() == 2)
    }
    fn structural_points(&self, s: &State, mode: Mode) -> &[Coord] {
        let p = &s.project;
        if mode == Mode::Face {
            self.targets.faces.get_or_init(|| {
                let model = p.model();
                let adjacency = NodeAdjacency::primary_frame(model);
                let mut result = vec![];
                for m in self.members(s) {
                    if let Some(i) = m.element
                        && let [a, b] = m.actual[..]
                        && let Some(faces) =
                            girder_column_faces(model, &model.elements[i], &adjacency)
                    {
                        for face in faces.into_iter().flatten() {
                            result.push(lerp(a, b, face.position_mm / face.length_mm))
                        }
                    }
                }
                result
            })
        } else {
            self.targets.splices.get_or_init(|| {
                let mut result = vec![];
                for m in self.members(s) {
                    if let Some(SupportMemberId::Primary(id)) = m.support
                        && let Some(Ok(values)) = p.splice_mm.get(&id)
                        && let [a, b] = m.actual[..]
                    {
                        result.extend(values.iter().map(|d| lerp(a, b, d / dist(a, b))));
                    }
                }
                result
            })
        }
    }
    fn tops(&self, s: &State) -> &[Segment] {
        self.targets.tops.get_or_init(|| {
            let mut result = vec![];
            for m in self.members(s) {
                beam_tops(s, m, &mut result);
            }
            result
        })
    }

    fn orbit_grid(&self, s: &State) -> &[Snap] {
        if self.key.view != crate::state::View::Orbit
            || !matches!(s.cad.mode, Mode::Auto | Mode::Grid)
        {
            return &[];
        }
        self.targets.orbit_grid.get_or_init(|| {
            sepika_app::geometry::space_grid(s.project.model())
                .points()
                .filter(|&q| self.rect.contains(self.map(q)))
                .map(|mm| Snap {
                    mm,
                    point: SnapPoint::Grid(mm),
                })
                .collect()
        })
    }

    pub fn drawing_point(&self, s: &State, p: Point, first: Option<Coord>) -> Result<(Snap, Mode)> {
        use Mode::*;
        let mode = s.cad.mode;
        let plane = cad::active(s, self.key.view);
        let accept = point_filter(s, &plane);
        if matches!(mode, Auto | End | Grid)
            && let Some(site) = self.snap_among(
                p,
                self.sites
                    .iter()
                    .chain(self.orbit_grid(s))
                    .copied()
                    .filter(|q| {
                        let node = matches!(q.point, SnapPoint::Node(_));
                        accept(q.mm) && (mode == Auto || (mode == End) == node)
                    }),
            )
        {
            if matches!(site.point, SnapPoint::Node(_)) {
                return Ok((site, End));
            }
            let q = editing::point_at(s.project.model(), site.mm)?;
            ensure!(accept(q.mm), "近接する既存節点が作業平面外にあります");
            return Ok((q, Grid));
        }
        let mut best = None;
        let mut score = (u8::MAX, f32::INFINITY);
        let mut offer = |kind: Mode, q: Coord| {
            if !accept(q) {
                return;
            }
            let [x, y] = self.map(q);
            let d = (p[0] - x).hypot(p[1] - y);
            let rank = match kind {
                End => 0,
                Mid | Crossing | Foot => 1,
                _ => 2,
            };
            if d <= 8. && (rank, d) < score {
                best = Some((q, kind));
                score = (rank, d)
            }
        };
        let nearest = |[a, b]: Segment| {
            let (d, t) = project_point(p, self.map(a), self.map(b))?;
            (d <= 8.).then(|| lerp(a, b, f64::from(t)))
        };
        match mode {
            Face | Splice => {
                for &q in self.structural_points(s, mode) {
                    offer(mode, q)
                }
            }
            Top => {
                for &line in self.tops(s) {
                    if let Some(q) = nearest(line) {
                        offer(Top, q)
                    }
                }
            }
            Grid | Free => {}
            _ => {
                let mut nearby = vec![];
                for m in self.members(s) {
                    let [a, b] = (if mode == Axis {
                        &m.actual
                    } else {
                        &m.reference
                    })[..] else {
                        continue;
                    };
                    if matches!(mode, Auto | End) {
                        offer(End, a);
                        offer(End, b)
                    }
                    if mode == End {
                        continue;
                    }
                    let line = [a, b];
                    let Some(q) = nearest(line) else { continue };
                    if matches!(mode, Auto | Mid) {
                        offer(Mid, midpoint(a, b))
                    }
                    if matches!(mode, Auto | Foot)
                        && let Some(point) = first.and_then(|v| foot(line, v))
                    {
                        offer(Foot, point)
                    }
                    if matches!(mode, Auto | Crossing) {
                        for &other in &nearby {
                            if let Some(pt) = crossing(line, other) {
                                offer(Crossing, pt)
                            }
                        }
                        nearby.push(line);
                    }
                    if matches!(mode, Auto | Near | Axis) {
                        offer(if mode == Axis { Axis } else { Near }, q)
                    }
                }
            }
        }
        let (mm, kind) = if let Some(hit) = best {
            hit
        } else {
            ensure!(
                matches!(mode, Auto | Free),
                "{}の候補がありません",
                mode.label()
            );
            (
                self.projection.unproject(plane?.1, p).ok_or_else(|| {
                    anyhow!("作業平面が視線と平行です。図の向きを変更してください")
                })?,
                Free,
            )
        };
        let q = editing::point_at(s.project.model(), mm)?;
        ensure!(accept(q.mm), "近接する既存節点が作業平面外にあります");
        Ok((q, kind))
    }

    pub fn guides_for_input(&mut self, s: &State) {
        let plane = cad::active(s, self.key.view);
        let accept = point_filter(s, &plane);
        if matches!(s.cad.mode, Mode::Auto | Mode::Grid | Mode::End) {
            for i in 0..self.sites.len() {
                let a = self.sites[i];
                let node = matches!(a.point, SnapPoint::Node(_));
                if accept(a.mm) && (s.cad.mode == Mode::Auto || (s.cad.mode == Mode::End) == node) {
                    self.marker(a.mm, if node { 6. } else { 3. }, 0x5393ad);
                }
            }
            for i in 0..self.orbit_grid(s).len() {
                let q = self.orbit_grid(s)[i].mm;
                if accept(q) {
                    self.marker(q, 3., 0x5393ad)
                }
            }
        }
        if let Ok((_, pl)) = &plane {
            let length = 42. / self.projection.scale;
            for (uv, label, color) in [([length, 0.], "U", 0xb56336), ([0., length], "V", 0x16846a)]
            {
                let tip = pl.point(uv);
                self.trace(&[pl.origin_mm, tip], color, 1.8);
                self.note(self.map(tip), label, false, None);
            }
        }
        match s.cad.mode {
            Mode::Face | Mode::Splice => {
                for i in 0..self.structural_points(s, s.cad.mode).len() {
                    let q = self.structural_points(s, s.cad.mode)[i];
                    if accept(q) {
                        self.marker(q, 6., super::INTERMEDIATE)
                    }
                }
            }
            Mode::Top => {
                for i in 0..self.tops(s).len() {
                    let line = self.tops(s)[i];
                    self.trace(&line, super::INTERMEDIATE, 1.8);
                }
            }
            _ => {}
        }
    }
}
