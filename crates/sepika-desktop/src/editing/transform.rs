use super::*;
use crate::cad::{self, Plane};
use sepika_app::geometry::vec3::{add, cross, dot, scale, sub};
use std::collections::{BTreeMap, BTreeSet};
#[cfg(test)]
mod tests;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    Translate,
    End(usize),
    Rotate,
    Copy,
    Array,
}
impl Kind {
    pub const ALL: [Self; 6] = [
        Self::Translate,
        Self::End(0),
        Self::End(1),
        Self::Rotate,
        Self::Copy,
        Self::Array,
    ];
    pub fn name(self) -> &'static str {
        match self {
            Self::Translate => "部材移動",
            Self::End(0) => "i端移動",
            Self::End(_) => "j端移動",
            Self::Rotate => "回転",
            Self::Copy => "複写",
            Self::Array => "配列",
        }
    }
    pub fn copies(self) -> bool {
        matches!(self, Self::Copy | Self::Array)
    }
}

pub fn members(s: &State) -> Result<BTreeSet<ElemId>> {
    ensure!(!s.selection.is_empty(), "主架構の線材を選択してください");
    s.selection
        .iter()
        .map(|&i| {
            let m = &s.project.members[i];
            m.element
                .map(|j| &s.project.model().elements[j])
                .filter(|e| {
                    e.nodes.len() == 2 && matches!(e.kind, ElementKind::Beam | ElementKind::Brace)
                })
                .map(|e| e.id)
                .ok_or_else(|| anyhow!("{} は主架構の線材ではありません", m.key))
        })
        .collect()
}
pub fn load_count(s: &State, ids: &BTreeSet<ElemId>) -> usize {
    s.project
        .model()
        .load_cases
        .iter()
        .flat_map(|lc| lc.manual_member())
        .filter(|(_, load)| ids.contains(&load.elem))
        .count()
}

pub fn endpoint(s: &State, k: usize) -> Result<Snap> {
    let ids = members(s)?;
    ensure!(ids.len() == 1, "端部移動では1本だけ選択してください");
    let m = s.project.model();
    let id = m.elements[ids.first().unwrap().index()].nodes[k];
    Ok(Snap {
        mm: m.nodes[id.index()].coord,
        point: SnapPoint::Node(id),
    })
}

#[derive(Default)]
pub struct Form {
    pub ready: bool,
    pub revision: u64,
    pub loads: Option<bool>,
    pub counts: Option<[usize; 2]>,
    pub offsets_mm: Vec<Coord>,
}
impl Form {
    pub fn counts(&self) -> [usize; 2] {
        self.counts.unwrap_or([3, 1])
    }
    pub fn clear_points(&mut self) {
        self.offsets_mm.clear()
    }
    pub fn arm(&mut self, s: &State, k: Kind) -> Result<Option<Snap>> {
        members(s)?;
        let q = if let Kind::End(i) = k {
            Some(endpoint(s, i)?)
        } else {
            None
        };
        self.revision = batch::revision(s);
        self.ready = true;
        Ok(q)
    }
    pub fn prepare(
        &mut self,
        s: &State,
        k: Kind,
        view: View,
        base: Coord,
        target: Coord,
    ) -> Result<Draft> {
        ensure!(
            self.revision == batch::revision(s),
            "モデルが変わりました。選択し直してください"
        );
        let p = &s.project;
        let m = p.model();
        let ids = members(s)?;
        let delta = sub(target, base);
        let mut draft = Draft::default();
        if k.copies() {
            let loads = load_count(s, &ids);
            ensure!(
                loads == 0 || self.loads.is_some(),
                "手入力部材荷重 {loads} 件を複写するか選択してください"
            );
            let mut offsets = self.offsets_mm.clone();
            if k == Kind::Array {
                offsets = array(delta, self.counts(), s, view)?;
            } else {
                offsets.push(delta);
            }
            let count = offsets.len();
            draft.ops.push(Box::new(EditFrameMembers::Copy {
                members: ids.clone(),
                offsets_mm: offsets.clone(),
                member_loads: self.loads == Some(true),
            }));
            let after = draft.preview(p)?;
            for e in &after.elements[m.elements.len()..] {
                draft.select.push(format!("#{}", e.id.0));
                draft.lines.push(
                    e.nodes
                        .iter()
                        .map(|n| after.nodes[n.index()].coord)
                        .collect(),
                );
            }
            draft.text = format!(
                "{} か所・{} 本　新設自由節点 {} 点　取付・接続条件の追加 {} 件　手入力部材荷重 {} 件を複写。節点荷重・支点は複写しません",
                count,
                draft.lines.len(),
                after.nodes.len() - m.nodes.len(),
                after
                    .frame_connections
                    .len()
                    .saturating_sub(m.frame_connections.len()),
                if self.loads == Some(true) {
                    loads * count
                } else {
                    0
                }
            );
            self.offsets_mm = offsets;
        } else {
            let motion = Motion::new(s, k, view, base, target)?;
            let mut moved = BTreeMap::new();
            for &id in &ids {
                let e = &m.elements[id.index()];
                for (i, &n) in e.nodes.iter().enumerate() {
                    if matches!(k,Kind::End(j) if i!=j) {
                        continue;
                    }
                    let q = m.nodes[n.index()].coord;
                    moved.insert(n, motion.point(q, i));
                }
            }
            draft.ops.push(Box::new(EditFrameMembers::Move(moved)));
            let after = draft.preview(p)?;
            let changed =
                |n: NodeId| dist(m.nodes[n.index()].coord, after.nodes[n.index()].coord) > 1e-6;
            let mut adjacent = vec![];
            for e in &after.elements {
                if e.nodes.iter().copied().any(changed) {
                    if !ids.contains(&e.id) {
                        adjacent.push(format!("#{}", e.id.0))
                    }
                    draft.lines.push(
                        e.nodes
                            .iter()
                            .map(|n| after.nodes[n.index()].coord)
                            .collect(),
                    );
                }
            }
            draft.select = ids.iter().map(|id| format!("#{}", id.0)).collect();
            let action = motion.rotation.map_or_else(
                || format!("移動 {:.1} mm", dist(target, base)),
                |r| format!("回転 {:+.3}°", r.angle.to_degrees()),
            );
            draft.text = format!(
                "{action}　変更節点 {} 点・選択外の接続部材 {} 本　{}",
                m.nodes.iter().filter(|n| changed(n.id)).count(),
                adjacent.len(),
                adjacent.join(" ")
            );
        }
        Ok(draft)
    }
}

pub struct Motion {
    kind: Kind,
    delta_mm: Coord,
    rotation: Option<Rotation>,
}
impl Motion {
    pub fn new(s: &State, kind: Kind, view: View, base: Coord, target: Coord) -> Result<Self> {
        let rotation = if kind == Kind::Rotate {
            Some(Rotation::from_target(
                cad::active(s, view)?.1,
                base,
                target,
            )?)
        } else {
            None
        };
        Ok(Self {
            kind,
            delta_mm: sub(target, base),
            rotation,
        })
    }
    pub fn point(&self, q: Coord, i: usize) -> Coord {
        if matches!(self.kind,Kind::End(j) if i!=j) {
            return q;
        }
        self.rotation
            .map_or_else(|| add(q, self.delta_mm), |r| r.apply(q))
    }
}
#[derive(Clone, Copy)]
struct Rotation {
    center: Coord,
    axis: Coord,
    angle: f64,
}
impl Rotation {
    fn from_target(p: Plane, center: Coord, target: Coord) -> Result<Self> {
        let v = sub(target, center);
        let (u, v) = (dot(v, p.u), dot(v, p.v));
        ensure!(u.hypot(v) > 1e-6, "回転方向を作業平面上で指定してください");
        Ok(Self {
            center,
            axis: p.normal(),
            angle: v.atan2(u),
        })
    }
    fn apply(self, q: Coord) -> Coord {
        let v = sub(q, self.center);
        let (sin, cos) = self.angle.sin_cos();
        add(
            self.center,
            add(
                add(scale(v, cos), scale(cross(self.axis, v), sin)),
                scale(self.axis, dot(self.axis, v) * (1. - cos)),
            ),
        )
    }
}
pub fn angle_point(s: &State, view: View, center: Coord, degrees: f64) -> Result<Coord> {
    ensure!(degrees.is_finite(), "回転角度を度で入力してください");
    let (_, mut p) = cad::active(s, view)?;
    p.origin_mm = center;
    let (sin, cos) = degrees.to_radians().sin_cos();
    Ok(p.point([cos * 1000., sin * 1000.]))
}

fn array(delta: Coord, [nu, nv]: [usize; 2], s: &State, view: View) -> Result<Vec<Coord>> {
    ensure!(
        nu > 0 && nv > 0 && (2..=1000).contains(&nu.saturating_mul(nv)),
        "配列は元を含む2～1000組で指定してください"
    );
    let (u, v) = if nv == 1 {
        (delta, [0.; 3])
    } else {
        let p = cad::active(s, view)?.1;
        ensure!(
            dot(delta, p.normal()).abs() < 1e-6,
            "2方向配列の間隔は作業平面に平行に指定してください"
        );
        (scale(p.u, dot(delta, p.u)), scale(p.v, dot(delta, p.v)))
    };
    ensure!(
        (nu == 1 || dist(u, [0.; 3]) > 1.) && (nv == 1 || dist(v, [0.; 3]) > 1.),
        "配列間隔を確認してください"
    );
    let mut offsets = vec![];
    for j in 0..nv {
        for i in 0..nu {
            if i + j > 0 {
                offsets.push(add(scale(u, i as f64), scale(v, j as f64)))
            }
        }
    }
    Ok(offsets)
}
