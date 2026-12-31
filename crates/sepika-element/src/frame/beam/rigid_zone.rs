//! 剛域の自動算定。

use crate::wall::misc_wall::InFrameMiscWallGeometry;
use sepika_core::adjacency::NodeAdjacency;
use sepika_core::ids::NodeId;
use std::collections::HashMap;

fn edge(a: NodeId, b: NodeId) -> [usize; 2] {
    [a.index().min(b.index()), a.index().max(b.index())]
}

#[derive(Default)]
struct ZoneWalls {
    strips: Vec<InFrameMiscWallGeometry>,
    seismic: HashMap<[usize; 2], Vec<[f64; 3]>>,
}

impl ZoneWalls {
    fn collect(model: &Model, rule: &RigidZoneRule) -> Self {
        if !rule.consider_walls {
            return Self::default();
        }
        let mut seismic = HashMap::<_, Vec<_>>::new();
        for wall in &model.elements {
            if wall.kind != sepika_core::model::ElementKind::Wall
                || !sepika_core::model::wall_is_seismic(wall, model)
            {
                continue;
            }
            let Some(g) = sepika_core::model::wall_element_geometry(wall, model) else {
                continue;
            };
            for [a, b] in [g.bottom, g.top] {
                seismic.entry(edge(a, b)).or_default().push([0., 0., 1.]);
            }
            for s in 0..2 {
                seismic
                    .entry(edge(g.bottom[s], g.top[s]))
                    .or_default()
                    .push(g.ex_bottom);
            }
        }
        Self {
            strips: crate::wall::misc_wall::collect_rigid_zone_walls(model),
            seismic,
        }
    }
}
use sepika_core::model::{Model, RigidZone, ZoneSource};
use sepika_core::structure_kind::member_structure_kind;

pub struct RigidZoneRule {
    /// 取り付く壁を考慮するか。
    pub consider_walls: bool,
}

impl Default for RigidZoneRule {
    fn default() -> Self {
        Self {
            consider_walls: true,
        }
    }
}

fn wall_extent(
    model: &Model,
    elem: &sepika_core::model::ElementData,
    depth: f64,
    walls: &[crate::wall::misc_wall::InFrameMiscWallGeometry],
    node: NodeId,
    accepts: impl Fn([f64; 3]) -> bool,
) -> f64 {
    if walls.is_empty() || elem.nodes.len() < 2 {
        return 0.0;
    }
    let (n0, n1) = (elem.nodes[0], elem.nodes[elem.nodes.len() - 1]);
    let same_pair = |a: sepika_core::ids::NodeId, b: sepika_core::ids::NodeId| -> bool {
        (n0 == a && n1 == b) || (n0 == b && n1 == a)
    };
    let axis = sepika_core::geom::element_axis(model, elem);
    let is_vertical = axis[2].abs() > sepika_core::geom::VERTICAL_COS_TOL;
    let mut out = 0.0_f64;

    for w in walls {
        if is_vertical {
            let (Some(bottom), Some(top)) = (w.bottom_pair, w.top_pair) else {
                continue;
            };
            for s in 0..2 {
                if !same_pair(bottom[s], top[s]) || w.slit.beam_face[usize::from(node == top[s])] {
                    continue;
                }
                let e_wall = w.bottom_dir;
                let sign = if s == 0 { 1.0 } else { -1.0 };
                let dir = [e_wall[0] * sign, e_wall[1] * sign, 0.0];
                if !accepts(dir) {
                    continue;
                }
                out = out.max((w.wing_length(s) - depth / 2.0).clamp(0.0, w.lw));
            }
        } else {
            for (pair, extent, dir) in [
                (w.bottom_pair, w.strip_height(false), [0.0, 0.0, 1.0]),
                (w.top_pair, w.strip_height(true), [0.0, 0.0, -1.0]),
            ] {
                let Some([a, b]) = pair else { continue };
                if !same_pair(a, b) || w.slit.column_face[usize::from(node == b)] || !accepts(dir) {
                    continue;
                }
                out = out.max((extent - depth / 2.0).clamp(0.0, w.h));
            }
        }
    }
    out
}

use sepika_core::geom::vec3::{dot, local_frame_axes};

fn projected_plane(axes: &[[f64; 3]; 3], direction: [f64; 3]) -> Option<usize> {
    let dy = dot(axes[1], direction).abs();
    let dz = dot(axes[2], direction).abs();
    ((dy - dz).abs() > 1e-12).then_some(usize::from(dz > dy))
}

fn section_depth_mm(section: &sepika_core::model::Section, plane: usize) -> f64 {
    if plane == 1 && section.width > 0.0 {
        section.width
    } else {
        section.depth
    }
}

struct Joint<'a> {
    model: &'a Model,
    adjacency: &'a NodeAdjacency,
    target: usize,
    axes: [[f64; 3]; 3],
    walls: &'a [crate::wall::misc_wall::InFrameMiscWallGeometry],
}

impl Joint<'_> {
    fn faces_mm(
        &self,
        node: sepika_core::ids::NodeId,
        toward: [f64; 3],
        steel_base: bool,
    ) -> Result<[f64; 2], ()> {
        let mut faces = [0.0_f64; 2];
        let target = &self.model.elements[self.target];
        for &ei in self.adjacency.indices_at(node) {
            let e = &self.model.elements[ei];
            if ei == self.target {
                continue;
            }
            let Some(sec) = self.model.member_section_at_node(e, node) else {
                continue;
            };
            if steel_base
                && (member_structure_kind(self.model, e).is_steel_like()
                    || sec.frame_use != Some(sepika_core::model::FrameSectionUse::Girder)
                    || e.nodes.iter().any(|n| {
                        (self.model.nodes[n.index()].coord[2]
                            - self.model.nodes[node.index()].coord[2])
                            .abs()
                            > 1e-6
                    }))
            {
                continue;
            }
            let geom =
                crate::transform::EndGeometry::try_of_element(e, self.model).map_err(|_| ())?;
            let Ok(axes) =
                local_frame_axes(geom.coords[0], geom.coords[1], e.local_axis.ref_vector)
            else {
                continue;
            };
            if dot(axes[0], self.axes[0]).abs() >= sepika_core::geom::ORTHOGONAL_DOT_MAX {
                continue;
            }
            let plane = projected_plane(&self.axes, axes[0]).ok_or(())?;
            let depth = if sec.width == sec.depth || sec.width <= 0. {
                sec.depth
            } else {
                section_depth_mm(sec, projected_plane(&axes, self.axes[0]).ok_or(())?)
            };
            let offset = e.end_offsets_mm[usize::from(e.nodes[0] != node)];
            let shift_mm = dot(offset, toward);
            let face = sepika_core::face_distance::eccentric_column_face_distance(
                self.model, target, e, node,
            )
            .map_err(|_| ())?
            .unwrap_or(depth / 2. + shift_mm);
            let extent = if steel_base {
                0.
            } else {
                wall_extent(self.model, e, 2. * face, self.walls, node, |dir| {
                    dot(dir, toward) > 1e-9
                })
            };
            faces[plane] = faces[plane].max(face + extent);
        }
        Ok(faces)
    }
}

fn all_rc_at(model: &Model, node: sepika_core::ids::NodeId, adjacency: &NodeAdjacency) -> bool {
    adjacency
        .elements_at(model, node)
        .all(|e| !member_structure_kind(model, e).is_steel_like())
}

/// `target_elem_idx` は `model.elements` 内の対象要素の添字。
fn rigid_zone_with_adjacency(
    model: &Model,
    target_elem_idx: usize,
    adjacency: &NodeAdjacency,
    wall_data: &ZoneWalls,
    face: [f64; 2],
    base_mm: f64,
) -> RigidZone {
    let elem = &model.elements[target_elem_idx];
    let nodes = &elem.nodes;
    if nodes.len() < 2 {
        return RigidZone::default();
    }

    let [node_i, node_j] = [nodes[0], nodes[nodes.len() - 1]];
    let Ok(geom) = crate::transform::EndGeometry::try_of_element(elem, model) else {
        return RigidZone::default();
    };
    let [ci, cj] = geom.coords;
    let Ok(axes) = local_frame_axes(ci, cj, elem.local_axis.ref_vector) else {
        return RigidZone::default();
    };
    let walls = &wall_data.strips;
    let joint = Joint {
        model,
        adjacency,
        target: target_elem_idx,
        axes,
        walls,
    };
    let mut source = [ZoneSource::Auto; 2];
    let mut lengths = [[0.; 2]; 2];
    let mut faces = [[0.; 2]; 2];
    let steel_column = member_structure_kind(model, elem).is_steel_like()
        && axes[0][2].abs() > sepika_core::geom::VERTICAL_COS_TOL
        && model
            .element_section(elem)
            .is_some_and(|s| s.frame_use == Some(sepika_core::model::FrameSectionUse::Column));
    for (end, (node, toward)) in [(node_i, axes[0]), (node_j, axes[0].map(|v| -v))]
        .into_iter()
        .enumerate()
    {
        let steel_base = steel_column
            && toward[2] > 0.
            && (model.nodes[node.index()].coord[2] - base_mm).abs() <= 1e-6;
        if steel_base || all_rc_at(model, node, adjacency) {
            match joint.faces_mm(node, toward, steel_base) {
                Ok(values) => faces[end] = values,
                Err(()) => source[end] = ZoneSource::RequiresManual,
            }
        }
    }
    let mut integral = [false; 2];
    if let Some(directions) = wall_data.seismic.get(&edge(node_i, node_j)) {
        for &direction in directions {
            if let Some(plane) = projected_plane(&axes, direction) {
                integral[plane] = true;
            } else {
                source = [ZoneSource::RequiresManual; 2];
            }
        }
    }
    for (plane, pair) in lengths.iter_mut().enumerate() {
        if integral[plane] {
            continue;
        }
        let depths_mm = [node_i, node_j].map(|node| {
            model
                .member_section_at_node(elem, node)
                .map_or(0., |s| section_depth_mm(s, plane))
        });
        let effective_mm = [0, 1].map(|end| {
            let depth = depths_mm[end];
            let mut d_mm = depth;
            for sign in [-1., 1.] {
                let shift_mm = dot(elem.end_offsets_mm[end], axes[plane + 1]) * sign;
                d_mm += wall_extent(
                    model,
                    elem,
                    depth + 2. * shift_mm,
                    walls,
                    [node_i, node_j][end],
                    |direction| {
                        projected_plane(&axes, direction) == Some(plane)
                            && dot(direction, axes[plane + 1]) * sign > 0.
                    },
                );
            }
            d_mm
        });
        *pair = [0, 1].map(|end| {
            if steel_column {
                faces[end][plane]
            } else {
                (faces[end][plane] - effective_mm[end] / 4.).max(0.)
            }
        });
        if geom.length > 0. && pair[0] + pair[1] >= geom.length {
            *pair = effective_mm.map(|d_mm| (geom.length / 2. - d_mm / 4.).max(0.));
        }
    }
    let [y, z] = lengths;
    RigidZone {
        length_i: y[0],
        length_j: y[1],
        local_z_mm: (z != y).then_some(z),
        source_i: source[0],
        source_j: source[1],
        face_i: Some(face[0]),
        face_j: Some(face[1]),
        ..Default::default()
    }
}

pub fn auto_rigid_zones(
    model: &sepika_core::model::Model,
    elem_id: sepika_core::ids::ElemId,
    rule: &RigidZoneRule,
) -> RigidZone {
    let Some(target_elem_idx) = model.elements.iter().position(|e| e.id == elem_id) else {
        return RigidZone::default();
    };
    let (faces, adjacency) = sepika_core::face_distance::try_face_distances_and_adjacency(model)
        .unwrap_or_else(|reason| panic!("{reason}"));
    let walls = ZoneWalls::collect(model, rule);
    rigid_zone_with_adjacency(
        model,
        target_elem_idx,
        &adjacency,
        &walls,
        faces[target_elem_idx],
        model.base_elevation(),
    )
}

pub fn recompute_auto_zones(zone: &mut RigidZone, recomputed: &RigidZone) {
    let mut y = [zone.length_i, zone.length_j];
    let mut z = zone.local_z_lengths_mm();
    let new_z = recomputed.local_z_lengths_mm();
    let mut sources = zone.sources();
    for end in 0..2 {
        if sources[0][end] != ZoneSource::Manual {
            y[end] = [recomputed.length_i, recomputed.length_j][end];
            sources[0][end] = recomputed.sources()[0][end];
        }
        if sources[1][end] != ZoneSource::Manual {
            z[end] = new_z[end];
            sources[1][end] = recomputed.sources()[1][end];
        }
    }
    [zone.length_i, zone.length_j] = y;
    zone.set_sources(sources);
    zone.local_z_mm = (z != [zone.length_i, zone.length_j]).then_some(z);
    zone.face_i = recomputed.face_i;
    zone.face_j = recomputed.face_j;
}

/// 手動欄を保持し、全要素の自動剛域を更新する。接合面を解決できない場合はパニックする。
pub fn apply_auto_rigid_zones(model: &mut Model, rule: &RigidZoneRule) {
    try_apply_auto_rigid_zones(model, rule).unwrap_or_else(|reason| panic!("{reason}"));
}

/// 端・局所変位方向ごとの手動欄を保持し、自動剛域を更新する。
/// 接合面を解決できない場合はモデルを変更せず理由を返す。
pub fn try_apply_auto_rigid_zones(model: &mut Model, rule: &RigidZoneRule) -> Result<(), String> {
    let (faces, adjacency) = sepika_core::face_distance::try_face_distances_and_adjacency(model)?;
    let walls = ZoneWalls::collect(model, rule);
    let base_mm = model.base_elevation();
    let recomputed: Vec<(usize, RigidZone)> = model
        .elements
        .iter()
        .enumerate()
        .filter(|(_, e)| e.kind == sepika_core::model::ElementKind::Beam)
        .map(|(i, _)| {
            (
                i,
                rigid_zone_with_adjacency(model, i, &adjacency, &walls, faces[i], base_mm),
            )
        })
        .collect();

    for (i, rz) in recomputed {
        recompute_auto_zones(&mut model.elements[i].rigid_zone, &rz);
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::wall::misc_wall::InFrameMiscWallGeometry;
    use sepika_core::ids::{ElemId, NodeId, SectionId, WallPlateId};
    use sepika_core::model::{
        ElementData, ElementKind, EndCondition, ForceRegime, LocalAxis, Node,
    };

    fn node(id: u32, coord: [f64; 3]) -> Node {
        Node {
            id: NodeId(id),
            coord,
            restraint: Default::default(),
            mass: None,
            story: None,
            support_spring: None,
        }
    }

    /// 左辺（節点 0-3）の柱と、それに取り付く壁 1 枚を持つモデル。
    fn column_with_wall() -> (Model, ElementData) {
        let model = Model {
            nodes: vec![
                node(0, [0.0, 0.0, 0.0]),
                node(1, [4000.0, 0.0, 0.0]),
                node(2, [4000.0, 0.0, 3000.0]),
                node(3, [0.0, 0.0, 3000.0]),
            ],
            ..Default::default()
        };
        let column = ElementData {
            id: ElemId(0),
            kind: ElementKind::Beam,
            nodes: smallvec::smallvec![NodeId(0), NodeId(3)],
            section: Some(SectionId(0)),
            local_axis: LocalAxis {
                ref_vector: [1.0, 0.0, 0.0],
            },
            end_cond: [EndCondition::Fixed, EndCondition::Fixed],
            force_regime: ForceRegime::default(),
            rigid_zone: Default::default(),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            plastic_zone: None,
            spring: None,
        };
        (model, column)
    }

    #[test]
    fn 接合する柱脚と梁のj端の外形を方向別に使う() {
        use sepika_core::model::Section;
        let (mut m, col) = column_with_wall();
        let mut beam = col.clone();
        beam.id = ElemId(1);
        beam.nodes = smallvec::smallvec![NodeId(1), NodeId(0)];
        beam.local_axis.ref_vector = [0., 0., 1.];
        beam.section = Some(SectionId(1));
        m.elements = vec![col, beam];
        for (id, (depth, width)) in [(600., 400.), (1000., 350.), (800., 500.), (1200., 350.)]
            .into_iter()
            .enumerate()
        {
            m.sections.push(Section {
                depth,
                width,
                ..Section::zero(SectionId(id as u32), format!("断面{id}"))
            });
        }
        m.set_member_end_sections(ElemId(0), [Some(SectionId(2)), None]);
        m.set_member_end_sections(ElemId(1), [None, Some(SectionId(3))]);
        try_apply_auto_rigid_zones(&mut m, &RigidZoneRule::default()).unwrap();
        assert_eq!(
            m.elements[0].rigid_zone.bending_arms_mm(),
            [[400., 0.], [0., 0.]]
        );
        assert_eq!(
            m.elements[1].rigid_zone.bending_arms_mm(),
            [[0., 100.], [0., 0.]]
        );

        m.sections[0].frame_use = Some(sepika_core::model::FrameSectionUse::Column);
        m.elements[0].end_offsets_mm = [[20.0, 0.0, 0.0]; 2];
        m.elements[1].section = None;
        m.member_end_sections.clear();
        let before = m.elements.clone();
        let error = try_apply_auto_rigid_zones(&mut m, &RigidZoneRule::default()).unwrap_err();
        assert!(error.contains("断面"), "{error}");
        assert_eq!(m.elements, before);
    }

    #[test]
    fn 直交材は大きい投影だけに算入し等しいとき手動指定を求める() {
        use sepika_core::model::Section;
        let (mut m, col) = column_with_wall();
        m.nodes.push(node(4, [0., -4000., 0.]));
        let mut x = col.clone();
        x.id = ElemId(1);
        x.nodes[1] = NodeId(1);
        x.local_axis.ref_vector = [0., 0., 1.];
        x.section = Some(SectionId(1));
        let mut y = x.clone();
        y.id = ElemId(2);
        y.nodes[1] = NodeId(4);
        y.section = Some(SectionId(2));
        m.elements = vec![col, x, y];
        for (id, (depth, width)) in [(600., 400.), (1000., 350.), (800., 350.)]
            .into_iter()
            .enumerate()
        {
            m.sections.push(Section {
                depth,
                width,
                ..Section::zero(SectionId(id as u32), format!("断面{id}"))
            });
        }
        let rule = RigidZoneRule::default();
        apply_auto_rigid_zones(&mut m, &rule);
        assert_eq!(
            m.elements[0].rigid_zone.bending_arms_mm(),
            [[350., 0.], [300., 0.]]
        );
        m.elements[0].local_axis.ref_vector = [0., 1., 0.];
        apply_auto_rigid_zones(&mut m, &rule);
        assert_eq!(
            m.elements[0].rigid_zone.bending_arms_mm(),
            [[250., 0.], [400., 0.]]
        );
        m.nodes[4].coord = [-4000., -4000., 0.];
        apply_auto_rigid_zones(&mut m, &rule);
        assert_eq!(
            m.elements[0].rigid_zone.source_i,
            ZoneSource::RequiresManual
        );
        let zone = &mut m.elements[0].rigid_zone;
        zone.source_i = ZoneSource::Manual;
        zone.length_i = 123.;
        zone.local_z_mm = Some([456., 0.]);
        apply_auto_rigid_zones(&mut m, &rule);
        assert_eq!(
            m.elements[0].rigid_zone.bending_arms_mm(),
            [[123., 0.], [456., 0.]]
        );
        m.stress_cfg.consider_rigid_zones = false;
        assert_eq!(
            m.analysis_rigid_zone(&m.elements[0]).bending_arms_mm(),
            [[0.; 2]; 2]
        );
    }

    fn wall_geometry(column_face: [bool; 2]) -> InFrameMiscWallGeometry {
        InFrameMiscWallGeometry {
            t: 150.0,
            lw: 4000.0,
            h: 3000.0,
            bottom_pair: Some([NodeId(0), NodeId(1)]),
            top_pair: Some([NodeId(3), NodeId(2)]),
            bottom_dir: [1.0, 0.0, 0.0],
            envelope: None,
            plate: WallPlateId(0),
            slit: sepika_core::model::WallSlit {
                column_face,
                beam_face: [false, false],
            },
        }
    }

    #[test]
    fn 梁際スリットのある側は剛域の腰壁張り出しを持たない() {
        let (model, _column) = column_with_wall();
        let beam = ElementData {
            id: ElemId(1),
            kind: ElementKind::Beam,
            nodes: smallvec::smallvec![NodeId(0), NodeId(1)],
            section: Some(SectionId(0)),
            local_axis: LocalAxis {
                ref_vector: [0.0, 0.0, 1.0],
            },
            end_cond: [EndCondition::Fixed, EndCondition::Fixed],
            force_regime: ForceRegime::default(),
            rigid_zone: Default::default(),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            plastic_zone: None,
            spring: None,
        };
        let depth = 600.0;

        let wall = wall_geometry([true, false]);
        let at = |node| {
            wall_extent(
                &model,
                &beam,
                depth,
                std::slice::from_ref(&wall),
                node,
                |_| true,
            )
        };
        assert_eq!(at(NodeId(0)), 0.);
        assert_eq!(at(NodeId(1)), 1200.);
        let with_slit = |beam_face: [bool; 2]| {
            let mut w = wall_geometry([false, false]);
            w.slit.beam_face = beam_face;
            wall_extent(&model, &beam, depth, &[w], NodeId(0), |_| true)
        };

        assert!((with_slit([false, false]) - 1200.0).abs() < 1e-9);
        assert!(with_slit([true, false]).abs() < 1e-9);
        assert!((with_slit([false, true]) - 2700.0).abs() < 1e-9);
    }

    #[test]
    fn 柱際スリットのある側は剛域の袖壁張り出しを持たない() {
        let (model, column) = column_with_wall();
        let depth = 300.0;

        let walls = [wall_geometry([false, false])];
        let plain = wall_extent(&model, &column, depth, &walls, column.nodes[0], |_| true);
        assert!((plain - 1850.0).abs() < 1e-9, "{plain}");

        let walls = [wall_geometry([true, false])];
        let slit = wall_extent(&model, &column, depth, &walls, column.nodes[0], |_| true);
        assert!((slit - 0.0).abs() < 1e-9, "{slit}");

        let walls = [wall_geometry([false, true])];
        let other = wall_extent(&model, &column, depth, &walls, column.nodes[0], |_| true);
        assert!((other - 1850.0).abs() < 1e-9, "{other}");
    }
}
