use std::collections::{HashMap, HashSet};

use super::member_response::RcShearFaceGeometry;
use sepika_core::dof::Dof;
use sepika_core::face_distance::girder_column_faces;
use sepika_core::geom::vec3::{dist, local_frame_axes};
use sepika_core::ids::{ElemId, NodeId};
use sepika_core::model::{
    ElementData, FrameSectionUse, LoadCase, MemberLoadKind, Model, Node, Section,
};
use sepika_core::section_shape::SectionShape;
use sepika_element::behavior::LoadedFrameResponse;
use sepika_element::frame::member_load::member_load_direction_in_frame;
use sepika_element::transform::LocalFrame;
use sepika_section::rc_capacity::{
    RcBeamUltimateShearIssue as Issue, RcBeamUltimateShearResponse, RcUltimateShearActions,
};

const AXIS_TOLERANCE: f64 = 32.0 * f64::EPSILON;

struct BeamPart<'a> {
    elem: &'a ElementData,
    frame: &'a LocalFrame,
    ends: [[f64; 3]; 2],
    length_mm: f64,
    axial_components: [bool; 3],
}

impl BeamPart<'_> {
    fn coincident_node<'a>(&self, model: &'a Model, side: usize) -> Option<&'a Node> {
        model
            .node(self.elem.nodes[side])
            .filter(|node| node.coord == self.ends[side] && !has_end_eccentricity(self.elem, side))
    }
}

fn isolated_end_nodes<'a>(
    model: &'a Model,
    geometry: &RcShearFaceGeometry,
    elem: &ElementData,
) -> Option<[&'a Node; 2]> {
    let [i, j] = elem.nodes.as_slice() else {
        return None;
    };
    let nodes = [model.node(*i)?, model.node(*j)?];
    (nodes.iter().all(|node| {
        !geometry.other_connections.contains(&node.id)
            && !geometry.diaphragm_nodes.contains(&node.id)
            && geometry
                .frame
                .elements_at(model, node.id)
                .all(|other| other.id == elem.id)
    }) && !has_end_eccentricity(elem, 0)
        && !has_end_eccentricity(elem, 1))
    .then_some(nodes)
}

pub(super) struct BeamShearStep {
    nodal: HashMap<NodeId, [bool; 3]>,
    member: HashMap<ElemId, Vec<MemberForceLocation>>,
    tolerance_n: f64,
}

struct MemberForceLocation {
    point_mm: Option<f64>,
    direction: [f64; 3],
}

impl BeamShearStep {
    pub(super) fn new(case: &LoadCase, force_scale: f64) -> Self {
        let mut nodal = HashMap::new();
        for load in &case.nodal {
            mark_components(nodal.entry(load.node).or_default(), &load.values[..3]);
        }
        let mut member = HashMap::<_, Vec<_>>::new();
        for load in &case.member {
            let point_mm = match load.kind {
                MemberLoadKind::Point { p, a } if p != 0.0 => Some(a),
                MemberLoadKind::Distributed { w1, w2, .. } if w1 != 0.0 || w2 != 0.0 => None,
                _ => continue,
            };
            member
                .entry(load.elem)
                .or_default()
                .push(MemberForceLocation {
                    point_mm,
                    direction: load.dir,
                });
        }
        Self {
            nodal,
            member,
            tolerance_n: axial_residual_tolerance_n(force_scale),
        }
    }

    fn member_loads(&self, elem: ElemId) -> &[MemberForceLocation] {
        self.member.get(&elem).map_or(&[], Vec::as_slice)
    }

    fn has_member_component(&self, elem: ElemId, frame: &LocalFrame, axis: usize) -> bool {
        self.member_loads(elem)
            .iter()
            .any(|load| member_load_direction_in_frame(load.direction, frame)[axis] != 0.0)
    }

    fn has_zero_axial_force(&self, elem: ElemId, frame: &LocalFrame, nodes: [&Node; 2]) -> bool {
        let axial = frame.rot[0];
        !self.has_member_component(elem, frame, 0)
            && nodes.into_iter().any(|node| {
                axial_direction_free(node, axial)
                    && !has_axis_component(self.nodal.get(&node.id), axial)
            })
    }

    fn verify_zero_axial_loads(&self, model: &Model, part: &BeamPart<'_>) -> Result<(), Issue> {
        let mut at_node = [[false; 3]; 2];
        let axis_aligned = part.axial_components.iter().filter(|&&v| v).count() == 1;
        for load in self.member_loads(part.elem.id) {
            let axial = member_load_direction_in_frame(load.direction, part.frame)[0];
            let side = [0.0, part.length_mm]
                .into_iter()
                .position(|end| load.point_mm == Some(end))
                .filter(|&side| part.coincident_node(model, side).is_some());
            if let Some(side) = side {
                // 斜め材の節点に一部並進拘束があると、直交荷重の一部だけが反力に流れ得る。
                if !axis_aligned || axial != 0.0 {
                    mark_components(&mut at_node[side], &load.direction);
                }
            } else if axial != 0.0 {
                return Err(Issue::Equilibrium);
            }
        }
        for (side, marked) in at_node.into_iter().enumerate() {
            let nodal = self
                .nodal
                .get(&part.elem.nodes[side])
                .copied()
                .unwrap_or_default();
            let components = std::array::from_fn(|i| nodal[i] || marked[i]);
            if has_unrestrained_axial_load(
                components,
                part.axial_components,
                part.coincident_node(model, side),
            ) {
                return Err(Issue::Equilibrium);
            }
        }
        Ok(())
    }

    fn confirm_zero_components(
        &self,
        model: &Model,
        geometry: &RcShearFaceGeometry,
        part: &BeamPart<'_>,
        axes: [[f64; 3]; 3],
        torsion_nmm: f64,
        actions: &mut RcUltimateShearActions,
    ) -> Result<(), Issue> {
        let axial_needed = actions.axial_range_n != [0.0; 2];
        let weak_needed = actions.max_mq[1] != (0.0, 0.0);
        if !(axial_needed || weak_needed) || !self.tolerance_n.is_finite() {
            return Ok(());
        }
        let Some(nodes) = isolated_end_nodes(model, geometry, part.elem) else {
            return Ok(());
        };
        let [ex, ey, ez] = axes;
        if axial_needed && self.has_zero_axial_force(part.elem.id, part.frame, nodes) {
            if !actions
                .axial_range_n
                .iter()
                .all(|n| n.abs() <= self.tolerance_n)
            {
                return Err(Issue::Equilibrium);
            }
            actions.axial_range_n = [0.0; 2];
        }
        let fixed = |node: &Node, dofs: [Dof; 3], axis: [f64; 3]| {
            dofs.into_iter()
                .zip(axis)
                .all(|(dof, component)| component == 0.0 || node.restraint.is_fixed(dof))
        };
        // 弱軸とねじりを完全拘束した節点では、拘束方向の節点荷重は直接反力となる。
        if weak_needed
            && !self.has_member_component(part.elem.id, part.frame, 2)
            && nodes.iter().all(|node| {
                fixed(node, TRANSLATION, ez)
                    && fixed(node, ROTATION, ey)
                    && fixed(node, ROTATION, ex)
            })
        {
            let (m, q) = actions.max_mq[1];
            let length_mm = part.length_mm;
            if !(q <= self.tolerance_n && m.max(torsion_nmm) / length_mm <= self.tolerance_n) {
                return Err(Issue::Equilibrium);
            }
            actions.max_mq[1] = (0.0, 0.0);
        }
        Ok(())
    }
}

pub(super) fn zero_axial_shear_beams(
    model: &Model,
    gravity: &LoadCase,
    reference: &LoadCase,
) -> HashSet<ElemId> {
    let geometry = RcShearFaceGeometry::new(model);
    let loads = [gravity, reference].map(|case| BeamShearStep::new(case, 1.0));
    model
        .elements
        .iter()
        .filter_map(|elem| {
            beam_section(model, elem)?;
            let nodes = isolated_end_nodes(model, &geometry, elem)?;
            let [i, j] = model.primary_frame_axis_end_positions(elem).ok()??;
            let frame = LocalFrame::from_nodes(i, j, elem.local_axis.ref_vector).ok()?;
            loads
                .iter()
                .all(|case| case.has_zero_axial_force(elem.id, &frame, nodes))
                .then_some(elem.id)
        })
        .collect()
}

pub(super) fn axial_residual_tolerance_n(force_scale: f64) -> f64 {
    crate::common::newton::STATIC_NEWTON.tol * force_scale
}

pub(super) fn zero_axial_residual_issue(
    response: Option<&LoadedFrameResponse>,
    tolerance_n: f64,
) -> Option<String> {
    let Some(response) = response else {
        return Some("軸力ゼロを確認したRC梁の断面力がありません".into());
    };
    let axial_at_ends = match response.section.inward_end_forces().axial {
        Ok(axial) => axial,
        Err(reason) => return Some(reason),
    };
    let axial_at_faces = [
        response.flex_face_force_local[0],
        response.flex_face_force_local[6],
    ];
    (!tolerance_n.is_finite()
        || !axial_at_ends
            .into_iter()
            .chain(axial_at_faces)
            .all(|n| n.abs() <= tolerance_n))
    .then(|| "軸力ゼロを確認したRC梁の軸力残差が釣合いの許容差を超えています".into())
}

const TRANSLATION: [Dof; 3] = [Dof::Ux, Dof::Uy, Dof::Uz];
const ROTATION: [Dof; 3] = [Dof::Rx, Dof::Ry, Dof::Rz];

fn has_unrestrained_axial_load(marked: [bool; 3], axial: [bool; 3], node: Option<&Node>) -> bool {
    marked
        .into_iter()
        .zip(axial)
        .zip(TRANSLATION)
        .any(|((applied, along_axis), dof)| {
            applied && along_axis && node.is_none_or(|node| !node.restraint.is_fixed(dof))
        })
}

fn axial_direction_free(node: &Node, axis: [f64; 3]) -> bool {
    TRANSLATION.into_iter().zip(axis).all(|(dof, component)| {
        component == 0.0
            || (!node.restraint.is_fixed(dof)
                && node
                    .support_spring
                    .is_none_or(|spring| spring[dof as usize] == 0.0))
    })
}

fn has_end_eccentricity(elem: &ElementData, side: usize) -> bool {
    elem.end_offsets_mm[side] != [0.0; 3]
        || [
            elem.rigid_zone.panel_offset_i,
            elem.rigid_zone.panel_offset_j,
        ][side]
            != 0.0
}

fn mark_components(marked: &mut [bool; 3], components: &[f64]) {
    for (marked, component) in marked.iter_mut().zip(components) {
        *marked |= *component != 0.0;
    }
}

fn has_axis_component(marked: Option<&[bool; 3]>, axis: [f64; 3]) -> bool {
    // 内積の相殺でゼロとみなさず、重ならない全体成分だけで作用なしを確認する。
    marked.is_some_and(|marked| {
        marked
            .iter()
            .zip(axis)
            .any(|(nonzero, projection)| *nonzero && projection != 0.0)
    })
}

pub(super) fn beam_section<'a>(model: &'a Model, elem: &ElementData) -> Option<&'a Section> {
    let section = model.element_section(elem)?;
    (elem.kind.is_primary_frame_support()
        && section.frame_use == Some(FrameSectionUse::Girder)
        && matches!(section.shape, Some(SectionShape::RcBeamRect { .. })))
    .then_some(section)
}

pub(super) fn beam_actions(
    model: &Model,
    id: ElemId,
    responses: &[Option<LoadedFrameResponse>],
    geometry: &mut Option<RcShearFaceGeometry>,
    applied: Option<&BeamShearStep>,
) -> RcBeamUltimateShearResponse {
    let geometry = geometry.get_or_insert_with(|| RcShearFaceGeometry::new(model));
    let elem = model.element(id).ok_or(Issue::Geometry)?;
    beam_section(model, elem).ok_or(Issue::Section)?;
    let [i, j] = model
        .primary_frame_axis_end_positions(elem)
        .map_err(|_| Issue::Geometry)?
        .ok_or(Issue::Geometry)?;
    let axes = local_frame_axes(i, j, elem.local_axis.ref_vector).map_err(|_| Issue::LocalAxis)?;
    let response = responses
        .get(id.index())
        .and_then(Option::as_ref)
        .ok_or(Issue::MissingResponse)?;
    let response_axes = response.section.frame().rot;
    if axes
        .iter()
        .zip(response_axes)
        .any(|(&a, b)| dist(a, b) > AXIS_TOLERANCE)
    {
        return Err(Issue::LocalAxis);
    }
    let length_mm = dist(i, j);
    let [lo, hi] = outer_faces(model, geometry, elem, [i, j], length_mm)?;
    if !(0.0 <= lo && lo < hi && hi <= length_mm) {
        return Err(Issue::FacePosition);
    }
    let ranges = response
        .section
        .section_force_ranges_mm([lo, hi], length_mm)
        .map_err(|_| Issue::Recovery)?;
    let max_abs = |k: usize| ranges[k][0].abs().max(ranges[k][1].abs());
    let mut actions = RcUltimateShearActions {
        axial_range_n: [-ranges[0][1], -ranges[0][0]],
        max_mq: [(max_abs(5), max_abs(1)), (max_abs(4), max_abs(2))],
    };
    if !actions.axial_range_n.into_iter().all(f64::is_finite) {
        return Err(Issue::Recovery);
    }
    if let Some(applied) = applied {
        let part = BeamPart {
            elem,
            frame: response.section.frame(),
            ends: [i, j],
            length_mm,
            axial_components: std::array::from_fn(|i| {
                axes[0][i] != 0.0 || response_axes[0][i] != 0.0
            }),
        };
        if actions.axial_range_n == [0.0; 2] {
            applied.verify_zero_axial_loads(model, &part)?;
        }
        if axes == response_axes {
            applied.confirm_zero_components(
                model,
                geometry,
                &part,
                axes,
                max_abs(3),
                &mut actions,
            )?;
        }
    }
    Ok(actions)
}

fn outer_faces(
    model: &Model,
    geometry: &RcShearFaceGeometry,
    elem: &ElementData,
    points: [[f64; 3]; 2],
    length_mm: f64,
) -> Result<[f64; 2], Issue> {
    let faces = girder_column_faces(model, elem, &geometry.frame).ok_or(Issue::FacePosition)?;
    let resolve = |side: usize| {
        let node = elem.nodes[side];
        if geometry.other_connections.contains(&node) {
            return Err(Issue::FacePosition);
        }
        let mut other = geometry
            .frame
            .elements_at(model, node)
            .filter(|o| o.id != elem.id)
            .peekable();
        if other.peek().is_none() {
            let prepared = [elem.rigid_zone.face_i, elem.rigid_zone.face_j][side];
            let panel = [
                elem.rigid_zone.panel_offset_i,
                elem.rigid_zone.panel_offset_j,
            ][side];
            return (prepared == Some(0.0)
                && model
                    .node(node)
                    .is_some_and(|node| node.coord == points[side])
                && panel == 0.0)
                .then_some(if side == 0 { 0.0 } else { length_mm })
                .ok_or(Issue::FacePosition);
        }
        if other.any(|o| {
            model.element_section(o).is_none_or(|s| {
                !matches!(
                    s.frame_use,
                    Some(FrameSectionUse::Column | FrameSectionUse::Girder)
                )
            })
        }) {
            return Err(Issue::FacePosition);
        }
        let face = faces[side].as_ref().map_err(|_| Issue::FacePosition)?;
        Ok(face.position_mm)
    };
    Ok([resolve(0)?, resolve(1)?])
}
