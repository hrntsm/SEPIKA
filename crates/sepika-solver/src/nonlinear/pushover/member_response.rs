//! 終局（最終確定ステップ）時の部材別応答の算定。
//!
//! - [`compute_member_response`] — 部材端内力を局所座標へ射影し、強軸・弱軸の
//!   設計用曲げ・せん断と軸圧縮力、部材変形角 Rp を [`PushoverMemberResponse`]
//!   として求める
//! - [`record_member_step`] — ヒンジ詳細図用に 1 確定ステップ分の部材端応答
//!   （軸力・剛域フェイスの局所曲げ・弦からの材端回転）を全部材について記録する

use super::geom::{
    axial_compression, axial_force_signed, dot3, member_local_frame, recording_face_force,
    recording_force,
};
use super::types::{
    DistinctFaceForces, MemberStepState, PushoverMemberResponse, RcColumnConfirmedActions,
    RcColumnForceIssue, RcColumnResponseDirections,
};
use crate::common::member_recording::MemberAxis;
use sepika_core::adjacency::NodeAdjacency;
use sepika_core::dof::DofMap;
use sepika_core::geom::vec3::{cross, dist, norm, sub, unit};
use sepika_core::ids::{ElemId, NodeId};
use sepika_core::model::{
    Constraint, ElementData, FrameSectionUse, LoadCase, Model, SupportMemberId,
};
use sepika_core::section_shape::SectionShape;
use sepika_element::behavior::{Ctx, ElementBehavior, LoadedFrameResponse, LocalVec};
use sepika_element::frame::member_load::{
    FrameForceProfile, InnerSectionForceError, LoadedFrameSection,
};
use sepika_section::rc_capacity::RcUltimateShearActions;
use std::collections::HashSet;

fn member_rp_angle(axis: &MemberAxis, [di, dj]: [[f64; 6]; 2]) -> f64 {
    if axis.length_mm <= 0.0 {
        return 0.0;
    }
    let transverse = if sepika_core::geom::is_vertical_axis(axis.ends[0], axis.ends[1]) {
        (dj[0] - di[0]).hypot(dj[1] - di[1])
    } else {
        (dj[2] - di[2]).abs()
    };
    transverse / axis.length_mm
}

/// 部材が伝達する加力方向の水平力 [N] を材端力から求める。
pub(crate) fn horizontal_force_in_dir(f: &LocalVec, n_nodes: usize, dir_idx: usize) -> f64 {
    let n = n_nodes.min(f.data.len() / 6);
    if n < 2 {
        return 0.0;
    }
    let half = n / 2;
    let sum = |range: std::ops::Range<usize>| -> f64 {
        range.map(|k| f.data[k * 6 + dir_idx]).sum::<f64>()
    };
    sum(0..half).abs().max(sum(half..n).abs())
}

/// ヒンジ詳細図用: 1 確定ステップ分の部材端応答（[`MemberStepState`]）を全部材に
/// ついて算定する（`model.elements` と同じ並び。2 節点の線材以外はゼロ埋め）。
/// f32 変換後に非有限となる成分は、部材・成分・理由を含むエラーを返す。
pub(crate) fn record_member_step(
    model: &Model,
    dofmap: &DofMap,
    behaviors: &[Box<dyn ElementBehavior>],
    total_disp: &[f64],
    responses: &[Option<LoadedFrameResponse>],
) -> Result<Vec<MemberStepState>, String> {
    let ctx = Ctx { model };
    model
        .elements
        .iter()
        .zip(behaviors)
        .zip(responses)
        .map(|((elem, b), response)| {
            if elem.nodes.len() != 2 {
                return Ok(MemberStepState::default());
            }
            let axis = MemberAxis::resolve(model, elem)?;
            let length = axis.length_mm;
            if length <= 0.0 {
                return Ok(MemberStepState::default());
            }
            let frame = member_local_frame(elem, axis.ends[0], axis.ends[1])
                .map_err(|reason| format!("部材 ID {} の局所座標: {reason}", elem.id.0))?;
            let ex = frame.rot[0];
            let ey = frame.rot[1];
            let ez = frame.rot[2];

            let f = recording_force(b.as_ref(), response.as_ref(), &ctx);
            let face_force = recording_face_force(model, elem, &f.data, response.as_ref());
            let (mut n_ends, my_i, mz_i, my_j, mz_j) = match face_force {
                Some(fl) => ([fl[0], -fl[6]], fl[4], fl[5], fl[10], fl[11]),
                None => {
                    let m_i = [f.data[3], f.data[4], f.data[5]];
                    let m_j = [f.data[9], f.data[10], f.data[11]];
                    let f_i = [f.data[0], f.data[1], f.data[2]];
                    let f_j = [f.data[6], f.data[7], f.data[8]];
                    (
                        axial_force_signed(f_i, f_j, ex),
                        dot3(m_i, ey),
                        dot3(m_i, ez),
                        dot3(m_j, ey),
                        dot3(m_j, ez),
                    )
                }
            };

            let [di, dj] = axis.displacements(elem, dofmap, total_disp);
            let (ry_i, rz_i, ry_j, rz_j) =
                crate::common::member_recording::end_rotations(&frame, length, di, dj);
            let end_spring = b.end_spring_rotations();
            let record = |value, component| {
                finite_history_value(value).map_err(|reason| {
                    format!("部材 {:?} の {component}={value:e}: {reason}", elem.id)
                })
            };

            let mut distinct_faces = [None; 2];
            if let Some(response) = response {
                let section = &response.section;
                for end in 0..2 {
                    let [n, my, _] = section.bending_face_nm(end, true)?;
                    n_ends[end] = -n;
                    if section.has_distinct_bending_faces(end) {
                        let [weak_n, _, mz] = section.bending_face_nm(end, false)?;
                        // 切断面の曲げを既存の局所材端力の符号にそろえる。
                        let sign = if end == 0 { -1. } else { 1. };
                        distinct_faces[end] = Some(DistinctFaceForces {
                            weak_axial_n: record(-weak_n, "weak_axial_n")?,
                            my_at_strong_nmm: record(sign * my, "my_at_strong_nmm")?,
                            mz_at_weak_nmm: record(sign * mz, "mz_at_weak_nmm")?,
                        });
                    }
                }
            } else if let Some(fl) = face_force {
                use sepika_element::frame::rigid_arm::{resolved_arms_mm, to_flex_force_by_axis};
                let [strong, weak] = resolved_arms_mm(&model.analysis_rigid_zone(elem), length);
                if strong != weak {
                    let delta = [weak[0] - strong[0], weak[1] - strong[1]];
                    let other = to_flex_force_by_axis(&fl, [delta, delta.map(|x| -x)]);
                    for end in 0..2 {
                        if delta[end] != 0. {
                            distinct_faces[end] = Some(DistinctFaceForces {
                                weak_axial_n: record(n_ends[end], "weak_axial_n")?,
                                my_at_strong_nmm: record(other[6 * end + 4], "my_at_strong_nmm")?,
                                mz_at_weak_nmm: record(other[6 * end + 5], "mz_at_weak_nmm")?,
                            });
                        }
                    }
                }
            }
            Ok(MemberStepState {
                rc_beam_ends: match model.element_section(elem).and_then(|s| s.shape.as_ref()) {
                    Some(SectionShape::RcBeamRect { b: width, d, .. }) => {
                        b.rc_beam_end_states(*width, *d)
                    }
                    _ => Default::default(),
                },
                distinct_faces,
                n_ends: [record(n_ends[0], "n_i")?, record(n_ends[1], "n_j")?],
                my_i: record(my_i, "my_i")?,
                mz_i: record(mz_i, "mz_i")?,
                my_j: record(my_j, "my_j")?,
                mz_j: record(mz_j, "mz_j")?,
                ry_i: record(ry_i, "ry_i")?,
                rz_i: record(rz_i, "rz_i")?,
                ry_j: record(ry_j, "ry_j")?,
                rz_j: record(rz_j, "rz_j")?,
                spring_rz_i: record(end_spring.map_or(0.0, |g| g[0]), "spring_rz_i")?,
                spring_rz_j: record(end_spring.map_or(0.0, |g| g[1]), "spring_rz_j")?,
                ..Default::default()
            })
        })
        .collect()
}

type MemberResponses = (
    Vec<PushoverMemberResponse>,
    Vec<(ElemId, FrameForceProfile)>,
);

fn finite_history_value(value: f64) -> Result<f32, &'static str> {
    let recorded = value as f32;
    if recorded.is_finite() {
        Ok(recorded)
    } else if value.is_finite() {
        Err("f32 変換で有限範囲を超えました")
    } else {
        Err("記録元が非有限値です")
    }
}

/// 同一確定ステップの部材別応答と作用荷重から、部材応答を記録する。
pub(crate) fn compute_member_response(
    model: &Model,
    dofmap: &DofMap,
    behaviors: &[Box<dyn ElementBehavior>],
    total_disp: &[f64],
    dir: crate::statics::analysis::SeismicDir,
    responses: &[Option<LoadedFrameResponse>],
    (case, force_scale, gravity_absent): (&LoadCase, f64, bool),
) -> Result<MemberResponses, String> {
    let dir_idx = dir.horizontal_index();
    let ctx = Ctx { model };
    let mut out = Vec::with_capacity(model.elements.len());
    let mut column_force_profiles = Vec::new();
    let mut shear_face_geometry = None;
    let applied = model
        .elements
        .iter()
        .any(|elem| super::rc_beam_shear::beam_section(model, elem).is_some())
        .then(|| super::rc_beam_shear::BeamShearStep::new(case, force_scale));
    for ((elem, b), response) in model.elements.iter().zip(behaviors).zip(responses) {
        if elem.nodes.len() != 2 {
            continue;
        }
        let (Some(pi), Some(pj)) = (
            model.nodes.get(elem.nodes[0].index()),
            model.nodes.get(elem.nodes[1].index()),
        ) else {
            continue;
        };
        let axis = MemberAxis::resolve(model, elem)?;
        let frame = member_local_frame(elem, axis.ends[0], axis.ends[1])
            .map_err(|reason| format!("部材 ID {} の局所座標: {reason}", elem.id.0))?;
        let ex = frame.rot[0];
        let ey = frame.rot[1];
        let ez = frame.rot[2];

        let f = recording_force(b.as_ref(), response.as_ref(), &ctx);
        let f_i = [f.data[0], f.data[1], f.data[2]];
        let f_j = [f.data[6], f.data[7], f.data[8]];

        let face_force = recording_face_force(model, elem, &f.data, response.as_ref());
        let (m_strong, m_weak) = match face_force {
            Some(fl) => (fl[5].abs().max(fl[11].abs()), fl[4].abs().max(fl[10].abs())),
            None => {
                let m_i = [f.data[3], f.data[4], f.data[5]];
                let m_j = [f.data[9], f.data[10], f.data[11]];
                (
                    dot3(m_i, ez).abs().max(dot3(m_j, ez).abs()),
                    dot3(m_i, ey).abs().max(dot3(m_j, ey).abs()),
                )
            }
        };
        let shear_strong = dot3(f_i, ey).abs().max(dot3(f_j, ey).abs());
        let shear_weak = dot3(f_i, ez).abs().max(dot3(f_j, ez).abs());
        let axial = axial_compression(f_i, f_j, ex);
        let rc_beam_ultimate_shear = super::rc_beam_shear::beam_section(model, elem).map(|_| {
            super::rc_beam_shear::beam_actions(
                model,
                elem.id,
                responses,
                &mut shear_face_geometry,
                applied.as_ref(),
            )
        });
        let rc_ultimate_shear = if rc_beam_ultimate_shear.is_none() {
            response.as_ref().and_then(|response| {
                rc_column_ultimate_shear_actions(
                    model,
                    elem,
                    [pi.coord, pj.coord],
                    &response.section,
                    &mut shear_face_geometry,
                )
            })
        } else {
            None
        };
        let rc_column_section = response
            .as_ref()
            .filter(|_| is_rc_design_column(model, elem))
            .map(|response| &response.section);
        let rc_column_table_compression_n =
            rc_column_section.and_then(LoadedFrameSection::max_nodal_end_compression_n);
        let rc_column_table_shear_n =
            rc_column_section.map(LoadedFrameSection::constant_section_shear_n);
        let mut rc_column_force_issue = None;
        let rc_column_actions = rc_column_section.and_then(|section| {
            let faces = match rc_column_certified_shear_faces(
                model,
                elem,
                [pi.coord, pj.coord],
                &mut shear_face_geometry,
            ) {
                Ok(faces) => faces?,
                Err(issue) => {
                    rc_column_force_issue = Some(issue);
                    return None;
                }
            };
            let recovery = section.inner_section_force_profile_and_ranges_mm(
                faces.positions_mm,
                faces.length_mm,
                faces.geometry_scale_mm,
                faces.confirmed_axis_ends,
            );
            if matches!(
                recovery,
                Err(InnerSectionForceError::PointLoadSideUnconfirmed)
            ) {
                rc_column_force_issue = Some(RcColumnForceIssue::PointLoadSideUnconfirmed);
            }
            let (profile, ranges) = recovery.ok()?;
            column_force_profiles.push((elem.id, profile));
            let max_abs = |component: usize| {
                let [lo, hi] = ranges[component];
                lo.abs().max(hi.abs())
            };
            let max_shear_n = [max_abs(1), max_abs(2)];
            let max_moment_nmm = [max_abs(5), max_abs(4)];
            let max_torsion_nmm = max_abs(3);
            Some(RcColumnConfirmedActions {
                face_positions_mm: faces.positions_mm,
                axial_range_n: [-ranges[0][1], -ranges[0][0]],
                path_min_axial_n: Some(-ranges[0][1]),
                path_max_axial_n: Some(-ranges[0][0]),
                max_shear_n,
                max_moment_nmm,
                max_torsion_nmm,
                path_directions: Some(RcColumnResponseDirections::from_step(
                    max_shear_n,
                    max_moment_nmm,
                    max_torsion_nmm,
                )),
                gravity_absent,
            })
        });
        let rp = member_rp_angle(&axis, axis.displacements(elem, dofmap, total_disp));
        let horizontal_force = horizontal_force_in_dir(&f, elem.nodes.len(), dir_idx);

        let member_section_forces = response.as_ref().and_then(|response| {
            if !model.has_member_end_sections(elem) {
                return None;
            }
            let section = &response.section;
            let length_mm = section.length_mm();
            let adjacency = &shear_face_geometry
                .get_or_insert_with(|| RcShearFaceGeometry::new(model))
                .frame;
            let [i, mid, j] = sepika_core::face_distance::rc_member_check_positions_mm(
                model, elem, adjacency, length_mm,
            )?;
            Some([
                section.at_girder_check_end_mm(i, length_mm, true).ok()?,
                section.at_continuous_section_mm(mid, length_mm).ok()?,
                section.at_girder_check_end_mm(j, length_mm, false).ok()?,
            ])
        });
        out.push(PushoverMemberResponse {
            member_section_forces,
            elem: elem.id,
            m_strong,
            m_weak,
            shear_strong,
            shear_weak,
            axial,
            rp,
            horizontal_force,
            wall_shear_signed: None,
            rc_ultimate_shear,
            rc_beam_ultimate_shear,
            rc_column_actions,
            rc_column_table_compression_n,
            rc_column_table_shear_n,
            rc_column_force_issue,
        });
    }
    Ok((out, column_force_profiles))
}

fn is_rc_design_column(model: &Model, elem: &ElementData) -> bool {
    elem.kind.is_primary_frame_support()
        && model.element_section(elem).is_some_and(|section| {
            section.frame_use == Some(FrameSectionUse::Column)
                && matches!(
                    section.shape,
                    Some(SectionShape::RcColumnRect { .. } | SectionShape::RcColumnCircle { .. })
                )
        })
}

fn rc_column_ultimate_shear_actions(
    model: &Model,
    elem: &ElementData,
    node_ends: [[f64; 3]; 2],
    response: &LoadedFrameSection,
    geometry: &mut Option<RcShearFaceGeometry>,
) -> Option<RcUltimateShearActions> {
    let section = model.element_section(elem)?;
    if !response.is_unloaded() || !matches!(section.shape, Some(SectionShape::RcColumnRect { .. }))
    {
        return None;
    }
    let (length_mm, positions_mm) =
        rc_column_ultimate_shear_faces(model, elem, node_ends, geometry)?;
    rc_ultimate_section_actions(response, length_mm, positions_mm)
}

struct RcColumnShearFaces {
    length_mm: f64,
    positions_mm: [f64; 2],
    geometry_scale_mm: [f64; 2],
    confirmed_axis_ends: [bool; 2],
}

fn rc_column_certified_shear_faces(
    model: &Model,
    elem: &ElementData,
    node_ends: [[f64; 3]; 2],
    geometry: &mut Option<RcShearFaceGeometry>,
) -> Result<Option<RcColumnShearFaces>, RcColumnForceIssue> {
    let geometry = geometry.get_or_insert_with(|| RcShearFaceGeometry::new(model));
    if !geometry.column_connections_known(elem) {
        return Ok(None);
    }
    let Some(certified) =
        sepika_core::face_distance::rc_column_girder_faces(model, elem, &geometry.frame)
    else {
        return Ok(None);
    };
    if !certified.has_positive_span || certified.ends.iter().flatten().any(Result::is_err) {
        return Err(RcColumnForceIssue::GirderFaceUnconfirmed);
    }
    let ends = model
        .primary_frame_axis_ends(elem)
        .map_err(|_| RcColumnForceIssue::GirderFaceUnconfirmed)?
        .unwrap_or(node_ends);
    let length_mm = dist(ends[0], ends[1]);
    let Some(axis) = unit(sub(ends[1], ends[0])) else {
        return Ok(None);
    };
    let column_scale_mm = node_ends
        .into_iter()
        .chain(ends)
        .chain(elem.end_offsets_mm)
        .flatten()
        .map(f64::abs)
        .fold(length_mm, f64::max);
    let mut faces = RcColumnShearFaces {
        length_mm,
        positions_mm: [0.0, length_mm],
        geometry_scale_mm: [column_scale_mm; 2],
        confirmed_axis_ends: [false; 2],
    };
    for (side, face) in certified.ends.into_iter().enumerate() {
        let inward = if side == 0 { axis } else { axis.map(|v| -v) };
        let node = elem.nodes[side];
        let mut continued = false;
        for other in geometry
            .frame
            .elements_at(model, node)
            .filter(|other| other.id != elem.id)
        {
            let Some(section) = model.element_section(other) else {
                return Ok(None);
            };
            let placement = model
                .calculation_beam_placement(SupportMemberId::Primary(other.id))
                .map_err(|_| RcColumnForceIssue::GirderFaceUnconfirmed)?;
            match section.frame_use {
                Some(FrameSectionUse::Column) => {
                    let Some(end) = other.nodes.iter().position(|&id| id == node) else {
                        return Ok(None);
                    };
                    if continued
                        || other.end_offsets_mm[end] != elem.end_offsets_mm[side]
                        || !column_continues_at_contact(
                            placement.actual_ends,
                            end,
                            ends[side],
                            inward,
                        )
                    {
                        return Ok(None);
                    }
                    continued = true;
                }
                Some(FrameSectionUse::Girder) if face.is_some() => {
                    let Some(SectionShape::RcBeamRect { b, d, .. }) = section.shape.as_ref() else {
                        return Ok(None);
                    };
                    faces.geometry_scale_mm[side] = placement
                        .reference_ends
                        .into_iter()
                        .chain(placement.actual_ends)
                        .chain(placement.end_offsets_mm)
                        .flatten()
                        .map(f64::abs)
                        .fold(faces.geometry_scale_mm[side].max(*b).max(*d), f64::max);
                }
                _ => return Ok(None),
            }
        }
        if let Some(face) = face {
            let face = face.map_err(|_| RcColumnForceIssue::GirderFaceUnconfirmed)?;
            if face.length_mm != faces.length_mm {
                return Err(RcColumnForceIssue::GirderFaceUnconfirmed);
            }
            faces.positions_mm[side] = face.position_mm;
        } else {
            let prepared = [elem.rigid_zone.face_i, elem.rigid_zone.face_j][side];
            let panel_offset_mm = [
                elem.rigid_zone.panel_offset_i,
                elem.rigid_zone.panel_offset_j,
            ][side];
            if panel_offset_mm != 0.0
                || !(continued
                    || prepared == Some(0.0)
                        && elem.end_offsets_mm[side] == [0.0; 3]
                        && ends[side] == node_ends[side])
            {
                return Ok(None);
            }
            faces.confirmed_axis_ends[side] = true;
        }
    }
    Ok(Some(faces))
}

fn rc_column_ultimate_shear_faces(
    model: &Model,
    elem: &ElementData,
    node_ends: [[f64; 3]; 2],
    geometry: &mut Option<RcShearFaceGeometry>,
) -> Option<(f64, [f64; 2])> {
    if !is_rc_design_column(model, elem) {
        return None;
    }
    let geometry = geometry.get_or_insert_with(|| RcShearFaceGeometry::new(model));
    let ends = model
        .primary_frame_axis_ends(elem)
        .ok()?
        .unwrap_or(node_ends);
    let length_mm = dist(ends[0], ends[1]);
    let position = |end: usize| {
        let node = elem.nodes[end];
        if !geometry.column_connections_known(elem) {
            return None;
        }
        let others = geometry
            .frame
            .elements_at(model, node)
            .filter(|other| other.id != elem.id);
        let mut others = others.peekable();
        if others.peek().is_none() {
            let prepared = [elem.rigid_zone.face_i, elem.rigid_zone.face_j][end];
            let panel = [
                elem.rigid_zone.panel_offset_i,
                elem.rigid_zone.panel_offset_j,
            ][end];
            return (prepared == Some(0.0) && ends[end] == node_ends[end] && panel == 0.0)
                .then_some(if end == 0 { 0.0 } else { length_mm });
        }
        let inward = unit(sub(ends[1 - end], ends[end]))?;
        let distance = column_beam_face_distance(model, others, node, ends[end], inward)?;
        Some(if end == 0 {
            distance
        } else {
            length_mm - distance
        })
    };
    Some((length_mm, [position(0)?, position(1)?]))
}

pub(super) struct RcShearFaceGeometry {
    pub(super) frame: NodeAdjacency,
    pub(super) other_connections: HashSet<NodeId>,
    pub(super) diaphragm_nodes: HashSet<NodeId>,
    unresolved: HashSet<NodeId>,
    wall_nodes: std::collections::HashMap<NodeId, Vec<ElemId>>,
    sides: sepika_core::model::WallSideColumnIndex,
}

impl RcShearFaceGeometry {
    fn column_connections_known(&self, elem: &ElementData) -> bool {
        elem.nodes.iter().all(|node| {
            !self.unresolved.contains(node)
                && self.wall_nodes.get(node).is_none_or(|walls| {
                    self.sides.replacement_bindings(elem.id).is_ok_and(|sides| {
                        walls
                            .iter()
                            .all(|wall| sides.iter().any(|side| side.wall == *wall))
                    })
                })
        })
    }

    pub(super) fn new(model: &Model) -> Self {
        use sepika_core::model::ElementKind;
        let mut unresolved = HashSet::new();
        let mut wall_nodes = std::collections::HashMap::<_, Vec<_>>::new();
        for elem in &model.elements {
            match elem.kind {
                ElementKind::Beam => (),
                // 軸材の節点力は柱端力に反映済み。パネルの第2節点以降は方向の参照先。
                ElementKind::Brace if elem.nodes.len() == 2 => (),
                ElementKind::PanelZone => unresolved.extend(elem.nodes.first().copied()),
                ElementKind::Wall => {
                    for &node in &elem.nodes {
                        wall_nodes.entry(node).or_default().push(elem.id);
                    }
                }
                _ => unresolved.extend(elem.nodes.iter().copied()),
            }
        }
        for plate in &model.wall_plates {
            if let Some(nodes) = plate.boundary_nodes(model) {
                if !model.elements.iter().any(|e| {
                    e.kind == ElementKind::Wall && nodes.iter().all(|n| e.nodes.contains(n))
                }) {
                    unresolved.extend(nodes);
                }
            }
        }
        let mut other_connections: HashSet<_> = model
            .elements
            .iter()
            .filter(|elem| !elem.kind.is_primary_frame_support())
            .flat_map(|elem| elem.nodes.iter().copied())
            .chain(
                model
                    .wall_plates
                    .iter()
                    .filter_map(|plate| plate.boundary_nodes(model))
                    .flatten(),
            )
            .collect();
        let mut diaphragm_nodes = HashSet::new();
        for constraint in &model.constraints {
            match constraint {
                Constraint::RigidLink { master, slaves, .. } => {
                    other_connections.insert(*master);
                    other_connections.extend(slaves);
                    unresolved.insert(*master);
                    unresolved.extend(slaves);
                }
                Constraint::Mpc { master, terms } => {
                    other_connections.insert(*master);
                    other_connections.extend(terms.iter().map(|&(node, _, _)| node));
                    unresolved.insert(*master);
                    unresolved.extend(terms.iter().map(|&(node, _, _)| node));
                }
                Constraint::RigidDiaphragm { master, slaves, .. } => {
                    diaphragm_nodes.insert(*master);
                    diaphragm_nodes.extend(slaves);
                }
            }
        }
        Self {
            frame: NodeAdjacency::primary_frame(model),
            other_connections,
            diaphragm_nodes,
            unresolved,
            wall_nodes,
            sides: sepika_core::model::WallSideColumnIndex::build(model),
        }
    }
}

fn column_beam_face_distance<'a>(
    model: &Model,
    others: impl Iterator<Item = &'a ElementData>,
    node: NodeId,
    origin: [f64; 3],
    inward: [f64; 3],
) -> Option<f64> {
    let parallel = |axis| norm(cross(axis, inward)) <= 32.0 * f64::EPSILON;
    let mut distance = None;
    let mut continuation = false;
    for other in others {
        let section = model.element_section(other)?;
        let placement = model
            .calculation_beam_placement(SupportMemberId::Primary(other.id))
            .ok()?;
        match section.frame_use? {
            FrameSectionUse::Column => {
                let side = other.nodes.iter().position(|&id| id == node)?;
                if continuation
                    || !column_continues_at_contact(placement.actual_ends, side, origin, inward)
                {
                    return None;
                }
                continuation = true;
            }
            FrameSectionUse::Girder => {
                let SectionShape::RcBeamRect { .. } = section.shape.as_ref()? else {
                    return None;
                };
                if !placement.axes[1..].iter().copied().any(parallel) {
                    return None;
                }
                let face = placement
                    .connection_face_at_contact_mm(origin, inward)
                    .ok()??;
                if !face.is_finite() || distance.is_some_and(|previous| previous != face) {
                    return None;
                }
                distance = Some(face);
            }
            _ => return None,
        }
    }
    Some(distance.unwrap_or(0.0))
}

fn column_continues_at_contact(
    ends: [[f64; 3]; 2],
    side: usize,
    origin: [f64; 3],
    inward: [f64; 3],
) -> bool {
    ends[side] == origin
        && unit(sub(ends[1 - side], ends[side])).is_some_and(|axis| {
            norm(cross(axis, inward)) <= 32.0 * f64::EPSILON && dot3(axis, inward) < 0.0
        })
}

fn rc_ultimate_section_actions(
    response: &LoadedFrameSection,
    length_mm: f64,
    [i_mm, j_mm]: [f64; 2],
) -> Option<RcUltimateShearActions> {
    if !i_mm.is_finite() || !j_mm.is_finite() || i_mm >= j_mm {
        return None;
    }
    // 全体系を経由して端力を再投影すると、単軸応答の直交軸に丸め誤差が生じる。
    let i = response.at_continuous_section_mm(i_mm, length_mm).ok()?;
    let j = response.at_continuous_section_mm(j_mm, length_mm).ok()?;
    let max_abs = |k: usize| i[k].abs().max(j[k].abs());
    let (n_i, n_j) = (-i[0], -j[0]);
    Some(RcUltimateShearActions {
        axial_range_n: [n_i.min(n_j), n_i.max(n_j)],
        max_mq: [(max_abs(5), max_abs(1)), (max_abs(4), max_abs(2))],
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use sepika_core::dof::Dof6Mask;
    use sepika_core::ids::{ElemId, SectionId};
    use sepika_core::model::{ElementKind, MemberLoad, MemberLoadKind, RigidZone};
    use sepika_core::section_shape::{BeamStirrup, RcBeamRebar, RebarSize};
    use sepika_element::behavior::{LocalMat, MassOption};
    use sepika_element::frame::beam::BeamElement;

    fn column_at_girder(
        column_z_mm: [f64; 2],
        supported_end: usize,
        girder_depth_mm: f64,
        girder_offset_mm: f64,
    ) -> Model {
        let (mut model, ..) = super::super::tests::rc_column_model_with_rigid_zone(RigidZone {
            face_i: Some(0.0),
            face_j: Some(0.0),
            ..Default::default()
        });
        model.nodes[0].coord[2] = column_z_mm[0];
        model.nodes[1].coord[2] = column_z_mm[1];
        model.sections[0].frame_use = Some(FrameSectionUse::Column);
        model.elements[0].local_axis.ref_vector = [1.0, 0.0, 0.0];
        let support_node = model.nodes[supported_end].id;
        let mut tip = model.nodes[supported_end].clone();
        tip.id = NodeId(2);
        tip.coord[1] = 3_600.0;
        model.nodes.push(tip);

        let mut girder = SectionShape::RcBeamRect {
            b: 400.0,
            d: girder_depth_mm,
            rebar: RcBeamRebar {
                main_dia: RebarSize::DiameterMm(25.0),
                top: vec![4],
                bottom: vec![4],
                cover: 40.0,
                stirrup: BeamStirrup {
                    dia: RebarSize::DiameterMm(10.0),
                    pitch: 100.0,
                    legs: 2,
                },
            },
        }
        .to_section(SectionId(1), "RC梁".into());
        girder.frame_use = Some(FrameSectionUse::Girder);
        girder.material = model.sections[0].material;
        girder.rebar_material = model.sections[0].rebar_material;
        girder.shear_rebar_material = model.sections[0].shear_rebar_material;
        model.sections.push(girder);
        let mut beam = model.elements[0].clone();
        beam.id = ElemId(1);
        beam.section = Some(SectionId(1));
        beam.nodes = [support_node, NodeId(2)].into_iter().collect();
        beam.local_axis.ref_vector = [0.0, 0.0, 1.0];
        beam.end_offsets_mm = [[0.0, 0.0, girder_offset_mm]; 2];
        model.elements.push(beam);
        model
    }

    #[test]
    fn パネル参照端と軸材は柱の切断を妨げず実接続の未確認は残す() {
        let mut model = column_at_girder([0., 3000.], 1, 600., 0.);
        let mut other = model.elements[1].clone();
        other.id = ElemId(2);
        other.nodes = [NodeId(2), NodeId(1)].into_iter().collect();
        model.elements.push(other);
        for (kind, known) in [
            (ElementKind::PanelZone, true),
            (ElementKind::Brace, true),
            (ElementKind::NodalSpring, false),
        ] {
            model.elements[2].kind = kind;
            assert_eq!(
                RcShearFaceGeometry::new(&model).column_connections_known(&model.elements[0]),
                known
            );
        }
        model.elements[2].kind = ElementKind::PanelZone;
        model.elements[2].nodes.reverse();
        assert!(!RcShearFaceGeometry::new(&model).column_connections_known(&model.elements[0]));
    }

    fn record_column_point_load(
        model: &Model,
        position_mm: f64,
        direction: [f64; 3],
    ) -> (
        Vec<PushoverMemberResponse>,
        Vec<(ElemId, FrameForceProfile)>,
    ) {
        let map = DofMap::build(model);
        let behaviors: Vec<Box<dyn ElementBehavior>> = model
            .elements
            .iter()
            .map(|element| Box::new(BeamElement::new(element, model)) as Box<dyn ElementBehavior>)
            .collect();
        let displacement = vec![0.0; map.n_active()];
        let load = MemberLoad::manual(
            ElemId(0),
            direction,
            MemberLoadKind::Point {
                a: position_mm,
                p: 8_000.0,
            },
        );
        let mut case = sepika_core::model::default_load_cases().remove(0);
        case.member = vec![load];
        let loaded = behaviors[0]
            .frame_load_response(&[0.0; 12], &case.member)
            .unwrap()
            .unwrap();
        let mut responses = Vec::with_capacity(model.elements.len());
        responses.push(Some(loaded));
        responses.resize_with(model.elements.len(), || None);
        compute_member_response(
            model,
            &map,
            &behaviors,
            &displacement,
            crate::statics::analysis::SeismicDir::X,
            &responses,
            (&case, 8_000.0, false),
        )
        .unwrap()
    }

    #[test]
    fn section_forces_preserve_axial_jump_and_use_the_actual_girder_face() {
        let mut model = column_at_girder([0., 3000.], 1, 600., 0.);
        model.set_member_end_sections(ElemId(0), [Some(SectionId(0)), None]);
        let record = |position_mm| {
            record_column_point_load(&model, position_mm, [0., 0., -1.]).0[0].member_section_forces
        };
        let [i, mid, j] = record(1000.).unwrap();
        assert!(i[0] < 0. && mid[0] > 0.);
        assert!((mid[0] - i[0] - 8000.).abs() < 1e-7);
        assert_eq!(mid[0], j[0]);
        let [_, mid, j] = record(2800.).unwrap();
        assert_eq!(mid[0], j[0]);
        assert!(record(1500.).is_none());
    }

    #[test]
    fn shifted_beam_face_holds_ambiguous_cut_but_records_constant_column_shear_by_direction() {
        let model = column_at_girder([300_000.1, 303_000.4], 1, 600.2, 0.0);
        let record =
            |position_mm, direction| record_column_point_load(&model, position_mm, direction);
        let (records, profiles) = record(2700.2, [1.0, 0.0, 0.0]);
        let column = &records[0];
        assert!(matches!(
            column.rc_column_force_issue,
            Some(RcColumnForceIssue::PointLoadSideUnconfirmed)
        ));
        let [in_plane, transverse] = column.rc_column_table_shear_n.unwrap();
        assert!(in_plane.is_none());
        assert!(transverse.unwrap().abs() < 1e-7);
        assert!(column.rc_column_actions.is_none());
        assert!(profiles.is_empty());

        let (records, _) = record(2700.2, [0.0, 0.0, -1.0]);
        assert!(matches!(
            records[0].rc_column_force_issue,
            Some(RcColumnForceIssue::PointLoadSideUnconfirmed)
        ));
        assert!(records[0]
            .rc_column_table_shear_n
            .unwrap()
            .into_iter()
            .all(|q| q.is_some_and(|value| value.abs() < 1e-7)));

        let (records, profiles) = record(2699.0, [1.0, 0.0, 0.0]);
        assert!(records[0].rc_column_force_issue.is_none());
        assert!(records[0].rc_column_actions.is_some());
        assert_eq!(profiles[0].1.intervals.len(), 2);
    }

    #[test]
    fn column_holds_points_at_coincident_calculated_girder_faces_and_recovers_true_axis_ends() {
        for offset_mm in [-1e-14, 0.0] {
            let model = column_at_girder([1_000.0, 4_000.0], 0, 600.0, offset_mm);
            let faces = rc_column_certified_shear_faces(
                &model,
                &model.elements[0],
                [model.nodes[0].coord, model.nodes[1].coord],
                &mut None,
            )
            .unwrap()
            .unwrap();
            assert_eq!(faces.positions_mm, [300.0, 3_000.0]);
            let (records, profiles) = record_column_point_load(&model, 300.0, [1.0, 0.0, 0.0]);
            assert!(matches!(
                records[0].rc_column_force_issue,
                Some(RcColumnForceIssue::PointLoadSideUnconfirmed)
            ));
            let [in_plane, transverse] = records[0].rc_column_table_shear_n.unwrap();
            assert!(in_plane.is_none());
            assert!(transverse.unwrap().abs() < 1e-7);
            assert!(profiles.is_empty());

            let (records, profiles) = record_column_point_load(&model, 300.01, [1.0, 0.0, 0.0]);
            assert!(records[0].rc_column_force_issue.is_none());
            assert_eq!(profiles[0].1.intervals.len(), 2);
        }

        let mut model = column_at_girder([300_000.0, 303_000.0], 0, 600.0, 0.0);
        model.elements.pop();
        for (position_mm, interval_count) in [(0.0, 1), (1e-9, 2), (3_000.0, 1)] {
            let (records, profiles) =
                record_column_point_load(&model, position_mm, [1.0, 0.0, 0.0]);
            assert!(records[0].rc_column_actions.is_some());
            assert!(records[0].rc_column_force_issue.is_none());
            assert_eq!(profiles[0].1.intervals.len(), interval_count);
        }

        model.nodes[2].coord = [0.0, 0.0, 297_000.0];
        model.elements[0].rigid_zone.face_i = None;
        let mut continuation = model.elements[0].clone();
        continuation.id = ElemId(1);
        continuation.nodes = [NodeId(2), NodeId(0)].into_iter().collect();
        model.elements.push(continuation);
        let (records, profiles) = record_column_point_load(&model, 1e-9, [1.0, 0.0, 0.0]);
        assert_eq!(
            records[0].rc_column_actions.unwrap().face_positions_mm[0],
            0.0
        );
        assert_eq!(profiles[0].1.intervals.len(), 2);
    }

    #[test]
    fn column_uses_the_confirmed_girder_face_when_only_the_column_section_contacts_the_girder() {
        let mut model = column_at_girder([0.0, 3_000.0], 0, 600.0, 0.0);
        let column = &mut model.sections[0];
        let Some(SectionShape::RcColumnRect { rebar, .. }) = column.shape.take() else {
            panic!("矩形RC柱");
        };
        let mut square = SectionShape::RcColumnRect {
            b: 600.0,
            d: 600.0,
            rebar,
        }
        .to_section(column.id, column.name.clone());
        square.frame_use = column.frame_use;
        square.material = column.material;
        square.rebar_material = column.rebar_material;
        square.shear_rebar_material = column.shear_rebar_material;
        *column = square;
        model.nodes[2].coord = [3_000.0, 0.0, 0.0];
        model.elements[1].end_offsets_mm = [[200.0, 0.0, 0.0]; 2];

        let column = &model.elements[0];
        let ends = [model.nodes[0].coord, model.nodes[1].coord];
        assert!(rc_column_ultimate_shear_faces(&model, column, ends, &mut None).is_none());
        let (records, profiles) = record_column_point_load(&model, 500.0, [1.0, 0.0, 0.0]);
        let actions = records[0].rc_column_actions.unwrap();
        assert_eq!(actions.face_positions_mm, [300.0, 3_000.0]);
        assert!(records[0].rc_column_force_issue.is_none());
        assert_eq!(profiles[0].1.intervals[0].range_mm, [300.0, 500.0]);
    }

    #[test]
    fn column_holds_shear_when_two_support_faces_have_different_geometric_residuals() {
        let mut model = column_at_girder([1_000.0, 4_000.0], 0, 600.0, 0.0);
        let mut tip = model.nodes[2].clone();
        tip.id = NodeId(3);
        tip.coord[1] = -tip.coord[1];
        model.nodes.push(tip);
        let mut opposite = model.elements[1].clone();
        opposite.id = ElemId(2);
        opposite.nodes[1] = NodeId(3);
        opposite.end_offsets_mm = [[0.0, 0.0, 1e-14]; 2];
        model.elements.push(opposite);

        let (records, profiles) = record_column_point_load(&model, 1_000.0, [0.0, 0.0, -1.0]);
        assert!(matches!(
            records[0].rc_column_force_issue,
            Some(RcColumnForceIssue::GirderFaceUnconfirmed)
        ));
        assert!(records[0].rc_column_actions.is_none());
        assert!(records[0]
            .rc_column_table_shear_n
            .unwrap()
            .into_iter()
            .all(|value| value.is_some()));
        assert!(profiles.is_empty());
    }

    #[test]
    fn inclined_uniaxial_frame_recovers_design_faces_without_a_weak_axis_action() {
        let zone = RigidZone {
            length_i: 500.0,
            length_j: 400.0,
            ..Default::default()
        };
        let (mut model, ..) = super::super::tests::rc_column_model_with_rigid_zone(zone);
        model.nodes[1].coord = [1_800.0, 2_400.0, 4_000.0];
        let elem = &mut model.elements[0];
        elem.kind = ElementKind::Beam;
        elem.local_axis.ref_vector = [0.0, 0.0, 1.0];
        let elem = &model.elements[0];
        let beam = BeamElement::new(elem, &model);
        let mut disp = [0.0; 12];
        disp[8] = -1.0;
        let response = beam.frame_load_response(&disp, &[]).unwrap().unwrap();
        let bounds =
            rc_ultimate_section_actions(&response.section, 5_000.0, [200.0, 4_750.0]).unwrap();
        assert_eq!(bounds.max_mq[1], (0.0, 0.0));
        let (m, q) = bounds.max_mq[0];
        assert!(q > 0.0);
        // 可撓長4100 mmの両端回転拘束で、iフェースは可撓端より外側300 mm。
        assert!((m / q - 2_350.0).abs() < 1e-9, "{bounds:?}");
        let [min, max] = bounds.axial_range_n;
        // 軸方向は全長5000 mm、強制変位の圧縮成分0.8 mm、EA=23000×240000 N。
        assert!((min - 883_200.0).abs() < 1e-7, "{bounds:?}");
        assert_eq!(max, min);

        let bounds =
            rc_ultimate_section_actions(&response.section, 5_000.0, [300.0, 4_950.0]).unwrap();
        let (m, q) = bounds.max_mq[0];
        // jフェースが可撓端より外側350 mmに移ると、j端側が支配する。
        assert!((m / q - 2_400.0).abs() < 1e-9, "{bounds:?}");

        assert!(
            rc_ultimate_section_actions(&response.section, 4_999.0, [300.0, 4_900.0]).is_none()
        );
    }

    #[test]
    fn ultimate_span_uses_rectangular_column_width_and_eccentric_girder_depth() {
        let (mut model, ..) = super::super::tests::rc_column_model_with_rigid_zone(RigidZone {
            length_j: 500.0,
            face_i: Some(0.0),
            face_j: Some(300.0),
            ..Default::default()
        });
        model.sections[0].frame_use = Some(FrameSectionUse::Column);
        model.elements[0].kind = ElementKind::Beam;
        let mut tip = model.nodes[1].clone();
        tip.id = NodeId(2);
        tip.coord = [0.0, 3_600.0, 3_000.0];
        model.nodes.push(tip);

        let shape = SectionShape::RcBeamRect {
            b: 400.0,
            d: 600.0,
            rebar: RcBeamRebar {
                main_dia: RebarSize::DiameterMm(25.0),
                top: vec![4],
                bottom: vec![4],
                cover: 40.0,
                stirrup: BeamStirrup {
                    dia: RebarSize::DiameterMm(10.0),
                    pitch: 100.0,
                    legs: 2,
                },
            },
        };
        let mut section = shape.to_section(SectionId(1), "RC梁".into());
        section.frame_use = Some(FrameSectionUse::Girder);
        section.material = model.sections[0].material;
        section.rebar_material = model.sections[0].rebar_material;
        section.shear_rebar_material = model.sections[0].shear_rebar_material;
        model.sections.push(section);

        let mut beam = model.elements[0].clone();
        beam.id = ElemId(1);
        beam.section = Some(SectionId(1));
        beam.nodes = [NodeId(1), NodeId(2)].into_iter().collect();
        beam.local_axis.ref_vector = [0.0, 0.0, 1.0];
        beam.end_offsets_mm = [[0.0, 0.0, -50.0]; 2];
        beam.rigid_zone = RigidZone {
            length_i: 500.0,
            face_i: Some(300.0),
            face_j: Some(0.0),
            ..Default::default()
        };
        model.elements.push(beam);

        let moment_shear_ratio = |model: &Model, index, global_dof| {
            let elem: &ElementData = &model.elements[index];
            let ends = [
                model.node(elem.nodes[0]).unwrap().coord,
                model.node(elem.nodes[1]).unwrap().coord,
            ];
            let beam = BeamElement::new(elem, model);
            let mut disp = [0.0; 12];
            disp[global_dof] = 1.0;
            let response = beam.frame_load_response(&disp, &[]).unwrap().unwrap();
            let actions = if index == 0 {
                rc_column_ultimate_shear_actions(model, elem, ends, &response.section, &mut None)
            } else {
                super::super::rc_beam_shear::beam_actions(
                    model,
                    elem.id,
                    &[None, Some(response)],
                    &mut None,
                    None,
                )
                .ok()
            };
            actions.map(|actions| actions.max_mq[0].0 / actions.max_mq[0].1)
        };

        // 柱はz=2650 mmの実梁下面（梁芯z=2950 mm）、梁は柱の幅400 mm側の面を使う。
        let column = moment_shear_ratio(&model, 0, 6).unwrap();
        assert!((column - 1_400.0).abs() < 1e-9, "{column}");
        // 偏心梁の取付け側は柱の有限区間内。単独の先端に偏心剛体アームがある場合は未確定。
        assert!(moment_shear_ratio(&model, 1, 8).is_none());
        model.nodes[2].coord[2] -= 50.0;
        model.elements[1].end_offsets_mm[1][2] = 0.0;
        let girder = moment_shear_ratio(&model, 1, 8).unwrap();
        assert!((girder - 1_850.0).abs() < 1e-9, "{girder}");
        for (position_mm, expected_shear_n) in [
            (200.0_f64.next_down(), 0.0),
            (200.0, 2_000.0),
            (200.0_f64.next_up(), 2_000.0),
        ] {
            let elem = &model.elements[1];
            let load = sepika_core::model::MemberLoad::manual(
                elem.id,
                [0.0, 0.0, -1.0],
                sepika_core::model::MemberLoadKind::Point {
                    a: position_mm,
                    p: 2_000.0,
                },
            );
            let response = BeamElement::new(elem, &model)
                .frame_load_response(&[0.0; 12], &[load])
                .unwrap()
                .unwrap();
            let actions = super::super::rc_beam_shear::beam_actions(
                &model,
                elem.id,
                &[None, Some(response)],
                &mut None,
                None,
            )
            .unwrap();
            assert!(
                (actions.max_mq[0].1 - expected_shear_n).abs() < 1e-8,
                "{actions:?}"
            );
        }
        model.elements[1].rigid_zone.face_j = Some(25.0);
        assert!(moment_shear_ratio(&model, 1, 8).is_none());
    }

    #[test]
    fn history_conversion_preserves_finite_rounding_at_both_f32_limits() {
        let max = f64::from(f32::MAX);
        let overflow = max + 2.0_f64.powi(103);
        for sign in [1.0, -1.0] {
            for (value, expected) in [
                (0.0, 0.0),
                (1.0 + 2.0_f64.powi(-24), 1.0),
                (f64::from(f32::from_bits(1)), f32::from_bits(1)),
                (2.0_f64.powi(-151), 0.0),
                (max, f32::MAX),
                (max.next_up(), f32::MAX),
                (overflow.next_down(), f32::MAX),
            ] {
                assert_eq!(
                    finite_history_value(sign * value).unwrap().to_bits(),
                    (sign as f32 * expected).to_bits(),
                    "{sign} * {value:e}"
                );
            }
            for value in [overflow, overflow.next_up(), f64::MAX] {
                assert_eq!(
                    finite_history_value(sign * value),
                    Err("f32 変換で有限範囲を超えました")
                );
            }
        }
        for value in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert_eq!(finite_history_value(value), Err("記録元が非有限値です"));
        }
    }

    struct Response {
        forces: [f64; 12],
        spring: [f64; 2],
    }

    impl ElementBehavior for Response {
        fn n_dof(&self) -> usize {
            12
        }
        fn global_dofs(&self, map: &DofMap) -> smallvec::SmallVec<[usize; 24]> {
            sepika_element::behavior::node_global_dofs(
                &[sepika_core::ids::NodeId(0), sepika_core::ids::NodeId(1)],
                map,
            )
        }
        fn tangent_stiffness(&self, _: &Ctx) -> LocalMat {
            LocalMat::zeros(12)
        }
        fn internal_force(&self, _: &Ctx) -> LocalVec {
            LocalVec {
                data: self.forces.as_slice().into(),
            }
        }
        fn mass_matrix(&self, _: MassOption) -> LocalMat {
            LocalMat::zeros(12)
        }
        fn end_spring_rotations(&self) -> Option<[f64; 2]> {
            Some(self.spring)
        }
    }

    fn record(values: [f64; 12]) -> Result<MemberStepState, String> {
        let mut model = super::super::tests::single_column_model(235.0, 80_000.0);
        model.nodes[1].coord = [3000.0, 0.0, 0.0];
        for node in &mut model.nodes {
            node.restraint = Dof6Mask::FREE;
        }
        model.elements[0].local_axis.ref_vector = [0.0, 1.0, 0.0];
        let map = DofMap::build(&model);
        let mut disp = vec![0.0; map.n_active()];
        for (global, value) in [
            (4, values[5]),
            (5, values[6]),
            (10, values[7]),
            (11, values[8]),
        ] {
            disp[map.active(global).unwrap() as usize] = value;
        }
        let behaviors: Vec<Box<dyn ElementBehavior>> = vec![Box::new(Response {
            forces: [
                values[0],
                0.0,
                0.0,
                0.0,
                values[1],
                values[2],
                -values[11],
                0.0,
                0.0,
                0.0,
                values[3],
                values[4],
            ],
            spring: [values[9], values[10]],
        })];
        record_member_step(&model, &map, &behaviors, &disp, &[None]).map(|r| r[0])
    }

    #[test]
    fn member_record_uses_colocated_axial_and_biaxial_moments_at_each_directional_face() {
        let mut model = super::super::tests::single_column_model(235.0, 80_000.0);
        model.stress_cfg.consider_rigid_zones = true;
        let rigid = &mut model.elements[0].rigid_zone;
        rigid.length_i = 400.;
        rigid.length_j = 300.;
        rigid.local_z_mm = Some([0.; 2]);
        let map = DofMap::build(&model);
        let mut beam = BeamElement::new(&model.elements[0], &model);
        let loads = [
            ([0., 0., -1.], 200., 8000.),
            ([0., 0., -1.], 2850., 3000.),
            ([1., 0., 0.], 1500., 4000.),
            ([0., 1., 0.], 1500., 5000.),
        ]
        .map(|(dir, a, p)| MemberLoad::manual(ElemId(0), dir, MemberLoadKind::Point { a, p }));
        let du = LocalVec {
            data: smallvec::smallvec![0.; 12],
        };
        beam.update_state_with_member_loads(&du, &loads, true, &Ctx { model: &model })
            .unwrap();
        let responses = [beam.state_frame_load_response().unwrap()];
        let record = record_member_step(
            &model,
            &map,
            &[Box::new(beam)],
            &vec![0.; map.n_active()],
            &responses,
        )
        .unwrap()[0];
        let section = &responses[0].as_ref().unwrap().section;
        for (end, x_mm, x_weak_mm, change_n) in [(0, 400., 0., 8000.), (1, 2700., 3000., -3000.)] {
            let strong = section.at(x_mm / 3000.).unwrap();
            let weak = section.at(x_weak_mm / 3000.).unwrap();
            assert_eq!(strong[0] - weak[0], change_n);
            assert_ne!(strong[4], weak[4]);
            assert_ne!(strong[5], weak[5]);
            for (axis_z, forces) in [(true, strong), (false, weak)] {
                let [my, mz, n] = [forces[4], forces[5], forces[0]].map(|v| f64::from(v as f32));
                assert_eq!(record.mn_surface_point(axis_z, Some(end)), [my, mz, n]);
                assert_eq!(
                    record.n_m_point(axis_z, Some(end)),
                    [if axis_z { mz } else { my }, -n]
                );
            }
        }
    }

    #[test]
    fn axial_point_load_at_quarter_span_records_opposite_end_force_signs() {
        let model = super::super::tests::single_column_model(235.0, 80_000.0);
        let map = DofMap::build(&model);
        let mut beam = BeamElement::new(&model.elements[0], &model);
        let load = MemberLoad::manual(
            ElemId(0),
            [0., 0., -1.],
            MemberLoadKind::Point { a: 750., p: 8000. },
        );
        let du = LocalVec {
            data: smallvec::smallvec![0.; 12],
        };
        beam.update_state_with_member_loads(&du, &[load], true, &Ctx { model: &model })
            .unwrap();
        let response = beam.state_frame_load_response().unwrap().unwrap();
        let records = record_member_step(
            &model,
            &map,
            &[Box::new(beam)],
            &vec![0.; map.n_active()],
            &[Some(response)],
        )
        .unwrap();
        assert_eq!(records[0].n_ends, [6000., -2000.]);
    }

    #[test]
    fn member_record_retains_all_signed_force_and_rotation_components() {
        let r = record([
            1.25, -2.5, 3.75, -4.5, 5.25, -0.125, 0.25, -0.375, 0.5, -0.625, 0.75, -8.,
        ])
        .unwrap();
        assert_eq!(
            [
                r.n_ends[0],
                r.my_i,
                r.mz_i,
                r.my_j,
                r.mz_j,
                r.ry_i,
                r.rz_i,
                r.ry_j,
                r.rz_j,
                r.spring_rz_i,
                r.spring_rz_j,
                r.n_ends[1],
            ],
            [1.25, -2.5, 3.75, -4.5, 5.25, -0.125, 0.25, -0.375, 0.5, -0.625, 0.75, -8.]
        );
    }

    #[test]
    fn member_record_rejects_each_overflowing_component_with_element_and_reason() {
        for (index, name) in [
            "n_i",
            "my_i",
            "mz_i",
            "my_j",
            "mz_j",
            "ry_i",
            "rz_i",
            "ry_j",
            "rz_j",
            "spring_rz_i",
            "spring_rz_j",
            "n_j",
        ]
        .into_iter()
        .enumerate()
        {
            for value in [1e40, -1e40] {
                let mut values = [0.0; 12];
                values[index] = value;
                let error = record(values).unwrap_err();
                assert!(error.contains("ElemId(0)"), "{error}");
                assert!(error.contains(&format!("の {name}=")), "{error}");
                assert!(error.contains("f32 変換で有限範囲を超えました"), "{error}");
            }
        }
        for value in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            let mut values = [0.0; 12];
            values[10] = value;
            let error = record(values).unwrap_err();
            assert!(error.contains("ElemId(0) の spring_rz_j="), "{error}");
            assert!(error.contains("記録元が非有限値です"), "{error}");
        }
    }
}
