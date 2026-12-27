//! 鉄筋コンクリート造梁の断面検定（RC 規準13条: 曲げ・せん断・付着）。
//! 強軸曲げ（`mz`）とそれに対のせん断（`qy`）のみを検定する。

use super::beam_flexure::flexure_at;
use super::beam_short_shear::ShearExtrema;
use super::beam_slab_qd1::BeamQd1Slab;
#[cfg(test)]
use super::AxisProps;
use super::{
    axis_props_from_shape, main_rebar_grade, rc_allow, rebar_allowable_tension,
    rebar_info_from_shape, rebar_sigma_y_of, shear_alpha, shear_capacity, shear_rebar_grade,
};
use crate::member_design_check::combine_incomplete_reasons;
use crate::ultimate::rc_props::RcDirection;
use crate::{
    CheckComponent, CheckKind, CheckOutcome, CheckResult, DesignCtx, LoadTerm, MemberForcesAt,
    QdMethod,
};
use sepika_core::adjacency::NodeAdjacency;
use sepika_core::diagnostic::Diagnostic;
use sepika_core::dof::Dof;
use sepika_core::face_distance::{
    girder_column_face_misses_due_to_offset, girder_support_column_faces,
};
use sepika_core::geom::vec3::{cross, dist, dot, local_frame_axes, unit, unit_from};
use sepika_core::ids::ElemId;
use sepika_core::model::{
    ElementData, EndCondition, FrameSectionUse, Material, Model, Node, SupportMemberId,
};
use sepika_core::section_shape::{RcBeamRebar, SectionShape};

#[cfg(test)]
pub(crate) struct BeamMoment {
    /// 引張鉄筋支配の許容曲げモーメント MA_t = at・ft・j。
    pub(crate) ma_t: f64,
    /// 圧縮縁コンクリート支配の許容曲げモーメント MA_c。
    pub(crate) ma_c: f64,
    /// MA = min(MA_t, MA_c)。
    pub(crate) ma: f64,
}

/// 梁の許容曲げモーメント MA を算定する（RC 規準 13条）。
#[cfg(test)]
pub(crate) fn beam_moment_capacity(
    props: &AxisProps,
    ft: f64,
    fc: f64,
    n_ratio: f64,
) -> Option<BeamMoment> {
    let ma_t = props.at * ft * props.j;

    let dc = props.dt;
    let d = props.d;
    let b = props.b;
    let ac = props.ac;
    let at = props.at;

    let b_coef = (n_ratio - 1.0) * ac + n_ratio * at;
    let c_coef = (n_ratio - 1.0) * ac * dc + n_ratio * at * d;
    let xn_mm = ((b_coef * b_coef + 2.0 * b * c_coef).sqrt() - b_coef) / b;
    if !xn_mm.is_finite() || xn_mm <= 0.0 || xn_mm >= d {
        return None;
    }
    let icr = b * xn_mm.powi(3) / 3.0
        + (n_ratio - 1.0) * ac * (xn_mm - dc).powi(2)
        + n_ratio * at * (d - xn_mm).powi(2);
    let ma_c = fc * icr / xn_mm;
    if !ma_t.is_finite() || !ma_c.is_finite() || ma_t <= 0.0 || ma_c <= 0.0 {
        return None;
    }
    Some(BeamMoment {
        ma_t,
        ma_c,
        ma: ma_t.min(ma_c),
    })
}

fn bending_component(
    forces: &MemberForcesAt,
    ctx: &DesignCtx,
    shape: &SectionShape,
    ft: f64,
    allow: &super::RcAllow,
    warnings: &mut Vec<Diagnostic>,
) -> Result<CheckComponent, String> {
    let adjusted;
    let forces = if let Some(design) = ctx.rc_beam_end_mz_nmm {
        adjusted = MemberForcesAt {
            mz: Some(design?),
            ..forces.clone()
        };
        &adjusted
    } else {
        forces
    };
    let mz = forces.mz.ok_or("曲げモーメントMzが欠落しています")?;
    let demand_nmm = mz.abs();
    let mut bare = || -> Result<_, String> {
        Ok(if demand_nmm == 0.0 {
            (0.0, "強軸曲げ需要=0 N·mm".into(), None, None)
        } else {
            let (section, note) = flexure_at(forces, ctx, shape, allow)?;
            let flange = section.flange;
            let centroid = ctx.rc_beam_checks.centroid_bending && flange.is_none();
            let bm = if centroid {
                section.centroid_capacity(ft)
            } else {
                section.capacity(1.0, ft)
            }
            .ok_or("許容曲げを求められません")?;
            let method = if centroid {
                warnings.push(Diagnostic::warning("D07035","照合用に圧縮筋を重心置換しました。実配筋より許容曲げが大きくなる場合があります。"));
                "照合用重心置換（上下同一縁距離、圧縮筋n倍）"
            } else if bm.uses_lever_arm {
                "引張筋側の算定はj=7d/8"
            } else {
                "引張筋側の算定は段別応力度"
            };
            let mut detail = format!(
            "MA_t={:.1} N·mm, MA_c={:.1} N·mm, MA={:.1} N·mm, |mz|={demand_nmm:.1} N·mm, x_n={:.2} mm, {method}",
            bm.ma_t, bm.ma_c, bm.ma, bm.xn_mm,
        );
            if let Some(flange) = flange {
                detail.push_str(&format!(
                    ", T形断面: 左右の有効幅の和={:.1} mm, スラブ厚={:.1} mm",
                    flange.extra_width_mm, flange.thickness_mm,
                ));
                if flange.steel_boundary {
                    detail.push_str(", 鉄骨小梁は上フランジ側面までの内法にのみ使用");
                }
            }
            if let Some(note) = note {
                detail.push_str(", ");
                detail.push_str(note);
            }
            (
                demand_nmm / bm.ma,
                detail,
                Some(bm.ma),
                Some(bm.uses_lever_arm),
            )
        })
    };
    let (ratio, detail, allowable_nmm, lever_arm) = match bare() {
        Ok(values) => values,
        Err(reason) if ctx.rc_attached.active() => {
            (0., format!("参考値未算定（{reason}）"), None, None)
        }
        Err(reason) => return Err(reason),
    };
    let reference_nmm = allowable_nmm.filter(|_| ctx.rc_attached.active());
    let (ratio, mut detail, allowable_nmm, lever_arm) = if ctx.rc_attached.active() {
        let test_moment = if mz < 0. { -1e8 } else { 1e8 };
        let stress = super::section_stress::attached_stress(
            shape,
            allow
                .n_ratio
                .ok_or(super::allowable::UNSUPPORTED_YOUNG_RATIO)?,
            ctx,
            0.,
            0.,
            test_moment,
        )?;
        let utilization = stress.utilization(allow.fc, ft);
        let ma = 1e8 / utilization;
        if !ma.is_finite() || ma <= 0. {
            return Err("壁付き梁の許容曲げを確認できません".into());
        }
        let note = stress.detail(demand_nmm / 1e8, allow.fc, ft);
        let reference = if reference_nmm.is_some() {
            format!("参考・壁なし検定比 {ratio:.4}（{detail}）")
        } else {
            detail
        };
        let detail=format!("第19条 壁付き MA={ma:.1} N·mm、|Mz|={demand_nmm:.1} N·mm、{note}。床の寄与なし。{reference}");
        (demand_nmm / ma, detail, Some(ma), None)
    } else {
        (ratio, detail, allowable_nmm, lever_arm)
    };
    if ctx.rc_beam_end_mz_nmm.is_some() {
        detail.push_str("、全長換算の梁端曲げ（鉛直時は節点、地震時増分は柱面）");
    }
    Ok(CheckComponent {
        section: crate::SectionCheck::at(
            forces,
            crate::SectionComparison::RcBeamBending {
                demand_nmm,
                allowable_nmm,
                reference_nmm,
                lever_arm,
            },
        ),
        kind: CheckKind::Bending,
        ratio,
        detail,
    })
}

/// 単一のRC矩形梁のQD1用検定位置と内法。
#[derive(Clone, Copy)]
pub struct BeamQd1Geometry {
    pub clear_span_mm: f64,
    pub(crate) axis_length_mm: f64,
    pub(crate) end_positions_mm: [f64; 2],
    /// i/j端それぞれの解析断面位置。
    pub end_positions: [f64; 2],
    /// 偏心による実柱面非交差で実材端を採ったか（i/j順）。
    pub uses_material_end: [bool; 2],

    missing_direct_qy_support: [bool; 2],
}

impl BeamQd1Geometry {
    /// QD1に使用する内法長さ [mm]。強軸曲げ伝達や直接支持端の局所Qy反力を確認できない場合は理由を返す。
    pub fn demand_clear_span_mm(&self) -> Result<f64, String> {
        let ends = match self.missing_direct_qy_support {
            [false, false] => return Ok(self.clear_span_mm),
            [true, false] => "i端",
            [false, true] => "j端",
            [true, true] => "i端・j端",
        };
        Err(format!(
            "QD1用の梁の{ends}で局所Qy方向の反力を受ける並進支持を確認できません"
        ))
    }
}

/// 単一のRC矩形梁の内法・検定位置を確認する。
/// 需要に用いる場合は `BeamQd1Geometry::demand_clear_span_mm` で支持条件を確認する。接続柱の遠端支持は問わない。
/// `adjacency` は同一モデルの `NodeAdjacency::primary_frame` を渡す。
pub fn beam_qd1_geometry(
    model: &Model,
    adjacency: &NodeAdjacency,
    elem: &ElementData,
) -> Result<BeamQd1Geometry, String> {
    let [i, j] = frame_end_positions(model, elem).ok_or("QD1用の梁の材軸を確定できません")?;
    let [_, ey, ez] = local_frame_axes(i, j, elem.local_axis.ref_vector)?;
    let length_mm = dist(i, j);
    let displaced = model
        .element_section(elem)
        .is_some_and(|sec| matches!(sec.shape, Some(SectionShape::RcBeamRect { .. })))
        .then(|| girder_column_face_misses_due_to_offset(model, elem, adjacency))
        .flatten()
        .unwrap_or_default();
    let end = |index| beam_qd1_end_geometry(model, adjacency, elem, index, ez, &displaced[index]);
    let i_end = end(0)?;
    let j_end = end(1)?;
    let [from_i_mm, from_j_mm] = [i_end.distance_mm, j_end.distance_mm];
    let clear_span_mm = length_mm - from_i_mm - from_j_mm;
    if !clear_span_mm.is_finite() || clear_span_mm <= 0.0 {
        return Err("QD1に必要な有限で正の内法長さが成立しません".into());
    }
    Ok(BeamQd1Geometry {
        clear_span_mm,
        axis_length_mm: length_mm,
        end_positions_mm: [from_i_mm, length_mm - from_j_mm],
        end_positions: [from_i_mm / length_mm, 1.0 - from_j_mm / length_mm],
        uses_material_end: displaced.map(|cols| !cols.is_empty()),
        missing_direct_qy_support: [i_end, j_end].map(|end| {
            end.direct_support
                .is_some_and(|node| !restrains_direction(node, ey, [Dof::Ux, Dof::Uy, Dof::Uz]))
        }),
    })
}

/// 単一のRC矩形梁でQD1需要に使用する内法長さ [mm] を返す。曲げ伝達・内法・直接支持端の並進支持に不備があれば理由を返す。
pub fn beam_qd1_clear_span(
    model: &Model,
    adjacency: &NodeAdjacency,
    elem: &ElementData,
) -> Result<f64, String> {
    beam_qd1_geometry(model, adjacency, elem)?.demand_clear_span_mm()
}

pub(super) fn beam_qd1_face_distance(
    model: &Model,
    adjacency: &NodeAdjacency,
    elem: &ElementData,
    index: usize,
    ez: [f64; 3],
) -> Result<f64, String> {
    beam_qd1_end_geometry(model, adjacency, elem, index, ez, &[]).map(|end| end.distance_mm)
}

#[derive(Clone, Copy)]
enum Qd1EndSupportIssue {
    Released,
    BendingSupport,
}

impl Qd1EndSupportIssue {
    fn reason(self, index: usize) -> String {
        let end = ["i端", "j端"][index];
        match self {
            Self::Released => format!("QD1用の梁の{end}で強軸曲げが解放されているか接合剛性が不正です"),
            Self::BendingSupport => format!("QD1用の梁の{end}が自由端・回転自由な支点、または強軸曲げの伝達先を確認できない接合です"),
        }
    }
}

struct Qd1EndGeometry<'a> {
    distance_mm: f64,
    direct_support: Option<&'a Node>,
}

fn beam_qd1_end_geometry<'a>(
    model: &'a Model,
    adjacency: &NodeAdjacency,
    elem: &ElementData,
    index: usize,
    ez: [f64; 3],
    displaced_columns: &[ElemId],
) -> Result<Qd1EndGeometry<'a>, String> {
    if !elem.kind.is_primary_frame_support() {
        return Err("QD1用に両端の強軸曲げを伝達する梁要素を確認できません".into());
    }
    let [i, j] = frame_end_positions(model, elem).ok_or("QD1用の梁の材軸を確定できません")?;
    let length_mm = dist(i, j);
    let end = ["i端", "j端"][index];
    if !transmits_bending(elem.end_cond[index]) {
        return Err(Qd1EndSupportIssue::Released.reason(index));
    }
    let node = elem
        .nodes
        .get(index)
        .and_then(|id| model.node(*id))
        .ok_or_else(|| format!("QD1用の梁の{end}に接続する節点を確認できません"))?;
    let restrained = restrains_direction(node, ez, [Dof::Rx, Dof::Ry, Dof::Rz]);
    let others = || {
        adjacency
            .elements_at(model, node.id)
            .filter(|other| other.id != elem.id)
    };
    let column_connected = others().any(|other| {
        model
            .element_section(other)
            .is_some_and(|section| section.frame_use == Some(FrameSectionUse::Column))
    });
    let distance_mm = if column_connected {
        let column_faces = girder_support_column_faces(model, elem, adjacency);
        let physical_face = column_faces
            .as_ref()
            .ok_or_else(|| format!("QD1用の内法長さ: {end}の実柱面を確認できません"))?[index]
            .as_ref();
        let (columns, distance_mm) = match physical_face {
            Ok(face) => (
                &face.columns[..],
                if index == 0 {
                    face.position_mm
                } else {
                    length_mm - face.position_mm
                },
            ),
            Err(_) if !displaced_columns.is_empty() => (displaced_columns, 0.0),
            Err(reason) => return Err(format!("QD1用の内法長さ: {reason}")),
        };
        if !restrained
            && !others().any(|column| {
                columns.contains(&column.id)
                    && column_axis_at_bending_connection(model, column, node, ez).is_some()
            })
        {
            return Err(Qd1EndSupportIssue::BendingSupport.reason(index));
        }
        distance_mm
    } else {
        if !restrained {
            return Err(Qd1EndSupportIssue::BendingSupport.reason(index));
        }
        if others().next().is_some() {
            return Err(format!(
                "QD1用の内法長さ: {end}で柱以外の接続部材との実端面を確認できません"
            ));
        }
        [elem.rigid_zone.face_i, elem.rigid_zone.face_j][index]
            .ok_or_else(|| format!("QD1用の内法長さ: {end}のフェース距離が未算定です"))?
    };
    if !distance_mm.is_finite() || distance_mm < 0.0 {
        return Err(format!(
            "QD1用の内法長さ: {end}のフェース距離が有限な非負値ではありません"
        ));
    }
    Ok(Qd1EndGeometry {
        distance_mm,
        direct_support: (!column_connected).then_some(node),
    })
}

/// 部材の一部でも、実際に割り当てられた床板を支持する場合に true。
pub(crate) fn beam_supports_slab(model: &Model, elem: &ElementData) -> bool {
    model.beam_has_slab(elem)
        || model.floor_assignment_regions.regions.iter().any(|region| {
            region.assignment.plate().is_some()
                && region
                    .boundary
                    .iter()
                    .any(|edge| edge.support == SupportMemberId::Primary(elem.id))
        })
}

pub(crate) fn beam_slab_unassigned(model: &Model, elem: &ElementData) -> bool {
    model.floor_assignment_regions.regions.iter().any(|region| {
        region.assignment.is_unset()
            && region
                .boundary
                .iter()
                .any(|edge| edge.support == SupportMemberId::Primary(elem.id))
    })
}

pub(crate) fn transmits_bending(condition: EndCondition) -> bool {
    match condition {
        EndCondition::Fixed => true,
        EndCondition::Pinned => false,
        EndCondition::SemiRigid { k_theta } => k_theta.is_finite() && k_theta > 0.0,
    }
}

pub(crate) fn restrains_direction(node: &Node, direction: [f64; 3], dofs: [Dof; 3]) -> bool {
    direction.into_iter().zip(dofs).all(|(component, dof)| {
        component.abs() < 1e-9
            || node.restraint.is_fixed(dof)
            || node.support_spring.is_some_and(|spring| {
                let k = spring[dof as usize];
                k.is_finite() && k > 0.0
            })
    })
}

pub(crate) fn column_transmits_bending(
    model: &Model,
    column: &ElementData,
    near: &Node,
    ez: [f64; 3],
) -> bool {
    let Some(ex) = column_axis_at_bending_connection(model, column, near, ez) else {
        return false;
    };
    let Some(translation_axis) = unit(cross(ez, ex)) else {
        return false;
    };
    let rotation_axis = cross(ex, translation_axis);
    let far_side = usize::from(column.nodes[0] == near.id);
    let Some(far) = model.node(column.nodes[far_side]) else {
        return false;
    };

    restrains_direction(far, translation_axis, [Dof::Ux, Dof::Uy, Dof::Uz])
        || (transmits_bending(column.end_cond[far_side])
            && restrains_direction(far, rotation_axis, [Dof::Rx, Dof::Ry, Dof::Rz]))
}

pub(crate) fn beam_column_bending_connections(
    model: &Model,
    adjacency: &NodeAdjacency,
    elem: &ElementData,
) -> Result<(), String> {
    let [i, j] = frame_end_positions(model, elem).ok_or("梁の材軸を確定できません")?;
    let [_, _, ez] = local_frame_axes(i, j, elem.local_axis.ref_vector)?;
    for (index, id) in elem.nodes.iter().take(2).copied().enumerate() {
        let end = ["i端", "j端"][index];
        let node = model
            .node(id)
            .ok_or_else(|| format!("梁の{end}の接続節点がありません"))?;
        if !transmits_bending(elem.end_cond[index]) {
            return Err(format!(
                "梁の{end}で強軸曲げが解放されているか接合剛性が不正です"
            ));
        }
        if !adjacency.elements_at(model, id).any(|column| {
            model
                .element_section(column)
                .is_some_and(|section| section.frame_use == Some(FrameSectionUse::Column))
                && column_axis_at_bending_connection(model, column, node, ez).is_some()
        }) {
            return Err(format!(
                "梁の{end}から接続柱への強軸曲げ伝達を確認できません"
            ));
        }
    }
    Ok(())
}

fn column_axis_at_bending_connection(
    model: &Model,
    column: &ElementData,
    near: &Node,
    ez: [f64; 3],
) -> Option<[f64; 3]> {
    let side = usize::from(column.nodes[0] != near.id);
    if !transmits_bending(column.end_cond[side]) {
        return None;
    }
    let [a, b] = frame_end_positions(model, column)?;
    let ex = unit_from(a, b)?;
    (dot(ex, ez).abs() < 1.0 - 1e-9).then_some(ex)
}

pub(crate) fn frame_end_positions(model: &Model, elem: &ElementData) -> Option<[[f64; 3]; 2]> {
    match model.primary_frame_axis_end_positions(elem).ok()? {
        Some(ends) => Some(ends),
        None => {
            let [i, j] = elem.nodes.as_slice() else {
                return None;
            };
            Some([model.node(*i)?.coord, model.node(*j)?.coord])
        }
    }
}

pub(crate) fn beam_end_yield_nmm(
    model: &Model,
    elem: &ElementData,
) -> Result<[[f64; 2]; 2], String> {
    let end = |side| {
        let sec = model
            .member_section_at(elem, sepika_core::model::MemberPosition::end(side))
            .ok_or("梁端の断面を確認できません")?;
        let shape = sec.shape.as_ref().ok_or("梁端の配筋を確認できません")?;
        let main = sec
            .rebar_material
            .and_then(|id| model.materials.get(id.index()));
        let shear = sec
            .shear_rebar_material
            .and_then(|id| model.materials.get(id.index()));
        let valid = crate::material_strength::main_rebar_category_issue(main).is_none()
            && crate::material_strength::main_rebar_grade_requiring_approval(
                super::main_rebar_grade(main),
            )
            .is_none()
            && shape.validate_rebar_size_materials(main, shear).is_ok();
        let walls = super::AttachedSection::resolve(model, elem, sec);
        if walls.active() {
            if !valid {
                return Err("壁付き梁の主筋を確認できません".into());
            }
            return super::attached::end_yield(model, sec, &walls, 0, 0.);
        }
        beam_qd1_end_moments(shape, main, valid)
    };
    Ok([end(0)?, end(1)?])
}

fn beam_qd1_end_pairs(
    shape: &SectionShape,
    ctx: &DesignCtx,
    main_rebar_valid: bool,
) -> Result<[[f64; 2]; 2], String> {
    let [[top_i_nmm, bottom_i_nmm], [top_j_nmm, bottom_j_nmm]] = match &ctx.rc_beam_end_yield_nmm {
        Some(ends) => ends.clone()?,
        None => [beam_qd1_end_moments(shape, ctx.rebar_material.as_ref(), main_rebar_valid)?; 2],
    };
    let [slab_i_nmm, slab_j_nmm] = ctx.rc_beam_qd1_slab_end_moments_nmm.unwrap_or([0.0; 2]);
    Ok([
        [-(top_i_nmm + slab_i_nmm), bottom_j_nmm],
        [bottom_i_nmm, -(top_j_nmm + slab_j_nmm)],
    ])
}

fn moment_pair_sum_nmm([i_nmm, j_nmm]: [f64; 2]) -> f64 {
    i_nmm.abs() + j_nmm.abs()
}

pub(super) struct BeamShearAlpha {
    pub(super) alpha: f64,
    detail: String,
}

pub(super) fn alpha_from_extrema(
    shape: &SectionShape,
    extrema: ShearExtrema,
    method: &str,
    slab: BeamQd1Slab,
) -> Result<BeamShearAlpha, String> {
    let [min_nmm, max_nmm] = extrema.mz_range_nmm;
    let abs_max_nmm = min_nmm.abs().max(max_nmm.abs());
    let tie_tolerance_nmm = 64.0 * f64::EPSILON * abs_max_nmm;
    let mut result: Option<BeamShearAlpha> = None;
    for mz_nmm in extrema.mz_range_nmm {
        if abs_max_nmm - mz_nmm.abs() > tie_tolerance_nmm {
            continue;
        }
        let (alpha, depth) = if mz_nmm == 0.0 {
            (
                if extrema.max_qy_n == 0.0 { 1.0 } else { 2.0 },
                String::new(),
            )
        } else {
            let props = axis_props_from_shape(shape, RcDirection::Strong, mz_nmm < 0.0)
                .filter(|p| p.d.is_finite() && p.d > 0.0 && p.at.is_finite() && p.at > 0.0)
                .ok_or("最大曲げモーメントを生じる位置の引張側の有効せいを確認できません")?;
            let depth_mm = if mz_nmm < 0.0 && slab.area_mm2 > 0.0 {
                (props.at * props.d + slab.first_moment_mm3) / (props.at + slab.area_mm2)
            } else {
                props.d
            };
            if !depth_mm.is_finite() || depth_mm <= 0.0 {
                return Err("最大曲げモーメントを生じる位置の有効せいが不正です".into());
            }
            let alpha = if extrema.max_qy_n == 0.0 {
                1.0
            } else {
                (4.0 / (1.0 + (abs_max_nmm / depth_mm) / extrema.max_qy_n)).clamp(1.0, 2.0)
            };
            (alpha, format!(", d={depth_mm:.1} mm"))
        };
        if result
            .as_ref()
            .is_none_or(|previous| alpha < previous.alpha)
        {
            result = Some(BeamShearAlpha {
                alpha,
                detail: format!(
                    "。{method}・{}: 最大 |Qy|={:.1} N, 最大絶対値の Mz={mz_nmm:.1} N·mm{depth}",
                    extrema.range_detail(),
                    extrema.max_qy_n,
                ),
            });
        }
    }
    result.ok_or_else(|| "最大曲げと最大せん断力を確認できません".into())
}

fn short_shear_alpha(
    shape: &SectionShape,
    ctx: &DesignCtx,
    demand_n: f64,
    method: Option<QdMethod>,
    pairs: Option<[[f64; 2]; 2]>,
) -> Result<BeamShearAlpha, String> {
    let response = ctx
        .rc_beam_short_shear
        .as_ref()
        .ok_or("同じ短期荷重状態の部材内断面力を確認できません")?;
    let elastic = || {
        let label = if method.is_some() {
            "QD2"
        } else {
            "解析断面力"
        };
        alpha_from_extrema(
            shape,
            *response.elastic.as_ref().map_err(Clone::clone)?,
            label,
            BeamQd1Slab::default(),
        )
    };
    let mechanism = || {
        let range = response.mechanism.as_ref().map_err(ToString::to_string)?;
        let slab = if ctx.rc_attached.active() {
            BeamQd1Slab::default()
        } else {
            range.slab.ok_or("QD1の床板筋の寄与を確認できません")?
        };
        let qd = ctx.seismic_qd.as_ref().ok_or("QD1の算定条件が未確認です")?;
        if qd.n_mechanism != 1.0 {
            return Err(
                "QD1と同じ両端降伏曲げ・長期荷重項に対応する断面力分布を確認できません".into(),
            );
        }
        let pairs = pairs.ok_or("QD1の両端降伏曲げを確認できません")?;
        let max_sum_nmm = moment_pair_sum_nmm(pairs[0]).max(moment_pair_sum_nmm(pairs[1]));
        let mut result: Option<BeamShearAlpha> = None;
        for pair in pairs
            .into_iter()
            .filter(|&p| moment_pair_sum_nmm(p) == max_sum_nmm)
        {
            let Some(extrema) = range.extrema(pair, demand_n)? else {
                continue;
            };
            let mut alpha = alpha_from_extrema(shape, extrema, "QD1", slab)?;
            alpha.detail.push_str(&format!(", Q0={:.1} N", range.q0_n));
            if result
                .as_ref()
                .is_none_or(|previous| alpha.alpha < previous.alpha)
            {
                result = Some(alpha);
            }
        }
        result.ok_or_else(|| "最大せん断力がQD1と一致する曲げ・せん断分布を確認できません".into())
    };
    match method {
        Some(QdMethod::Qd1) => mechanism(),
        Some(QdMethod::Min) => {
            let qd1 = mechanism()?;
            let qd2 = elastic()?;
            Ok(if qd1.alpha <= qd2.alpha { qd1 } else { qd2 })
        }
        _ => elastic(),
    }
}

pub(super) fn beam_qd1_end_moments(
    shape: &SectionShape,
    rebar_material: Option<&Material>,
    main_rebar_valid: bool,
) -> Result<[f64; 2], String> {
    let sigma_y = rebar_sigma_y_of(rebar_material);
    if !main_rebar_valid || !sigma_y.is_finite() || sigma_y <= 0.0 {
        return Err("QD1用の梁端降伏曲げモーメントに必要な主筋の降伏強度を確定できません".into());
    }

    let magnitude = |tension_is_top, side| {
        let props = axis_props_from_shape(shape, RcDirection::Strong, tension_is_top)
            .ok_or_else(|| format!("QD1用の梁端の{side}引張断面を確定できません"))?;
        let my_nmm =
            sepika_section::rc_capacity::rc_beam_yield_moment_nmm(props.at * sigma_y, props.d);
        if !my_nmm.is_finite() || my_nmm <= 0.0 {
            return Err(format!(
                "QD1用の梁端の{side}引張降伏曲げモーメントを確定できません"
            ));
        }
        Ok(my_nmm)
    };
    Ok([magnitude(true, "上端")?, magnitude(false, "下端")?])
}

/// 梁の断面検定（RC 規準 13条）。強軸曲げ mz とそれに対のせん断 qy のみを扱う。
#[allow(clippy::too_many_arguments)]
pub(crate) fn beam_check(
    forces: &MemberForcesAt,
    mat: &Material,
    ctx: &DesignCtx,
    shape: &SectionShape,
    rebar: &RcBeamRebar,
    fc_raw: f64,
    main_rebar_valid: bool,
    shear_rebar_valid: bool,
    shear_reference_valid: bool,
    section_issue: &mut Option<String>,
    warnings: &mut Vec<Diagnostic>,
) -> CheckOutcome {
    let long_term = ctx.term == LoadTerm::Long;
    let seismic_qd = ctx
        .seismic_qd
        .as_ref()
        .filter(|_| !long_term && !ctx.rc_damage_control);
    let uses_qd1 = seismic_qd.is_some_and(|qd| qd.method != QdMethod::Qd2);
    let bond_rebar_supported = super::bond::deformed_bar(rebar.main_dia, ctx, main_rebar_valid);
    let allow = rc_allow(
        fc_raw,
        mat.concrete_class,
        shear_rebar_valid.then(|| shear_rebar_grade(ctx.shear_rebar_material.as_ref())),
        long_term,
    );

    let tension_is_top = if forces.mz.is_some_and(|mz| mz < 0.0) {
        true
    } else if forces.mz.is_some_and(|mz| mz > 0.0) {
        false
    } else {
        let at_top = axis_props_from_shape(shape, RcDirection::Strong, true).map(|p| p.at);
        let at_bottom = axis_props_from_shape(shape, RcDirection::Strong, false).map(|p| p.at);
        match (at_top, at_bottom) {
            (Some(t), Some(b)) => t < b,
            (Some(_), None) => true,
            _ => false,
        }
    };
    let mut props = axis_props_from_shape(shape, RcDirection::Strong, tension_is_top)
        .expect("梁の断面諸元を算定できる形状のみ来る");
    let info =
        rebar_info_from_shape(shape, tension_is_top).expect("梁の鉄筋情報を算定できる形状のみ来る");
    let grade = main_rebar_grade(ctx.rebar_material.as_ref());
    let ft = rebar_allowable_tension(grade, info.main_dia.designation_or_diameter_mm(), long_term)
        .filter(|_| main_rebar_valid);
    let mut components = Vec::new();
    if let Some(ft) = ft {
        match bending_component(forces, ctx, shape, ft, &allow, warnings) {
            Ok(bending) => components.push(bending),
            Err(reason) => {
                let direction = if forces.mz.is_none() {
                    ""
                } else if tension_is_top {
                    "（負曲げ）"
                } else {
                    "（正曲げ）"
                };
                *section_issue = Some(format!("RC 梁曲げ検定不能{direction}: {reason}"));
            }
        }
    }

    let span = ctx
        .shear_span
        .or_else(|| Some((forces.mz?.abs(), forces.qy?.abs())));
    let valid_tension_props = [props.b, props.d, props.j, props.at, fc_raw]
        .into_iter()
        .all(|value| value.is_finite() && value > 0.0);
    let mut moment_pairs = None;
    let recovered_q0 = if ctx.rc_attached.active() {
        None
    } else {
        ctx.rc_beam_short_shear
            .as_ref()
            .map(|span| span.mechanism.as_ref().map(|mechanism| mechanism.q0_n))
    };
    let exterior_load_hold = matches!(
        recovered_q0,
        Some(Err(
            sepika_element::frame::member_load::StrongSpanIssue::ExteriorLoadTransfer
        ))
    );

    let mut opening_issue = None;
    let mut adjusted;
    let seismic_qd = match seismic_qd {
        Some(qd) if ctx.rc_attached.active() && uses_qd1 => {
            adjusted = qd.clone();
            adjusted.q_simple =
                super::design_shear::gravity_component(qd, forces.pos, 1).map(f64::abs);
            match ctx.rc_attached.span(0, qd.clear_length) {
                Ok(span) => {
                    adjusted.clear_length = span;
                }
                Err(reason) => opening_issue = Some(reason),
            }
            Some(&adjusted)
        }
        other => other,
    };
    let demand = if ctx.rc_beam_missing_seismic_gravity {
        *section_issue = combine_incomplete_reasons(
            section_issue.take(),
            Some("地震時の安全確保に必要な同じ荷重状態の重力参照断面力がありません"),
        );
        None
    } else if !shear_reference_valid {
        None
    } else if let Some(qd) = seismic_qd {
        let mechanism_issue = opening_issue.or(ctx.rc_beam_qd1_issue.as_deref()).or(
            (exterior_load_hold && ctx.rc_beam_qd1_slab_unverified)
                .then_some("QD1の床板筋の寄与を確認できません"),
        );
        let demand = super::beam_design_shear(
            qd,
            forces.pos,
            forces.qy,
            mechanism_issue,
            recovered_q0,
            || {
                let pairs = beam_qd1_end_pairs(shape, ctx, main_rebar_valid)?;
                moment_pairs = Some(pairs);
                Ok(moment_pair_sum_nmm(pairs[0]).max(moment_pair_sum_nmm(pairs[1])))
            },
        );
        match demand {
            Ok((lower_bound_n, QdMethod::Qd1 | QdMethod::Min))
                if ctx.rc_beam_short_shear.is_some() && ctx.rc_beam_qd1_slab_unverified =>
            {
                *section_issue = combine_incomplete_reasons(
                    section_issue.take(),
                    Some(&format!(
                        "QD1の床板筋の寄与を確認できません（梁本体によるQD1の下限={lower_bound_n:.1} N）"
                    )),
                );
                None
            }
            Ok((demand_n, method)) => Some((demand_n, Some(method))),
            Err(reason) => {
                *section_issue = combine_incomplete_reasons(section_issue.take(), Some(&reason));
                None
            }
        }
    } else {
        forces.qy.map(|qy| (qy.abs(), None))
    }
    .filter(|_| forces.mz.is_some());
    let adopted_qd = demand.map(|(demand_n, _)| demand_n);
    let concrete_only = long_term && !ctx.rc_beam_allows_long_shear_cracking;
    let mut three_point_used = false;
    let (alpha, alpha_detail) = if ctx.rc_attached.active()
        && matches!(demand, Some((_, Some(QdMethod::Qd1 | QdMethod::Min))))
    {
        (
            Some(1.),
            "。壁付き梁の解析長期せん断力を使い、第15条はαの下限で評価".into(),
        )
    } else if ctx.rc_beam_checks.three_point_shear {
        three_point_used = true;
        match ctx
            .rc_beam_envelope
            .unwrap_or(Err("3点略算の部材断面力がありません"))
        {
            Ok((m, q)) => (
                Some(shear_alpha(m, q, props.d, 2.)),
                format!(
                    "。照合用3点略算 M={m:.1} N·mm、Q={q:.1} N、d={:.2} mm",
                    props.d
                ),
            ),
            Err(reason) => {
                *section_issue = combine_incomplete_reasons(section_issue.take(), Some(reason));
                (None, String::new())
            }
        }
    } else if let Some(response) = &ctx.rc_beam_long_shear {
        match response.as_ref().map_err(Clone::clone).and_then(|extrema| {
            alpha_from_extrema(shape, *extrema, "長期解析断面力", BeamQd1Slab::default())
        }) {
            Ok(input) => (Some(input.alpha), input.detail),
            Err(reason) => {
                *section_issue = combine_incomplete_reasons(
                    section_issue.take(),
                    Some(&format!("RC 梁長期せん断検定不能: {reason}")),
                );
                (None, String::new())
            }
        }
    } else if ctx.rc_beam_short_shear.is_some() {
        match demand.map(|(q, method)| short_shear_alpha(shape, ctx, q, method, moment_pairs)) {
            Some(Ok(input)) => (Some(input.alpha), input.detail),
            Some(Err(reason)) => {
                let candidate = match demand {
                    Some((q, Some(QdMethod::Qd1))) => format!("（式によるQD1候補={q:.1} N）"),
                    _ => String::new(),
                };
                *section_issue = combine_incomplete_reasons(
                    section_issue.take(),
                    Some(&format!("RC 梁せん断検定不能: {reason}{candidate}")),
                );
                (None, String::new())
            }
            None => (None, String::new()),
        }
    } else {
        let alpha = span
            .filter(|(m, q)| m.is_finite() && q.is_finite())
            .map(|(m, q)| shear_alpha(m, q, props.d, 2.0));
        (alpha, "。保存点による試算（部材内極値の照合なし）".into())
    };
    let shear_input_issue = if forces.qy.is_none() && (adopted_qd.is_none() || span.is_none()) {
        Some("RC 梁せん断検定不能: 解析せん断力Qyが欠落しています")
    } else if forces.mz == Some(0.0)
        && props.at <= 0.0
        && adopted_qd.map_or(forces.qy.is_some_and(|qy| qy != 0.0) || uses_qd1, |q| {
            q > 0.0
        })
    {
        Some("RC 梁せん断検定不能: 引張側に主筋がなく有効せいを確定できません")
    } else {
        None
    };
    if let Some(reason) = shear_input_issue {
        *section_issue = combine_incomplete_reasons(section_issue.take(), Some(reason));
    }
    // 間隔の診断を先に追加すると、間隔を使わない QD1 も未算定になる。
    let check_stirrup_spacing = info.shear_pitch.is_finite();
    let has_stirrups = info.shear_legs > 0 && info.shear_dia.area_mm2() > 0.0;
    let stirrup_effect_available = check_stirrup_spacing || !has_stirrups;
    if !check_stirrup_spacing {
        *section_issue = combine_incomplete_reasons(
            section_issue.take(),
            Some("RC 梁検定: あばら筋間隔が非有限です"),
        );
        if !has_stirrups {
            props.pw = 0.0;
        }
    }
    let qa = alpha.and_then(|alpha| {
        if concrete_only {
            Some(props.b * props.j * alpha * allow.fs)
        } else if stirrup_effect_available && props.pw.is_finite() {
            shear_capacity(
                &props,
                &allow,
                Some(alpha),
                ctx.term,
                ctx.rc_damage_control,
                false,
            )
        } else {
            None
        }
    });
    let qa = qa.filter(|qa| qa.is_finite() && *qa > 0.0);
    let (qa, wall_detail) =
        super::attached::select_shear(ctx, 0, &props, &allow, mat, qa, section_issue);
    let qd2_fallback = seismic_qd.is_some_and(|qd| qd.method == QdMethod::Min)
        && exterior_load_hold
        && !ctx.rc_beam_qd1_slab_unverified;
    let q_design = adopted_qd.filter(|_| valid_tension_props && (!qd2_fallback || qa.is_some()));
    if qd2_fallback && q_design.is_none() {
        *section_issue = combine_incomplete_reasons(
            section_issue.take(),
            Some("内法外の荷重伝達を確認できずQD1用Q0を算定できません。QD2単独に必要な同断面の検定条件も不足しています"),
        );
    }
    if let Some(((q_design, qa), alpha)) = q_design.zip(qa).zip(alpha) {
        let yield_detail = if let (Some(qd), Some(pairs)) = (
            seismic_qd,
            moment_pairs.filter(|_| ctx.rc_attached.active()),
        ) {
            warnings.push(Diagnostic::warning(
                "D07036",
                "壁付き梁の初降伏に床筋を含めず、QD1を過小評価する場合があります。",
            ));
            let span = qd.clear_length;
            let sum = moment_pair_sum_nmm(pairs[0]).max(moment_pair_sum_nmm(pairs[1]));
            format!("。壁付き初降伏、内法 {span:.1} mm、ΣMy={sum:.1} N·mm。床筋を除くためQD1を過小評価する場合あり")
        } else {
            String::new()
        };
        if three_point_used {
            warnings.push(Diagnostic::warning("D07034","せん断の3点略算を使用しました。途中の曲げの極値や割増の影響で許容せん断力を過大評価する場合があります。"));
        }
        if qd2_fallback {
            warnings.push(Diagnostic::warning(
                "D07037",
                "内法外の荷重伝達を確認できずQD1用Q0は未算定です。QD2単独を採用しました。",
            ));
        }
        let demand_label = if seismic_qd.is_some() { "QD" } else { "|Q|" };
        let methods = [demand.and_then(|(_, method)| method), None];
        let reinforcement = if concrete_only {
            "（式(15.1)）".to_owned()
        } else if long_term {
            format!(", pw={:.5}（式(15.2)）", props.pw)
        } else {
            format!(", pw={:.5}", props.pw)
        };
        components.push(CheckComponent {
            section: crate::SectionCheck::rc_shear(
                forces,
                seismic_qd,
                [Some(q_design), None],
                [Some(qa), None],
                methods,
            ),
            kind: CheckKind::Shear,
            ratio: q_design / qa,
            detail: format!(
                "QA={qa:.1} N, {demand_label}={q_design:.1} N, α={alpha:.3}{reinforcement}"
            ) + &super::design_shear::qd2_note(seismic_qd, methods)
                + &alpha_detail
                + &wall_detail
                + &yield_detail
                + if qd2_fallback {
                    "。QD2単独を採用（QD1用Q0は内法外の荷重伝達を確認できないため未算定）"
                } else {
                    ""
                }
                + &if uses_qd1
                    && ctx.rc_beam_short_shear.is_none()
                    && ctx.rc_beam_qd1_slab_unverified
                {
                    warnings.push(Diagnostic::warning(
                        "D07020",
                        crate::RC_BEAM_QD1_SLAB_WARNING,
                    ));
                    format!("。警告: {}", crate::RC_BEAM_QD1_SLAB_WARNING)
                } else {
                    String::new()
                },
        });
    }

    if main_rebar_valid && bond_rebar_supported && !ctx.rc_beam_checks.average_only {
        match super::bond::flexural_check(forces, ctx, shape, fc_raw, mat.concrete_class) {
            Ok(c) => components.push(c),
            Err(e) => {
                *section_issue = combine_incomplete_reasons(
                    section_issue.take(),
                    Some(&format!("RC 梁曲げ付着未算定: {e}")),
                )
            }
        }
    }
    let bond = if bond_rebar_supported {
        super::bond::check(forces, ctx, shape, &allow, fc_raw, mat.concrete_class)
    } else {
        Err("異形主筋の種類を確認できません".into())
    };
    let mut detail = format!(
        "at={:.1} mm², d={:.1} mm, j={:.1} mm",
        props.at, props.d, props.j
    );
    match bond {
        Ok(component) => components.push(component),
        Err(reason) => {
            let reason = format!("RC 梁付着検定未算定: {reason}");
            *section_issue = combine_incomplete_reasons(section_issue.take(), Some(&reason));
        }
    }
    let basis = if ctx.rc_attached.active() {
        "RC規準19条・15条・16条（壁付き梁）"
    } else {
        "RC 規準13条・15条・16条（梁の曲げ・せん断・付着）"
    }
    .to_string();
    if ctx.has_member_end_sections || super::provisions::is_member_level_station(forces.pos) {
        if let Some(provisions) =
            super::provisions::beam_provisions(shape, ctx.kind == crate::MemberKind::Girder)
        {
            components.extend(provisions.determined.provision_component());
            detail.push_str(&provisions.determined.warning_suffix());
            if let Some(reason) = provisions.unverified_detail() {
                detail.push_str(&format!("。{reason}"));
            }
        }
    }

    CheckOutcome::Checked(CheckResult {
        basis,
        detail,
        components,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rc::tests::{ctx_beam, make_material, make_section, rc_beam_shape};
    use crate::DesignCheck;
    use sepika_core::section_shape::SectionShape;
    use sepika_core::units::ConcreteClass;

    fn make_material_class(fc: f64, grade: &str, class: ConcreteClass) -> Material {
        Material {
            concrete_class: class,
            ..make_material(fc, grade)
        }
    }

    fn checked_beam(
        forces: &MemberForcesAt,
        mat: &Material,
        ctx: &DesignCtx,
        shape: &SectionShape,
    ) -> CheckResult {
        let SectionShape::RcBeamRect { rebar, .. } = shape else {
            unreachable!()
        };
        beam_check(
            forces,
            mat,
            ctx,
            shape,
            rebar,
            24.0,
            true,
            true,
            true,
            &mut None,
            &mut vec![],
        )
        .unwrap_checked()
    }

    #[test]
    fn 配筋標準の横あき不足を表示して本数を維持する() {
        use sepika_core::section_shape::{RebarSize, StandardRebar::*};
        let mut shape = rc_beam_shape(350., 700., 5, 22., 1, 40., 13., 200., 2);
        let SectionShape::RcBeamRect { rebar, .. } = &mut shape else {
            unreachable!()
        };
        rebar.main_dia = RebarSize::Standard(D22);
        rebar.stirrup.dia = RebarSize::Standard(D13);
        rebar.top = vec![5];
        rebar.bottom = vec![2];
        let forces = MemberForcesAt::from_local(0.5, [0., 10000., 0., 0., 0., -1e6]).unwrap();
        let result = checked_beam(
            &forces,
            &make_material(24., "SD345"),
            &ctx_beam(LoadTerm::Short),
            &shape,
        );
        assert!(result
            .components
            .iter()
            .any(|c| c.kind == CheckKind::Provision
                && c.ratio > 1.
                && c.detail.contains("53.50 mm < 59.0 mm")));
        assert!(result
            .components
            .iter()
            .any(|c| c.kind == CheckKind::FlexuralBond && c.detail.contains("Σψ=349.00 mm")));
    }

    #[test]
    fn 上下の主筋が接近する場合も配筋標準の中心間隔を確認する() {
        use sepika_core::section_shape::{RebarSize, StandardRebar::*};
        for (depth, short) in [(194., true), (195., false)] {
            let mut shape = rc_beam_shape(350., depth, 2, 22., 1, 40., 13., 80., 2);
            let SectionShape::RcBeamRect { rebar, .. } = &mut shape else {
                unreachable!()
            };
            rebar.main_dia = RebarSize::Standard(D22);
            rebar.stirrup.dia = RebarSize::Standard(D13);
            let provision = crate::rc::provisions::beam_provisions(&shape, true).unwrap();
            assert_eq!(
                provision
                    .determined
                    .errors
                    .iter()
                    .any(|s| s.contains("上下の主筋中心間隔")),
                short
            );
        }
    }

    #[test]
    fn test_beam_check_seismic_qd_increases_shear_ratio() {
        use crate::{QdMethod, SeismicQd};
        // 短期・地震時: QL=20kN、当該組合せ Q=60kN → QE=40kN、
        // QD2 = 20+1.5×40 = 80kN（QD1 は ΣMy が大きく効かないよう長スパン）。
        let mat = make_material(24.0, "SD345");
        let shape = rc_beam_shape(400.0, 700.0, 6, 22.0, 1, 40.0, 10.0, 100.0, 2);
        let forces = MemberForcesAt {
            pos: 0.0,
            n: Some(0.0),
            qy: Some(60_000.0),
            qz: Some(0.0),
            mx: Some(0.0),
            my: Some(0.0),
            mz: Some(10.0e6),
        };
        let ctx_plain = DesignCtx {
            length: 6000.0,
            clear_length: Some(6000.0),
            rc_damage_control: false,
            ..ctx_beam(LoadTerm::Short)
        };
        let base = checked_beam(&forces, &mat, &ctx_plain, &shape);
        let ctx_qd = DesignCtx {
            seismic_qd: Some(SeismicQd {
                long_at: vec![(
                    0.0,
                    [
                        Some(0.0),
                        Some(20_000.0),
                        Some(0.0),
                        Some(0.0),
                        Some(0.0),
                        Some(0.0),
                    ],
                )],
                n_factor: 1.5,
                n_mechanism: 1.0,
                q_simple: None,
                clear_length: 6000.0,
                method: QdMethod::Qd2,
            }),
            ..ctx_plain
        };
        let with_qd = checked_beam(&forces, &mat, &ctx_qd, &shape);
        // QD=80kN > 解析値 60kN なのでせん断検定比が 4/3 倍になる
        // （曲げ・付着が支配しない前提の内力設定）。
        assert!(
            with_qd.ratio() > base.ratio(),
            "with_qd={} <= base={}",
            with_qd.ratio(),
            base.ratio()
        );
    }

    #[test]
    fn test_beam_moment_light_reinforcement_tension_governs() {
        let shape = rc_beam_shape(300.0, 600.0, 4, 19.0, 1, 40.0, 10.0, 100.0, 2);
        let props = crate::rc::section_props::axis_props_from_shape(
            &shape,
            crate::ultimate::rc_props::RcDirection::Strong,
            false,
        )
        .unwrap();
        let ft = rebar_allowable_tension("SD345", 19.0, true).unwrap();
        let fc = super::super::concrete_allowable_compression(24.0, true);
        let n_ratio = super::super::young_ratio_n(24.0).unwrap();
        let bm = beam_moment_capacity(&props, ft, fc, n_ratio).unwrap();

        // 直径19 mmの主筋4本、長期許容引張応力度215 N/mm²、応力中心間距離472.9375 mm。
        let expected_ma_t_n_mm = 115_318_579.961_746_83;
        assert!((bm.ma_t - expected_ma_t_n_mm).abs() < 1e-6);
        assert!(bm.ma_t <= bm.ma_c, "軽配筋では MA_t が支配するはず");
        assert!((bm.ma - bm.ma_t).abs() < 1e-6);
    }

    #[test]
    fn test_beam_moment_heavy_reinforcement_compression_governs() {
        let shape = rc_beam_shape(400.0, 600.0, 4, 25.0, 2, 40.0, 10.0, 100.0, 2);
        let props = crate::rc::section_props::axis_props_from_shape(
            &shape,
            crate::ultimate::rc_props::RcDirection::Strong,
            false,
        )
        .unwrap();
        let ft = rebar_allowable_tension("SD345", 32.0, true).unwrap();
        let fc = super::super::concrete_allowable_compression(24.0, true);
        let n_ratio = super::super::young_ratio_n(24.0).unwrap();
        let bm = beam_moment_capacity(&props, ft, fc, n_ratio).unwrap();

        assert!(bm.ma_c < bm.ma_t, "過大配筋では MA_c が支配するはず");
        assert!((bm.ma - bm.ma_c).abs() < 1e-6);
    }

    #[test]
    fn test_beam_mid_with_unverified_slab_keeps_rectangular_capacity() {
        let shape = rc_beam_shape(400.0, 600.0, 4, 25.0, 2, 40.0, 10.0, 100.0, 2);
        let mat = make_material(24.0, "SD345");
        let forces = MemberForcesAt {
            pos: 0.5,
            n: Some(0.0),
            qy: Some(1_000.0), // 曲げ支配にするためせん断を小さく
            qz: Some(0.0),
            mx: Some(0.0),
            my: Some(0.0),
            mz: Some(50_000_000.0),
        };
        let ctx_plain = DesignCtx {
            term: LoadTerm::Long,
            kind: crate::MemberKind::Girder,
            length: 6000.0,
            beam_has_slab: false,
            ..Default::default()
        };
        let ctx_slab = DesignCtx {
            term: LoadTerm::Long,
            kind: crate::MemberKind::Girder,
            length: 6000.0,
            beam_has_slab: true,
            ..Default::default()
        };
        let r0 = checked_beam(&forces, &mat, &ctx_plain, &shape);
        let r1 = checked_beam(&forces, &mat, &ctx_slab, &shape);
        let bend0 = r0
            .components
            .iter()
            .find(|c| c.kind == crate::CheckKind::Bending)
            .unwrap()
            .ratio;
        let bend1 = r1
            .components
            .iter()
            .find(|c| c.kind == crate::CheckKind::Bending)
            .unwrap()
            .ratio;
        assert_eq!(bend1, bend0);
        assert!(r1.components[0]
            .detail
            .contains("スラブの取付き・一体性を確認できない"));
    }

    #[test]
    fn test_beam_check_trait_reports_ratio_basis_components_and_details() {
        let shape = rc_beam_shape(300.0, 600.0, 4, 19.0, 1, 40.0, 10.0, 100.0, 2);
        let sec = make_section(shape);
        let mat = make_material(24.0, "SD345");
        let ctx = ctx_beam(LoadTerm::Long);
        let forces = MemberForcesAt {
            pos: 0.0,
            n: Some(0.0),
            qy: Some(20_000.0),
            qz: Some(0.0),
            mx: Some(0.0),
            my: Some(0.0),
            mz: Some(30_000_000.0),
        };
        let design = crate::rc::RcDesign;
        let result = design.check(&forces, &sec, &mat, &ctx).unwrap_checked();
        assert!(result.ratio() > 0.0);
        assert!(result.basis.contains("13条"));

        assert!(!result.components.is_empty());
        assert!(result
            .components
            .iter()
            .any(|c| c.kind == crate::CheckKind::Bending));
        assert!(result
            .components
            .iter()
            .any(|c| c.kind == crate::CheckKind::Shear));

        let bending = result
            .components
            .iter()
            .find(|c| c.kind == crate::CheckKind::Bending)
            .expect("Bending component が存在するはず");
        let shear = result
            .components
            .iter()
            .find(|c| c.kind == crate::CheckKind::Shear)
            .expect("Shear component が存在するはず");
        assert!(bending.detail.contains("MA_t="));
        assert!(!shear.detail.contains("MA_t="));
        assert!(shear.detail.contains("QA="));
        assert!(!bending.detail.contains("QA="));
        assert!(result.detail.contains("at="));
    }

    #[test]
    fn test_beam_check_lightweight_reduces_capacity() {
        let shape = rc_beam_shape(300.0, 600.0, 4, 19.0, 1, 40.0, 10.0, 100.0, 2);
        let sec = make_section(shape);
        let mat_n = make_material(24.0, "SD345");
        let mat_l = make_material_class(24.0, "SD345", ConcreteClass::Lightweight1);
        let ctx = ctx_beam(LoadTerm::Short);
        let forces = MemberForcesAt {
            pos: 0.5,
            n: Some(0.0),
            qy: Some(300_000.0),
            qz: Some(0.0),
            mx: Some(0.0),
            my: Some(0.0),
            mz: Some(5_000_000.0),
        };
        let design = crate::rc::RcDesign;
        let r_n = design.check(&forces, &sec, &mat_n, &ctx).unwrap_checked();
        let outcomes = design
            .check_outcomes(&forces, &sec, &mat_l, &ctx)
            .collect::<Vec<_>>();
        let [CheckOutcome::Checked(r_l), CheckOutcome::Skipped { reason }] = outcomes.as_slice()
        else {
            panic!("{outcomes:?}");
        };
        assert!(reason.contains("普通コンクリート"));
        assert!(
            r_l.ratio() > r_n.ratio(),
            "軽量1種は許容応力度低減により検定比が大きくなるはず: normal={}, light={}",
            r_n.ratio(),
            r_l.ratio()
        );
    }

    #[test]
    fn test_beam_check_provision_error_on_cover() {
        let shape = rc_beam_shape(300.0, 600.0, 4, 19.0, 1, 20.0, 10.0, 100.0, 2);
        let sec = make_section(shape);
        let mat = make_material(24.0, "SD345");
        let ctx = ctx_beam(LoadTerm::Long);
        let forces = MemberForcesAt {
            pos: 0.5,
            n: Some(0.0),
            qy: Some(0.0),
            qz: Some(0.0),
            mx: Some(0.0),
            my: Some(0.0),
            mz: Some(1_000_000.0),
        };
        let result = crate::rc::RcDesign
            .check(&forces, &sec, &mat, &ctx)
            .unwrap_checked();
        assert!(result
            .components
            .iter()
            .any(|c| c.kind == crate::CheckKind::Provision));
        assert!(!result.ok());
    }

    #[test]
    fn test_beam_mid_negative_with_slab_keeps_min_ma() {
        let shape = rc_beam_shape(400.0, 600.0, 4, 25.0, 2, 40.0, 10.0, 100.0, 2);
        let mat = make_material(24.0, "SD345");
        let forces = MemberForcesAt {
            pos: 0.5,
            n: Some(0.0),
            qy: Some(1_000.0),
            qz: Some(0.0),
            mx: Some(0.0),
            my: Some(0.0),
            mz: Some(-50_000_000.0),
        };
        let ctx_plain = DesignCtx {
            term: LoadTerm::Long,
            kind: crate::MemberKind::Girder,
            length: 6000.0,
            beam_has_slab: false,
            ..Default::default()
        };
        let ctx_slab = DesignCtx {
            term: LoadTerm::Long,
            kind: crate::MemberKind::Girder,
            length: 6000.0,
            beam_has_slab: true,
            ..Default::default()
        };
        let r0 = checked_beam(&forces, &mat, &ctx_plain, &shape);
        let r1 = checked_beam(&forces, &mat, &ctx_slab, &shape);
        let bend0 = r0
            .components
            .iter()
            .find(|c| c.kind == crate::CheckKind::Bending)
            .unwrap()
            .ratio;
        let bend1 = r1
            .components
            .iter()
            .find(|c| c.kind == crate::CheckKind::Bending)
            .unwrap()
            .ratio;
        assert!(
            (bend0 - bend1).abs() < 1e-12,
            "負曲げではスラブの有無で曲げ検定比が変わらないはず: {bend0} vs {bend1}"
        );
    }

    #[test]
    fn test_beam_check_trait_reports_ratio_basis_components_and_details_includes_bond_detail() {
        let shape = rc_beam_shape(300.0, 600.0, 4, 19.0, 1, 40.0, 10.0, 100.0, 2);
        let sec = make_section(shape);
        let mat = make_material(24.0, "SD345");
        let mut ctx = ctx_beam(LoadTerm::Short);
        ctx.length = 3000.0;
        ctx.clear_length = Some(3000.0);
        let forces = MemberForcesAt {
            pos: 0.0,
            n: Some(0.0),
            qy: Some(20_000.0),
            qz: Some(0.0),
            mx: Some(0.0),
            my: Some(0.0),
            mz: Some(30_000_000.0),
        };
        let design = crate::rc::RcDesign;
        let result = design.check(&forces, &sec, &mat, &ctx).unwrap_checked();
        assert!(crate::full_detail(&result).contains("ld="));
        assert!(crate::full_detail(&result).contains("付着検定比"));
        assert!(result
            .components
            .iter()
            .any(|c| c.kind == crate::CheckKind::Bond));
    }

    #[test]
    fn test_beam_check_bond_skipped_without_length_regression() {
        let shape = rc_beam_shape(300.0, 600.0, 4, 19.0, 1, 40.0, 10.0, 100.0, 2);
        let sec = make_section(shape);
        let mat = make_material(24.0, "SD345");
        let ctx = DesignCtx {
            clear_length: None,
            ..ctx_beam(LoadTerm::Long)
        };
        let forces = MemberForcesAt {
            pos: 0.0,
            n: Some(0.0),
            qy: Some(0.0),
            qz: Some(0.0),
            mx: Some(0.0),
            my: Some(0.0),
            mz: Some(1_000_000.0),
        };
        let design = crate::rc::RcDesign;
        assert!(matches!(
            design.check(&forces, &sec, &mat, &ctx),
            CheckOutcome::Skipped { reason } if reason.contains("内法長さを確認できません")
        ));
    }

    #[test]
    fn test_beam_bond_detail_uses_bending_sign_and_position_independently() {
        let shape = rc_beam_shape(300.0, 600.0, 4, 19.0, 1, 40.0, 10.0, 100.0, 2);
        let sec = make_section(shape);
        let mat = make_material(24.0, "SD345");
        let mut ctx = ctx_beam(LoadTerm::Long);
        ctx.length = 3000.0;
        ctx.clear_length = Some(3000.0);
        for (pos, mz, expected) in [
            (0.0, -30.0e6, "上側1段目（表6.3の上端筋）"),
            (0.5, -30.0e6, "上側1段目（表6.3の上端筋）"),
            (0.0, 30.0e6, "下側1段目（表6.3のその他の鉄筋）"),
            (0.5, 30.0e6, "下側1段目（表6.3のその他の鉄筋）"),
        ] {
            let forces = MemberForcesAt {
                pos,
                n: Some(0.0),
                qy: Some(20_000.0),
                qz: Some(0.0),
                mx: Some(0.0),
                my: Some(0.0),
                mz: Some(mz),
            };
            let result = crate::RcDesign
                .check(&forces, &sec, &mat, &ctx)
                .unwrap_checked();
            let detail = result
                .components
                .iter()
                .find(|c| c.kind == CheckKind::Bond)
                .expect("Bond component")
                .detail
                .clone();
            assert!(detail.contains(expected), "{detail}");
        }
    }

    #[test]
    fn test_beam_bond_accepts_numeric_diameter_with_deformed_or_custom_rebar_grade() {
        let shape = rc_beam_shape(300.0, 600.0, 4, 19.0, 1, 40.0, 10.0, 100.0, 2);
        let sec = make_section(shape);
        let mut ctx = ctx_beam(LoadTerm::Long);
        ctx.length = 3000.0;
        ctx.clear_length = Some(3000.0);
        let forces = MemberForcesAt {
            pos: 0.5,
            n: Some(0.0),
            qy: Some(20_000.0),
            qz: Some(0.0),
            mx: Some(0.0),
            my: Some(0.0),
            mz: Some(30.0e6),
        };
        let mut detail = |grade: &str| {
            ctx.rebar_material = Some(crate::rc::tests::make_rebar_material(grade, 235.0));
            crate::RcDesign
                .check(&forces, &sec, &make_material(24.0, grade), &ctx)
                .unwrap_checked()
                .components
                .iter()
                .find(|c| c.kind == CheckKind::Bond)
                .expect("Bond component")
                .detail
                .clone()
        };
        assert!(detail("SD345").contains("0.8fa=1.8480"));
        assert!(detail("任意名称").contains("0.8fa=1.8480"));
    }
}
