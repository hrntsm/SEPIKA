use std::collections::HashSet;

use crate::design_load::{DesignLoad, LoadDuration, MemberDesignLoad};
use crate::LoadTerm;
use sepika_core::adjacency::NodeAdjacency;
use sepika_core::dof::Dof;
use sepika_core::face_distance::{girder_clear_span_faces, girder_column_faces, GirderSpanFace};
use sepika_core::ids::{ElemId, LoadCaseId, NodeId};
use sepika_core::model::{
    Constraint, ElementData, ElementKind, EndCondition, FrameSectionUse, Model, PlateAssignment,
};
use sepika_core::section_shape::SectionShape;
use sepika_core::units::ConcreteClass;
use sepika_element::frame::beam::{rc_girder_gross_inertia, BeamElement, MemberForces};
use sepika_element::frame::member_load::LoadedFrameSection;
use sepika_load::floor::response::Polynomial;
use sepika_load::slab_load;
use sepika_solver::common::member_response::StaticMemberLoads;

use super::Deflection;

pub(crate) enum RcDeflection {
    NotRequired(String),
    Calculated(Deflection, &'static str),
}

pub(crate) enum RcDeflectionError {
    Applicability(String),
    Calculation(String),
}

impl RcDeflectionError {
    pub(crate) fn detail(self) -> String {
        match self {
            Self::Applicability(reason) => format!("長期たわみ計算要否 未判定（{reason}）"),
            Self::Calculation(reason) => {
                format!("長期たわみ計算が必要。長期たわみ未算定（{reason}）")
            }
        }
    }
}

pub(crate) struct RcDeflectionLoads<'a> {
    floor_girders: Result<HashSet<ElemId>, String>,
    member_loads: Result<&'a StaticMemberLoads<'a>, String>,
}

impl<'a> RcDeflectionLoads<'a> {
    pub(crate) fn new(
        model: &Model,
        combination_id: sepika_core::ids::LoadCombinationId,
        solved_terms: Result<&[(LoadCaseId, f64)], &str>,
        verified: Option<&MemberDesignLoad<'_>>,
        beam_loads: &'a Result<StaticMemberLoads<'a>, &'static str>,
    ) -> Self {
        let member_loads = solved_terms.map_err(str::to_owned).and_then(|terms| {
            let resolved;
            let load = match verified {
                Some(load) if load.combination().is_some_and(|c| c.id == combination_id) => load,
                _ => {
                    resolved = MemberDesignLoad::resolve(
                        model,
                        Ok(DesignLoad::Combination(combination_id)),
                        LoadTerm::Long,
                    );
                    &resolved
                }
            };
            if load.state()?.duration != LoadDuration::Long {
                return Err("選択した荷重組合せは長期ではありません".into());
            }
            if terms != load.terms() {
                return Err(
                    "選択した長期荷重組合せと保存した断面力の荷重ケース・係数が一致しません".into(),
                );
            }
            beam_loads.as_ref().map_err(|&reason| reason.to_owned())
        });
        Self {
            floor_girders: floor_girders(model),
            member_loads,
        }
    }

    pub(crate) fn check(
        &self,
        model: &Model,
        adjacency: &NodeAdjacency,
        member: &ElementData,
        shape: &SectionShape,
        forces: &MemberForces,
    ) -> Result<RcDeflection, RcDeflectionError> {
        use RcDeflectionError::{Applicability, Calculation};

        let floor_girders = self
            .floor_girders
            .as_ref()
            .map_err(|reason| Applicability(reason.clone()))?;
        if !floor_girders.contains(&member.id) {
            return Ok(RcDeflection::NotRequired(
                "長期たわみ照査 対象外（床板を支持しない梁）".into(),
            ));
        }
        let SectionShape::RcBeamRect { b, d, .. } = *shape else {
            return Err(Applicability("長方形RC梁の断面を確認できません".into()));
        };
        if model.element_material(member).is_some_and(|material| {
            matches!(
                material.concrete_class,
                ConcreteClass::Lightweight1 | ConcreteClass::Lightweight2
            )
        }) {
            return Err(Applicability(
                "軽量コンクリート梁の長期たわみは別途照査してください".into(),
            ));
        }
        if !d.is_finite() || d <= 0.0 {
            return Err(Applicability("梁せいが正の有限値ではありません".into()));
        }
        let beam = BeamElement::try_new(member, model).map_err(Applicability)?;
        let span = span(model, adjacency, member, &beam).map_err(Applicability)?;
        let depth_span_ratio = d / span.length_mm();
        if depth_span_ratio > 0.1 {
            return Ok(RcDeflection::NotRequired(format!(
                "長期たわみ計算は省略可（D/L={depth_span_ratio:.6} > 1/10, L={:.3} mm{}）",
                span.length_mm(),
                span.reference(),
            )));
        }
        let [lo, hi] = span.bounds_mm;
        let start_mm = beam.rigid.rigid_length_i();
        let end_mm = beam.length - beam.rigid.rigid_length_j();
        let tol_mm = 32.0 * f64::EPSILON * beam.length.max(1.0);
        if lo < start_mm - tol_mm || hi > end_mm + tol_mm {
            return Err(Calculation(format!(
                "内法（i端から{lo:.3}〜{hi:.3} mm{}）に剛域が含まれます。曲げ変形区間は{start_mm:.3}〜{end_mm:.3} mmです",
                span.reference()
            )));
        }
        let inertia_mm4 = rc_girder_gross_inertia(model, member, b, d).map_err(Calculation)?;
        let analysis_inertia_mm4 = sepika_core::section_shape::rectangle_inertia_mm4(b, d)
            * model.slab_attachment(member.id).map_or(1., |s| s.factor());
        if !beam.iz.is_finite() || (beam.iz / analysis_inertia_mm4 - 1.0).abs() > 1e-12 {
            return Err(Calculation(
                "解析の強軸曲げ剛性が梁単体とスラブ取付きの指定から求めた値と一致しません".into(),
            ));
        }
        let ei_n_mm2 = beam.e * inertia_mm4;
        let ga_n = beam.g * beam.as_y;
        if ![ei_n_mm2, ga_n]
            .into_iter()
            .all(|value| value.is_finite() && value > 0.0)
        {
            return Err(Calculation(
                "全断面の曲げ剛性EIと有効せん断剛性GAを確認できません".into(),
            ));
        }
        let loads = self
            .member_loads
            .as_ref()
            .map_err(|reason| Calculation(reason.clone()))?;
        for &(position, _) in &forces.at {
            loads
                .confirm_recorded_section_cut(member, position)
                .map_err(|reason| Calculation(reason.into()))?;
        }
        let response = loads
            .recover_strong_section_response(member, forces)
            .map_err(Calculation)?;
        let value = maximum(&response, span, ei_n_mm2, ga_n).map_err(Calculation)?;
        Ok(RcDeflection::Calculated(value, span.reference()))
    }
}

fn floor_girders(model: &Model) -> Result<HashSet<ElemId>, String> {
    if model.slabs.is_empty() && model.floor_assignment_regions.regions.is_empty() {
        return Ok(HashSet::new());
    }
    if model
        .floor_assignment_regions
        .regions
        .iter()
        .any(|region| region.assignment == PlateAssignment::Unset)
    {
        return Err("床板割当が未確定で荷重伝達先を確認できません".into());
    }
    slab_load::floor_load_receiving_members(model)
        .map_err(|reason| format!("床板または小梁からの荷重伝達先を確認できません。{reason}"))
}

#[derive(Clone, Copy)]
struct Span {
    bounds_mm: [f64; 2],
    fixed_end: Option<usize>,
    extended: [bool; 2],
    local_y_up: f64,
}

impl Span {
    fn reference(self) -> &'static str {
        match self.extended {
            [true, true] => "、両端で柱側面を延長",
            [true, false] => "、i端で柱側面を延長",
            [false, true] => "、j端で柱側面を延長",
            [false, false] => "",
        }
    }

    fn length_mm(self) -> f64 {
        self.bounds_mm[1] - self.bounds_mm[0]
    }
}

fn span(
    model: &Model,
    adjacency: &NodeAdjacency,
    member: &ElementData,
    beam: &BeamElement,
) -> Result<Span, String> {
    let length_mm = beam.length;
    let local_y_up = beam.axis.rot[1][2];
    if member.kind != ElementKind::Beam
        || local_y_up.abs() < 1.0 - 1e-12
        || beam.axis.rot[0][2].abs() > 1e-12
    {
        return Err("水平で強軸曲げが鉛直変形となる単一の弾性梁が必要です".into());
    }
    let [i, j] = beam.nodes;
    let supported = [i, j].map(|node| has_vertical_support(model, adjacency, member.id, node));
    let fixed_end = match supported {
        [true, true] => None,
        [true, false] | [false, true] => {
            let fixed = usize::from(supported[1]);
            let support = model
                .node(beam.nodes[fixed])
                .ok_or("片持ち梁の支持節点がありません")?;
            let needs_rx = beam.axis.rot[2][0].abs() > 1e-12;
            let needs_ry = beam.axis.rot[2][1].abs() > 1e-12;
            let free_node_id = beam.nodes[1 - fixed];
            let free_node = model
                .node(free_node_id)
                .ok_or("片持ち梁の自由節点がありません")?;
            let free_rigid_length =
                [beam.rigid.rigid_length_i(), beam.rigid.rigid_length_j()][1 - fixed];
            if !support.restraint.is_fixed(Dof::Uz)
                || (needs_rx && !support.restraint.is_fixed(Dof::Rx))
                || (needs_ry && !support.restraint.is_fixed(Dof::Ry))
                || beam.end_cond[fixed] != EndCondition::Fixed
                || [Dof::Rx, Dof::Ry]
                    .into_iter()
                    .zip([needs_rx, needs_ry])
                    .any(|(dof, needed)| needed && free_node.restraint.is_fixed(dof))
                || free_node.support_spring.is_some()
                || free_rigid_length != 0.0
                || model.constraints.iter().any(|constraint| match constraint {
                    Constraint::Mpc { master, terms } => {
                        let relevant_dof = |dof| {
                            dof == Dof::Uz
                                || needs_rx && dof == Dof::Rx
                                || needs_ry && dof == Dof::Ry
                        };
                        terms.iter().any(|&(node, dof, factor)| {
                            factor != 0.0
                                && relevant_dof(dof)
                                && (node == free_node_id || *master == free_node_id)
                        })
                    }
                    Constraint::RigidLink {
                        master,
                        slaves,
                        dofs,
                    } => {
                        (*master == free_node_id || slaves.contains(&free_node_id))
                            && (dofs.is_fixed(Dof::Uz)
                                || needs_rx && dofs.is_fixed(Dof::Rx)
                                || needs_ry && dofs.is_fixed(Dof::Ry))
                    }
                    Constraint::RigidDiaphragm { .. } => false,
                })
                || model
                    .elements
                    .iter()
                    .any(|element| element.id != member.id && element.nodes.contains(&free_node_id))
            {
                return Err("片持ち梁の支持端の鉛直・回転拘束または自由端を確認できません。別途照査してください".into());
            }
            Some(fixed)
        }
        [false, false] => return Err("両端支持または固定端の支持条件を確認できません".into()),
    };
    let rigid_lengths_mm = [beam.rigid.rigid_length_i(), beam.rigid.rigid_length_j()];
    let tol_mm = 32.0 * f64::EPSILON * length_mm.max(1.0);
    let mut bounds_mm = [0.0, length_mm];
    let mut extended = [false; 2];
    let no_offsets = member.end_offsets_mm == [[0.0; 3]; 2] && rigid_lengths_mm == [0.0; 2];
    if fixed_end.is_none() || !no_offsets {
        let faces = if fixed_end.is_none() {
            girder_clear_span_faces(model, member, adjacency)
        } else {
            girder_column_faces(model, member, adjacency).map(|faces| {
                faces.map(|face| {
                    face.map(|face| GirderSpanFace {
                        face,
                        extended: false,
                    })
                })
            })
        }
        .ok_or("柱面を確認できません")?;
        for (side, face) in faces.into_iter().enumerate() {
            match face {
                Ok(GirderSpanFace {
                    face,
                    extended: used,
                }) => {
                    if (face.length_mm - length_mm).abs() > tol_mm {
                        return Err("柱面の材軸長が解析の材軸長と一致しません".into());
                    }
                    bounds_mm[side] = face.position_mm;
                    extended[side] = used;
                }
                Err(_)
                    if rigid_lengths_mm[side] == 0.0
                        && member.end_offsets_mm[side] == [0.0; 3]
                        && !adjacency
                            .elements_at(model, beam.nodes[side])
                            .any(|element| {
                                model.element_section(element).is_some_and(|section| {
                                    section.frame_use == Some(FrameSectionUse::Column)
                                })
                            }) => {}
                Err(reason) => return Err(reason),
            }
        }
        let [lo, hi] = bounds_mm;
        if hi <= lo {
            return Err("柱面間に正の内法がありません".into());
        }
        if fixed_end.is_some()
            && ((lo - rigid_lengths_mm[0]).abs() > tol_mm
                || (length_mm - hi - rigid_lengths_mm[1]).abs() > tol_mm)
        {
            return Err("片持ち梁の支持位置と解析の曲げ変形区間の境界が一致しません".into());
        }
    }
    Ok(Span {
        bounds_mm,
        extended,
        fixed_end,
        local_y_up,
    })
}

fn has_vertical_support(
    model: &Model,
    adjacency: &NodeAdjacency,
    member: ElemId,
    node_id: NodeId,
) -> bool {
    let Some(node) = model.node(node_id) else {
        return false;
    };
    node.restraint.is_fixed(Dof::Uz)
        || adjacency.elements_at(model, node_id).any(|element| {
            element.id != member
                && model
                    .element_section(element)
                    .is_some_and(|section| section.frame_use == Some(FrameSectionUse::Column))
                && element
                    .nodes
                    .iter()
                    .copied()
                    .filter(|&id| id != node_id)
                    .any(|other| {
                        model.node(other).is_some_and(|other| {
                            other.coord[2] < node.coord[2]
                                && sepika_core::geom::is_vertical_axis(node.coord, other.coord)
                        })
                    })
        })
}

fn maximum(
    response: &LoadedFrameSection,
    span: Span,
    ei_n_mm2: f64,
    ga_n: f64,
) -> Result<Deflection, String> {
    let (profile, starts) =
        response.section_force_profile_mm(span.bounds_mm, response.length_mm())?;
    let [lo, hi] = span.bounds_mm;
    let length_mm = hi - lo;
    let mut curves = Vec::with_capacity(profile.intervals.len());
    let mut downward_mm = 0.0;
    let mut rotation = 0.0;

    for (interval, start) in profile.intervals.into_iter().zip(starts) {
        let [a, b] = interval.range_mm;
        let width_mm = b - a;
        let shear = Polynomial(interval.coefficients_n[1].to_vec()).scale(span.local_y_up);
        let mut moment = shear.integral().scale(width_mm);
        moment.0[0] = start[5] * span.local_y_up;
        let mut bending_rotation = moment.scale(-width_mm / ei_n_mm2).integral();
        bending_rotation.0[0] = rotation;
        rotation = bending_rotation.value(1.0);
        let mut displacement = bending_rotation
            .add(&shear.scale(1.0 / ga_n))
            .scale(width_mm)
            .integral();
        displacement.0[0] = downward_mm;
        downward_mm = displacement.value(1.0);
        curves.push((a, width_mm, displacement));
    }

    let (offset_mm, slope) = match span.fixed_end {
        None => (0.0, downward_mm / length_mm),
        Some(0) => (0.0, 0.0),
        Some(_) => (downward_mm - rotation * length_mm, rotation),
    };
    let mut signed_max = 0.0_f64;
    let mut position_mm = lo;
    for (a, width_mm, mut curve) in curves {
        curve.0[0] -= offset_mm + slope * (a - lo);
        curve.0[1] -= slope * width_mm;
        if !curve.0.iter().all(|coefficient| coefficient.is_finite()) {
            return Err("たわみの区間積分を有限値で表現できません".into());
        }
        let scale = curve.0.iter().map(|value| value.abs()).fold(0.0, f64::max);
        if scale == 0.0 {
            continue;
        }
        let normalized = Polynomial(curve.0.iter().map(|value| value / scale).collect());
        for t in [0.0, 1.0]
            .into_iter()
            .chain(normalized.derivative().roots(0.0, 1.0))
        {
            let value = curve.value(t);
            if !value.is_finite() {
                return Err("最大たわみを有限値で表現できません".into());
            }
            if value.abs() > signed_max.abs() {
                signed_max = value;
                position_mm = a + t * width_mm;
            }
        }
    }
    Ok(Deflection {
        downward_mm: signed_max,
        position_mm,
        span_mm: length_mm,
    })
}
