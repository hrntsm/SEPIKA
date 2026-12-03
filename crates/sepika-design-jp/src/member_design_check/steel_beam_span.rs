use std::collections::HashMap;

use sepika_core::adjacency::NodeAdjacency;
use sepika_core::dof::Dof;
use sepika_core::geom::vec3::{cross, local_frame_axes};
use sepika_core::ids::ElemId;
use sepika_core::model::{ElementData, Model, SecondaryMemberKind, Section, SupportMemberId};
use sepika_core::structure_kind::StructureKind;
use sepika_element::frame::beam::MemberForces;
use sepika_element::frame::member_load::FrameStrongBendingSpan;
use sepika_solver::common::member_response::{ConfirmedMemberResponse, StaticMemberLoads};

use crate::steel::SteelBeamMomentDiagram;
use crate::MemberKind;

pub(super) fn requires_bending_span(
    sec: &Section,
    structure: StructureKind,
    kind: MemberKind,
) -> bool {
    structure == StructureKind::S
        && kind == MemberKind::Girder
        && crate::steel::requires_h_section_verification(sec)
}

pub(super) fn bracing_positions(model: &Model) -> HashMap<ElemId, Vec<f64>> {
    let mut by_girder = HashMap::<_, Vec<_>>::new();
    for beam in model
        .beams()
        .filter(|beam| beam.kind == SecondaryMemberKind::Beam)
    {
        let excluded = beam.lateral_bracing_exclusions.unwrap_or_default();
        for (anchor, excluded) in beam.ends.anchors().iter().zip(excluded) {
            let SupportMemberId::Primary(girder) = anchor.support else {
                continue;
            };
            if !excluded {
                by_girder.entry(girder).or_default().push(anchor.position);
            }
        }
    }
    by_girder
}

fn end_supports_exist(
    model: &Model,
    adjacent: &NodeAdjacency,
    elem: &ElementData,
) -> Result<(), String> {
    let [i, j] = model
        .primary_frame_axis_end_positions(elem)?
        .ok_or("鋼大梁の実材軸を確認できません")?;
    let [axis, _, lateral] = local_frame_axes(i, j, elem.local_axis.ref_vector)?;
    let translations = [Dof::Ux, Dof::Uy, Dof::Uz];
    let rotations = [Dof::Rx, Dof::Ry, Dof::Rz];
    for (side, &node) in elem.nodes.iter().enumerate() {
        let frame_joint = adjacent
            .elements_at(model, node)
            .any(|other| other.id != elem.id);
        let restraint = model.node(node).is_some_and(|node| {
            let offset_lever = cross(elem.end_offsets_mm[side], lateral);
            (0..3).all(|d| {
                (lateral[d] == 0.0 || node.restraint.is_fixed(translations[d]))
                    && (axis[d] == 0.0 && offset_lever[d] == 0.0
                        || node.restraint.is_fixed(rotations[d]))
            })
        });
        if !frame_joint && !restraint {
            let side = ["i端", "j端"][side];
            return Err(format!(
                "鋼大梁の{side}に柱・梁との接合または横移動・ねじれの拘束を確認できません"
            ));
        }
    }
    Ok(())
}

pub(super) enum BendingInput<'a> {
    Confirmed(ConfirmedMemberResponse<'a>),
    Saved(&'a StaticMemberLoads<'a>, &'a MemberForces),
}

pub(super) fn bending_span(
    input: BendingInput<'_>,
    model: &Model,
    adjacent: &NodeAdjacency,
    elem: &ElementData,
    positions: &[f64],
    length_mm: f64,
) -> Result<Vec<SteelBeamInterval>, String> {
    end_supports_exist(model, adjacent, elem)?;
    if !length_mm.is_finite() || length_mm <= 1e-9 {
        return Err("鋼大梁の実材軸長が有限な正値でありません".into());
    }
    let mut boundaries = vec![0.0, length_mm];
    for &position in positions {
        if !(0.0..=1.0).contains(&position) {
            return Err("小梁の取付き位置を鋼大梁の実材軸上に確認できません".into());
        }
        if position > 0.0 && position < 1.0 {
            boundaries.push(position * length_mm);
        }
    }
    boundaries.sort_by(f64::total_cmp);
    boundaries.dedup();
    if boundaries.windows(2).any(|w| w[1] - w[0] <= 1e-9) {
        return Err("鋼大梁の隣接する補剛位置を正の長さの区間として区別できません".into());
    }
    let full_axis = [0.0, length_mm];
    let spans = match (input, boundaries.len()) {
        (BendingInput::Confirmed(response), 2) => {
            vec![response.strong_bending_span(full_axis, full_axis)?]
        }
        (BendingInput::Saved(loads, forces), 2) => {
            vec![loads.recover_strong_bending_span(elem, length_mm, full_axis, forces)?]
        }
        (BendingInput::Confirmed(response), _) => {
            response.strong_bending_intervals(&boundaries, full_axis)?
        }
        (BendingInput::Saved(loads, forces), _) => {
            loads.recover_strong_bending_intervals(elem, &boundaries, full_axis, forces)?
        }
    };
    Ok(spans
        .into_iter()
        .zip(boundaries.windows(2))
        .map(|(span, bounds)| SteelBeamInterval {
            bounds_mm: [bounds[0], bounds[1]],
            diagram: beam_diagram(&span),
            issue: span.unverified_distribution,
        })
        .collect())
}

fn beam_diagram(span: &FrameStrongBendingSpan) -> SteelBeamMomentDiagram {
    if span.unverified_distribution.is_some() {
        SteelBeamMomentDiagram::Unverified
    } else if span.interior_maximum {
        SteelBeamMomentDiagram::InteriorMaximum
    } else if span.monotonic {
        SteelBeamMomentDiagram::Monotonic(span.end_moments_nmm)
    } else {
        SteelBeamMomentDiagram::Unverified
    }
}

pub(super) struct SteelBeamInterval {
    pub bounds_mm: [f64; 2],
    pub diagram: SteelBeamMomentDiagram,
    pub issue: Option<&'static str>,
}
