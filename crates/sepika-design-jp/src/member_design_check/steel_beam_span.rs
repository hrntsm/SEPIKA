use sepika_core::adjacency::NodeAdjacency;
use sepika_core::model::{ElementData, Model, Section};
use sepika_core::steel_beam_bracing::bracing_boundaries_mm;
pub(super) use sepika_core::steel_beam_bracing::bracing_positions;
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
    let boundaries = bracing_boundaries_mm(model, adjacent, elem, positions, length_mm)?;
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
