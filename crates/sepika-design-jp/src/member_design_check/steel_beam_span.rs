use sepika_core::model::{ElementData, Section};
use sepika_core::structure_kind::StructureKind;
use sepika_element::frame::beam::MemberForces;
use sepika_element::frame::member_load::FrameStrongBendingPeak;
use sepika_solver::common::member_response::{ConfirmedMemberResponse, StaticMemberLoads};

use crate::steel::{beam_lateral_buckling_length, SteelBeamMomentDiagram};
use crate::{DesignCtx, MemberKind};

pub(super) fn requires_bending_span(
    sec: &Section,
    structure: StructureKind,
    ctx: &DesignCtx,
) -> bool {
    structure == StructureKind::S
        && ctx.kind == MemberKind::Girder
        && crate::steel::requires_h_section_verification(sec)
        && (has_equal_brace_count(ctx) || has_positive_buckling_length(ctx))
}

fn has_equal_brace_count(ctx: &DesignCtx) -> bool {
    ctx.steel_attr.as_ref().is_some_and(|attr| {
        attr.lb_direct.is_none() && attr.lateral_brace_count.is_some_and(|n| n > 0)
    })
}

fn has_positive_buckling_length(ctx: &DesignCtx) -> bool {
    [0.0, 0.5, 1.0]
        .into_iter()
        .any(|pos| beam_lateral_buckling_length(ctx, pos).0 > 0.0)
}

pub(super) fn has_middle_bracing(ctx: &DesignCtx) -> bool {
    ctx.steel_attr
        .as_ref()
        .is_some_and(|attr| attr.lateral_brace_count.is_some_and(|n| n > 0))
        || [0.0, 0.5, 1.0].into_iter().any(|pos| {
            let (lb, partial) = beam_lateral_buckling_length(ctx, pos);
            lb > 0.0 && partial
        })
}

pub(super) enum BendingInput<'a> {
    Confirmed(ConfirmedMemberResponse<'a>),
    Saved(&'a StaticMemberLoads<'a>, &'a MemberForces),
}

pub(super) fn bending_span(
    input: BendingInput<'_>,
    elem: &ElementData,
    ctx: &DesignCtx,
) -> Result<RecoveredBending, String> {
    let count = ctx
        .steel_attr
        .as_ref()
        .and_then(|a| a.lateral_brace_count)
        .unwrap_or(0);
    if count == 0
        && [0.0, 0.5, 1.0].into_iter().any(|pos| {
            let (lb, partial) = beam_lateral_buckling_length(ctx, pos);
            partial || !lb.is_finite() || (lb - ctx.length).abs() > 1e-9
        })
        || count > 0
            && ctx
                .steel_attr
                .as_ref()
                .is_some_and(|a| a.lb_direct.is_some())
    {
        return Err("指定した横座屈長さから補剛端の位置を確認できません".into());
    }
    let [Some(face_i_mm), Some(face_j_mm)] = [elem.rigid_zone.face_i, elem.rigid_zone.face_j]
    else {
        return Err("鋼梁の両端の材端フェース位置が未確認です".into());
    };
    let end_mm = ctx.length - face_j_mm;
    if !face_i_mm.is_finite()
        || !face_j_mm.is_finite()
        || face_i_mm < 0.0
        || face_j_mm < 0.0
        || face_i_mm >= end_mm
    {
        return Err("鋼梁の材端フェース間に正の区間を確認できません".into());
    }
    let demand = [face_i_mm, end_mm];
    if count == 0 {
        let span = match input {
            BendingInput::Confirmed(response) => {
                response.strong_bending_span([0.0, ctx.length], demand)
            }
            BendingInput::Saved(loads, forces) => {
                loads.recover_strong_bending_span(elem, ctx.length, demand, forces)
            }
        }?;
        return Ok(RecoveredBending::Single {
            diagram: beam_diagram(&span),
            cuts: span.demand_peaks,
        });
    }
    if count > 10_000 {
        return Err("等間隔横補剛本数が通常検定の上限（10,000）を超えています".into());
    }
    let sections = f64::from(count) + 1.0;
    let length_mm = ctx.length / sections;
    if length_mm <= 1e-9 || !(face_i_mm < length_mm && end_mm > ctx.length - length_mm) {
        return Err("材端フェース間で各等間隔補剛区間の正の検定範囲を確認できません".into());
    }
    let boundaries = (0..=u64::from(count) + 1)
        .map(|index| ctx.length * (index as f64 / sections))
        .collect::<Vec<_>>();
    let spans = match input {
        BendingInput::Confirmed(response) => response.strong_bending_intervals(&boundaries, demand),
        BendingInput::Saved(loads, forces) => {
            loads.recover_strong_bending_intervals(elem, &boundaries, demand, forces)
        }
    }?;
    Ok(RecoveredBending::Multiple(
        spans
            .into_iter()
            .zip(boundaries.windows(2))
            .map(|(span, bounds)| SteelBeamInterval {
                bounds_mm: [bounds[0], bounds[1]],
                bounds_xi: [bounds[0] / ctx.length, bounds[1] / ctx.length],
                length_mm,
                diagram: beam_diagram(&span),
                boundary_cuts: span
                    .demand_peaks
                    .into_iter()
                    .filter(|cut| cut.x_mm == bounds[0] || cut.x_mm == bounds[1])
                    .collect(),
            })
            .collect(),
    ))
}

fn beam_diagram(
    span: &sepika_element::frame::member_load::FrameStrongBendingSpan,
) -> SteelBeamMomentDiagram {
    if span.interior_maximum {
        SteelBeamMomentDiagram::InteriorMaximum
    } else if span.monotonic {
        SteelBeamMomentDiagram::Monotonic(span.end_moments_nmm)
    } else {
        SteelBeamMomentDiagram::Unverified
    }
}

pub(super) enum RecoveredBending {
    Single {
        diagram: SteelBeamMomentDiagram,
        cuts: Vec<FrameStrongBendingPeak>,
    },
    Multiple(Vec<SteelBeamInterval>),
}

pub(super) struct SteelBeamInterval {
    pub bounds_mm: [f64; 2],
    pub bounds_xi: [f64; 2],
    pub length_mm: f64,
    pub diagram: SteelBeamMomentDiagram,
    pub boundary_cuts: Vec<FrameStrongBendingPeak>,
}
