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
    let (boundaries, cantilever) =
        match bracing_boundaries_mm(model, adjacent, elem, positions, length_mm) {
            Ok(bounds) => (bounds, false),
            Err(_)
                if length_mm.is_finite()
                    && length_mm > 0.
                    && sepika_core::steel_beam_bracing::restrained_cantilever(
                        model, adjacent, elem,
                    )
                    && !sepika_element::frame::beam::i_end_torsion_release(elem, model) =>
            {
                (vec![0., length_mm], true)
            }
            Err(e) => return Err(e),
        };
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
            bracing_mm: [bounds[0], bounds[1]],
            monotonic_ends: span.monotonic.then_some(span.end_moments_nmm),
            cantilever,
            diagram: if cantilever && span.unverified_distribution.is_none() {
                SteelBeamMomentDiagram::InteriorMaximum
            } else {
                beam_diagram(&span)
            },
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
        SteelBeamMomentDiagram::InteriorMaximum
    }
}

pub(super) struct SteelBeamInterval {
    pub cantilever: bool,
    pub bounds_mm: [f64; 2],
    pub bracing_mm: [f64; 2],
    monotonic_ends: Option<[f64; 2]>,
    pub diagram: SteelBeamMomentDiagram,
    pub issue: Option<&'static str>,
}

/// 分割材の照査位置は各材の座標に残し、補剛区間と曲げ分布を一本材で共有する。
pub(super) fn join_intervals(
    parts: &mut [Vec<SteelBeamInterval>],
    braced_nodes: &[bool],
) -> Result<(), String> {
    let mut flat = Vec::new();
    let mut breaks = vec![0];
    let mut offset = 0.;
    for (index, part) in parts.iter_mut().enumerate() {
        let length = part.last().ok_or("一本材の補剛区間がありません")?.bounds_mm[1];
        for (k, section) in part.iter_mut().enumerate() {
            if section.cantilever {
                return Err("一本材の外端で横補剛の支持条件を確認できません".into());
            }
            if k > 0 || index > 0 && braced_nodes[index - 1] {
                breaks.push(flat.len())
            }
            section.bracing_mm = section.bounds_mm.map(|x| x + offset);
            flat.push(section);
        }
        offset += length;
    }
    breaks.push(flat.len());
    for pair in breaks.windows(2) {
        let spans = &mut flat[pair[0]..pair[1]];
        if spans.len() == 1 {
            continue;
        }
        let bounds = [spans[0].bracing_mm[0], spans.last().unwrap().bracing_mm[1]];
        let issue = spans.iter().find_map(|v| v.issue);
        let mut up = true;
        let mut down = true;
        let mut ends = None;
        for part in spans.iter() {
            let Some([a, b]) = part.monotonic_ends else {
                up = false;
                down = false;
                break;
            };
            let [first, last] = ends.unwrap_or([a, a]);
            up &= last <= a && a <= b;
            down &= last >= a && a >= b;
            ends = Some([first, b]);
        }
        let diagram = if issue.is_some() {
            SteelBeamMomentDiagram::Unverified
        } else if up || down {
            SteelBeamMomentDiagram::Monotonic(ends.unwrap())
        } else {
            SteelBeamMomentDiagram::InteriorMaximum
        };
        for part in spans {
            part.bracing_mm = bounds;
            part.diagram = diagram;
            part.issue = issue;
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    fn interval(bounds_mm: [f64; 2], moments: [f64; 2]) -> SteelBeamInterval {
        SteelBeamInterval {
            bounds_mm,
            bracing_mm: bounds_mm,
            cantilever: false,
            monotonic_ends: Some(moments),
            diagram: SteelBeamMomentDiagram::Monotonic(moments),
            issue: None,
        }
    }
    #[test]
    fn 一本材は分割点で曲げ分布を切らず実際の補剛だけで区切る() {
        let mut parts = [
            vec![interval([0., 4000.], [2., 1.])],
            vec![interval([0., 4000.], [1., -3.])],
        ];
        join_intervals(&mut parts, &[false]).unwrap();
        for p in parts.iter().flatten() {
            assert_eq!(p.bounds_mm, [0., 4000.]);
            assert_eq!(p.bracing_mm, [0., 8000.]);
            assert!(matches!(
                p.diagram,
                SteelBeamMomentDiagram::Monotonic([2., -3.])
            ));
        }
        let mut parts = [
            vec![
                interval([0., 1000.], [0., 1.]),
                interval([1000., 4000.], [1., 4.]),
            ],
            vec![
                interval([0., 2500.], [3., 0.]),
                interval([2500., 4000.], [0., 1.]),
            ],
        ];
        join_intervals(&mut parts, &[false]).unwrap();
        for p in [&parts[0][1], &parts[1][0]] {
            assert_eq!(p.bracing_mm, [1000., 6500.]);
            assert!(matches!(p.diagram, SteelBeamMomentDiagram::InteriorMaximum));
        }
        let mut parts = [
            vec![interval([0., 4000.], [2., 1.])],
            vec![interval([0., 4000.], [1., -3.])],
        ];
        join_intervals(&mut parts, &[true]).unwrap();
        assert_eq!(parts[0][0].bracing_mm, [0., 4000.]);
        assert_eq!(parts[1][0].bracing_mm, [4000., 8000.]);
    }
}
