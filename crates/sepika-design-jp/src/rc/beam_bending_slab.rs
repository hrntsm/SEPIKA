use super::beam::{beam_supports_slab, frame_end_positions};
use crate::design_position::{is_near_design_position, same_qd1_station};
use sepika_core::adjacency::NodeAdjacency;
use sepika_core::dof::Dof;
use sepika_core::geom::vec3::{dist, dot, local_frame_axes, sub};
use sepika_core::ids::SlabId;
use sepika_core::model::{
    ElementData, ElementKind, EndCondition, FrameSectionUse, Material, MaterialCategory, Model,
    PlateAssignment, SupportMemberId,
};
use sepika_core::section_shape::SectionShape;
use sepika_element::frame::beam::{
    continuous_slab_width_mm, i_end_torsion_release, rc_beam_slab_strips_at, RcBeamSlabStrip,
};

const POSITION_TOL: f64 = 32.0 * f64::EPSILON;
const DISTANCE_TOL_MM: f64 = 1e-6;

#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct BeamFlange {
    pub extra_width_mm: f64,
    pub thickness_mm: f64,
    pub steel_boundary: bool,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum SlabBending {
    Absent,
    Present(BeamFlange),
    Unverified,
    Incomplete(&'static str),
}

#[derive(Clone, Copy)]
pub(crate) struct BeamBendingStation {
    pub seismic: Option<bool>,
    pub slab: SlabBending,
    pub bond_slabs: Result<[[f64; 2]; 2], &'static str>,
}

/// 指定断面ごとの床板圧縮域と、短期地震時の梁端の適用条件。
pub struct RcBeamBending {
    stations: [(f64, BeamBendingStation); 3],
}

impl RcBeamBending {
    pub(crate) fn section_at(&self, position: f64) -> Option<BeamBendingStation> {
        if let Some((_, station)) = self
            .stations
            .iter()
            .find(|(xi, _)| same_qd1_station(*xi, position))
        {
            return Some(*station);
        }
        let mut matches = self
            .stations
            .iter()
            .filter(|(xi, _)| is_near_design_position(position, &[*xi]));
        let (_, station) = matches.next()?;
        matches.next().is_none().then_some(*station)
    }
}

fn contains_position(span: [f64; 2], position: f64) -> bool {
    position >= span[0].min(span[1]) - POSITION_TOL
        && position <= span[0].max(span[1]) + POSITION_TOL
}

fn slab_top_mm(model: &Model, id: SlabId) -> Option<f64> {
    let slab = model.slab(id)?;
    let reference = slab.reference_story?;
    let story = model.stories.iter().find(|story| story.id == reference)?;
    Some(story.fl_mm()? + slab.vertical_eccentricity_mm?)
}

#[derive(Clone, Copy)]
enum Support {
    Rigid,
    Pin,
    Free,
}

#[derive(Clone, Copy)]
enum WidthSpan {
    Continuous(f64),
    SimpleEquivalent(f64),
}

impl WidthSpan {
    fn side_width_mm(self, clear_width_mm: f64) -> f64 {
        match self {
            Self::Continuous(length_mm) => continuous_slab_width_mm(clear_width_mm, length_mm),
            Self::SimpleEquivalent(length_mm) => {
                let ratio = clear_width_mm / length_mm;
                if ratio < 1.0 {
                    (0.5 - 0.3 * ratio) * clear_width_mm
                } else {
                    0.2 * length_mm
                }
            }
        }
    }
}

fn width_span(model: &Model, adjacency: &NodeAdjacency, elem: &ElementData) -> Option<WidthSpan> {
    let [i, j] = frame_end_positions(model, elem)?;
    let [_, _, ez] = local_frame_axes(i, j, elem.local_axis.ref_vector).ok()?;
    let span_mm = dist(i, j);
    let support = |side: usize| {
        let node = model.node(*elem.nodes.get(side)?)?;
        let mut connected = adjacency
            .elements_at(model, node.id)
            .filter(|other| other.id != elem.id)
            .peekable();
        let has_frame = connected.peek().is_some();
        let mut frame_support = false;
        let mut frame_rigid = false;
        let mut unknown_connection = false;
        for other in connected {
            let Some(section) = model.element_section(other) else {
                unknown_connection = true;
                continue;
            };
            if !matches!(
                section.frame_use,
                Some(FrameSectionUse::Column | FrameSectionUse::Girder)
            ) {
                unknown_connection = true;
                continue;
            }
            let Some([start, end]) = frame_end_positions(model, other) else {
                unknown_connection = true;
                continue;
            };
            let axis = sub(end, start);
            let length = dist(start, end);
            let at = usize::from(other.nodes[0] != node.id);
            let carries_vertical = if section.frame_use == Some(FrameSectionUse::Column) {
                axis[2].abs() > DISTANCE_TOL_MM
            } else {
                true
            };
            frame_support |= carries_vertical;
            if carries_vertical && dot(axis, ez).abs() < (1.0 - POSITION_TOL) * length {
                frame_rigid |= other.end_cond[at] == EndCondition::Fixed;
                unknown_connection |= matches!(other.end_cond[at], EndCondition::SemiRigid { .. });
            } else if section.frame_use == Some(FrameSectionUse::Girder) {
                unknown_connection |= !i_end_torsion_release(other, model);
            }
        }
        let fixed_vertical = node.restraint.is_fixed(Dof::Uz);
        let rotations = ez
            .into_iter()
            .zip([Dof::Rx, Dof::Ry, Dof::Rz])
            .filter(|(component, _)| component.abs() > POSITION_TOL);
        let fixed_rotation = rotations
            .clone()
            .all(|(_, dof)| node.restraint.is_fixed(dof));
        let some_rotation_fixed = rotations
            .clone()
            .any(|(_, dof)| node.restraint.is_fixed(dof));
        let spring = node.support_spring.is_some_and(|stiffness| {
            stiffness[Dof::Uz as usize] != 0.0
                || rotations
                    .clone()
                    .any(|(_, dof)| stiffness[dof as usize] != 0.0)
        });
        let other_support = || {
            model.elements.iter().any(|other| {
                other.id != elem.id
                    && other.kind != ElementKind::Beam
                    && other.nodes.contains(&node.id)
            })
        };
        match elem.end_cond[side] {
            EndCondition::Pinned if fixed_vertical || frame_support => Some(Support::Pin),
            EndCondition::Fixed if (fixed_vertical && fixed_rotation) || frame_rigid => {
                Some(Support::Rigid)
            }
            EndCondition::Fixed
                if (fixed_vertical || frame_support)
                    && !some_rotation_fixed
                    && !spring
                    && !unknown_connection
                    && !other_support() =>
            {
                Some(Support::Pin)
            }
            EndCondition::Fixed | EndCondition::Pinned
                if !fixed_vertical
                    && !some_rotation_fixed
                    && !spring
                    && !has_frame
                    && !other_support() =>
            {
                Some(Support::Free)
            }
            _ => None,
        }
    };
    match [support(0)?, support(1)?] {
        [Support::Rigid, Support::Rigid] => Some(WidthSpan::Continuous(span_mm)),
        [Support::Pin, Support::Pin] => Some(WidthSpan::SimpleEquivalent(span_mm)),
        [Support::Pin, Support::Rigid] | [Support::Rigid, Support::Pin] => {
            Some(WidthSpan::SimpleEquivalent(0.7 * span_mm))
        }
        [Support::Free, Support::Rigid] | [Support::Rigid, Support::Free] => {
            Some(WidthSpan::SimpleEquivalent(2.0 * span_mm))
        }
        _ => None,
    }
}

fn strip_flange(
    model: &Model,
    beam: &Material,
    strip: &RcBeamSlabStrip,
    span: WidthSpan,
) -> Result<BeamFlange, &'static str> {
    let slab = model
        .slab(strip.slab)
        .and_then(|slab| model.slab_plate_material(slab))
        .ok_or("T形梁を構成する床板のコンクリート材料を確認できません")?;
    if !slab.is_standard_concrete() || !beam.is_standard_concrete() || slab.fc != beam.fc {
        return Err("T形梁の梁本体と床板で普通コンクリートの設計基準強度が一致しません");
    }
    let opposite_placement = strip.opposing_beam.and_then(|support| {
        let (section, material, purpose) = match support {
            SupportMemberId::Primary(id) => {
                let e = model.element(id)?;
                (
                    model.element_section(e)?,
                    model.element_material(e)?,
                    FrameSectionUse::Girder,
                )
            }
            SupportMemberId::Secondary(id) => {
                let sm = model.secondary_member(id)?;
                (
                    model.section(sm.section?)?,
                    model.secondary_material(sm)?,
                    FrameSectionUse::Beam,
                )
            }
        };
        if section.frame_use != Some(purpose) {
            return None;
        }
        let (placement, _) = model.slab_contact_placement(support).ok()?;
        let (depth_mm, steel_boundary) = match placement.section_shape {
            SectionShape::RcBeamRect { d, .. } if material.is_standard_concrete() => (d, false),
            SectionShape::SteelH { height, width, .. }
                if purpose == FrameSectionUse::Beam
                    && material.category == MaterialCategory::Steel
                    && (width - section.width).abs() <= DISTANCE_TOL_MM =>
            {
                (height, true)
            }
            _ => return None,
        };
        Some((placement, depth_mm, steel_boundary))
    });
    let Some((opposite, depth_mm, steel_boundary)) = opposite_placement else {
        return Err("T形梁の対向梁側面またはスラブ自由縁までの幅を確定できません");
    };
    if strip.clear_width_mm <= 0.0 {
        return Err("T形梁の対向梁までの内法距離を確定できません");
    }
    let slab_top_mm =
        slab_top_mm(model, strip.slab).ok_or("T形梁を構成する床板の天端を確認できません")?;
    let bottom = slab_top_mm - strip.thickness_mm;
    if opposite.axes[1][2] < 1.0 - POSITION_TOL
        || opposite.actual_ends.iter().any(|end| {
            let top = end[2] + depth_mm / 2.;
            if steel_boundary {
                (top - bottom).abs() > DISTANCE_TOL_MM
            } else if matches!(opposite.member, SupportMemberId::Secondary(_)) {
                top > slab_top_mm + DISTANCE_TOL_MM
                    || top <= bottom + DISTANCE_TOL_MM
                    || top - depth_mm >= bottom - DISTANCE_TOL_MM
            } else {
                (top - slab_top_mm).abs() > DISTANCE_TOL_MM
            }
        })
    {
        return Err(if steel_boundary {
            "T形梁の鉄骨小梁の上フランジ上面と床板下面が一致しません"
        } else {
            "T形梁の対向梁と床板の取付き高さから一体性を確認できません"
        });
    }
    Ok(BeamFlange {
        extra_width_mm: span.side_width_mm(strip.clear_width_mm),
        thickness_mm: strip.thickness_mm,
        steel_boundary,
    })
}

fn resolve_flange(
    model: &Model,
    material: &Material,
    strips: &[Vec<RcBeamSlabStrip>; 2],
    span: WidthSpan,
    position: f64,
) -> Result<SlabBending, &'static str> {
    let on_side = |from_i: bool| -> Result<[Option<BeamFlange>; 2], &'static str> {
        let mut flanges = [None; 2];
        for (strips, flange) in strips.iter().zip(&mut flanges) {
            for strip in strips {
                let [lo, hi] = strip.span;
                let included = if from_i {
                    lo + POSITION_TOL < position && position <= hi + POSITION_TOL
                } else {
                    lo - POSITION_TOL <= position && position < hi - POSITION_TOL
                };
                if included {
                    if flange.is_some() {
                        return Err("T形梁の断面で同じ側の床板が重複しています");
                    }
                    *flange = Some(strip_flange(model, material, strip, span)?);
                }
            }
        }
        Ok(flanges)
    };
    let flanges = if position <= POSITION_TOL {
        on_side(false)?
    } else if 1.0 - position <= POSITION_TOL {
        on_side(true)?
    } else {
        let mut before = on_side(true)?;
        for pair in before.iter_mut().zip(on_side(false)?) {
            match pair {
                (None, None) => {}
                (Some(a), Some(b))
                    if (a.extra_width_mm - b.extra_width_mm).abs() <= DISTANCE_TOL_MM
                        && (a.thickness_mm - b.thickness_mm).abs() <= DISTANCE_TOL_MM =>
                {
                    a.steel_boundary |= b.steel_boundary;
                }
                _ => return Err("T形梁の指定断面の前後で床板が異なり、切断側を特定できません"),
            }
        }
        before
    };
    match flanges {
        [None, None] => Err("T形梁の断面に対応する床板の実寸法を求められません"),
        [Some(flange), None] | [None, Some(flange)] => Ok(SlabBending::Present(flange)),
        [Some(left), Some(right)] => {
            if (left.thickness_mm - right.thickness_mm).abs() > DISTANCE_TOL_MM {
                return Err("T形梁の断面で床板の実厚が一致しません");
            }
            Ok(SlabBending::Present(BeamFlange {
                thickness_mm: left.thickness_mm,
                extra_width_mm: left.extra_width_mm + right.extra_width_mm,
                steel_boundary: left.steel_boundary || right.steel_boundary,
            }))
        }
    }
}

fn physical_slabs(
    strips: &[Vec<RcBeamSlabStrip>; 2],
    position: f64,
) -> Result<[[f64; 2]; 2], &'static str> {
    let at_cut = |xi: f64, from_i: bool| {
        let mut sides = [[0.0; 2]; 2];
        for (strips, side) in strips.iter().rev().zip(&mut sides) {
            let mut matches = strips.iter().filter(|strip| {
                let [lo, hi] = strip.span;
                if from_i {
                    lo + POSITION_TOL < xi && xi <= hi + POSITION_TOL
                } else {
                    lo - POSITION_TOL <= xi && xi < hi - POSITION_TOL
                }
            });
            if let Some(strip) = matches.next() {
                if matches.next().is_some() {
                    return Err("同じ側の床板が重複し、実かぶりを求められません");
                }
                *side = [strip.physical_width_mm, strip.thickness_mm];
            }
        }
        Ok(sides)
    };
    if position <= POSITION_TOL {
        return at_cut(position, false);
    }
    let before = at_cut(position, true)?;
    if 1.0 - position > POSITION_TOL {
        let after = at_cut(position, false)?;
        if !before
            .into_iter()
            .flatten()
            .zip(after.into_iter().flatten())
            .all(|(before, after)| (before - after).abs() <= DISTANCE_TOL_MM)
        {
            return Err("指定断面の前後で床板の外周が異なり、実かぶりを確認できません");
        }
    }
    Ok(before)
}

pub(crate) fn resolve(
    model: &Model,
    adjacency: &NodeAdjacency,
    elem: &ElementData,
    section: (&SectionShape, &Material),
    [i, center, j]: [f64; 3],
    seismic: Option<bool>,
) -> Option<RcBeamBending> {
    let (SectionShape::RcBeamRect { b, d, .. }, beam_material) = section else {
        return None;
    };
    let support = SupportMemberId::Primary(elem.id);
    let assignments: Vec<_> = model
        .floor_assignment_regions
        .regions
        .iter()
        .flat_map(|region| {
            region
                .boundary
                .iter()
                .filter(|edge| edge.support == support)
                .map(|edge| (edge.span, region.assignment))
        })
        .collect();
    let legacy_slab_reference = model.floor_regions.iter().any(|region| {
        !region.slab_ids.is_empty() && elem.nodes.iter().all(|node| region.boundary.contains(node))
    });
    if assignments.is_empty() && !legacy_slab_reference && !beam_supports_slab(model, elem) {
        return None;
    }
    let attachment_top_mm = model
        .calculation_beam_placement(support)
        .ok()
        .filter(|p| {
            p.axes[1][2] > 1.0 - POSITION_TOL
                && (p.actual_ends[0][2] - p.actual_ends[1][2]).abs() <= DISTANCE_TOL_MM
        })
        .map(|p| p.actual_ends[0][2] + d / 2.0);
    let span = width_span(model, adjacency, elem);
    let slab_unverified = || {
        (
            SlabBending::Unverified,
            Err("床板の取付き・一体性を確認できません"),
        )
    };
    let at = |position| {
        let mut attached = false;
        for &(range, assignment) in &assignments {
            if assignment != PlateAssignment::NoPlate && range.iter().any(|xi| !xi.is_finite()) {
                return slab_unverified();
            }
            if !contains_position(range, position) {
                continue;
            }
            if assignment != PlateAssignment::NoPlate
                && range.iter().any(|xi| !(0.0..=1.0).contains(xi))
            {
                return slab_unverified();
            }
            match assignment {
                PlateAssignment::NoPlate => continue,
                PlateAssignment::Unset => return slab_unverified(),
                PlateAssignment::Plate(id) => {
                    let matches_top = attachment_top_mm.zip(slab_top_mm(model, id)).is_some_and(
                        |(beam_top_mm, slab_top_mm)| {
                            (beam_top_mm - slab_top_mm).abs() <= DISTANCE_TOL_MM
                        },
                    );
                    if !matches_top {
                        return slab_unverified();
                    }
                    attached = true;
                }
            }
        }
        if !attached {
            return if assignments.is_empty() {
                slab_unverified()
            } else {
                (SlabBending::Absent, Ok([[0.0; 2]; 2]))
            };
        }
        let Ok(strips) = rc_beam_slab_strips_at(model, elem, *b, *d, position) else {
            return (
                SlabBending::Incomplete("T形梁を構成する床板の取付区間・実厚・幅を確定できません"),
                Err("床板の取付区間・実厚・幅を確定できません"),
            );
        };
        let flange = span
            .ok_or("T形梁の有効幅を定める支持条件を確認できません")
            .and_then(|span| resolve_flange(model, beam_material, &strips, span, position))
            .unwrap_or_else(SlabBending::Incomplete);
        (flange, physical_slabs(&strips, position))
    };
    let station = |position, seismic| {
        let (slab, bond_slabs) = at(position);
        (
            position,
            BeamBendingStation {
                seismic,
                slab,
                bond_slabs,
            },
        )
    };
    Some(RcBeamBending {
        stations: [
            station(i, seismic),
            station(j, seismic),
            station(center, Some(false)),
        ],
    })
}
