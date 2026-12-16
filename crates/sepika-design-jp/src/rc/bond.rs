use sepika_core::section_shape::{RebarPoint, SectionShape};
use sepika_core::units::ConcreteClass;
use sepika_core::{
    geom::vec3::local_frame_axes,
    model::{ElementData, Model},
};
use sepika_element::frame::beam::MemberForces;
use sepika_solver::common::member_response::StaticMemberLoads;

use super::beam::{alpha_from_extrema, BeamQd1Geometry};
use super::beam_flexure::{depth_from_compression_mm, flexure_at};
use super::beam_short_shear::ShearExtrema;
use super::beam_slab_qd1::BeamQd1Slab;
use super::{axis_props_from_shape, rc_member_clear_span, RcAllow};
use crate::design_position::same_qd1_station;
use crate::material_strength::{concrete_allowable_shear, covered_allowable_bond, is_top_cast};
use crate::ultimate::rc_props::RcDirection;
use crate::{CheckComponent, CheckKind, DesignCtx, LoadTerm, MemberForcesAt};

/// RC梁の平均付着に用いる内法と、同じ荷重組合せの部材内断面力。
#[derive(Debug)]
pub struct RcBeamBondSpan {
    clear_length_mm: Result<f64, String>,
    cast_down: Result<[f64; 2], &'static str>,
    response: Result<BondSpanResponse, String>,
}

#[derive(Debug)]
struct BondSpanResponse {
    extrema: ShearExtrema,
    weak_shear_absent: bool,
    outside_stations: [Option<f64>; 2],
}

impl RcBeamBondSpan {
    pub(crate) fn outside_detail(&self) -> String {
        let mut detail = String::new();
        if let Ok(response) = &self.response {
            for (side, position) in ["上端引張", "下端引張"]
                .into_iter()
                .zip(response.outside_stations)
            {
                if let Some(xi) = position {
                    detail.push_str(&format!(
                        "。{side}の最大曲げは指定断面外（材軸位置 {:.3}%）、別途照査",
                        xi * 100.0
                    ));
                }
            }
        }
        detail
    }

    fn response_detail(&self) -> String {
        match &self.response {
            Ok(_) => self.outside_detail(),
            Err(reason) => format!("。内法内の曲げ・せん断分布を確認できません（{reason}）"),
        }
    }
}

struct BarCheck {
    ratio: f64,
    layer: usize,
    on_upper_face: bool,
    upper: bool,
    stress_mpa: f64,
    bond_mpa: f64,
    allowance_mpa: f64,
    cover: f64,
}

pub(crate) fn beam_cast_down(model: &Model, elem: &ElementData) -> Result<[f64; 2], &'static str> {
    let [i, j] = super::frame_end_positions(model, elem)
        .ok_or("主筋の下側を求める梁の実材軸を確認できません")?;
    let [ex, ey, ez] = local_frame_axes(i, j, elem.local_axis.ref_vector)?;
    if ex[2].abs() > 32.0 * f64::EPSILON {
        return Err("傾斜梁の主筋は水平鉄筋の打込み深さを確認できません");
    }
    let vertical_projection = ey[2].hypot(ez[2]);
    Ok([-ez[2] / vertical_projection, -ey[2] / vertical_projection])
}

pub(crate) fn recover(
    model: &Model,
    elem: &ElementData,
    loads: Result<&StaticMemberLoads<'_>, &str>,
    recorded: &MemberForces,
    geometry: Option<BeamQd1Geometry>,
) -> RcBeamBondSpan {
    let clear_length_mm = geometry.map_or_else(
        || rc_member_clear_span(elem, model).map_err(|reason| reason.to_string()),
        |geometry| Ok(geometry.clear_span_mm),
    );
    let cast_down = beam_cast_down(model, elem);
    let response = (|| {
        clear_length_mm.as_ref().map_err(Clone::clone)?;
        let length_mm = geometry.map_or_else(
            || model.member_length(elem),
            |geometry| geometry.axis_length_mm,
        );
        let ([i, j], [i_mm, j_mm]) = if let Some(geometry) = geometry {
            (geometry.end_positions, geometry.end_positions_mm)
        } else {
            let [Some((i, i_mm)), Some((j, j_mm))] = elem.rigid_zone.face_stations(length_mm)
            else {
                return Err("両端フェースの位置を実材軸上で確定できません".into());
            };
            ([i, j], [i_mm, j_mm])
        };
        let response = loads?.recover_strong_section_response(elem, recorded)?;
        let is_design_position = |pos| {
            [i, 0.5, j]
                .into_iter()
                .any(|xi| i <= xi && xi <= j && same_qd1_station(xi, pos))
        };
        let extrema = response.section_force_extrema_mm([i_mm, j_mm], length_mm, |x_mm| {
            !is_design_position(x_mm / length_mm)
        })?;
        let mz_range_nmm = extrema.values[5];
        let outside_stations = std::array::from_fn(|side| {
            let moment_nmm = mz_range_nmm[side];
            let position = extrema.positions_mm[5][side] / length_mm;
            let has_tension = if side == 0 {
                moment_nmm < 0.0
            } else {
                moment_nmm > 0.0
            };
            (has_tension && !is_design_position(position)).then_some(position)
        });
        Ok(BondSpanResponse {
            extrema: ShearExtrema::from_force_ranges(extrema.values, [i_mm, j_mm]),
            weak_shear_absent: extrema.values[2] == [0.0; 2]
                && recorded.at.iter().all(|(_, forces)| forces[2] == 0.0),
            outside_stations,
        })
    })();
    RcBeamBondSpan {
        clear_length_mm,
        cast_down,
        response,
    }
}

fn no_shear_cracking(response: &BondSpanResponse, shape: &SectionShape, fc_mpa: f64) -> bool {
    if !response.weak_shear_absent {
        return false;
    }
    let Ok(alpha) = alpha_from_extrema(shape, response.extrema, "", BeamQd1Slab::default()) else {
        return false;
    };
    let [min_mz, max_mz] = response.extrema.mz_range_nmm;
    let q_n = response.extrema.max_qy_n;
    let m_nmm = min_mz.abs().max(max_mz.abs());
    let shear_allowable_mpa = concrete_allowable_shear(fc_mpa, true);
    [true, false]
        .into_iter()
        .filter(|&top| m_nmm == 0.0 || if top { min_mz < 0.0 } else { max_mz > 0.0 })
        .all(|top| {
            axis_props_from_shape(shape, RcDirection::Strong, top).is_some_and(|props| {
                let capacity_n = props.b * props.j * alpha.alpha * shear_allowable_mpa;
                props.at > 0.0 && capacity_n.is_finite() && capacity_n > 0.0 && q_n <= capacity_n
            })
        })
}

fn cover_mm(
    RebarPoint { x, y }: RebarPoint,
    half_width: f64,
    half_depth: f64,
    radius: f64,
    slabs: [[f64; 2]; 2],
) -> f64 {
    let mut distance = half_depth - y.abs();
    for (direction, [slab_width, thickness]) in [1.0, -1.0].into_iter().zip(slabs) {
        let horizontal = half_width - direction * x;
        if slab_width > 0.0 && thickness > 0.0 {
            let slab_bottom = half_depth - thickness;
            distance = distance
                .min(horizontal.hypot((y - slab_bottom).max(0.0)))
                .min(horizontal + slab_width);
        } else {
            distance = distance.min(horizontal);
        }
    }
    distance - radius
}

pub(crate) fn casting_depth_mm(
    RebarPoint { x, y }: RebarPoint,
    [down_x, down_y]: [f64; 2],
    [half_width, half_depth]: [f64; 2],
    slabs: [[f64; 2]; 2],
) -> f64 {
    let exit = |position: f64, direction: f64, extent: f64| {
        if direction == 0.0 {
            f64::INFINITY
        } else {
            (extent - direction.signum() * position) / direction.abs()
        }
    };
    let across = exit(x, down_x, half_width);
    let through_depth = exit(y, down_y, half_depth);
    let [slab_width_mm, slab_thickness_mm] = slabs[usize::from(down_x < 0.0)];
    if across < through_depth
        && slab_width_mm > 0.0
        && down_y.mul_add(across, y) >= half_depth - slab_thickness_mm
    {
        let outward = across + slab_width_mm / down_x.abs();
        let downward = if down_y < 0.0 {
            (half_depth - slab_thickness_mm - y) / down_y
        } else {
            through_depth
        };
        outward.min(downward)
    } else {
        across.min(through_depth)
    }
}

pub(super) fn check(
    forces: &MemberForcesAt,
    ctx: &DesignCtx,
    shape: &SectionShape,
    allow: &RcAllow,
    fc_mpa: f64,
    concrete_class: ConcreteClass,
) -> Result<CheckComponent, String> {
    if !matches!(
        concrete_class,
        ConcreteClass::Normal | ConcreteClass::UserDefined
    ) || !(18.0..=60.0).contains(&fc_mpa)
    {
        return Err("普通コンクリートのFc 18〜60 N/mm²が適用範囲です".into());
    }
    let SectionShape::RcBeamRect { b, d, rebar } = shape else {
        return Err("RC梁の断面形状を確認できません".into());
    };
    let moment_nmm = forces
        .mz
        .filter(|m| m.is_finite())
        .ok_or("同じ荷重組合せの曲げモーメントMzを確認できません")?;
    let span = ctx.rc_beam_bond.as_ref();
    let ld_mm = match span {
        Some(span) => *span.clear_length_mm.as_ref().map_err(Clone::clone)?,
        None => ctx
            .clear_length
            .filter(|ld| ld.is_finite() && *ld > 0.0)
            .ok_or("両端フェース間の内法長さを確認できません")?,
    };
    let cast_down = span.map_or(Ok([0.0, -1.0]), |span| span.cast_down)?;
    let slabs = match ctx.rc_beam_bending.as_ref() {
        Some(bending) => {
            bending
                .section_at(forces.pos)
                .ok_or("指定断面の床板の取付きを確認できません")?
                .bond_slabs?
        }
        None if ctx.beam_has_slab => return Err("床板の取付きと外周を確認できません".into()),
        None => [[0.0; 2]; 2],
    };
    let long_term = ctx.term == LoadTerm::Long;
    let equation = if long_term { "16.2" } else { "16.4" };
    let response_detail = span.map_or_else(
        || "。内法内の曲げ・せん断分布は未確認".into(),
        RcBeamBondSpan::response_detail,
    );
    if moment_nmm == 0.0 {
        return Ok(CheckComponent {
            section: crate::SectionCheck::at(forces, crate::SectionComparison::RcBond { demand_mpa: 0.0, allowable_mpa: None, long_term }),
            kind: CheckKind::Bond,
            ratio: 0.0,
            detail: format!(
                "式({equation})・通し筋のみ（カットオフ筋は別途照査）。引張応力度0、ld={ld_mm:.1} mm{response_detail}"
            ),
        });
    }
    let (flexure, note) = flexure_at(forces, ctx, shape, allow)?;
    let (depth_mm, stress) = flexure
        .signed_stress_at(moment_nmm)
        .ok_or("段別配筋の引張応力度を求められません")?;
    let response = span.map(|span| &span.response);
    let shear_cracking_excluded = response.is_some_and(|value| {
        value
            .as_ref()
            .is_ok_and(|response| no_shear_cracking(response, shape, fc_mpa))
    });
    let (effective_mm, length_label) = if shear_cracking_excluded {
        (ld_mm, "ld（式(15.1)以下）")
    } else {
        (ld_mm - depth_mm, "ld−d")
    };
    if !effective_mm.is_finite() || effective_mm <= 0.0 {
        return Err("有効付着長さが正の値になりません".into());
    }
    let diameter_mm = rebar.main_dia.designation_or_diameter_mm();
    let bars = rebar
        .bar_positions(*b, *d)
        .map_err(|_| "梁の主筋位置を求められません")?;
    let mut controlling: Option<BarCheck> = None;
    let mut prev_bar: Option<RebarPoint> = None;
    let mut layer = 1;
    for bar in bars {
        if let Some(previous) = prev_bar {
            if (previous.y >= 0.0) != (bar.y >= 0.0) {
                layer = 1;
            } else if previous.y != bar.y {
                layer += 1;
            }
        }
        prev_bar = Some(bar);
        let stress_mpa = stress(depth_from_compression_mm(*d, moment_nmm, bar));
        if stress_mpa <= 0.0 {
            continue;
        }
        let cover = cover_mm(bar, b / 2.0, d / 2.0, diameter_mm / 2.0, slabs);
        let upper = is_top_cast(casting_depth_mm(bar, cast_down, [b / 2.0, d / 2.0], slabs));
        let allowance_mpa =
            covered_allowable_bond(fc_mpa, upper, long_term, cover, diameter_mm) * 0.8;
        let bond_mpa = stress_mpa * diameter_mm / (4.0 * effective_mm);
        let ratio = bond_mpa / allowance_mpa;
        if !(allowance_mpa > 0.0 && ratio.is_finite()) {
            return Err("主筋の実かぶりまたは平均付着応力度を確認できません".into());
        }
        if controlling
            .as_ref()
            .is_none_or(|previous| ratio > previous.ratio)
        {
            controlling = Some(BarCheck {
                ratio,
                layer,
                on_upper_face: bar.y >= 0.0,
                upper,
                stress_mpa,
                bond_mpa,
                allowance_mpa,
                cover,
            });
        }
    }
    let BarCheck {
        ratio,
        layer,
        on_upper_face,
        upper,
        stress_mpa,
        bond_mpa,
        allowance_mpa,
        cover,
    } = controlling.ok_or("引張側の主筋を確認できません")?;
    let face = if on_upper_face { "上側" } else { "下側" };
    let classification = if upper {
        "上端筋"
    } else {
        "その他の鉄筋"
    };
    let mut detail = format!(
        "式({equation})・通し筋のみ（カットオフ筋は別途照査）。付着検定比={ratio:.3}、支配段={face}{layer}段目（表6.3の{classification}）、実かぶり={cover:.2} mm、σt={stress_mpa:.3} N/mm²、τa2={bond_mpa:.4} N/mm²、0.8fa={allowance_mpa:.4} N/mm²、ld={ld_mm:.1} mm、{length_label}={effective_mm:.1} mm"
    );
    if let Some(note) = note {
        detail.push_str(&format!("。{note}"));
    }
    detail.push_str(&response_detail);
    Ok(CheckComponent {
        section: crate::SectionCheck::at(
            forces,
            crate::SectionComparison::RcBond {
                demand_mpa: bond_mpa,
                allowable_mpa: Some(allowance_mpa),
                long_term,
            },
        ),
        kind: CheckKind::Bond,
        ratio,
        detail,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn physical_cover_uses_slab_reentrant_corner() {
        let bar = RebarPoint { x: 132.0, y: 240.0 };
        assert!((cover_mm(bar, 150.0, 270.0, 10.0, [[0.0; 2]; 2]) - 8.0).abs() < 1e-12);
        assert!((cover_mm(bar, 150.0, 270.0, 10.0, [[70.0, 60.0], [0.0; 2]]) - 20.0).abs() < 1e-12);
    }

    #[test]
    fn rolled_beam_uses_casting_vertical_for_the_table_6_3_position() {
        let bar = RebarPoint {
            x: 170.0,
            y: -120.0,
        };
        assert_eq!(
            casting_depth_mm(bar, [0.0, -1.0], [200.0, 300.0], [[0.0; 2]; 2]),
            180.0
        );
        assert_eq!(
            casting_depth_mm(bar, [-1.0, 0.0], [200.0, 300.0], [[0.0; 2]; 2]),
            370.0
        );
    }
}
