//! RC梁の材端別基準。各端で局所 Mz の正・負順に評価する。

use super::{
    checked_length_mm, rc_beam_young_ratio, rc_concrete_fc, rc_reference_yield_moment, Envelope,
    StrengthBasis,
};
use crate::frame::beam::{end_geometry, BeamElement};
use crate::rc_beam_backbone::{
    rc_beam_alpha_evaluation, rc_beam_second_slope, rc_beam_yield_evaluation, span_stiffness,
};
use sepika_core::{
    model::{ElementData, MemberPosition, Model},
    section_shape::SectionShape,
};
use sepika_section::rc_capacity::{rc_crack_moment, RcAlphaSection};

pub(super) fn alpha_section(
    flanged: bool,
    effective_width_mm: f64,
    top: bool,
    slab_mm2: f64,
) -> RcAlphaSection {
    match (flanged, top) {
        (false, _) => RcAlphaSection::Rectangular,
        (true, true) => RcAlphaSection::TTopTension {
            effective_width_mm,
            slab_tension_area_mm2: slab_mm2,
        },
        (true, false) => RcAlphaSection::TBottomTension { effective_width_mm },
    }
}

pub(super) fn backbones(
    data: &ElementData,
    model: &Model,
    basis: StrengthBasis,
    areas: [Option<u32>; 2],
) -> Result<[[Envelope; 2]; 2], String> {
    let span_mm = checked_length_mm(data, model)? / 2.0;
    let beam = BeamElement::try_new(data, model)?;
    let k0 = span_stiffness(beam.e * beam.iz, span_mm).map_err(|e| e.to_string())?;
    let end = |index: usize, position| -> Result<[Envelope; 2], String> {
        let member = &*model.member_at_position(data, position);
        let Some(SectionShape::RcBeamRect { b, d, rebar }) =
            model.element_section(member).and_then(|s| s.shape.as_ref())
        else {
            return Err("材端にRC梁の断面が必要です".into());
        };
        let fc = rc_concrete_fc(member, model)?;
        let n = rc_beam_young_ratio(member, model).map_err(|e| e.to_string())?;
        let geometry = end_geometry(model, data, *b, *d, index)?;
        let flanged = model.slab_attachment(data.id).is_some();
        let slab_mm2 = match (flanged, areas[index]) {
            (true, None) => {
                return Err(
                    "上端主筋と同材種・同重心高さの定着したスラブ引張筋面積が未確認です".into(),
                )
            }
            (false, Some(area)) if area != 0 => {
                return Err("スラブ協力なしの梁にスラブ引張筋を加算できません".into())
            }
            (_, area) => f64::from(area.unwrap_or_default()),
        };
        let bars = rebar.bar_positions(*b, *d).map_err(|e| e.to_string())?;
        let z0 = geometry.centroid_mm;
        let bar_mm2 = rebar.main_dia.area_mm2();
        let mut area_mm2 = geometry.area_mm2;
        let mut first_mm3 = 0.0;
        let mut second_mm4 = geometry.inertia_mm4;
        for (area, z) in bars
            .iter()
            .map(|bar| (bar_mm2, d / 2.0 + bar.y))
            .chain([(slab_mm2, d - rebar.top_centroid_from_edge())])
        {
            let converted = (n - 1.0) * area;
            area_mm2 += converted;
            first_mm3 += converted * (z - z0);
            second_mm4 += converted * (z - z0).powi(2);
        }
        let centroid_mm = z0 + first_mm3 / area_mm2;
        let inertia_mm4 = second_mm4 - first_mm3.powi(2) / area_mm2;
        let evaluate = |top: bool| -> Result<Envelope, String> {
            let tension = rebar.bending_steel(*d, top).tension;
            let section = alpha_section(flanged, geometry.width_mm, top, slab_mm2);
            let my = rc_reference_yield_moment(member, model, basis, top, slab_mm2)?;
            let edge_mm = if top { d - centroid_mm } else { centroid_mm };
            let mc = rc_crack_moment(fc, inertia_mm4 / edge_mm);
            let alpha = rc_beam_alpha_evaluation(
                *b,
                *d,
                tension.effective_depth_mm,
                tension.area_mm2,
                section,
                span_mm / d,
                n,
                Some(geometry.inertia_mm4),
            )
            .map_err(|e| e.to_string())?;
            // 幾何断面の降伏割線を維持し、弾性梁が負担する回転だけを控除する。
            let ratio = alpha.alpha_y * geometry.inertia_mm4 / beam.iz;
            let evaluation = rc_beam_yield_evaluation(my, ratio, k0).map_err(|e| e.to_string())?;
            evaluation
                .additional_flexibility
                .map_err(|e| e.to_string())?;
            let tc = mc / k0;
            let ty = evaluation.total_rotation_rad;
            rc_beam_second_slope(mc, my, tc, ty).map_err(|e| e.to_string())?;
            Ok(Envelope {
                mc,
                tc,
                my,
                ty,
                mu: my,
            })
        };
        let top = evaluate(true).map_err(|e| format!("上端引張時 {e}"))?;
        let bottom = evaluate(false).map_err(|e| format!("下端引張時 {e}"))?;
        Ok(if index == 0 {
            [top, bottom]
        } else {
            [bottom, top]
        })
    };
    Ok([
        end(0, MemberPosition::I).map_err(|e| format!("i端 {e}"))?,
        end(1, MemberPosition::J).map_err(|e| format!("j端 {e}"))?,
    ])
}
