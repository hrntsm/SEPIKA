//! 線材のせん断降伏耐力 Qy と降伏イベントを記録する。
//!
//! - [`ShearThreshold`] / [`DirThreshold`] / [`ShearDir`] — 方向別 Qy しきい値
//! - [`build_shear_yield_thresholds`] — 全部材のしきい値を組み立て
//! - [`track_shear_yield`] — 各ステップのせん断降伏を軸力 σ0 を反映して判定

use super::geom::member_local_frame;
use super::geom::{axial_compression, dot3, recording_force};
use super::types::{MemberShearDiagnostic, MemberShearYield, ShearYieldEvent};
use sepika_core::ids::ElemId;
use sepika_core::material_grade::{
    material_strength_factor_main_rebar, material_strength_factor_steel,
};
use sepika_core::model::{ElementData, Material, MaterialCategory, MemberPosition, Model, Section};
use sepika_core::section_shape::SectionShape;
use sepika_element::behavior::{Ctx, ElementBehavior, LoadedFrameResponse};
use sepika_section::rc_capacity::{rc_qsu_simple, RcCapacityInput};

/// せん断降伏耐力 Qy の判定しきい値（部材ごと、局所 y・z 方向、独立）。
pub(crate) struct ShearThreshold {
    pub(crate) y: DirThreshold,
    pub(crate) z: DirThreshold,
    ends: [Option<Box<[DirThreshold; 2]>>; 2],
}

/// せん断降伏耐力 Qy の算定方式（方向別）。
pub(crate) enum DirThreshold {
    Static(f64),
    RcArakawa {
        /// σ0 抜きの入力一式（`sigma_0` は常に 0.0 のプレースホルダ。
        /// [`DirThreshold::qy`] が呼び出しのたびに軸力由来の値へ差し替える）。
        input: RcCapacityInput,
        /// 全断面積 [mm²]（= b・D。方向によらず同一値。σ0 = 圧縮軸力/gross_area
        /// の算定に用いる）。
        gross_area: f64,
    },
}

impl DirThreshold {
    fn reached(&self, shear_n: f64, compression_n: f64) -> bool {
        let limit_n = self.qy(compression_n.max(0.0));
        limit_n.is_finite() && shear_n.abs() >= limit_n
    }

    /// 圧縮軸力 `n_compress` [N]（0 以上。引張は呼び出し側で 0 として渡す）から Qy [N] を求める。
    pub(crate) fn qy(&self, n_compress: f64) -> f64 {
        match self {
            DirThreshold::Static(v) => *v,
            DirThreshold::RcArakawa { input, gross_area } => {
                let sigma_0 = if *gross_area > 0.0 {
                    n_compress / gross_area
                } else {
                    0.0
                };
                let mut inp = *input;
                inp.sigma_0 = sigma_0;
                rc_qsu_simple(&inp)
            }
        }
    }
}

/// せん断降伏耐力 Qy 算定対象の方向（局所座標系。せい方向＝ローカル y）。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum ShearDir {
    /// 局所 y 方向（強軸曲げ＝Mz 面に伴うせん断、`Section.as_z` 対応）。
    Y,
    /// 局所 z 方向（弱軸曲げ＝My 面に伴うせん断、`Section.as_y` 対応）。
    Z,
}

fn real_rebar_capacity_input(
    shape: &SectionShape,
    mat: &Material,
    rebar_mat: Option<&Material>,
    shear_mat: Option<&Material>,
    dir: ShearDir,
    clear_span: f64,
) -> Option<RcCapacityInput> {
    let (b, d, steel_candidates, pw) = match shape {
        SectionShape::RcBeamRect { b, d, rebar } => {
            if dir != ShearDir::Y {
                return None;
            }
            let bottom = rebar.bending_steel(*d, false).tension;
            let top = rebar.bending_steel(*d, true).tension;
            (
                *b,
                *d,
                vec![
                    (bottom.area_mm2, bottom.effective_depth_mm),
                    (top.area_mm2, top.effective_depth_mm),
                ],
                rebar.pw(*b),
            )
        }
        SectionShape::RcColumnRect { b, d, rebar } => {
            let edge = rebar.edge_steel(
                if dir == ShearDir::Y {
                    sepika_core::rc_rebar_geom::RectEdge::Top
                } else {
                    sepika_core::rc_rebar_geom::RectEdge::Left
                },
                *b,
                *d,
            );
            let (width, depth, pw) = if dir == ShearDir::Y {
                (
                    *b,
                    *d,
                    if rebar.hoop.pitch > 0.0 {
                        rebar.aw_x_mm2() / (*b * rebar.hoop.pitch)
                    } else {
                        0.0
                    },
                )
            } else {
                (
                    *d,
                    *b,
                    if rebar.hoop.pitch > 0.0 {
                        rebar.aw_y_mm2() / (*d * rebar.hoop.pitch)
                    } else {
                        0.0
                    },
                )
            };
            (
                width,
                depth,
                vec![(edge.area_mm2, edge.effective_depth_mm)],
                pw,
            )
        }
        SectionShape::RcColumnCircle { d, rebar } => {
            let side = rebar.equivalent_square_side_mm(*d);
            (
                side,
                side,
                vec![(
                    rebar.equivalent_tension_area_mm2(),
                    rebar.equivalent_effective_depth_mm(*d),
                )],
                rebar.pw(side),
            )
        }
        _ => return None,
    };
    let fc = mat.fc?;
    if b <= 0.0 || d <= 0.0 {
        return None;
    }
    let input_for = |(at, d_eff)| RcCapacityInput {
        b,
        d,
        at,
        d_eff,
        sigma_y: sepika_core::material_grade::rebar_yield_strength(rebar_mat)
            .or(mat.fy)
            .unwrap_or(345.0)
            * rebar_mat
                .map(material_strength_factor_main_rebar)
                .unwrap_or(1.1),
        fc,
        pw,
        sigma_wy: sepika_core::material_grade::shear_rebar_yield_strength(shear_mat)
            .unwrap_or(sepika_core::material_grade::SHEAR_REBAR_DEFAULT_FY),
        clear_span,
        sigma_0: 0.0,
    };
    steel_candidates
        .into_iter()
        .filter(|(at, d_eff)| *at > 0.0 && *d_eff > 0.0)
        .map(input_for)
        .min_by(|a, b| {
            rc_qsu_simple(a)
                .partial_cmp(&rc_qsu_simple(b))
                .unwrap_or(std::cmp::Ordering::Equal)
        })
}

/// 方向別のせん断降伏耐力しきい値（[`DirThreshold`]）を組み立てる。
#[derive(Clone, Copy)]
pub(crate) struct SecMaterials<'a> {
    pub material: Option<&'a Material>,
    pub rebar_mat: Option<&'a Material>,
    pub shear_mat: Option<&'a Material>,
}

/// 断面形状から精算できる場合は [`DirThreshold::RcArakawa`]、他は [`DirThreshold::Static`] とする。
fn build_dir_threshold(
    as_area: f64,
    mats: SecMaterials<'_>,
    section: Option<&Section>,
    dir: ShearDir,
    clear_span: f64,
) -> DirThreshold {
    let SecMaterials {
        material,
        rebar_mat,
        shear_mat,
        ..
    } = mats;
    if as_area <= 0.0 {
        return DirThreshold::Static(f64::INFINITY);
    }
    let Some(mat) = material else {
        return DirThreshold::Static(f64::INFINITY);
    };
    let shape = section.and_then(|s| s.shape.as_ref());
    if mat.category == MaterialCategory::Steel {
        return DirThreshold::Static(f64::INFINITY);
    }
    if let Some(shape) = shape {
        if let Some(input) =
            real_rebar_capacity_input(shape, mat, rebar_mat, shear_mat, dir, clear_span)
        {
            if rc_qsu_simple(&input) > 0.0 {
                return DirThreshold::RcArakawa {
                    gross_area: input.b * input.d,
                    input,
                };
            }
        }
    }
    if let Some(fy) = mat.fy {
        return DirThreshold::Static(
            as_area * fy * material_strength_factor_steel(mat) / 3.0_f64.sqrt(),
        );
    }
    let Some(fc) = mat.fc else {
        return DirThreshold::Static(f64::INFINITY);
    };
    DirThreshold::Static(as_area * 0.7 * fc.sqrt())
}

/// せん断降伏耐力 Qy [N] を算定する。
///
/// 軸力なし（σ0=0）の静的評価。
#[cfg(test)]
pub(crate) fn compute_shear_yield_qy(
    as_area: f64,
    mats: SecMaterials<'_>,
    section: Option<&Section>,
    dir: ShearDir,
    clear_span: f64,
) -> f64 {
    build_dir_threshold(as_area, mats, section, dir, clear_span).qy(0.0)
}

/// 部材長（節点間距離）[mm]。節点参照が欠落・退化の場合は None。
fn elem_length(model: &Model, elem: &ElementData) -> Option<f64> {
    let len = model.member_length(elem);
    (len > 0.0).then_some(len)
}

pub(crate) fn build_shear_yield_thresholds(model: &Model) -> Vec<ShearThreshold> {
    model
        .elements
        .iter()
        .map(|elem| {
            if sepika_element::frame::beam::is_elastic_wall_girder(model, elem) {
                return ShearThreshold {
                    y: DirThreshold::Static(f64::INFINITY),
                    z: DirThreshold::Static(f64::INFINITY),
                    ends: [None, None],
                };
            }
            let raw_length = elem_length(model, elem).unwrap_or(0.0);
            let [ly, lz] = sepika_element::frame::rigid_arm::flexible_lengths_mm(
                &model.analysis_rigid_zone(elem),
                raw_length,
            );
            let section_threshold = |local: &ElementData| {
                let sec = model.element_section(local);
                let mats = SecMaterials {
                    material: model.element_material(local),
                    rebar_mat: model.element_rebar_material(local),
                    shear_mat: model.element_shear_rebar_material(local),
                };
                let (as_y, as_z) = sec.map(|s| (s.as_y, s.as_z)).unwrap_or((0.0, 0.0));
                [
                    build_dir_threshold(as_z, mats, sec, ShearDir::Y, ly),
                    build_dir_threshold(as_y, mats, sec, ShearDir::Z, lz),
                ]
            };
            let [y, z] = section_threshold(elem);
            let ends = [0, 1].map(|end| {
                let local = model.member_at_position(elem, MemberPosition::end(end));
                (local.section != elem.section).then(|| Box::new(section_threshold(&local)))
            });
            ShearThreshold { y, z, ends }
        })
        .collect()
}

/// せん断降伏イベントの追跡（曲げとは独立の判定）。
pub(crate) fn track_shear_yield(
    model: &Model,
    behaviors: &[Box<dyn ElementBehavior>],
    responses: &[Option<LoadedFrameResponse>],
    thresholds: &[ShearThreshold],
    step: u32,
    events: &mut Vec<ShearYieldEvent>,
) -> Result<(), String> {
    let ctx = Ctx { model };
    for (i, ((elem, b), response)) in model
        .elements
        .iter()
        .zip(behaviors)
        .zip(responses)
        .enumerate()
    {
        if b.member_shear_status().is_some()
            || sepika_element::frame::beam::is_elastic_wall_girder(model, elem)
            || elem.nodes.len() != 2
        {
            continue;
        }
        let [pi, pj] = model.member_axis_coords(elem)?;
        if sepika_core::geom::vec3::dist(pi, pj) <= 0.0 {
            continue;
        }
        let frame = member_local_frame(elem, pi, pj)
            .map_err(|reason| format!("部材 ID {} の局所座標: {reason}", elem.id.0))?;
        let ex = frame.rot[0];
        let ey = frame.rot[1];
        let ez = frame.rot[2];

        let f = recording_force(b.as_ref(), response.as_ref(), &ctx);
        let f_i = [f.data[0], f.data[1], f.data[2]];
        let f_j = [f.data[6], f.data[7], f.data[8]];
        let th = &thresholds[i];
        let reached = if th.ends.iter().any(Option::is_some) {
            let length_mm = model.member_length(elem);
            let center_mm = if response.is_some() && model.is_general_rc_girder(elem) {
                let adjacency = sepika_core::adjacency::NodeAdjacency::primary_frame(model);
                let [i_mm, j_mm] =
                    sepika_core::face_distance::rc_girder_faces_mm(model, elem, &adjacency)
                        .ok_or_else(|| {
                            format!(
                                "部材 ID {} のせん断降伏判定で内法中央を確定できません",
                                elem.id.0
                            )
                        })?;
                i_mm.midpoint(j_mm)
            } else {
                0.5 * length_mm
            };
            let arms_mm = sepika_element::frame::rigid_arm::resolved_arms_mm(
                &model.analysis_rigid_zone(elem),
                length_mm,
            );
            let mut reached = false;
            for (axis, (direction, center)) in [(ey, &th.y), (ez, &th.z)].into_iter().enumerate() {
                let [left_mm, right_mm] = arms_mm[axis];
                for (end, (force, x_mm)) in [(f_i, left_mm), (f_j, length_mm - right_mm)]
                    .into_iter()
                    .enumerate()
                {
                    let limit = th.ends[end].as_ref().map_or(center, |pair| &pair[axis]);
                    if let Some(response) = response {
                        let cut = |x_mm| {
                            response
                                .section
                                .at_girder_check_end_mm(x_mm, length_mm, end == 0)
                        };
                        let face = cut(x_mm)?;
                        reached |= limit.reached(face[1 + axis], -face[0]);
                        // 集中荷重位置では中央断面の両側を調べる。
                        let middle = cut(center_mm)?;
                        reached |= center.reached(middle[1 + axis], -middle[0]);
                    } else {
                        let q_n = dot3(force, direction);
                        let compression_n = if end == 0 {
                            dot3(force, ex)
                        } else {
                            -dot3(force, ex)
                        };
                        // 部材荷重なしでは、同じせん断力と軸力が中央にも作用する。
                        reached |=
                            limit.reached(q_n, compression_n) || center.reached(q_n, compression_n);
                    }
                }
            }
            reached
        } else {
            let vy = dot3(f_i, ey).abs().max(dot3(f_j, ey).abs());
            let vz = dot3(f_i, ez).abs().max(dot3(f_j, ez).abs());
            let n_compress = axial_compression(f_i, f_j, ex);
            th.y.reached(vy, n_compress) || th.z.reached(vz, n_compress)
        };
        if reached {
            events.push(ShearYieldEvent {
                step,
                elem: elem.id,
                detail: None,
            });
        }
    }
    Ok(())
}

pub(super) fn record_member_shear(
    model: &Model,
    behaviors: &[Box<dyn ElementBehavior>],
    step: u32,
    events: &mut Vec<ShearYieldEvent>,
    diagnostics: &mut Vec<MemberShearDiagnostic>,
) {
    for (elem, behavior) in model.elements.iter().zip(behaviors) {
        let Some(status) = behavior.member_shear_status() else {
            continue;
        };
        if let Some(reason) = &status.span_issue {
            record_shear_diagnostic(diagnostics, elem.id, step, None, status.is_rc, reason);
        }
        for (index, end) in status.ends.iter().enumerate() {
            let at_i = index == 0;
            if let Some(reason) = &status.end_issues[index] {
                record_shear_diagnostic(
                    diagnostics,
                    elem.id,
                    step,
                    Some(at_i),
                    status.is_rc,
                    reason,
                );
            }
            match end {
                Some(Ok(end))
                    if end.reached
                        && !events.iter().any(|event| {
                            event.elem == elem.id
                                && event.detail.is_some_and(|detail| {
                                    detail.at_i == at_i
                                        && detail.governing_axis == end.governing_axis
                                })
                        }) =>
                {
                    events.push(ShearYieldEvent {
                        step,
                        elem: elem.id,
                        detail: Some(MemberShearYield {
                            at_i,
                            is_rc: status.is_rc,
                            shear_n: end.shear_n,
                            limit_n: end.limit_n,
                            governing_axis: end.governing_axis,
                            exactly_at_limit: end.exactly_at_limit,
                        }),
                    });
                }
                Some(Err(reason)) => record_shear_diagnostic(
                    diagnostics,
                    elem.id,
                    step,
                    Some(at_i),
                    status.is_rc,
                    reason,
                ),
                _ => {}
            }
        }
    }
}

pub(super) fn record_shear_diagnostic(
    diagnostics: &mut Vec<MemberShearDiagnostic>,
    elem: ElemId,
    step: u32,
    at_i: Option<bool>,
    is_rc: bool,
    reason: &str,
) {
    if diagnostics
        .iter()
        .any(|previous| previous.elem == elem && previous.at_i == at_i && previous.reason == reason)
    {
        return;
    }
    diagnostics.push(MemberShearDiagnostic {
        step,
        elem,
        at_i,
        is_rc,
        reason: reason.into(),
    });
}

#[cfg(test)]
mod ratio_contract_tests {
    use super::*;

    #[test]
    fn shear_factory_uses_web_width_effective_depth_and_decimal_hoop_ratio() {
        use sepika_core::ids::MaterialId;
        use sepika_core::model::MaterialCategory;
        use sepika_core::section_shape::{BeamStirrup, RcBeamRebar};
        let main_dia = (2400.0 / std::f64::consts::PI).sqrt();
        let hoop_dia = (120.0 / std::f64::consts::PI).sqrt();
        let shape = SectionShape::RcBeamRect {
            b: 300.0,
            d: 600.0,
            rebar: RcBeamRebar {
                main_dia: sepika_core::section_shape::RebarSize::DiameterMm(main_dia),
                top: vec![3],
                bottom: vec![3],
                cover: 60.0 - hoop_dia - main_dia / 2.0,
                stirrup: BeamStirrup {
                    dia: sepika_core::section_shape::RebarSize::DiameterMm(hoop_dia),
                    pitch: 100.0,
                    legs: 2,
                },
            },
        };
        let mat = Material {
            id: MaterialId(0),
            name: "FC24".into(),
            category: MaterialCategory::Concrete,
            young: 20_000.0,
            poisson: 0.2,
            density: 0.0,
            shear: None,
            fc: Some(24.0),
            fy: None,
            approved_rebar: Default::default(),
            strength_factor: None,
            concrete_class: Default::default(),
        };
        let input =
            real_rebar_capacity_input(&shape, &mat, None, None, ShearDir::Y, 3000.0).unwrap();
        assert!((input.at - 1800.0).abs() < 1e-9);
        assert_eq!(input.b, 300.0);
        assert_eq!(input.d, 600.0);
        assert!((input.d_eff - 540.0).abs() < 1e-12);
        assert!((input.pw - 0.002).abs() < 1e-15);
        assert!((rc_qsu_simple(&input) - 235_681.416_383_415_87).abs() < 1e-8);
    }
}
