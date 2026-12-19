//! 耐震壁（Wall 要素 × RcWall 形状）のせん断検定配線。

use super::common::ForcesAt;
mod allowable;

use crate::rc::wall_nonlinear::{wall_shear_trilinear, WallShearTrilinearInput};
use crate::wall_check::{WallCheckKind, WallIssue, WallResult, WallShearReference, WallSkipKind};
use crate::{CheckComponent, CheckKind, CheckOutcome, CheckResult, LoadTerm};
use sepika_core::ids::{ElemId, LoadCaseId, NodeId};
use sepika_core::model::rc_wall_opening_geometry;
use sepika_core::model::{ElementKind, LoadCase, Model, WallSideColumnIndex};
use sepika_core::section_shape::SectionShape;
use sepika_element::frame::beam::MemberForces;
use std::borrow::Cow;
use std::cell::{OnceCell, RefCell};
use std::collections::HashMap;

impl From<sepika_core::model::RcWallOpeningIssue> for WallIssue {
    fn from(error: sepika_core::model::RcWallOpeningIssue) -> Self {
        use sepika_core::model::RcWallOpeningIssue;
        match error {
            RcWallOpeningIssue::Outside(reason) => WallSkipKind::NotApplicable.issue(reason),
            RcWallOpeningIssue::Unresolved(reason) => WallSkipKind::MissingInput.issue(reason),
        }
    }
}

impl From<sepika_element::wall::static_face::WallFaceError> for WallIssue {
    fn from(error: sepika_element::wall::static_face::WallFaceError) -> Self {
        use sepika_element::wall::static_face::WallFaceError;
        match error {
            WallFaceError::MissingResponse(reason) => WallSkipKind::MissingResponse.issue(reason),
            WallFaceError::ReleaseResidual(reason) => WallSkipKind::NotApplicable.issue(reason),
            WallFaceError::MissingInput(reason) => WallSkipKind::MissingInput.issue(reason),
            WallFaceError::Unsupported(reason) => WallSkipKind::NotImplemented.issue(reason),
            WallFaceError::Invalid(reason) => WallSkipKind::InvalidInput.issue(reason),
        }
    }
}

#[derive(Clone, Copy)]
pub(crate) struct WallSafetyReference<'a> {
    pub(crate) forces: &'a [(ElemId, MemberForces)],
    pub(crate) route: crate::wall_check::WallSafetyRoute,
    pub(crate) factor: f64,
}

pub(super) struct WallCheckContext<'a> {
    model: &'a Model,
    term: LoadTerm,
    selected_terms: Option<&'a [(LoadCaseId, f64)]>,
    side_columns: OnceCell<WallSideColumnIndex>,
    continuous: RefCell<HashMap<ElemId, WallResult>>,
    safety: Option<Result<WallSafetyReference<'a>, (WallSkipKind, &'a str)>>,
    reference_cases: OnceCell<Result<Cow<'a, [LoadCase]>, WallIssue>>,
}

impl<'a> WallCheckContext<'a> {
    pub(super) fn new(
        model: &'a Model,
        term: LoadTerm,
        selected_terms: Option<&'a [(LoadCaseId, f64)]>,
    ) -> Self {
        Self {
            model,
            term,
            selected_terms,
            side_columns: OnceCell::new(),
            continuous: RefCell::new(HashMap::new()),
            safety: None,
            reference_cases: OnceCell::new(),
        }
    }

    fn kinds(&self) -> &'static [WallCheckKind] {
        if self.safety.is_some() {
            &[WallCheckKind::SafetyShear]
        } else {
            &[
                WallCheckKind::AllowableShear,
                WallCheckKind::ReferenceSkeleton,
            ]
        }
    }

    fn reference_cases(&self) -> Result<&[LoadCase], WallIssue> {
        self.reference_cases
            .get_or_init(|| match self.selected_terms {
                Some(terms) => terms
                    .iter()
                    .filter(|(_, factor)| *factor != 0.0)
                    .map(|(id, factor)| {
                        if !factor.is_finite() {
                            return Err(
                                WallSkipKind::InvalidInput.issue("参照荷重係数が非有限です")
                            );
                        }
                        self.model
                            .load_cases
                            .iter()
                            .find(|case| case.id == *id)
                            .cloned()
                            .ok_or_else(|| {
                                WallSkipKind::MissingInput.issue("参照荷重ケースが不足しています")
                            })
                    })
                    .collect::<Result<Vec<_>, _>>()
                    .map(Cow::Owned),
                None => Ok(Cow::Borrowed(&self.model.load_cases)),
            })
            .as_deref()
            .map_err(Clone::clone)
    }
}

/// 耐震壁（Wall 要素 × RcWall 形状）のせん断検定を一括で `out` へ追加する。
pub(super) fn check_walls(
    context: &WallCheckContext<'_>,
    member_forces: &[(ElemId, ForcesAt<'_>)],
    reference_batch: &[(ElemId, ForcesAt<'_>)],
    out: &mut Vec<(NodeId, String, CheckOutcome)>,
) -> HashMap<ElemId, WallShearReference> {
    let mut rows = Vec::new();
    let skeletons = check_rows(context, member_forces, reference_batch, &mut rows);
    out.extend(rows.into_iter().map(|(node, kind, result)| {
        let label = if kind == WallCheckKind::ReferenceSkeleton {
            "耐震壁(RC)せん断非線形"
        } else {
            "耐震壁(RC)"
        };
        let outcome = match result {
            Ok(row) => CheckOutcome::Checked(row),
            Err(issue) => CheckOutcome::Skipped {
                reason: issue.reason,
            },
        };
        (node, label.into(), outcome)
    }));
    skeletons
}

fn check_rows(
    context: &WallCheckContext<'_>,
    member_forces: &[(ElemId, ForcesAt<'_>)],
    reference_batch: &[(ElemId, ForcesAt<'_>)],
    out: &mut Vec<(NodeId, WallCheckKind, WallResult)>,
) -> HashMap<ElemId, WallShearReference> {
    let model = context.model;
    let mut skeletons = HashMap::new();
    for &(id, forces) in member_forces {
        let first = out.len();
        skeletons.extend(check_walls_selected(
            context,
            &[(id, forces)],
            reference_batch,
            out,
        ));
        let Some(method) = model
            .element(id)
            .and_then(|elem| reference_shear_method(model, model.element_section(elem)))
        else {
            continue;
        };
        let method = method.label();
        for (_, kind, outcome) in &mut out[first..] {
            if *kind == WallCheckKind::ReferenceSkeleton {
                match outcome {
                    Ok(result) => result.basis = format!("{}（{method}）", result.basis),
                    Err(issue) => issue.reason.insert_str(0, &format!("{method}: ")),
                }
            }
        }
    }
    skeletons
}

fn check_walls_selected(
    context: &WallCheckContext<'_>,
    member_forces: &[(ElemId, ForcesAt<'_>)],
    reference_batch: &[(ElemId, ForcesAt<'_>)],
    out: &mut Vec<(NodeId, WallCheckKind, WallResult)>,
) -> HashMap<ElemId, WallShearReference> {
    let model = context.model;
    let mut skeletons = HashMap::new();
    for (eid, forces) in member_forces {
        let Some(elem) = model.element(*eid) else {
            continue;
        };
        if elem.kind != ElementKind::Wall {
            continue;
        }
        let Some(sec) = model.element_section(elem) else {
            continue;
        };
        let Some(SectionShape::RcWall {
            thickness,
            ps,
            pwh_ratio,
            pwv_ratio,
            ..
        }) = sec.shape
        else {
            continue;
        };
        let Some(mat) = model.element_material(elem) else {
            for &kind in context.kinds() {
                out.push((
                    elem.nodes[0],
                    kind,
                    Err(WallSkipKind::MissingInput.issue(format!(
                        "耐震壁 ID {} のコンクリート材料が未割当または解決不能です（Fc不足）",
                        elem.id.0
                    ))),
                ));
            }
            continue;
        };
        if mat.category != sepika_core::model::MaterialCategory::Concrete {
            for &kind in context.kinds() {
                out.push((
                    elem.nodes[0],
                    kind,
                    Err(WallSkipKind::InvalidInput.issue(format!(
                            "耐震壁 ID {} のコンクリート主材 ID {} の材料区分 {:?} はコンクリート役割に不適合です",
                            elem.id.0, mat.id.0, mat.category
                        ))),
                ));
            }
            continue;
        }
        let fc = mat.fc.unwrap_or(0.0);
        if !fc.is_finite() || fc <= 0.0 {
            for &kind in context.kinds() {
                out.push((elem.nodes[0], kind, Err(WallSkipKind::InvalidInput.issue(format!("耐震壁 ID {} のコンクリート材料 ID {} の Fc が欠落または有限の正値ではありません", elem.id.0, mat.id.0))),));
            }
            continue;
        }
        if !thickness.is_finite() || thickness <= 0.0 {
            for &kind in context.kinds() {
                out.push((
                    elem.nodes[0],
                    kind,
                    Err(WallSkipKind::InvalidInput.issue(format!(
                        "耐震壁 ID {} の実壁厚は有限の正値が必要です",
                        elem.id.0
                    ))),
                ));
            }
            continue;
        }
        let wall_shear_mat = model.element_shear_rebar_material(elem);
        let coords: Vec<[f64; 3]> = elem
            .nodes
            .iter()
            .filter_map(|nid| model.nodes.get(nid.index()))
            .map(|n| n.coord)
            .collect();
        if coords.len() < 3 {
            continue;
        }
        let mut l = 0.0_f64;
        for i in 0..coords.len() {
            for jj in (i + 1)..coords.len() {
                let dx = coords[i][0] - coords[jj][0];
                let dy = coords[i][1] - coords[jj][1];
                l = l.max((dx * dx + dy * dy).sqrt());
            }
        }
        if l < 1e-9 {
            continue;
        }
        let h = coords.iter().map(|c| c[2]).fold(f64::MIN, f64::max)
            - coords.iter().map(|c| c[2]).fold(f64::MAX, f64::min);

        if !sepika_element::wall::misc_wall::wall_is_seismic(elem, model) {
            continue;
        }
        if !sepika_element::wall::misc_wall::is_rc_wall(elem, model) {
            continue;
        }
        let opening =
            rc_wall_opening_geometry(elem, model).map(|geometry| geometry.strength_dimensions());
        let l = opening.map_or(l, |(_, _, _, length)| length);
        let side_column_index = context
            .side_columns
            .get_or_init(|| WallSideColumnIndex::build(model));
        let bindings = match side_column_index.wall_replacement_bindings(elem.id) {
            Ok(bindings) => bindings,
            Err(issues) => {
                for &kind in context.kinds() {
                    out.push((
                        elem.nodes[0],
                        kind,
                        Err(WallSkipKind::InvalidInput.issue(
                            issues
                                .iter()
                                .map(|issue| {
                                    sepika_element::factory::wall_side_column_issue_message(
                                        issue, None,
                                    )
                                })
                                .collect::<Vec<_>>()
                                .join("; "),
                        )),
                    ));
                }
                continue;
            }
        };
        let wall_geometry = sepika_core::model::wall_element_geometry(elem, model);
        let outcome = wall_geometry.as_ref().map_or_else(
            || Err(WallSkipKind::MissingInput.issue("壁の検定用幾何が不足しています")),
            |geometry| {
                allowable::check(context, elem, geometry, &bindings, forces, reference_batch)
            },
        );
        out.push((elem.nodes[0], context.kinds()[0], outcome));
        if context.safety.is_some() {
            continue;
        }
        let q_design = forces
            .iter()
            .map(|(_, f)| f[1].abs().max(f[2].abs()))
            .fold(0.0, f64::max);
        let sigma_wh = match wall_rebar_strength(wall_shear_mat, "横筋") {
            Ok(strength) => strength,
            Err(msg) => {
                out.push((
                    elem.nodes[0],
                    WallCheckKind::ReferenceSkeleton,
                    Err(msg.prefixed(&format!("耐震壁 ID {} の", elem.id.0))),
                ));
                continue;
            }
        };
        let mut nonlinear_issue = (mat.concrete_class != sepika_core::units::ConcreteClass::Normal)
            .then(|| {
                WallSkipKind::NotImplemented.issue("通常コンクリート以外の参考骨格は未対応です")
            });
        let mut column_geometry = [None; 2];
        if !wall_geometry.as_ref().is_some_and(|geometry| {
            sepika_core::geom::vec3::unit_from(geometry.bottom_center, geometry.top_center)
                .is_some_and(|direction| (direction[2].abs() - 1.0).abs() <= 1e-9)
                && geometry.ex_bottom[2].abs() <= 1e-9
        }) {
            nonlinear_issue = Some(WallSkipKind::NotImplemented.issue("原研究で適用未確認の傾斜壁または不正な壁幾何の参考骨格は未対応です（鉛直壁のみ対応）"));
        }
        let mut col_main_area_max = 0.0_f64;
        let mut dc_max = 0.0_f64;
        let mut reference_column_shape = None;
        if let Some(geometry) = &wall_geometry {
            for (side, column_dimensions) in column_geometry.iter_mut().enumerate() {
                let columns: Vec<_> = bindings
                    .iter()
                    .filter(|binding| binding.side == side)
                    .filter_map(|binding| model.element(binding.column))
                    .collect();
                if columns.len() > 1 {
                    nonlinear_issue = Some(
                        WallSkipKind::NotImplemented
                            .issue("同じ壁辺に複数の側柱がある参考骨格は未対応です"),
                    );
                }
                for column in columns {
                    let Some(section) = model.member_section_at_node(column, geometry.bottom[side])
                    else {
                        nonlinear_issue = Some(WallSkipKind::MissingInput.issue(format!(
                            "側柱 ID {} の断面が未割当または解決不能です",
                            column.id.0
                        )));
                        continue;
                    };
                    let Some(column_mat) = section
                        .material
                        .and_then(|id| model.materials.get(id.index()))
                    else {
                        nonlinear_issue = Some(WallSkipKind::MissingInput.issue(format!(
                            "側柱 ID {} のコンクリート主材が未割当または解決不能です",
                            column.id.0
                        )));
                        continue;
                    };
                    if column_mat.category != mat.category
                        || column_mat.concrete_class != mat.concrete_class
                        || column_mat.fc != mat.fc
                        || column_mat.young != mat.young
                        || column_mat.poisson != mat.poisson
                        || column_mat.shear != mat.shear
                    {
                        nonlinear_issue = Some(WallSkipKind::NotImplemented.issue(format!("側柱 ID {} のコンクリート主材 ID {} と壁の材料領域・コンクリート種別が異なる参考骨格は未対応です", column.id.0, column_mat.id.0)));
                    }
                    let Some(shape @ SectionShape::RcColumnRect { b, d, rebar }) =
                        section.shape.as_ref()
                    else {
                        nonlinear_issue = Some(WallSkipKind::InvalidInput.issue(format!("側柱 ID {} の主筋量・骨格用有効断面を解決できません（同質の正方形RC側柱のみ対応）", column.id.0)));
                        continue;
                    };
                    if b != d {
                        nonlinear_issue = Some(WallSkipKind::NotImplemented.issue(format!(
                            "側柱 ID {} の骨格用有効断面は未対応です（正方形RC側柱のみ対応）",
                            column.id.0
                        )));
                    }
                    if !side_column_section_is_parallel(column, model, geometry) {
                        nonlinear_issue = Some(WallSkipKind::NotImplemented.issue(format!("側柱 ID {} の断面方向が壁面内方向・壁面法線に平行ではないため、骨格用有効断面は未対応です", column.id.0)));
                    }
                    if reference_column_shape.is_some_and(|first| first != shape) {
                        nonlinear_issue = Some(WallSkipKind::NotImplemented.issue(format!(
                            "側柱 ID {} の断面寸法・配筋が反対側の柱と非対称な参考骨格は未対応です",
                            column.id.0
                        )));
                    }
                    reference_column_shape = Some(shape);
                    *column_dimensions = Some([*d, *b]);
                    dc_max = dc_max.max(*d);
                    col_main_area_max = col_main_area_max.max(rebar.total_main_area());
                }
            }
        }
        if nonlinear_issue.is_none() {
            nonlinear_issue = match column_geometry {
                [None, None] => Some(
                    WallSkipKind::NotApplicable
                        .issue("両側柱付き壁が参考骨格の適用範囲です（側柱なし）"),
                ),
                [Some(_), None] | [None, Some(_)] => Some(
                    WallSkipKind::NotImplemented
                        .issue("片側のみ側柱がある非対称な参考骨格は未対応です"),
                ),
                [Some(_), Some(_)] => None,
            };
        }
        if opening.is_some() {
            out.push((
                elem.nodes[0],
                WallCheckKind::ReferenceSkeleton,
                Err(WallSkipKind::NotImplemented.issue(format!(
                    "耐震壁 ID {} の有開口壁のQc用開口低減率が未確定のため参考骨格は未対応です",
                    elem.id.0
                ))),
            ));
            continue;
        }
        let horizontal_ratio = match pwh_ratio {
            Some(ratio) if ratio.is_finite() && ratio >= 0.0 && ps.is_finite() && ratio >= ps => {
                Ok(ratio)
            }
            Some(_) => Err(WallSkipKind::InvalidInput
                .issue("横筋比 pwh_ratio が有限・非負・直交最小筋比以上ではありません")),
            None => Err(WallSkipKind::MissingInput
                .issue("横筋比 pwh_ratio が未入力です（直交最小筋比 ps からは推定しません）")),
        };
        let pwh_ratio = match horizontal_ratio {
            Ok(ratio) => ratio,
            Err(msg) => {
                out.push((
                    elem.nodes[0],
                    WallCheckKind::ReferenceSkeleton,
                    Err(msg.prefixed(&format!("耐震壁 ID {} の", elem.id.0))),
                ));
                continue;
            }
        };
        let pwv_ratio = match pwv_ratio {
            Some(ratio) if ratio.is_finite() && ratio >= 0.0 && ps.is_finite() && ratio >= ps => {
                ratio
            }
            _ => {
                out.push((
                    elem.nodes[0],
                    WallCheckKind::ReferenceSkeleton,
                    Err(WallSkipKind::InvalidInput.issue(format!("耐震壁 ID {} の縦筋比 pwv_ratio は明示した有限・非負・直交最小筋比以上の値が必要です（psから推定しません）", elem.id.0))),
                ));
                continue;
            }
        };
        if !sepika_section::rc_wall_capacity::wall_shear_beta_s_geometry_supported(h, l) {
            out.push((
                elem.nodes[0],
                WallCheckKind::ReferenceSkeleton,
                Err(WallSkipKind::NotApplicable.issue(format!(
                    "耐震壁 ID {} の高さ/壁長が剛性比の原研究範囲 0.33〜1.63 外です",
                    elem.id.0
                ))),
            ));
            continue;
        }
        let section_properties = sepika_core::section_shape::wall_rectangular_section_properties(
            l,
            thickness,
            column_geometry,
        );
        let qu_physical_area_mm2 = section_properties.map(|p| p.area).unwrap_or(0.0);
        let shear_area_mm2 = section_properties.map(|p| p.shear_area).unwrap_or(0.0);
        if let Some(msg) = nonlinear_issue {
            out.push((
                elem.nodes[0],
                WallCheckKind::ReferenceSkeleton,
                Err(msg.prefixed(&format!("耐震壁 ID {} の", elem.id.0))),
            ));
            continue;
        }
        let (d_wall, te) = sepika_section::rc_wall_capacity::wall_shear_dimensions_mm(
            l,
            column_geometry.map(|col| col.map_or(0.0, |[d, _]| d)),
            qu_physical_area_mm2,
            thickness,
        );
        if col_main_area_max > 0.0 && qu_physical_area_mm2 > 0.0 && d_wall > 0.0 {
            let resolved = (|| {
                let face = sepika_element::wall::static_face::StaticWallFace::new(elem, model)?;
                face.ensure_loads(context.reference_cases()?, false)
                    .map_err(|reason| WallSkipKind::NotImplemented.issue(reason))?;
                let state = face.recover(reference_batch)?;
                if state.shear_n == 0.0 {
                    return Err(WallSkipKind::InvalidInput.issue(format!(
                        "壁 ID {}: 壁脚faceのQ=0でM/(QD)が未解決です",
                        elem.id.0
                    )));
                }
                let ratio = state.shear_span_ratio().ok_or_else(|| {
                    WallSkipKind::InvalidInput.issue(format!(
                        "壁 ID {}: 壁脚のせん断スパン比を求められません",
                        elem.id.0
                    ))
                })?;
                Ok((state, ratio))
            })();
            let (state, ratio) = match resolved {
                Ok(state) => state,
                Err(reason) => {
                    out.push((elem.nodes[0], WallCheckKind::ReferenceSkeleton, Err(reason)));
                    continue;
                }
            };
            let sigma_0 = state.compression_n / state.physical_area_mm2;
            let compression_range =
                sepika_section::rc_wall_capacity::wall_compression_range_mpa(fc);
            if !sigma_0.is_finite() || !compression_range.contains(&sigma_0) {
                out.push((
                    elem.nodes[0],
                    WallCheckKind::ReferenceSkeleton,
                    Err(WallSkipKind::NotApplicable.issue(format!(
                            "壁 ID {}: 壁脚faceの圧縮正N/Aが適用範囲外です（{:.3} N/mm²、適用範囲は0〜0.4Fc = {:.3} N/mm²）",
                            elem.id.0, sigma_0, compression_range.end()
                        ))),
                ));
                continue;
            }
            let shear_span_ratio = sepika_section::rc_wall_capacity::wall_shear_span_ratio(ratio);
            let tri_inp = WallShearTrilinearInput {
                wall_height_mm: h,
                wall_length_mm: l,
                capacity: sepika_section::rc_wall_capacity::RcWallShearInput {
                    method: model.stress_cfg.rc_wall_shear_method,
                    fc,
                    te,
                    t: thickness,
                    d_wall,
                    dc_compression: dc_max,
                    tension_column_at: col_main_area_max,
                    sigma_wh,
                    pwh_ratio,
                    pwv_ratio,
                    sigma_0,
                    shear_span_ratio,
                    opening,
                },
            };
            let tri = match wall_shear_trilinear(&tri_inp) {
                Ok(tri) => tri,
                Err(msg) => {
                    out.push((
                        elem.nodes[0],
                        WallCheckKind::ReferenceSkeleton,
                        Err(WallSkipKind::InvalidInput
                            .issue(format!("耐震壁 ID {} の{}", elem.id.0, msg))),
                    ));
                    continue;
                }
            };
            let shear_mpa = mat.shear_modulus();
            let points = match tri.displacement_points(shear_mpa, shear_area_mm2, h) {
                Ok(points) => points,
                Err(msg) => {
                    out.push((
                        elem.nodes[0],
                        WallCheckKind::ReferenceSkeleton,
                        Err(WallSkipKind::InvalidInput
                            .issue(format!("耐震壁 ID {} の{}", elem.id.0, msg))),
                    ));
                    continue;
                }
            };
            let angle_points = points.map(|(delta_mm, q_n)| (delta_mm / h, q_n));
            let second_stiffness_n_per_mm = (tri.qu - tri.qc) / (points[2].0 - points[1].0);
            if angle_points.iter().any(|(gamma, _)| !gamma.is_finite())
                || !second_stiffness_n_per_mm.is_finite()
                || second_stiffness_n_per_mm <= 0.0
            {
                out.push((
                    elem.nodes[0],
                    WallCheckKind::ReferenceSkeleton,
                    Err(WallSkipKind::InvalidInput
                        .issue("参考骨格のせん断角・第2区間剛性が有限の有効値ではありません")),
                ));
                continue;
            }
            skeletons.insert(
                elem.id,
                crate::wall_check::WallShearReference {
                    aw_qc_mm2: thickness * l,
                    displacement_points: points,
                    angle_points,
                    beta_s: tri.beta_s,
                    second_stiffness_n_per_mm,
                },
            );
            let ratio = q_design / tri.qu;
            let detail = format!(
                "Qc={:.1} kN, βs={:.3}, Qu={:.1} kN, r={:.3}, QD={:.1} kN, δc={:.4} mm, δu={:.4} mm（純せん断の参考骨格）, Nface={:.1} kN, Mface={:.1} kNm, Qface={:.1} kN, A={:.1} mm²",
                tri.qc / 1000.0,
                tri.beta_s,
                tri.qu / 1000.0,
                tri.r_opening,
                q_design / 1000.0,
                points[1].0,
                points[2].0,
                state.compression_n / 1000.0, state.moment_nmm / 1e6, state.shear_n / 1000.0, state.physical_area_mm2
            );
            out.push((
                elem.nodes[0],
                WallCheckKind::ReferenceSkeleton,
                Ok(CheckResult {
                    basis: "耐震壁せん断参考骨格（横筋βs・終局割線接続）".to_string(),
                    detail: String::new(),
                    components: vec![CheckComponent {
                        section: None,
                        kind: CheckKind::Shear,
                        ratio,
                        detail,
                    }],
                }),
            ));
        } else {
            out.push((
                elem.nodes[0],
                WallCheckKind::ReferenceSkeleton,
                Err(WallSkipKind::MissingInput.issue(format!(
                    "耐震壁 ID {} の側柱主筋量または有効断面が不足し、参考骨格を算定できません",
                    elem.id.0
                ))),
            ));
        }
    }
    skeletons
}

fn side_column_section_is_parallel(
    column: &sepika_core::model::ElementData,
    model: &Model,
    wall: &sepika_core::model::WallElementGeometry,
) -> bool {
    use sepika_core::geom::vec3::{dot, unit_from};
    let Some(height_direction) = unit_from(wall.bottom_center, wall.top_center) else {
        return false;
    };
    let Some(first) = column.nodes.first().and_then(|id| model.node(*id)) else {
        return false;
    };
    let Some(second) = column.nodes.get(1).and_then(|id| model.node(*id)) else {
        return false;
    };
    let frame = sepika_element::transform::LocalFrame::from_nodes(
        first.coord,
        second.coord,
        column.local_axis.ref_vector,
    )
    .unwrap_or_else(|reason| panic!("部材 ID {} の局所座標: {reason}", column.id.0));
    let parallel = |a, b| (dot(a, b).abs() - 1.0).abs() <= 1e-9;
    dot(wall.ex_bottom, height_direction).abs() <= 1e-9
        && parallel(frame.rot[0], height_direction)
        && (parallel(frame.rot[1], wall.ex_bottom) || parallel(frame.rot[2], wall.ex_bottom))
}

/// 材料役割の割当・対応材種・有限正 fy を検査し、名称から強度を推定しない。
fn wall_rebar_strength(
    mat: Option<&sepika_core::model::Material>,
    role: &str,
) -> Result<f64, WallIssue> {
    let mat =
        mat.ok_or_else(|| WallSkipKind::MissingInput.issue(format!("{role}材料が未割当です")))?;
    if mat.category != sepika_core::model::MaterialCategory::Rebar
        || !sepika_core::material_grade::is_supported_shear_rebar_grade(&mat.name)
    {
        return Err(WallSkipKind::InvalidInput.issue(format!(
            "{role}材料 ID {} の{}",
            mat.id.0,
            sepika_core::material_grade::unsupported_shear_rebar_message(&mat.name)
        )));
    }
    mat.fy
        .filter(|fy| fy.is_finite() && *fy > 0.0)
        .ok_or_else(|| {
            let kind = if mat.fy.is_none() {
                WallSkipKind::MissingInput
            } else {
                WallSkipKind::InvalidInput
            };
            kind.issue(format!(
                "{role}材料 ID {}「{}」の降伏強度 fy が未設定または有限の正値ではありません",
                mat.id.0, mat.name
            ))
        })
}

fn reference_shear_method(
    model: &Model,
    section: Option<&sepika_core::model::Section>,
) -> Option<sepika_core::model::RcWallShearMethod> {
    section
        .filter(|section| {
            matches!(section.shape, Some(SectionShape::RcWall { .. }))
                && section
                    .material
                    .and_then(|id| model.materials.get(id.index()).filter(|m| m.id == id))
                    .is_none_or(|material| {
                        material.category == sepika_core::model::MaterialCategory::Concrete
                    })
        })
        .map(|_| model.stress_cfg.rc_wall_shear_method)
}

pub(super) fn collect_wall_design_checks(
    model: &Model,
    forces: &[(ElemId, ForcesAt<'_>)],
    inputs: super::WallDesignInputs<'_>,
) -> Vec<crate::wall_check::WallCheck> {
    use crate::wall_check::WallCheck;
    let super::WallDesignInputs {
        term,
        index,
        case,
        load_terms,
        safety,
    } = inputs;
    let mut out = Vec::new();
    let mut candidates: Vec<_> = model
        .elements
        .iter()
        .filter(|e| e.kind == ElementKind::Wall)
        .map(|e| (index.and_then(|i| i.plate_of(e.id)), Some(e)))
        .collect();
    for plate in &model.wall_plates {
        if !candidates.iter().any(|(id, _)| *id == Some(plate.id)) {
            candidates.push((Some(plate.id), None));
        }
    }
    let mut context = WallCheckContext::new(model, term, load_terms);
    context.safety = safety;
    for (plate_id, elem) in candidates {
        let plate = plate_id.and_then(|id| model.wall_plate(id));
        let input_invalid = elem
            .and_then(|e| model.element_section(e))
            .and_then(|s| s.shape.as_ref())
            .is_some_and(|shape| matches!(shape, SectionShape::RcWall { thickness, .. } if !thickness.is_finite() || *thickness <= 0.0))
            || elem.is_some_and(|e| sepika_core::model::wall_element_geometry(e, model).is_none())
            || elem
                .and_then(|e| model.element_section(e))
                .and_then(|s| s.thickness)
                .is_some_and(|t| !t.is_finite() || t <= 0.0);
        let known_slit = plate.is_some_and(|p| p.slit.any())
            || elem.is_some_and(|e| {
                model
                    .wall_attrs
                    .iter()
                    .any(|a| a.elem == e.id && a.slit.any())
            });
        let mut seismic_target = !known_slit
            && (input_invalid
                || match elem {
                    Some(e) => sepika_element::wall::misc_wall::wall_is_seismic(e, model),
                    None => plate.is_some_and(|p| {
                        model.wall_plate_covers_region(p) || p.boundary_nodes(model).is_none()
                    }),
                });
        let section = elem
            .and_then(|e| model.element_section(e))
            .or_else(|| plate.and_then(|p| model.wall_plate_section(p)));
        let response =
            elem.and_then(|e| forces.iter().find(|(id, _)| *id == e.id).map(|(_, f)| *f));
        let steel_issue = plate
            .and_then(|p| model.wall_plate_steel_input_issue(p))
            .or_else(|| elem.and_then(|e| sepika_core::model::wall_steel_input_issue(e, model)));
        let opening_assessment = elem
            .filter(|e| sepika_core::model::is_rc_wall(e, model))
            .map(|e| sepika_core::model::rc_wall_opening_assessment(e, model));
        let opening_issue = match opening_assessment {
            Some(Ok(Some(a))) => a
                .exclusion_reason()
                .map(|reason| (WallSkipKind::NotApplicable, reason)),
            Some(Err(sepika_core::model::RcWallOpeningIssue::Outside(reason))) => {
                Some((WallSkipKind::NotApplicable, reason))
            }
            Some(Err(sepika_core::model::RcWallOpeningIssue::Unresolved(reason)))
                if !known_slit =>
            {
                seismic_target = true;
                Some((WallSkipKind::MissingInput, reason))
            }
            _ => None,
        };
        let issue = if let Some(reason) = steel_issue {
            Some((WallSkipKind::InvalidInput, reason))
        } else if input_invalid {
            Some((
                WallSkipKind::InvalidInput,
                "壁幾何または板厚が不正です（入力不足を自重のみへ読み替えません）".into(),
            ))
        } else if let Some(issue) = opening_issue {
            Some(issue)
        } else if !seismic_target {
            Some((
                WallSkipKind::NotApplicable,
                "自重・雑壁のみの壁版は耐震壁検定対象外です".to_string(),
            ))
        } else if elem.is_none() {
            Some((
                WallSkipKind::MissingInput,
                "壁要素を生成できません（断面割当または壁領域・境界入力不足）".into(),
            ))
        } else if let Some((sec, mat)) = section.and_then(|sec| {
            let id = sec.material?;
            let mat = model.materials.get(id.index()).filter(|mat| mat.id == id)?;
            Some((sec, mat))
        }) {
            match sec.shape.as_ref() {
                Some(SectionShape::RcWall { .. })
                    if mat.category != sepika_core::model::MaterialCategory::Concrete =>
                {
                    Some((
                        WallSkipKind::InvalidInput,
                        "RC壁の主材料区分がコンクリートではありません".into(),
                    ))
                }
                Some(SectionShape::RcWall { .. }) if mat.fc.is_none() => Some((
                    WallSkipKind::MissingInput,
                    "コンクリート強度 Fc が未入力です".into(),
                )),
                Some(SectionShape::RcWall { .. })
                    if !mat.fc.is_some_and(|fc| fc.is_finite() && fc > 0.0) =>
                {
                    Some((
                        WallSkipKind::InvalidInput,
                        "Fc が有限の正値ではありません".into(),
                    ))
                }
                Some(SectionShape::RcWall { .. }) => {
                    if response.is_none_or(|f| f.is_empty()) {
                        Some((
                            WallSkipKind::MissingResponse,
                            "壁応答を取得できません（空応答をゼロ応力として扱いません）".into(),
                        ))
                    } else if response
                        .is_some_and(|f| f.iter().any(|(_, v)| v.iter().any(|x| !x.is_finite())))
                    {
                        Some((
                            WallSkipKind::InvalidInput,
                            "壁応答に非有限値があります".into(),
                        ))
                    } else {
                        None
                    }
                }
                _ => Some((
                    WallSkipKind::NotApplicable,
                    "この壁形状・材料への検定式は適用できません".into(),
                )),
            }
        } else {
            let reason = if section.is_some() {
                "壁主材料が未割当または解決不能です"
            } else {
                "壁断面が未割当または解決不能です"
            };
            Some((WallSkipKind::MissingInput, reason.into()))
        };
        let mut computed = Vec::new();
        let mut skeletons = if issue.is_none() {
            let e = elem.unwrap();
            check_rows(
                &context,
                &[(e.id, response.unwrap())],
                forces,
                &mut computed,
            )
        } else {
            HashMap::new()
        };
        for &kind in context.kinds() {
            let result = if let Some((why, reason)) = &issue {
                Err(why.issue(reason.clone()))
            } else if let Some(i) = computed.iter().position(|(_, k, _)| *k == kind) {
                computed.swap_remove(i).2.map_err(|failure| {
                    if kind == WallCheckKind::ReferenceSkeleton || term != LoadTerm::Long {
                        let rebar = elem.and_then(|e| model.element_shear_rebar_material(e));
                        if let Err(mut material) = wall_rebar_strength(rebar, "横筋") {
                            if material.kind != failure.kind
                                || matches!(context.safety, Some(Err(_)))
                            {
                                material.reason.push('、');
                                material.reason.push_str(&failure.reason);
                                return material;
                            }
                        }
                    }
                    failure
                })
            } else {
                Err(WallSkipKind::MissingInput
                    .issue("壁幾何・材料役割・参考骨格の必要入力を解決できません"))
            };
            let (outcome, skip_kind) = match result {
                Ok(row) => (CheckOutcome::Checked(row), None),
                Err(failure) => (
                    CheckOutcome::Skipped {
                        reason: failure.reason,
                    },
                    Some(failure.kind),
                ),
            };
            out.push(WallCheck {
                plate: plate_id,
                elem: elem.map(|e| e.id),
                node: elem.and_then(|e| e.nodes.first().copied()).or_else(|| {
                    plate
                        .and_then(|p| p.boundary_nodes(model))
                        .and_then(|n| n.first().copied())
                }),
                case: case.into(),
                kind,
                shear_method: (kind == WallCheckKind::ReferenceSkeleton)
                    .then(|| reference_shear_method(model, section))
                    .flatten(),
                seismic_target,
                seismic_scope: None,
                skip_kind,
                reference_skeleton: if kind == WallCheckKind::ReferenceSkeleton
                    && matches!(outcome, CheckOutcome::Checked(_))
                {
                    elem.and_then(|e| skeletons.remove(&e.id))
                } else {
                    None
                },
                outcome,
            });
        }
    }
    out
}
