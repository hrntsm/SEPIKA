//! 鋼構造の許容応力度と断面検定。
//! 形状は `Section.shape` 優先、なければ `Section.name` から推定し、合わなければ `Other` とする。

use crate::material_strength::steel_compression_curve;
use crate::{
    CheckComponent, CheckKind, CheckOutcome, CheckResult, DesignCheck, DesignCtx, MemberForcesAt,
    MemberKind,
};
use sepika_core::model::{
    ElementData, ElementKind, FrameSectionUse, Material, Model, PropertyBasis, Section,
};
use sepika_core::section_shape::SectionShape;
use sepika_core::structure_kind::{member_structure_kind, StructureKind};

pub use crate::material_strength::{
    big_lambda, plate_thickness, steel_f_value, steel_f_value_prefix, steel_fc, steel_fs, steel_ft,
};

mod beam;
mod brace;
pub(crate) mod circular_tube;
mod column;
pub mod column_beam;
pub(crate) use column::check_symmetric_h_plate_slenderness;
pub(crate) use column::column_allowables;
pub(crate) use column::SymmetricHFullTension;
pub mod buckling_length;
#[cfg(test)]
mod compression_method_tests;
pub mod lateral_bracing;
pub mod limits;
pub mod panel_zone;
pub mod scope;
mod section;
#[cfg(test)]
mod shear_contract_tests;
#[cfg(test)]
mod torsion_contract_tests;

pub(crate) use section::column_span_parameters;
use section::effective_h::{resolve_effective_h_section, web_shear_issue, EffectiveHSection};
pub use section::steel_fb_h_asd2019;

pub(crate) fn check_h_column_local_buckling_applicability(
    forces: &MemberForcesAt,
    sec: &Section,
    mat: &Material,
) -> Result<(), String> {
    if resolve_effective_h_section(forces, sec, mat, MemberKind::Column)?.is_some() {
        Ok(())
    } else {
        check_symmetric_h_plate_slenderness(forces, sec, mat)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum ShapeCategory {
    H,
    Box,
    Pipe,
    Other,
}

/// `Section.name` の先頭アルファベットトークンから形状カテゴリを推定する。
/// 例: "H-300x300x10x15"→H、"BOX-200x200x12"→Box、"PIPE-216.3x8.2"→Pipe。
/// 該当しない場合は `Other`（一般断面フォールバック）。
fn classify_shape(name: &str) -> ShapeCategory {
    let token: String = name
        .trim()
        .to_uppercase()
        .chars()
        .take_while(|c| c.is_ascii_alphabetic())
        .collect();
    match token.as_str() {
        "H" => ShapeCategory::H,
        "BOX" => ShapeCategory::Box,
        "PIPE" | "P" => ShapeCategory::Pipe,
        _ => ShapeCategory::Other,
    }
}

/// 形状カテゴリと板厚 `(カテゴリ, tf, tw)` を解決する。
/// `Section.shape` があれば実寸、なければ `Section.thickness` を `tf ≈ tw` とする。
fn shape_of(sec: &Section) -> (ShapeCategory, f64, f64) {
    if let Some(shape) = &sec.shape {
        match *shape {
            SectionShape::SteelH {
                web_thick,
                flange_thick,
                ..
            } => return (ShapeCategory::H, flange_thick, web_thick),
            SectionShape::SteelBox { thick, .. } => return (ShapeCategory::Box, thick, thick),
            SectionShape::SteelPipe { thick, .. } => return (ShapeCategory::Pipe, thick, thick),
            SectionShape::SteelChannel {
                web_thick,
                flange_thick,
                ..
            }
            | SectionShape::SteelTee {
                web_thick,
                flange_thick,
                ..
            } => return (ShapeCategory::Other, flange_thick, web_thick),
            SectionShape::SteelFlatBar { thick, .. } => {
                return (ShapeCategory::Other, thick, thick)
            }
            SectionShape::SteelRoundBar { dia } => return (ShapeCategory::Other, dia, dia),
            SectionShape::RcBeamRect { .. }
            | SectionShape::RcColumnRect { .. }
            | SectionShape::RcColumnCircle { .. }
            | SectionShape::RcWall { .. }
            | SectionShape::RcSlab { .. } => return (ShapeCategory::Other, 0.0, 0.0),
        }
    }
    let t = sec.thickness.unwrap_or(0.0);
    (classify_shape(&sec.name), t, t)
}

/// 上下対称H形の形状が明示された断面か。断面符号からは判定しない。
pub fn is_symmetric_h_section(sec: &Section) -> bool {
    matches!(&sec.shape, Some(SectionShape::SteelH { .. }))
}

/// S造の大梁として用途を特定できる部材。
pub fn is_steel_girder(model: &Model, elem: &ElementData) -> bool {
    MemberKind::try_of_element(elem, model) == Ok(MemberKind::Girder)
        && member_structure_kind(model, elem) == StructureKind::S
}

/// 保存応答との照合対象となる対称H形鋼の大梁。
pub fn is_saved_steel_beam_target(model: &Model, id: sepika_core::ids::ElemId) -> bool {
    model.element(id).is_some_and(|elem| {
        matches!(elem.kind, ElementKind::Beam | ElementKind::Brace)
            && is_steel_girder(model, elem)
            && model
                .element_section(elem)
                .is_some_and(is_symmetric_h_section)
    })
}

/// 柱用途の対称H形鋼で、主架構の支持材に該当する部材。
pub fn is_symmetric_h_column(model: &Model, elem: &ElementData) -> bool {
    elem.kind.is_primary_frame_support()
        && model.element_section(elem).is_some_and(|sec| {
            sec.frame_use == Some(FrameSectionUse::Column) && is_symmetric_h_section(sec)
        })
        && member_structure_kind(model, elem) == StructureKind::S
}

/// H形専用の条件の確認が必要か。名称だけでは条件を満たしたとみなさない。
pub(crate) fn requires_h_section_verification(sec: &Section) -> bool {
    shape_of(sec).0 == ShapeCategory::H
}

/// 形状を持つ対称H形鋼の（全せい、ウェブ内法せい、ウェブ厚）[mm]。
pub(crate) fn symmetric_h_web(sec: &Section) -> Option<(f64, f64, f64)> {
    match sec.shape {
        Some(SectionShape::SteelH {
            height,
            flange_thick,
            web_thick,
            ..
        }) => Some((height, height - 2.0 * flange_thick, web_thick)),
        _ => None,
    }
}

fn strong_axis_h_tension(forces: &MemberForcesAt, sec: &Section) -> bool {
    symmetric_h_web(sec).is_some() && forces.n.is_some_and(|n| n > 0.0) && forces.my == Some(0.0)
}

struct StrongAxisTensionBendingRatios {
    tension: f64,
    compression: f64,
}

impl StrongAxisTensionBendingRatios {
    fn governing(&self) -> f64 {
        self.tension.max(self.compression.max(0.0))
    }
}

fn strong_axis_tension_bending_ratios(
    sigma_t_mpa: f64,
    sigma_b_mpa: f64,
    ft_mpa: f64,
    fb_mpa: f64,
) -> StrongAxisTensionBendingRatios {
    StrongAxisTensionBendingRatios {
        tension: strong_axis_tension_edge_ratio(sigma_t_mpa, sigma_b_mpa, ft_mpa),
        compression: (sigma_b_mpa - sigma_t_mpa) / safe_denom(fb_mpa),
    }
}

fn strong_axis_tension_edge_ratio(sigma_t_mpa: f64, sigma_b_mpa: f64, ft_mpa: f64) -> f64 {
    (sigma_t_mpa + sigma_b_mpa) / safe_denom(ft_mpa)
}

pub(crate) const INVALID_NODE_SPAN_FOR_LATERAL_BUCKLING: &str =
    "横座屈長さの既定値には有限な正の節点間距離が必要です";

/// 一般H形鋼柱の横座屈長さ \[mm\]。支点確認が未入力の場合は節点間距離を用いる。
pub fn column_lateral_buckling_length(
    model: &sepika_core::model::Model,
    elem: &sepika_core::model::ElementData,
    attr: Option<&sepika_core::model::SteelDesignAttr>,
) -> Result<f64, &'static str> {
    if attr
        .and_then(|a| a.lateral_brace_count)
        .is_some_and(|count| count > 0)
    {
        return Err(
            "中間横補剛が入力されています。補剛位置と拘束を確認した区間の横座屈長さは未算定です",
        );
    }
    let Some(confirmed) = attr.and_then(|a| a.column_lateral_buckling_end_supports.as_ref()) else {
        let span_mm = frame_node_span_mm(model, elem);
        return (span_mm.is_finite() && span_mm > 0.0)
            .then_some(span_mm)
            .ok_or(INVALID_NODE_SPAN_FOR_LATERAL_BUCKLING);
    };
    let current = model
        .column_end_supports(elem)
        .ok_or("実材軸長を有限な正値で取得できないため、横座屈長さは未算定です")?;
    if *confirmed != current {
        return Err("実材端の条件が確認時から変わりました。両実材端の拘束と中間横補剛の有無を再確認してください");
    }
    Ok(current.length_mm())
}

fn web_stress_mpa(q_n: f64, depth_mm: f64, thickness_mm: f64) -> Option<f64> {
    let area_mm2 = depth_mm * thickness_mm;
    (area_mm2.is_finite() && area_mm2 > 0.0 && depth_mm > 0.0).then(|| q_n.abs() / area_mm2)
}

pub(crate) fn joist_web_shear(
    sec: &Section,
    mat: &Material,
    q_n: f64,
) -> Result<(Option<CheckComponent>, Option<String>), String> {
    let Some((height, _, web)) = symmetric_h_web(sec) else {
        return Ok((
            None,
            Some("小梁のウェブせん断は実寸のある対称H形鋼が対象です".into()),
        ));
    };
    let forces = MemberForcesAt::from_local(0.0, [0.0, q_n, 0.0, 0.0, 0.0, 0.0])?;
    let issue = web_shear_issue(&forces, sec, mat, MemberKind::Girder).err();
    let tau = web_stress_mpa(q_n, height, web).ok_or("小梁のウェブ断面積が不正です")?;
    let f = if issue.is_some() {
        sepika_core::material_grade::resolve_steel_f(Some(mat), Some(web))?
    } else {
        crate::material_strength::section_steel_f(sec, Some(mat))?
    };
    let fs = steel_fs(f, crate::LoadTerm::Long);
    let component = shear_stress_component(tau, fs, "H形鋼のウェブ面内せん断");
    if !component.ratio.is_finite() || (q_n != 0.0 && component.ratio == 0.0) {
        return Err("小梁のウェブせん断検定比を有限精度で表現できません".into());
    }
    Ok((Some(component), issue))
}

pub(crate) fn combine_shear(
    method: sepika_core::model::SteelShearCombination,
    first: f64,
    second: f64,
) -> f64 {
    use sepika_core::model::SteelShearCombination;
    match method {
        SteelShearCombination::Vector => first.hypot(second),
        SteelShearCombination::AbsoluteSum => first.abs() + second.abs(),
    }
}

fn box_shear_mpa(
    sec: &Section,
    ctx: &DesignCtx,
    qy_n: f64,
    qz_n: f64,
) -> Option<(f64, &'static str)> {
    use sepika_core::model::BoxShearArea;
    let Some(SectionShape::SteelBox {
        height,
        width,
        thick,
        horizontal_thick,
        corner_r,
    }) = sec.shape
    else {
        return None;
    };
    let (r, basis) = match ctx.box_shear_area {
        BoxShearArea::Straight => (
            corner_r.filter(|r| r.is_finite() && *r >= 0.)?,
            "角形鋼管の直線部2面・二軸せん断",
        ),
        BoxShearArea::Clear => (0., "角形鋼管の内法2面・二軸せん断"),
    };
    if ![height, width, thick, horizontal_thick]
        .iter()
        .all(|v| v.is_finite() && *v > 0.)
    {
        return None;
    }
    let y = web_stress_mpa(qy_n, height - 2. * horizontal_thick.max(r), 2. * thick)?;
    let z = web_stress_mpa(qz_n, width - 2. * thick.max(r), 2. * horizontal_thick)?;
    Some((combine_shear(ctx.steel_shear_combination, y, z), basis))
}

pub(crate) fn is_general_steel_section(sec: &Section) -> bool {
    sec.shape.is_none() && classify_shape(&sec.name) == ShapeCategory::Other
}

fn general_shear_areas(sec: &Section, ctx: &DesignCtx) -> [Option<(f64, &'static str)>; 2] {
    let direct = ctx
        .steel_attr
        .as_ref()
        .map(|a| a.shear_areas_mm2)
        .unwrap_or_default();
    let stiffness = [
        (sec.as_z, sec.property_basis.as_z, "剛性用Asz"),
        (sec.as_y, sec.property_basis.as_y, "剛性用Asy"),
    ];
    std::array::from_fn(|i| {
        let (area, basis, source) = stiffness[i];
        let (value, origin) = match direct[i] {
            Some(a) => (a, "直接指定"),
            None if basis != sepika_core::model::PropertyBasis::PendingShape => (area, source),
            None => return None,
        };
        (value.is_finite() && value > 0.0).then_some((value, origin))
    })
}

fn h_shear_mpa(
    sec: &Section,
    ctx: &DesignCtx,
    qy_n: f64,
    qz_n: f64,
) -> Option<(f64, &'static str)> {
    let (height_mm, clear_mm, web_mm) = symmetric_h_web(sec)?;
    let depth_mm = if ctx.kind == MemberKind::Girder {
        height_mm
    } else {
        clear_mm
    };
    let web_mpa = web_stress_mpa(qy_n, depth_mm, web_mm)?;
    if qz_n == 0.0 {
        return Some((web_mpa, "H形鋼のウェブ面内せん断"));
    }
    let Some(SectionShape::SteelH {
        width,
        flange_thick,
        ..
    }) = sec.shape
    else {
        return None;
    };
    let flange_mpa = web_stress_mpa(qz_n, width, 2.0 * flange_thick / 1.5)?;
    Some((
        combine_shear(ctx.steel_shear_combination, web_mpa, flange_mpa),
        "H形鋼の二方向せん断（弱軸は上下フランジ総面積を1.5で除す）",
    ))
}

fn shear_component(
    forces: &MemberForcesAt,
    sec: &Section,
    ctx: &DesignCtx,
    fs_mpa: f64,
) -> Option<CheckComponent> {
    let general_detail;
    let (tau_mpa, basis) = match symmetric_h_web(sec) {
        _ if is_general_steel_section(sec) => {
            if forces.qy == Some(0.0) && forces.qz == Some(0.0) {
                return None;
            }
            let [ay, az] = general_shear_areas(sec, ctx);
            let stress = |q: f64, area: Option<(f64, &str)>| {
                if q == 0.0 {
                    Some(0.0)
                } else {
                    Some(q.abs() / area?.0)
                }
            };
            let describe = |area: Option<(f64, &str)>| {
                area.map_or_else(
                    || "作用なし".to_owned(),
                    |(v, source)| format!("{v} mm²（{source}）"),
                )
            };
            general_detail = format!(
                "一般断面の二方向せん断 Ay={}、Az={}",
                describe(ay),
                describe(az)
            );
            (
                combine_shear(
                    ctx.steel_shear_combination,
                    stress(forces.qy?, ay)?,
                    stress(forces.qz?, az)?,
                ),
                general_detail.as_str(),
            )
        }
        Some(_) => h_shear_mpa(sec, ctx, forces.qy?, forces.qz?)?,
        _ if matches!(sec.shape, Some(SectionShape::SteelBox { .. })) => {
            box_shear_mpa(sec, ctx, forces.qy?, forces.qz?)?
        }
        _ if matches!(sec.shape, Some(SectionShape::SteelPipe { .. }))
            && sec.area.is_finite()
            && sec.area > 0.0 =>
        {
            (
                forces.qy?.hypot(forces.qz?) / (sec.area / 2.0),
                "円形鋼管の最大せん断",
            )
        }
        _ => return None,
    };
    let mut component = shear_stress_component(tau_mpa, fs_mpa, basis);
    if is_general_steel_section(sec)
        || matches!(sec.shape, Some(SectionShape::SteelBox { .. }))
        || (symmetric_h_web(sec).is_some() && forces.qz != Some(0.0))
    {
        component.detail.push_str("。二方向合成は");
        component
            .detail
            .push_str(ctx.steel_shear_combination.label());
    }
    component.section = crate::SectionCheck::at(
        forces,
        crate::SectionComparison::SteelStress {
            demand_mpa: tau_mpa,
            allowable_mpa: fs_mpa,
        },
    );
    Some(component)
}

fn shear_stress_component(tau_mpa: f64, fs_mpa: f64, basis: &str) -> CheckComponent {
    CheckComponent {
        section: None,
        kind: CheckKind::Shear,
        ratio: tau_mpa / fs_mpa,
        detail: format!(
            "{basis}: τ={tau_mpa:.4} N/mm², fs={fs_mpa:.4} N/mm², せん断比={:.4}",
            tau_mpa / fs_mpa
        ),
    }
}

fn independent_h_web_shear_failure(
    forces: &MemberForcesAt,
    sec: &Section,
    mat: &Material,
    ctx: &DesignCtx,
) -> Option<CheckComponent> {
    let (height_mm, web_depth_mm, web_thick_mm) = symmetric_h_web(sec)?;
    if !matches!(ctx.kind, MemberKind::Girder | MemberKind::Column)
        || forces.mx != Some(0.0)
        || height_mm <= web_depth_mm
        || ![height_mm, web_depth_mm, web_thick_mm]
            .into_iter()
            .all(|value| value.is_finite() && value > 0.0)
    {
        return None;
    }
    let f = sepika_core::material_grade::resolve_steel_f(Some(mat), Some(web_thick_mm)).ok()?;
    let (tau_mpa, _) = h_shear_mpa(sec, ctx, forces.qy?, 0.0)?;
    let fs_mpa = steel_fs(f, ctx.term);
    let mut component = shear_stress_component(tau_mpa, fs_mpa, "H形鋼のウェブ面内せん断");
    component.section = crate::SectionCheck::at(
        forces,
        crate::SectionComparison::SteelStress {
            demand_mpa: tau_mpa,
            allowable_mpa: fs_mpa,
        },
    );
    if !component.ratio.is_finite() || component.ratio <= 1.0 {
        return None;
    }
    component
        .detail
        .push_str("。ウェブのせん断応力度が材料許容上限を超えるため不適合");
    Some(component)
}

fn h_column_shear_failure(
    forces: &MemberForcesAt,
    sec: &Section,
    mat: &Material,
    ctx: &DesignCtx,
    scope: Option<StaticColumnSectionCheck>,
    effective: Option<&EffectiveHSection>,
) -> Option<CheckComponent> {
    if ctx.kind != MemberKind::Column
        || symmetric_h_web(sec).is_none()
        || forces.mx != Some(0.0)
        || forces.qy.is_none()
        || scope.is_some_and(|s| s.weak_shear_disagreement || !s.independent_stress_available)
        || web_shear_issue(forces, sec, mat, ctx.kind).is_err()
    {
        return None;
    }
    let f = crate::material_strength::section_steel_f(sec, Some(mat)).ok()?;
    let mut shear = shear_component(forces, sec, ctx, steel_fs(f, ctx.term))?;
    check_same_point_shear(Some(&mut shear), forces, sec, ctx, f, scope, effective)
        .is_none()
        .then_some(shear)
        .filter(|c| c.ratio.is_finite() && c.ratio > 1.0)
}

pub(crate) fn buckling_lengths_with_defaults(
    kind: MemberKind,
    node_span_mm: f64,
    strong_mm: Option<f64>,
    weak_mm: Option<f64>,
) -> (f64, f64) {
    if kind == MemberKind::Column {
        (strong_mm.unwrap_or(0.), weak_mm.unwrap_or(0.))
    } else {
        (
            strong_mm.unwrap_or(node_span_mm),
            weak_mm.unwrap_or(node_span_mm),
        )
    }
}

/// S部材の座屈長さ（強軸、弱軸）\[mm\]。柱の未指定軸は接続架構から算定し、算定不能なら0。
pub fn frame_buckling_lengths(
    model: &sepika_core::model::Model,
    elem: &sepika_core::model::ElementData,
    kind: MemberKind,
    attr: Option<&sepika_core::model::SteelDesignAttr>,
) -> (f64, f64) {
    let (strong_mm, weak_mm) = attr
        .map(|a| (a.lk_y_direct, a.lk_z_direct))
        .unwrap_or_default();
    if kind == MemberKind::Girder {
        if let Some(run) = model.girder_run(elem.id) {
            let [strong, weak] = run.buckling_mm;
            return buckling_lengths_with_defaults(
                kind,
                run.node_span_mm(model).unwrap_or(0.),
                strong,
                weak,
            );
        }
    }
    if kind == MemberKind::Column {
        let [y, z] = buckling_length::column_buckling_lengths_mm(model, elem, [strong_mm, weak_mm]);
        return (y.unwrap_or(0.), z.unwrap_or(0.));
    }
    buckling_lengths_with_defaults(kind, frame_node_span_mm(model, elem), strong_mm, weak_mm)
}

/// 部材両端の節点座標間の距離 \[mm\]。両端の参照を解決できない場合は0。
pub fn frame_node_span_mm(
    model: &sepika_core::model::Model,
    elem: &sepika_core::model::ElementData,
) -> f64 {
    match elem.nodes.as_slice() {
        [i, j] => model.node(*i).zip(model.node(*j)).map_or(0.0, |(a, b)| {
            sepika_core::geom::vec3::dist(a.coord, b.coord)
        }),
        _ => 0.0,
    }
}

const WEAK_H_SHEAR_UNAVAILABLE: &str = "H形鋼に作用する弱軸せん断力Qzの照査条件を確定できません";
const MISSING_SHEAR_FORCE: &str = "せん断力が欠落しています";
pub(crate) const SAME_POINT_SHEAR_FORMULA: &str = "式(5.24): 同一点";
const NONFINITE_STATIC_COLUMN_FORCE: &str =
    "この断面の保存断面力に非有限な成分があるため、組合せを確定できません";

fn check_same_point_shear(
    shear: Option<&mut CheckComponent>,
    forces: &MemberForcesAt,
    sec: &Section,
    ctx: &DesignCtx,
    f: f64,
    static_column: Option<StaticColumnSectionCheck>,
    effective: Option<&EffectiveHSection>,
) -> Option<&'static str> {
    let zero_shear_limit = static_column.is_some_and(|scope| scope.zero_shear_limit);
    if ctx.kind == MemberKind::Brace
        || (!zero_shear_limit && forces.qy == Some(0.0) && forces.qz == Some(0.0))
    {
        return None;
    }
    let Some(shear) = shear else {
        if is_general_steel_section(sec) {
            return Some(
                "一般断面の作用方向に有限な正の検定用せん断面積または剛性用せん断面積が必要です",
            );
        }
        return Some("作用するせん断力の断面形状・方向に対応する照査条件を確定できません");
    };
    if !shear.ratio.is_finite() {
        return Some("せん断力の照査比を有限値で算定できません");
    }
    let [Some(n), Some(qy), Some(qz), _, Some(my), Some(mz)] = forces.components() else {
        return Some("同一点の組合せ応力度に必要な断面力が欠落しています");
    };
    if n == 0.0 && my == 0.0 && mz == 0.0 {
        return None;
    }
    let envelope = is_general_steel_section(sec)
        || matches!(sec.shape, Some(SectionShape::SteelBox { .. }))
        || (qz != 0.0 && symmetric_h_web(sec).is_some());
    let stresses = if envelope {
        if effective.is_some() {
            return Some("有効断面での弱軸せん断と垂直応力度の包絡は未算定です");
        }
        let (height, width) = match sec.shape {
            Some(
                SectionShape::SteelBox { height, width, .. }
                | SectionShape::SteelH { height, width, .. },
            ) => (height, width),
            _ => (sec.depth, sec.width),
        };
        if (mz != 0.0 && !(height.is_finite() && height > 0.0))
            || (my != 0.0 && !(width.is_finite() && width > 0.0))
        {
            return Some("外縁応力度の算定に必要な断面せいまたは幅が未確定です");
        }
        let tau_mpa = match shear.section.as_ref().map(|s| &s.comparison) {
            Some(crate::SectionComparison::SteelStress { demand_mpa, .. }) => *demand_mpa,
            _ => return Some("合成せん断応力度を確定できません"),
        };
        exterior_normal_mpa(forces, sec, height, width).map(|sigma| (sigma, tau_mpa))
    } else if let Some(SectionShape::SteelPipe { .. }) = sec.shape {
        (my == 0.0 && mz == 0.0).then(|| (n.abs() / sec.area, qy.hypot(qz) / (sec.area / 2.0)))
    } else if let Some(effective) = effective {
        symmetric_h_web(sec).map(|(_, depth_mm, thickness_mm)| {
            (
                effective.normal_web_stress_mpa(n, mz, depth_mm),
                qy.abs() / (depth_mm * thickness_mm),
            )
        })
    } else if ctx.kind == MemberKind::Column {
        h_column_web_stresses(forces, sec)
    } else if let Some((_, web_depth_mm, tw)) = symmetric_h_web(sec) {
        [web_depth_mm, tw, sec.area, sec.iy, sec.iz]
            .iter()
            .all(|v| v.is_finite() && *v > 0.0)
            .then(|| {
                (
                    n.abs() / sec.area
                        + mz.abs() / sec.iy * (web_depth_mm / 2.0)
                        + my.abs() / sec.iz * (tw / 2.0),
                    qy.abs() / (web_depth_mm * tw),
                )
            })
    } else {
        None
    };
    if let Some((sigma, tau)) = stresses.filter(|(sigma, tau)| {
        sigma.is_finite()
            && tau.is_finite()
            && (static_column.is_some() || sec.area.is_finite() && sec.area > 0.0)
    }) {
        let ft = crate::material_strength::steel_ft(f, ctx.term);
        let fs = crate::material_strength::steel_fs(f, ctx.term);
        let ratio = (sigma / ft).hypot(tau / fs);
        if ratio.is_finite() {
            if ratio > shear.ratio {
                shear.ratio = ratio;
                shear.section = crate::SectionCheck::at(
                    forces,
                    crate::SectionComparison::SteelCombinedShear {
                        normal_mpa: sigma,
                        shear_mpa: tau,
                        normal_limit_mpa: ft,
                        shear_limit_mpa: fs,
                    },
                );
            }
            let formula = if envelope {
                "式(5.24)を準用した外縁の最大垂直応力度と合成せん断応力度の包絡"
            } else {
                SAME_POINT_SHEAR_FORMULA
            };
            shear.detail.push_str(&format!(
                "。{formula} σ={sigma:.4} N/mm², τ={tau:.4} N/mm², 組合せ応力度比={ratio:.4}"
            ));
            return None;
        }
    }
    Some("式(5.24)の同一点の垂直応力度とせん断応力度を確定できません")
}

fn h_column_web_stresses(forces: &MemberForcesAt, sec: &Section) -> Option<(f64, f64)> {
    if forces.mx != Some(0.0) || forces.qz != Some(0.0) {
        return None;
    }
    let (_, web_depth_mm, tw) = symmetric_h_web(sec)?;
    sec.shape.as_ref()?.validate_surface_radius().ok()?;
    let sigma = exterior_normal_mpa(forces, sec, web_depth_mm, tw)?;
    Some((sigma, forces.qy?.abs() / (web_depth_mm * tw)))
}

fn exterior_normal_mpa(
    forces: &MemberForcesAt,
    sec: &Section,
    height_mm: f64,
    width_mm: f64,
) -> Option<f64> {
    let sigma_axial = if forces.n == Some(0.0) {
        0.0
    } else {
        forces.n?.abs() / sec.resolved_area().ok().filter(|a| *a > 0.0)?
    };
    let normal = |force: f64, property: f64, source| {
        if force == 0.0 {
            Some(0.0)
        } else if force.is_finite()
            && property.is_finite()
            && property > 0.0
            && source != PropertyBasis::PendingShape
        {
            Some(force.abs() / property)
        } else {
            None
        }
    };
    let basis = sec.property_basis;
    let sigma = sigma_axial
        + normal(forces.mz?, sec.iy, basis.iy)? * (height_mm / 2.0)
        + normal(forces.my?, sec.iz, basis.iz)? * (width_mm / 2.0);
    Some(sigma)
}

fn static_column_same_point_failure(
    forces: &MemberForcesAt,
    sec: &Section,
    mat: &Material,
    ctx: &DesignCtx,
    scope: StaticColumnSectionCheck,
) -> Option<CheckComponent> {
    if scope.weak_shear_disagreement
        || forces.mx != Some(0.0)
        || forces.qz != Some(0.0)
        || symmetric_h_web(sec).is_none()
        || (forces.qy == Some(0.0) && !scope.zero_shear_limit)
        || (forces.n == Some(0.0) && forces.my == Some(0.0) && forces.mz == Some(0.0))
    {
        return None;
    }
    let effective = resolve_effective_h_section(forces, sec, mat, ctx.kind).ok()?;
    if effective.is_none()
        && (forces.n.is_some_and(|n| n < 0.0)
            || forces.my.is_some_and(|my| my != 0.0)
            || forces.mz.is_some_and(|mz| mz != 0.0))
    {
        check_symmetric_h_plate_slenderness(forces, sec, mat).ok()?;
    }
    h_column_shear_failure(forces, sec, mat, ctx, Some(scope), effective.as_ref())
}

fn static_column_tension_edge_failure(
    forces: &MemberForcesAt,
    sec: &Section,
    mat: &Material,
    ctx: &DesignCtx,
) -> Option<CheckComponent> {
    if forces.mx != Some(0.0) {
        return None;
    }
    let f = crate::material_strength::section_steel_f(sec, Some(mat)).ok()?;
    let ft_mpa = crate::material_strength::steel_ft(f, ctx.term);
    if strong_axis_h_tension(forces, sec)
        && forces.mz.is_some_and(|mz| mz != 0.0)
        && ![sec.property_basis.iy, sec.property_basis.depth].contains(&PropertyBasis::PendingShape)
    {
        check_symmetric_h_plate_slenderness(forces, sec, mat).ok()?;
        let area_mm2 = sec.resolved_area().ok().filter(|a| *a > 0.0)?;
        let z_mm3 = section_modulus(sec.iy, sec.depth / 2.0);
        if !z_mm3.is_finite() || z_mm3 <= 0.0 {
            return None;
        }
        let sigma_t_mpa = forces.n? / area_mm2;
        let sigma_b_mpa = forces.mz?.abs() / z_mm3;
        let ratio = strong_axis_tension_edge_ratio(sigma_t_mpa, sigma_b_mpa, ft_mpa);
        return (ratio.is_finite() && ratio > 1.0).then(|| CheckComponent {
            section: crate::SectionCheck::at(forces, crate::SectionComparison::SteelStress { demand_mpa: sigma_t_mpa + sigma_b_mpa, allowable_mpa: ft_mpa }),
            kind: CheckKind::AxialBending,
            ratio,
            detail: format!("式(6.3) 引張側={ratio:.4}。σt={sigma_t_mpa:.4} N/mm², σbt={sigma_b_mpa:.4} N/mm², ft={ft_mpa:.4} N/mm²"),
        });
    }
    if forces.my.is_none_or(|my| my == 0.0) {
        return None;
    }
    let full = column::SymmetricHFullTension::resolve(forces, sec)?;
    check_symmetric_h_plate_slenderness(forces, sec, mat).ok()?;
    let ratio = full.ratio(ft_mpa);
    (ratio.is_finite() && ratio > 1.0).then(|| CheckComponent {
        section: crate::SectionCheck::at(forces, crate::SectionComparison::SteelStress { demand_mpa: full.sigma_t_mpa + full.strong_bending_mpa + full.weak_bending_mpa, allowable_mpa: ft_mpa }),
        kind: CheckKind::AxialBending,
        ratio,
        detail: format!("全断面引張の引張側 Rt=(σt+σby+σbz)/ft={ratio:.4}（二軸への準用）。σt={:.4} N/mm², σby(強軸)={:.4} N/mm², σbz(弱軸)={:.4} N/mm², ft={ft_mpa:.4} N/mm²", full.sigma_t_mpa, full.strong_bending_mpa, full.weak_bending_mpa),
    })
}

/// 分母の絶対値が `1e-9` を超えるときは元の値を返し、それ以外は正の `1e-9` を返す。
fn safe_denom(x: f64) -> f64 {
    if x.abs() > 1e-9 {
        x
    } else {
        1e-9
    }
}

/// 断面係数 Z = I / (半せい)。半せいが極小なら 0（呼び出し側で 1.0 にフォールバック）。
fn section_modulus(i: f64, half_dim: f64) -> f64 {
    if half_dim > 1e-9 {
        i / half_dim
    } else {
        0.0
    }
}

fn nonzero(z: f64) -> f64 {
    if z.abs() > 1e-9 {
        z
    } else {
        1.0
    }
}

fn axial_material_limit_failure(
    forces: &MemberForcesAt,
    area_mm2: f64,
    term: crate::LoadTerm,
    f: f64,
) -> Option<CheckComponent> {
    axial_limit_failure(forces, area_mm2, steel_ft(f, term), "材料許容上限")
}

fn symmetric_h_material_cap_mpa(sec: &Section, mat: &Material) -> Option<f64> {
    symmetric_h_web(sec)?;
    let (_, flange_thick_mm, web_thick_mm) = shape_of(sec);
    let plate_f =
        |thick_mm| sepika_core::material_grade::resolve_steel_f(Some(mat), Some(thick_mm)).ok();
    let flange = plate_f(flange_thick_mm)?;
    let web = plate_f(web_thick_mm)?;
    Some(flange.max(web))
}

fn axial_limit_failure(
    forces: &MemberForcesAt,
    area_mm2: f64,
    limit_mpa: f64,
    limit_label: &str,
) -> Option<CheckComponent> {
    if ![area_mm2, limit_mpa]
        .iter()
        .all(|v| v.is_finite() && *v > 0.0)
    {
        return None;
    }
    let axial_n = forces.n?;
    let stress_mpa = axial_n.abs() / area_mm2;
    let ratio = stress_mpa / limit_mpa;
    (ratio.is_finite() && ratio > 1.0).then(|| CheckComponent {
        section: crate::SectionCheck::at(forces,crate::SectionComparison::SteelStress {demand_mpa: stress_mpa, allowable_mpa: limit_mpa}),
        kind: CheckKind::Axial,
        ratio,
        detail: format!(
            "N={axial_n:.4} N, A={area_mm2:.4} mm², |N|/A={stress_mpa:.4} N/mm², {limit_label}={limit_mpa:.4} N/mm²",
        ),
    })
}

fn buckling_section<'a>(ctx: &'a DesignCtx, sec: &'a Section) -> &'a Section {
    ctx.steel_buckling_section
        .as_deref()
        .map_or(sec, |(center, _)| center)
}

fn buckling_inputs<'a>(
    ctx: &'a DesignCtx,
    sec: &'a Section,
    mat: &'a Material,
    f: f64,
) -> Result<(&'a Section, &'a Material, f64), String> {
    match ctx.steel_buckling_section.as_deref() {
        Some((center, material)) => Ok((
            center,
            material,
            crate::material_strength::section_steel_f(center, Some(material))?,
        )),
        None => Ok((sec, mat, f)),
    }
}

fn member_compression_curve(
    ctx: &DesignCtx,
    f: f64,
    mat: &Material,
    sec: &Section,
) -> Result<crate::material_strength::SteelCompressionCurve, String> {
    let (sec, mat, f) = buckling_inputs(ctx, sec, mat, f)?;
    steel_compression_curve(ctx.steel_compression_method, f, mat, sec)
}

fn independent_h_column_compression_failure(
    forces: &MemberForcesAt,
    section: (&Section, f64),
    mat: &Material,
    ctx: &DesignCtx,
    f_mpa: f64,
    slenderness: &column::HColumnCompressionSlenderness,
) -> Option<CheckComponent> {
    let (sec, area_mm2) = section;
    let curve = member_compression_curve(ctx, f_mpa, mat, sec);
    let Some((fc_mpa, label)) = curve
        .as_ref()
        .ok()
        .and_then(|curve| slenderness.allowable_compression_limit(curve, ctx.term))
    else {
        return axial_material_limit_failure(forces, area_mm2, ctx.term, f_mpa);
    };
    if steel_ft(f_mpa, ctx.term) < fc_mpa {
        return axial_material_limit_failure(forces, area_mm2, ctx.term, f_mpa);
    }
    let mut check = axial_limit_failure(forces, area_mm2, fc_mpa, label)?;
    check.detail.push_str("、許容圧縮応力度は");
    check.detail.push_str(ctx.steel_compression_method.label());
    if slenderness.reason().is_some() {
        check
            .detail
            .push_str(&format!("、軸力比の下限={:.4}", check.ratio));
    }
    Some(check)
}

fn compression_buckling_lengths_mm(ctx: &DesignCtx, secondary_post: bool) -> [f64; 2] {
    if secondary_post || ctx.length == 0.0 {
        [
            ctx.lk_y.unwrap_or(ctx.length),
            ctx.lk_z.unwrap_or(ctx.length),
        ]
    } else {
        let (strong_mm, weak_mm) = buckling_lengths_with_defaults(
            ctx.kind,
            ctx.node_span_mm.unwrap_or(ctx.length),
            ctx.lk_y,
            ctx.lk_z,
        );
        [strong_mm, weak_mm]
    }
}

fn compression_length_issue(lengths_mm: [f64; 2]) -> Option<String> {
    let axis = match lengths_mm.map(|value| value.is_finite() && value > 0.0) {
        [true, true] => return None,
        [true, false] => "弱軸",
        [false, true] => "強軸",
        [false, false] => "両軸",
    };
    Some(format!("圧縮材の強軸・弱軸の座屈長さには有限な正値が必要です。{axis}の座屈長さを確定できません。直接値または接続架構の回転拘束を確認し、算定不能な軸は直接指定してください"))
}

fn check_compression_slenderness(
    forces: &MemberForcesAt,
    sec: &Section,
    ctx: &DesignCtx,
    secondary_post: bool,
) -> Result<Option<f64>, CheckOutcome> {
    if forces.n.is_some_and(|n| n >= 0.0) {
        return Ok(None);
    }
    let lengths_mm = compression_buckling_lengths_mm(ctx, secondary_post);
    if !secondary_post && ctx.length != 0.0 {
        if let Some(reason) = compression_length_issue(lengths_mm) {
            return Err(CheckOutcome::Skipped { reason });
        }
    }
    if forces.n.is_none()
        || [sec.area, sec.iy, sec.iz]
            .iter()
            .any(|v| !v.is_finite() || *v <= 0.0)
        || lengths_mm.iter().any(|v| !v.is_finite() || *v < 0.0)
    {
        return Err(CheckOutcome::Skipped {
            reason: "有効細長比の法定上限を判定できません。軸力・断面性能・有効座屈長さを確認してください".into(),
        });
    }
    let radii_mm = [(sec.iy / sec.area).sqrt(), (sec.iz / sec.area).sqrt()];
    let lambdas = [lengths_mm[0] / radii_mm[0], lengths_mm[1] / radii_mm[1]];
    if radii_mm.iter().any(|v| !v.is_finite() || *v <= 0.0)
        || lambdas.iter().any(|v| !v.is_finite())
    {
        return Err(CheckOutcome::Skipped {
            reason: "有効細長比を有限値で算定できないため法定上限を判定できません".into(),
        });
    }
    let lambda = lambdas[0].max(lambdas[1]);
    let limit = if ctx.kind == MemberKind::Column {
        200.0
    } else {
        250.0
    };
    if lambda <= limit {
        return Ok(Some(lambda));
    }
    Err(compression_slenderness_failure(
        forces, lambda, limit, false,
    ))
}

fn compression_slenderness_failure(
    forces: &MemberForcesAt,
    lambda: f64,
    limit: f64,
    lower_bound: bool,
) -> CheckOutcome {
    let label = if lower_bound {
        "有効細長比の下限"
    } else {
        "有効細長比"
    };
    let detail = format!(
        "{label}λ={lambda} > 法定上限{limit}。λ/上限={ratio}（応力度比ではありません）",
        ratio = lambda / limit
    );
    CheckOutcome::Checked(CheckResult {
        basis: "建築基準法施行令第65条 有効細長比上限".into(),
        detail: String::new(),
        components: vec![CheckComponent {
            section: crate::SectionCheck::at(
                forces,
                crate::SectionComparison::SteelSlenderness {
                    lambda,
                    limit,
                    lower_bound,
                },
            ),
            kind: CheckKind::Provision,
            ratio: lambda / limit,
            detail,
        }],
    })
}

/// 鋼部材の許容応力度検定。
/// 平鋼の柱・大梁で片方向でもせん断力が非零なら、理由付きの未算定とする。
///
/// 対称H形鋼の弱軸せん断と垂直応力度は外縁で包絡し、実寸が不明な場合は未算定とする。
/// 圧縮・軸力なしでは確認済みの不適合を保持し、組合せの未算定理由を併記する。
///
/// 材軸ねじりとそれを含む組合せは検定対象外とし、独立に確定した不適合を保持する。
pub struct SteelDesign;

#[derive(Clone, Copy)]
pub(crate) struct StaticColumnSectionCheck {
    pub(crate) parameters: Option<(f64, f64)>,
    pub(crate) assumed_c: bool,
    pub(crate) zero_shear_limit: bool,
    pub(crate) weak_shear_disagreement: bool,
    pub(crate) independent_stress_available: bool,
    pub(crate) other_cut_on_disagreement: Option<[Option<f64>; 6]>,
}

impl StaticColumnSectionCheck {
    fn same_cut_component(
        self,
        forces: &MemberForcesAt,
        check: impl Fn(&MemberForcesAt) -> Option<CheckComponent>,
    ) -> Option<CheckComponent> {
        let component = check(forces)?;
        if let Some(other) = self.other_cut_on_disagreement {
            check(&MemberForcesAt::from_available(forces.pos, other))?;
        }
        Some(component)
    }
}

#[derive(Clone, Copy)]
enum SteelCheckScope {
    Ordinary,
    StaticColumn(StaticColumnSectionCheck),
    SecondaryPost,
}

/// 一般H形鋼梁の補剛区間全体に対して成立する符号付きの強軸曲げ分布。
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum SteelBeamMomentDiagram {
    /// 区間内で符号付き曲げが単調。材軸 i/j 順の端部曲げモーメント [N·mm]。
    Monotonic([f64; 2]),
    /// 強軸曲げの絶対値最大が区間内部にある。端部と同値で確認できた平坦区間を含む。
    InteriorMaximum,
    /// 単調または内部最大を確認できていない。
    #[default]
    Unverified,
}

impl DesignCheck for SteelDesign {
    fn check(
        &self,
        forces: &MemberForcesAt,
        sec: &Section,
        mat: &Material,
        ctx: &DesignCtx,
    ) -> CheckOutcome {
        let (outcome, incomplete) = self.check_with_incomplete(forces, sec, mat, ctx);
        let mut outcomes =
            crate::member_design_check::strength_outcomes(outcome, incomplete.as_deref());
        let mut first = outcomes.next().expect("強度検定結果は少なくとも1件");
        if let (CheckOutcome::Checked(result), Some(incomplete)) = (&mut first, incomplete) {
            result.basis.push('。');
            result.basis.push_str(&incomplete);
        }
        first
    }
}

impl SteelDesign {
    /// 条件を確定できない位置では、未評価理由と独立した不適合を別の行で返す。
    pub fn check_outcomes(
        &self,
        forces: &MemberForcesAt,
        sec: &Section,
        mat: &Material,
        ctx: &DesignCtx,
    ) -> impl Iterator<Item = CheckOutcome> {
        let (outcome, incomplete) = self.check_with_incomplete(forces, sec, mat, ctx);
        crate::member_design_check::strength_outcomes(outcome, incomplete.as_deref())
    }

    pub(crate) fn check_with_incomplete(
        &self,
        forces: &MemberForcesAt,
        sec: &Section,
        mat: &Material,
        ctx: &DesignCtx,
    ) -> (CheckOutcome, Option<String>) {
        let mut incomplete = None;
        let outcome = self.check_section(
            forces,
            sec,
            mat,
            ctx,
            SteelCheckScope::Ordinary,
            &mut incomplete,
        );
        (outcome, incomplete)
    }

    pub(crate) fn check_static_column_section(
        &self,
        forces: &MemberForcesAt,
        sec: &Section,
        mat: &Material,
        ctx: &DesignCtx,
        scope: StaticColumnSectionCheck,
        section_issue: Option<&str>,
    ) -> (CheckOutcome, Option<String>) {
        let section_issue = section_issue.or_else(|| {
            if [forces.n, forces.mx, forces.my, forces.mz]
                .into_iter()
                .any(|value| value.is_none())
            {
                Some(NONFINITE_STATIC_COLUMN_FORCE)
            } else if [sec.area, sec.iy, sec.iz, sec.depth, sec.width]
                .into_iter()
                .any(|value| !value.is_finite() || value <= 0.0)
            {
                Some("軸曲げ検定に必要な断面性能を有限な正値で確定できません")
            } else {
                None
            }
        });
        let mut incomplete = None;
        let mut outcome = match section_issue {
            Some(reason) => CheckOutcome::Skipped {
                reason: crate::member_design_check::combine_incomplete_reasons(
                    Some(reason.into()),
                    crate::member_design_check::member_torsion_exclusion_reason(forces),
                )
                .expect("断面の未算定理由がある"),
            },
            None => self.check_section(
                forces,
                sec,
                mat,
                ctx,
                SteelCheckScope::StaticColumn(scope),
                &mut incomplete,
            ),
        };
        let missing_shear = forces.qy.is_none() || forces.qz.is_none();
        if missing_shear {
            incomplete = crate::member_design_check::combine_incomplete_reasons(
                incomplete,
                Some(NONFINITE_STATIC_COLUMN_FORCE),
            );
        }
        if scope.weak_shear_disagreement {
            incomplete = crate::member_design_check::combine_incomplete_reasons(
                incomplete,
                Some("保存断面力と回復断面力で弱軸せん断の有無が一致しません"),
            );
        }
        let material_cap = || symmetric_h_material_cap_mpa(sec, mat);
        let bending_failure = |cap| {
            let full_section = resolve_effective_h_section(forces, sec, mat, ctx.kind)
                .is_ok_and(|section| section.is_none());
            column::strong_bending_material_failure(forces, sec, mat, ctx, cap, full_section)
        };
        let require_shape_agreement =
            || resolve_effective_h_section(forces, sec, mat, ctx.kind).is_err();
        let compression_slenderness = || {
            let compressive = |n: Option<f64>| n.is_some_and(|n| n < 0.0);
            (compressive(forces.n)
                && scope
                    .other_cut_on_disagreement
                    .is_none_or(|other| compressive(other[0])))
            .then(|| {
                column::HColumnCompressionSlenderness::resolve(
                    buckling_section(ctx, sec),
                    ctx,
                    require_shape_agreement(),
                )
            })
        };
        let supplied_h_section = sec.shape.is_none() && requires_h_section_verification(sec);
        if supplied_h_section && forces.n.is_some_and(|n| n < 0.0) {
            if let Some(verified) = compression_slenderness() {
                incomplete = crate::member_design_check::combine_incomplete_reasons(
                    incomplete,
                    verified.reason(),
                );
            }
            let material_reason = crate::material_strength::section_steel_f(sec, Some(mat))
                .and_then(|f| member_compression_curve(ctx, f, mat, sec))
                .err();
            incomplete = crate::member_design_check::combine_incomplete_reasons(
                incomplete,
                material_reason.as_deref(),
            );
        }
        let compression_failure = |verified: &column::HColumnCompressionSlenderness| {
            if !supplied_h_section {
                symmetric_h_web(sec)?;
            }
            let area_mm2 = column::full_section_area(sec, require_shape_agreement()).ok()?;
            let f = crate::material_strength::section_steel_f(sec, Some(mat)).ok()?;
            if !supplied_h_section {
                let curve = member_compression_curve(ctx, f, mat, sec).ok()?;
                verified.allowable_compression_limit(&curve, ctx.term)?;
            }
            independent_h_column_compression_failure(forces, (sec, area_mm2), mat, ctx, f, verified)
        };
        let web_shear_failure = || {
            scope.same_cut_component(forces, |force| {
                independent_h_web_shear_failure(force, sec, mat, ctx)
            })
        };
        if let CheckOutcome::Checked(result) = &mut outcome {
            if missing_shear && !result.components.iter().any(|c| c.kind == CheckKind::Shear) {
                result.components.extend(web_shear_failure());
            }
            if incomplete.is_some()
                && !result.components.iter().any(|component| {
                    matches!(component.kind, CheckKind::Axial | CheckKind::AxialBending)
                })
            {
                if let Some(compression) = compression_slenderness()
                    .as_ref()
                    .and_then(compression_failure)
                {
                    result.basis.push_str("。許容圧縮応力度の独立照査");
                    result.components.push(compression);
                }
            }
            if incomplete.is_some()
                && forces.mx == Some(0.0)
                && !result.components.iter().any(|component| {
                    matches!(component.kind, CheckKind::AxialBending | CheckKind::Bending)
                        && component.ratio.is_finite()
                        && component.ratio > 1.0
                })
            {
                if let Some(CheckOutcome::Checked(bending)) =
                    material_cap().and_then(bending_failure)
                {
                    result.basis.push('。');
                    result.basis.push_str(&bending.basis);
                    result.components.extend(bending.components);
                }
            }
        }
        if let CheckOutcome::Skipped { reason } = &outcome {
            let mut components = Vec::new();
            if let Some(verified) = compression_slenderness() {
                if let Some(lambda) = verified.lower_bound().filter(|lambda| *lambda > 200.0) {
                    if let CheckOutcome::Checked(slenderness) = compression_slenderness_failure(
                        forces,
                        lambda,
                        200.0,
                        verified.reason().is_some(),
                    ) {
                        components.extend(slenderness.components);
                    }
                }
                components.extend(compression_failure(&verified));
            }
            if let Some(f_cap_mpa) = material_cap() {
                if sec.property_basis.area == PropertyBasis::Shape
                    && !components
                        .iter()
                        .any(|component| component.kind == CheckKind::Axial)
                {
                    components.extend(sec.resolved_area().ok().and_then(|area| {
                        axial_material_limit_failure(forces, area, ctx.term, f_cap_mpa)
                    }));
                }
                if let Some(CheckOutcome::Checked(bending)) = bending_failure(f_cap_mpa) {
                    components.extend(bending.components);
                }
            }
            components.extend(web_shear_failure());
            if scope.independent_stress_available {
                components.extend(scope.same_cut_component(forces, |force| {
                    static_column_same_point_failure(force, sec, mat, ctx, scope)
                }));
                components.extend(scope.same_cut_component(forces, |force| {
                    static_column_tension_edge_failure(force, sec, mat, ctx)
                }));
            }
            if !components.is_empty() {
                return (
                    CheckOutcome::Checked(CheckResult {
                        basis: "鋼構造許容応力度設計規準 H形鋼柱の独立照査".into(),
                        detail: String::new(),
                        components,
                    }),
                    crate::member_design_check::combine_incomplete_reasons(
                        incomplete,
                        Some(reason),
                    ),
                );
            }
        }
        (outcome, incomplete)
    }

    pub(crate) fn check_secondary_post(
        &self,
        forces: &MemberForcesAt,
        sec: &Section,
        mat: &Material,
        ctx: &DesignCtx,
    ) -> (CheckOutcome, Option<String>) {
        let mut incomplete = None;
        let outcome = self.check_section(
            forces,
            sec,
            mat,
            ctx,
            SteelCheckScope::SecondaryPost,
            &mut incomplete,
        );
        (outcome, incomplete)
    }

    fn independent_bending_failure(
        &self,
        forces: &MemberForcesAt,
        sec: &Section,
        mat: &Material,
        ctx: &DesignCtx,
        scope: SteelCheckScope,
    ) -> Option<CheckComponent> {
        if ctx.kind == MemberKind::Brace
            || ![forces.my, forces.mz]
                .into_iter()
                .flatten()
                .any(|moment| moment != 0.0)
        {
            return None;
        }
        let bending_forces = MemberForcesAt {
            n: Some(0.0),
            qy: Some(0.0),
            qz: Some(0.0),
            ..forces.clone()
        };
        let failure = |outcome| match outcome {
            CheckOutcome::Checked(result) => result.components.into_iter().find(|check| {
                matches!(check.kind, CheckKind::Bending | CheckKind::AxialBending)
                    && check.ratio.is_finite()
                    && check.ratio > 1.0
            }),
            CheckOutcome::Skipped { .. } => None,
        };
        let mut bending =
            failure(self.check_section(&bending_forces, sec, mat, ctx, scope, &mut None)).or_else(
                || {
                    let cap = symmetric_h_material_cap_mpa(sec, mat)?;
                    failure(column::strong_bending_material_failure(
                        forces, sec, mat, ctx, cap, false,
                    )?)
                },
            )?;
        bending.kind = CheckKind::Bending;
        bending.detail.insert_str(0, "曲げのみの独立照査。");
        Some(bending)
    }

    fn check_section(
        &self,
        forces: &MemberForcesAt,
        sec: &Section,
        mat: &Material,
        ctx: &DesignCtx,
        scope: SteelCheckScope,
        incomplete: &mut Option<String>,
    ) -> CheckOutcome {
        let secondary_post = matches!(scope, SteelCheckScope::SecondaryPost);
        let full_tension = (!secondary_post && ctx.kind == MemberKind::Column)
            .then(|| column::SymmetricHFullTension::resolve(forces, sec))
            .flatten();
        let static_column = match scope {
            SteelCheckScope::StaticColumn(scope) => Some(scope),
            _ => None,
        };
        let mut lateral_buckling = if secondary_post {
            column::ColumnLateralBuckling::OutsideScope
        } else if matches!(
            scope,
            SteelCheckScope::StaticColumn(StaticColumnSectionCheck {
                parameters: None,
                ..
            })
        ) && forces.mz.is_some_and(|mz| mz != 0.0)
        {
            column::ColumnLateralBuckling::Unconfirmed(
                "単一補剛区間の強軸曲げ・横座屈は未算定です".into(),
            )
        } else {
            column::ColumnLateralBuckling::resolve(ctx, buckling_section(ctx, sec), forces)
        };
        if full_tension.is_none() {
            lateral_buckling.verify_section(ctx, sec, forces);
            if let column::ColumnLateralBuckling::Unconfirmed(reason) = &lateral_buckling {
                *incomplete = Some(reason.to_owned());
            }
        }
        let torsion_reason = crate::member_design_check::member_torsion_exclusion_reason(forces);
        let h_combined_reason = h_column_weak_shear_combination_reason(
            forces,
            sec,
            !secondary_post && ctx.kind == MemberKind::Column,
            torsion_reason,
        )
        .filter(|_| static_column.is_none() || forces.qz.is_some());
        let symmetric_h_column = ctx.kind == MemberKind::Column && symmetric_h_web(sec).is_some();
        let verify_h_section = !secondary_post
            && matches!(ctx.kind, MemberKind::Girder | MemberKind::Column)
            && symmetric_h_web(sec).is_some()
            && torsion_reason.is_none();
        let effective_resolution = if verify_h_section {
            resolve_effective_h_section(forces, sec, mat, ctx.kind)
        } else {
            Ok(None)
        };
        let effective = effective_resolution.as_ref().ok().and_then(Option::as_ref);
        let effective_check_unavailable = effective
            .is_some()
            .then_some("局部座屈を考慮した有効断面の軸曲げ検定の適否を確定できません");
        if matches!(
            lateral_buckling,
            column::ColumnLateralBuckling::Unconfirmed(_)
        ) {
            *incomplete = crate::member_design_check::combine_incomplete_reasons(
                incomplete.take(),
                effective_check_unavailable,
            );
        }
        let applying_shear = [forces.qy, forces.qz]
            .into_iter()
            .flatten()
            .any(|q| q != 0.0);
        let web_shear_reason = (verify_h_section
            && (applying_shear || static_column.is_some_and(|scope| scope.zero_shear_limit)))
        .then(|| web_shear_issue(forces, sec, mat, ctx.kind).err())
        .flatten()
        .map(|reason| {
            format!("ウェブのせん断を含む照査は未算定です。局部座屈の影響を含め設計者が別途照査してください。{reason}")
        });
        let ordinary_h_column = symmetric_h_column && !secondary_post;
        let ordinary_weak_h_column = ordinary_h_column && forces.my.is_some_and(|my| my != 0.0);
        let check_plate_slenderness = forces.n.is_some_and(|n| n < 0.0)
            || [forces.my, forces.mz]
                .into_iter()
                .flatten()
                .any(|m| m != 0.0);
        let unidentified_h_column = !secondary_post
            && ctx.kind == MemberKind::Column
            && requires_h_section_verification(sec)
            && !symmetric_h_column
            && check_plate_slenderness
            && torsion_reason.is_none();
        const H_PLATE_DIMENSIONS_UNAVAILABLE: &str =
            "H形鋼柱の実断面形状を確認できないため、局部座屈の幅厚比条件は未確認です";
        let plate_slenderness_reason = match effective_resolution.as_ref() {
            Err(reason) => Some(reason.clone()),
            Ok(None) if verify_h_section && check_plate_slenderness => {
                column::check_h_plate_slenderness(forces, sec, mat, ctx.kind).err()
            }
            _ => None,
        };
        let invalid_effective_section = symmetric_h_column && effective_resolution.is_err();
        let h_slenderness = (ordinary_h_column
            && effective.is_none()
            && forces.n.is_some_and(|n| n < 0.0))
        .then(|| {
            column::HColumnCompressionSlenderness::resolve(
                buckling_section(ctx, sec),
                ctx,
                invalid_effective_section,
            )
        });
        let h_slenderness_reason = h_slenderness
            .as_ref()
            .and_then(column::HColumnCompressionSlenderness::reason);
        let incomplete_weak_h_column = ordinary_weak_h_column
            && (plate_slenderness_reason.is_some() || h_slenderness_reason.is_some());
        let h_combined_reason =
            h_combined_reason.filter(|_| !incomplete_weak_h_column || forces.qz.is_some());
        let weak_shear_reason = (incomplete_weak_h_column
            && torsion_reason.is_none()
            && forces.qz.is_some_and(|qz| qz != 0.0)
            && h_combined_reason.is_none())
        .then_some(WEAK_H_SHEAR_UNAVAILABLE);
        let invalid_shear =
            ctx.kind != MemberKind::Brace && (forces.qy.is_none() || forces.qz.is_none());
        let invalid_shear_reason = invalid_shear.then_some(MISSING_SHEAR_FORCE);
        let slenderness = if let Some(verified) = &h_slenderness {
            let lower_bound = verified.lower_bound();
            let limit = 200.0;
            if let Some(lambda) = lower_bound.filter(|&lambda| lambda > limit) {
                *incomplete = crate::member_design_check::combine_incomplete_reasons(
                    incomplete.take(),
                    h_slenderness_reason,
                );
                Err(compression_slenderness_failure(
                    forces,
                    lambda,
                    limit,
                    h_slenderness_reason.is_some(),
                ))
            } else if let Some(reason) = h_slenderness_reason {
                Err(CheckOutcome::Skipped {
                    reason: reason.into(),
                })
            } else {
                Ok(lower_bound)
            }
        } else {
            check_compression_slenderness(forces, buckling_section(ctx, sec), ctx, secondary_post)
        };
        let lambda = match slenderness {
            Ok(Some(lambda)) if !secondary_post => lambda,
            Ok(None) if ordinary_h_column => 0.0,
            Ok(_) => crate::effective_slenderness(
                buckling_section(ctx, sec).iy,
                buckling_section(ctx, sec).iz,
                nonzero(buckling_section(ctx, sec).area),
                ctx.length,
                ctx.lk_y,
                ctx.lk_z,
            ),
            Err(mut outcome) => {
                for issue in torsion_reason
                    .into_iter()
                    .chain(h_combined_reason.filter(|_| forces.n.is_some_and(|n| n <= 0.0)))
                    .chain(weak_shear_reason)
                    .chain(invalid_shear_reason)
                    .chain(web_shear_reason.as_deref())
                    .chain(unidentified_h_column.then_some(H_PLATE_DIMENSIONS_UNAVAILABLE))
                    .chain(effective_check_unavailable)
                    .chain(plate_slenderness_reason.as_deref())
                {
                    match &mut outcome {
                        CheckOutcome::Checked(_) => {
                            *incomplete = crate::member_design_check::combine_incomplete_reasons(
                                incomplete.take(),
                                Some(issue),
                            );
                        }
                        CheckOutcome::Skipped { reason } => {
                            reason.push('。');
                            reason.push_str(issue);
                        }
                    }
                }
                let independent_axial = if h_slenderness_reason.is_some()
                    || incomplete_weak_h_column
                    || invalid_effective_section
                    || (effective.is_some()
                        || plate_slenderness_reason.is_some()
                        || unidentified_h_column)
                        && matches!(&outcome, CheckOutcome::Skipped { .. })
                {
                    column::full_section_area(sec, invalid_effective_section)
                        .ok()
                        .zip(crate::material_strength::section_steel_f(sec, Some(mat)).ok())
                        .and_then(|(area_mm2, f)| {
                            if let Some(verified) = &h_slenderness {
                                independent_h_column_compression_failure(
                                    forces,
                                    (sec, area_mm2),
                                    mat,
                                    ctx,
                                    f,
                                    verified,
                                )
                            } else {
                                axial_material_limit_failure(forces, area_mm2, ctx.term, f)
                            }
                        })
                } else {
                    None
                };
                let shear_failure = if h_slenderness_reason.is_some()
                    && plate_slenderness_reason.is_none()
                    && !invalid_shear
                {
                    h_column_shear_failure(forces, sec, mat, ctx, static_column, None)
                } else {
                    None
                }
                .or_else(|| independent_h_web_shear_failure(forces, sec, mat, ctx));
                let mut independent_checks: Vec<_> =
                    independent_axial.into_iter().chain(shear_failure).collect();
                if h_slenderness_reason.is_some() && forces.mx == Some(0.0) {
                    if let Some(CheckOutcome::Checked(bending)) =
                        symmetric_h_material_cap_mpa(sec, mat).and_then(|cap| {
                            column::strong_bending_material_failure(
                                forces,
                                sec,
                                mat,
                                ctx,
                                cap,
                                !invalid_effective_section,
                            )
                        })
                    {
                        independent_checks.extend(bending.components);
                    }
                }
                if !independent_checks.is_empty() {
                    match &mut outcome {
                        CheckOutcome::Checked(result) => {
                            result.components.extend(independent_checks)
                        }
                        CheckOutcome::Skipped { reason } => {
                            *incomplete = crate::member_design_check::combine_incomplete_reasons(
                                incomplete.take(),
                                Some(reason),
                            );
                            outcome = CheckOutcome::Checked(CheckResult {
                                basis: "鋼構造許容応力度設計規準 H形鋼の独立照査".into(),
                                detail: String::new(),
                                components: independent_checks,
                            });
                        }
                    }
                }
                return outcome;
            }
        };
        if let Some(reason) = torsion_reason {
            if static_column.is_none() {
                let h_cap = symmetric_h_material_cap_mpa(sec, mat);
                let f = h_cap
                    .or_else(|| crate::material_strength::section_steel_f(sec, Some(mat)).ok());
                let mut components = Vec::new();
                components.extend(
                    f.zip(sec.resolved_area().ok()).and_then(|(f, area)| {
                        axial_material_limit_failure(forces, area, ctx.term, f)
                    }),
                );
                if matches!(ctx.kind, MemberKind::Girder | MemberKind::Column) {
                    if let Some(CheckOutcome::Checked(bending)) = h_cap.and_then(|cap| {
                        column::strong_bending_material_failure(forces, sec, mat, ctx, cap, false)
                    }) {
                        components.extend(bending.components);
                    }
                }
                if !components.is_empty() {
                    *incomplete = crate::member_design_check::combine_incomplete_reasons(
                        incomplete.take(),
                        Some(reason),
                    );
                    return CheckOutcome::Checked(CheckResult {
                        basis: "鋼部材の軸力・曲げの材料許容上限の独立照査".into(),
                        detail: String::new(),
                        components,
                    });
                }
            }
            return CheckOutcome::Skipped {
                reason: reason.into(),
            };
        }
        if matches!(ctx.kind, MemberKind::Girder | MemberKind::Column)
            && matches!(sec.shape, Some(SectionShape::SteelFlatBar { .. }))
            && (forces.qy != Some(0.0) || forces.qz != Some(0.0))
        {
            return CheckOutcome::Skipped {
                reason: "平鋼のせん断応力度の評価方法と適用する許容値の組合せが未確定のため、鋼部材検定は未算定です".into(),
            };
        }
        if let Some(reason) = h_combined_reason
            .filter(|_| forces.n.is_some_and(|n| n > 0.0) && symmetric_h_web(sec).is_none())
        {
            return CheckOutcome::Skipped {
                reason: reason.into(),
            };
        }
        if let Some(shape @ SectionShape::SteelBox { .. }) = &sec.shape {
            if let Err(reason) = shape.validate_surface_radius() {
                return CheckOutcome::Skipped { reason };
            }
            if shape.has_unequal_box_thickness() {
                return CheckOutcome::Skipped {
                    reason:
                        "異厚BOXのせん断性能の採用式・適用条件が未確認のため鋼部材検定は未算定です"
                            .into(),
                };
            }
        }
        let f = match crate::material_strength::section_steel_f(sec, Some(mat)) {
            Ok(f) => f,
            Err(reason) => {
                let mut reason = reason;
                for issue in h_combined_reason
                    .into_iter()
                    .chain(weak_shear_reason)
                    .chain(invalid_shear_reason)
                    .chain(web_shear_reason.as_deref())
                    .chain(unidentified_h_column.then_some(H_PLATE_DIMENSIONS_UNAVAILABLE))
                    .chain(plate_slenderness_reason.as_deref())
                {
                    reason.push('。');
                    reason.push_str(issue);
                }
                return CheckOutcome::Skipped { reason };
            }
        };
        let term = ctx.term;
        let fc_mpa = if forces.n.is_some_and(|n| n < 0.0) {
            match member_compression_curve(ctx, f, mat, sec) {
                Ok(curve) => curve.allowable(lambda, term).min(steel_ft(f, term)),
                Err(mut reason) => {
                    let mut shear = (ctx.kind != MemberKind::Brace
                        && !invalid_shear
                        && web_shear_reason.is_none()
                        && plate_slenderness_reason.is_none())
                    .then(|| shear_component(forces, sec, ctx, steel_fs(f, term)))
                    .flatten();
                    if shear.is_some() {
                        if let Some(shear_issue) = check_same_point_shear(
                            shear.as_mut(),
                            forces,
                            sec,
                            ctx,
                            f,
                            static_column,
                            effective,
                        ) {
                            reason.push('。');
                            reason.push_str(shear_issue);
                        }
                    } else if let Some(shear_issue) = web_shear_reason.as_deref() {
                        reason.push('。');
                        reason.push_str(shear_issue);
                    }
                    let bending = self.independent_bending_failure(forces, sec, mat, ctx, scope);
                    let components: Vec<_> = sec
                        .resolved_area()
                        .ok()
                        .and_then(|area| axial_material_limit_failure(forces, area, term, f))
                        .into_iter()
                        .chain(
                            shear
                                .or_else(|| independent_h_web_shear_failure(forces, sec, mat, ctx)),
                        )
                        .chain(bending)
                        .filter(|check| check.ratio.is_finite() && check.ratio > 1.0)
                        .collect();
                    if components.is_empty() {
                        return CheckOutcome::Skipped { reason };
                    }
                    *incomplete = crate::member_design_check::combine_incomplete_reasons(
                        incomplete.take(),
                        Some(&reason),
                    );
                    return CheckOutcome::Checked(CheckResult {
                        basis: "鋼部材の独立照査".into(),
                        detail: String::new(),
                        components,
                    });
                }
            }
        } else {
            steel_ft(f, term)
        };
        if invalid_shear && !incomplete_weak_h_column && static_column.is_none() {
            *incomplete = crate::member_design_check::combine_incomplete_reasons(
                incomplete.take(),
                Some(MISSING_SHEAR_FORCE),
            );
        }
        if let Some(reason) = plate_slenderness_reason {
            for other_reason in [
                h_combined_reason.or(weak_shear_reason),
                invalid_shear_reason,
                web_shear_reason.as_deref(),
            ]
            .into_iter()
            .flatten()
            {
                *incomplete = crate::member_design_check::combine_incomplete_reasons(
                    incomplete.take(),
                    Some(other_reason),
                );
            }
            let components: Vec<_> = column::full_section_area(sec, invalid_effective_section)
                .ok()
                .and_then(|area_mm2| {
                    if let Some(verified) = &h_slenderness {
                        independent_h_column_compression_failure(
                            forces,
                            (sec, area_mm2),
                            mat,
                            ctx,
                            f,
                            verified,
                        )
                    } else if forces.n.is_some_and(|n| n < 0.0) {
                        // 局部座屈で有効面積が減っても、全断面で算定する許容圧縮応力度は変わらない。
                        axial_limit_failure(forces, area_mm2, fc_mpa, "fc")
                    } else {
                        axial_material_limit_failure(forces, area_mm2, term, f)
                    }
                })
                .into_iter()
                .chain(independent_h_web_shear_failure(forces, sec, mat, ctx))
                .collect();
            if components.is_empty() {
                return CheckOutcome::Skipped { reason };
            }
            *incomplete = crate::member_design_check::combine_incomplete_reasons(
                incomplete.take(),
                Some(&reason),
            );
            return CheckOutcome::Checked(CheckResult {
                basis: "鋼構造許容応力度設計規準 H形鋼柱の独立照査".into(),
                detail: String::new(),
                components,
            });
        }
        let effective_axial_failure = || {
            if effective.is_none() || ctx.kind != MemberKind::Column {
                return None;
            }
            let area_mm2 = sec.resolved_area().ok()?;
            axial_limit_failure(forces, area_mm2, fc_mpa, "fc")
        };
        let cr = match ctx.kind {
            MemberKind::Girder => {
                beam::check_beam(forces, sec, mat, ctx, f, fc_mpa, incomplete, effective)
                    .map(CheckOutcome::Checked)
            }
            MemberKind::Column => column_allowables(
                sec,
                mat,
                ctx,
                f,
                fc_mpa,
                if full_tension.is_some() {
                    None
                } else {
                    lateral_buckling.length_mm(ctx.length).map(|length_mm| {
                        let parameters = match scope {
                            SteelCheckScope::StaticColumn(scope) => scope.parameters,
                            _ => None,
                        };
                        (length_mm, parameters)
                    })
                },
                effective.is_some(),
            )
            .map(|allowables| {
                let mut outcome = column::check_column(
                    forces,
                    sec,
                    ctx,
                    allowables,
                    lambda,
                    &lateral_buckling,
                    effective,
                );
                if forces.mz.is_some_and(|mz| mz != 0.0)
                    && matches!(
                        lateral_buckling,
                        column::ColumnLateralBuckling::Confirmed(_)
                    )
                    && static_column
                        .is_some_and(|scope| scope.assumed_c && scope.parameters.is_some())
                {
                    if let CheckOutcome::Checked(result) = &mut outcome {
                        if let Some(component) = result
                            .components
                            .iter_mut()
                            .find(|c| c.kind == CheckKind::AxialBending)
                        {
                            result.basis.push('。');
                            result.basis.push_str(crate::STEEL_COLUMN_ASSUMED_C);
                            component.detail.push('。');
                            component.detail.push_str(crate::STEEL_COLUMN_ASSUMED_C);
                        }
                    }
                }
                outcome
            }),
            MemberKind::Brace => forces
                .n
                .map(|n| {
                    CheckOutcome::Checked(brace::check_brace(
                        forces, n, sec, ctx, f, lambda, fc_mpa,
                    ))
                })
                .ok_or_else(|| "軸力Nが欠落しています".into()),
        };
        let cr = cr.map_err(|reason| format!("鋼横座屈検定: {reason}"));
        let weak_shear_disagreement =
            static_column.is_some_and(|scope| scope.weak_shear_disagreement);
        match cr {
            Ok(CheckOutcome::Checked(mut result)) => {
                if unidentified_h_column {
                    let reason = match result.components.iter().find(|component| {
                        component.kind == CheckKind::AxialBending && component.ratio.is_finite()
                    }) {
                        Some(component) => format!(
                            "{H_PLATE_DIMENSIONS_UNAVAILABLE}。全断面による参考比={:.4}。{}",
                            component.ratio, component.detail
                        ),
                        None => H_PLATE_DIMENSIONS_UNAVAILABLE.into(),
                    };
                    *incomplete = crate::member_design_check::combine_incomplete_reasons(
                        incomplete.take(),
                        Some(&reason),
                    );
                }
                let shear_unconfirmed = invalid_shear;
                if shear_unconfirmed {
                    result
                        .components
                        .retain(|c| c.kind != CheckKind::Shear || c.ratio.is_finite());
                }
                if shear_unconfirmed
                    && !result.components.iter().any(|c| c.kind == CheckKind::Shear)
                {
                    result
                        .components
                        .extend(independent_h_web_shear_failure(forces, sec, mat, ctx));
                }
                let web_shear_unavailable = web_shear_reason.is_some();
                if let Some(mut reason) = web_shear_reason {
                    result
                        .components
                        .retain(|component| component.kind != CheckKind::Shear);
                    if applying_shear {
                        if let Some(normal) = result.components.iter().find(|component| {
                            matches!(component.kind, CheckKind::Bending | CheckKind::AxialBending)
                                && component.ratio.is_finite()
                        }) {
                            let limitation = if incomplete.is_some() {
                                "（確認できた条件での下限）"
                            } else {
                                ""
                            };
                            reason.push_str(&format!(
                                "。算定できた{}検定比={:.4}{limitation}。{}",
                                normal.kind.label(),
                                normal.ratio,
                                normal.detail
                            ));
                        }
                    }
                    result.components.extend(effective_axial_failure());
                    result
                        .components
                        .extend(independent_h_web_shear_failure(forces, sec, mat, ctx));
                    *incomplete = crate::member_design_check::combine_incomplete_reasons(
                        incomplete.take(),
                        Some(&reason),
                    );
                }
                let shear = result
                    .components
                    .iter_mut()
                    .find(|c| c.kind == CheckKind::Shear);
                let shear_reason =
                    if weak_shear_disagreement || shear_unconfirmed || web_shear_unavailable {
                        None
                    } else {
                        check_same_point_shear(shear, forces, sec, ctx, f, static_column, effective)
                    };
                if let Some(reason) = h_combined_reason.or(shear_reason) {
                    result
                        .components
                        .retain(|component| component.ratio.is_finite());
                    *incomplete = crate::member_design_check::combine_incomplete_reasons(
                        incomplete.take(),
                        Some(reason),
                    );
                }
                CheckOutcome::Checked(result)
            }
            Ok(CheckOutcome::Skipped { reason }) | Err(reason) => {
                let mut reason = match h_combined_reason {
                    Some(combined) if !reason.contains(combined) => format!("{reason}。{combined}"),
                    _ => reason,
                };
                if let Some(web_reason) = web_shear_reason {
                    reason.push('。');
                    reason.push_str(&web_reason);
                }
                if unidentified_h_column {
                    reason.push('。');
                    reason.push_str(H_PLATE_DIMENSIONS_UNAVAILABLE);
                }
                let mut components: Vec<_> = effective_axial_failure()
                    .into_iter()
                    .chain(independent_h_web_shear_failure(forces, sec, mat, ctx))
                    .collect();
                if let Some(scope) =
                    static_column.filter(|scope| scope.independent_stress_available)
                {
                    components.extend(static_column_same_point_failure(
                        forces, sec, mat, ctx, scope,
                    ));
                    components.extend(static_column_tension_edge_failure(forces, sec, mat, ctx));
                }
                if components.is_empty() {
                    return CheckOutcome::Skipped { reason };
                }
                *incomplete = crate::member_design_check::combine_incomplete_reasons(
                    incomplete.take(),
                    Some(&reason),
                );
                CheckOutcome::Checked(CheckResult {
                    basis: "鋼構造許容応力度設計規準 H形鋼の独立照査".into(),
                    detail: String::new(),
                    components,
                })
            }
        }
    }
}

fn h_column_weak_shear_combination_reason(
    forces: &MemberForcesAt,
    sec: &Section,
    primary_column: bool,
    torsion_reason: Option<&str>,
) -> Option<&'static str> {
    (primary_column
        && torsion_reason.is_none()
        && forces.n.is_some()
        && forces.qz.is_some_and(|qz| qz != 0.0)
        && forces.mz.is_some_and(|mz| mz != 0.0)
        && symmetric_h_web(sec).is_none()
        && shape_of(sec).0 == ShapeCategory::H)
    .then_some(if forces.n.is_some_and(|n| n > 0.0) {
        "H形鋼柱に弱軸せん断・強軸曲げ・引張軸力が同時に作用しています。弱軸せん断に対するフランジ内の設計用公称応力度の分布を規準から確定できず、同一点の組合せ応力度は未算定です"
    } else {
        "圧縮軸力または軸力なしのH形鋼柱に弱軸せん断と強軸曲げが同時に作用しています。弱軸せん断に対するフランジ内の設計用公称応力度の分布を規準から確定できず、同一点の組合せ応力度は未算定です"
    })
}

struct BendingStresses {
    strong: f64,
    weak: f64,
    pipe: f64,
}

impl BendingStresses {
    fn new(mz: f64, my: f64, z_strong: f64, z_weak: f64) -> Self {
        Self {
            strong: mz.abs() / z_strong,
            weak: my.abs() / z_weak,
            pipe: (mz.powi(2) + my.powi(2)).sqrt() / z_strong,
        }
    }
    fn ratios(&self, shape: ShapeCategory, fb_strong: f64, fb_weak: f64) -> (f64, f64) {
        match shape {
            ShapeCategory::Pipe => (self.pipe / safe_denom(fb_strong), 0.0),
            _ => (
                self.strong / safe_denom(fb_strong),
                self.weak / safe_denom(fb_weak),
            ),
        }
    }
}

#[cfg(test)]
pub(crate) mod test_support {
    use sepika_core::ids::{MaterialId, SectionId};
    use sepika_core::model::{Material, MaterialCategory, Section};
    use sepika_core::section_shape::SectionShape;

    pub(crate) fn mat(name: &str) -> Material {
        Material {
            approved_rebar: Default::default(),
            strength_factor: None,
            concrete_class: Default::default(),
            id: MaterialId(0),
            name: name.to_string(),
            category: MaterialCategory::Steel,
            young: 205_000.0,
            poisson: 0.3,
            density: 7.85e-9,
            shear: None,
            fc: None,
            fy: None,
        }
    }

    pub(crate) fn rect_section(b: f64, d: f64, name: &str) -> Section {
        Section {
            frame_use: Some(sepika_core::model::FrameSectionUse::Girder),
            id: SectionId(0),
            name: name.to_string(),
            area: b * d,
            iy: b * d.powi(3) / 12.0,
            iz: d * b.powi(3) / 12.0,
            j: 0.0,
            depth: d,
            width: b,
            as_y: 0.0,
            as_z: 0.0,
            floor: None,
            panel_thickness: None,
            thickness: None,
            shape: None,
            material: Some(MaterialId(0)),
            rebar_material: None,
            shear_rebar_material: None,
            property_basis: Default::default(),
        }
    }

    /// `SectionShape::SteelH` 付きの断面（実寸 tf/tw を持つ正規経路の検証用）。
    pub(crate) fn h_section(h: f64, b: f64, tw: f64, tf: f64) -> Section {
        let shape = SectionShape::SteelH {
            root_r: Some(0.0),
            height: h,
            width: b,
            web_thick: tw,
            flange_thick: tf,
        };
        shape.to_section(SectionId(0), format!("H-{}x{}x{}x{}", h, b, tw, tf))
    }
}

#[test]
fn 一本材の軸圧縮座屈長さは未指定軸を両外端の節点間距離とする() {
    use sepika_core::{
        frame_gen::{frame_model, FrameSpec},
        model::GirderRun,
    };
    let mut model = frame_model(&FrameSpec {
        x_spans: vec![4000.; 2],
        ..Default::default()
    })
    .unwrap();
    let members = model
        .elements
        .iter()
        .filter(|e| {
            e.nodes.iter().all(|&id| {
                let p = model.node(id).unwrap().coord;
                p[1] == 0. && p[2] == 0.
            })
        })
        .map(|e| e.id)
        .collect::<Vec<_>>();
    assert_eq!(members.len(), 2);
    model.girder_runs.push(GirderRun {
        members: members.clone(),
        buckling_mm: [None, Some(6300.)],
    });
    for id in members {
        let e = model.element(id).unwrap();
        assert_eq!(frame_node_span_mm(&model, e), 4000.);
        assert_eq!(
            frame_buckling_lengths(&model, e, MemberKind::Girder, None),
            (8000., 6300.)
        );
    }
}

#[cfg(test)]
mod sm520_tests {
    use super::*;
    use crate::LoadTerm;
    use test_support::{h_section, mat, rect_section};
    fn forces() -> MemberForcesAt {
        MemberForcesAt::from_local(0.5, [2_200_000.0, 0.0, 0.0, 0.0, 0.0, 0.0]).unwrap()
    }
    #[test]
    fn sm520_out_of_range_is_skipped_for_every_steel_member_and_explicit_fy() {
        let sec = h_section(1000.0, 400.0, 100.001, 80.0);
        for name in ["SM520", "SM520B", "SM520C"] {
            for fy in [None, Some(177.0), Some(235.0), Some(335.0), Some(999.0)] {
                let mut material = mat(name);
                material.fy = fy;
                for kind in [MemberKind::Brace, MemberKind::Girder, MemberKind::Column] {
                    let ctx = DesignCtx {
                        kind,
                        ..Default::default()
                    };
                    assert!(
                        matches!(SteelDesign.check(&forces(), &sec, &material, &ctx), CheckOutcome::Skipped { reason } if reason.contains("適用範囲") && reason.contains("100.001"))
                    );
                }
                if fy.is_some() {
                    material.name = "任意鋼材".into();
                    assert!(matches!(
                        SteelDesign.check(
                            &forces(),
                            &sec,
                            &material,
                            &DesignCtx {
                                kind: MemberKind::Brace,
                                ..Default::default()
                            }
                        ),
                        CheckOutcome::Skipped { reason } if reason.contains("任意鋼材") && reason.contains("対応リスト")
                    ));
                }
            }
        }
    }
    #[test]
    fn sm520_325_fails_fixed_tension_demand_which_335_passes() {
        let mut sec = rect_section(100.0, 100.0, "固定面積ブレース");
        sec.thickness = Some(80.0);
        let ctx = DesignCtx {
            kind: MemberKind::Brace,
            term: LoadTerm::Long,
            ..Default::default()
        };
        let checked = SteelDesign
            .check(&forces(), &sec, &mat("SM520B"), &ctx)
            .unwrap_checked();
        assert!((checked.ratio() - 1.0153846153846153).abs() < 1e-12);
        assert!(!checked.ok());
        sec.thickness = Some(75.0);
        let thinner_checked = SteelDesign
            .check(&forces(), &sec, &mat("SM520B"), &ctx)
            .unwrap_checked();
        assert!((thinner_checked.ratio() - 0.9850746268656716).abs() < 1e-12);
        assert!(thinner_checked.ok());
        assert!((2_200_000.0 / checked.ratio() - 2_166_666.6666666665).abs() < 1e-8);
        assert!((2_200_000.0 / thinner_checked.ratio() - 2_233_333.3333333335).abs() < 1e-8);
    }
}
