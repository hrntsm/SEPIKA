//! 均等配置の必要横補剛箇所数（参考情報）の適用確認。

use sepika_core::ids::NodeId;
use sepika_core::ids::{ElemId, SectionId};
use sepika_core::model::Model;
use sepika_core::model::{ElementData, ElementKind, EndCondition, FrameSectionUse};
use sepika_core::{
    model::{Material, MaterialCategory, Section},
    section_shape::SectionShape,
};

/// 柱間節点全長に対する参考数。実配置・補剛性能の適合を表さない。
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(tag = "status", rename_all = "snake_case")]
pub enum LateralBracingReference {
    Available {
        required_count: u32,
        length_mm: f64,
        governing_element: ElemId,
        section: SectionId,
        section_name: String,
        material_name: String,
        lambda_y: f64,
    },
    Unavailable {
        reason: String,
    },
}

pub(crate) const UNCONFIRMED_DETAIL: &str =
    "必要横補剛箇所数（参考）: 算定不能（柱間全長・端条件未確認）。実配置・補剛性能は未検定";

impl LateralBracingReference {
    pub(crate) fn detail(&self) -> String {
        match self {
            Self::Available { required_count, length_mm, governing_element, section_name, material_name, lambda_y, .. } => format!(
                "必要横補剛箇所数（参考）n={required_count} (柱間節点全長L={length_mm:.3} mm, 要素={}, 断面={section_name}, 材種={material_name}, λy={lambda_y:.3})。モデルに表現された区間断面のみ評価。未表現の断面変化・実配置・補剛性能は未検定", governing_element.0),
            Self::Unavailable { reason } => format!("必要横補剛箇所数（参考）: 算定不能（{reason}）。実配置・補剛性能は未検定"),
        }
    }
}

fn positive(value: f64, name: &str) -> Result<(), String> {
    if !value.is_finite() || value <= 0.0 {
        Err(format!("{name}が非有限または正値でありません"))
    } else {
        Ok(())
    }
}

fn explicit_use(model: &Model, elem: &ElementData, usage: FrameSectionUse) -> bool {
    model
        .element_section(elem)
        .is_some_and(|s| Some(s.id) == elem.section && s.frame_use == Some(usage))
}

fn column_at(model: &Model, node: NodeId) -> bool {
    model.elements.iter().any(|e| {
        matches!(e.kind, ElementKind::Beam)
            && e.nodes.len() == 2
            && e.nodes.contains(&node)
            && explicit_use(model, e, FrameSectionUse::Column)
            && model.member_length(e).is_finite()
            && model.member_length(e) > 0.0
    })
}

fn validate_uniform_span(model: &Model, e: &ElementData) -> Result<(), String> {
    let elem_id = e.id;
    if !matches!(e.kind, ElementKind::Beam)
        || e.nodes.len() != 2
        || !explicit_use(model, e, FrameSectionUse::Girder)
    {
        return Err(format!("要素{}は明示した2節点大梁でありません", elem_id.0));
    }
    if e.end_cond != [EndCondition::Fixed; 2] {
        return Err("柱間両外端Fixed/Fixed以外は対象外です".into());
    }
    for &id in &e.nodes {
        let node = model
            .node(id)
            .filter(|n| n.id == id)
            .ok_or("節点IDが欠落しています")?;
        if !node.coord.iter().all(|v| v.is_finite()) {
            return Err("節点座標が非有限です".into());
        }
        if !column_at(model, id) {
            return Err("柱間両外端の同一NodeIdへの明示Column接続が未確認です".into());
        }
    }
    positive(model.member_length(e), "節点間L")?;
    Ok(())
}

/// 柱間大梁の実材軸長 [mm]、必要箇所数、弱軸細長比を返す。
pub fn uniform_requirement(model: &Model, e: &ElementData) -> Result<(f64, u32, f64), String> {
    validate_uniform_span(model, e)?;
    let elem_id = e.id;
    let [start, end] = model
        .primary_frame_axis_ends(e)?
        .ok_or_else(|| format!("要素{}の大梁実材軸を解決できません", elem_id.0))?;
    let length = sepika_core::geom::vec3::dist(start, end);
    positive(length, "柱間全長L")?;
    let sec = model.element_section(e).ok_or("断面が欠落しています")?;
    sec.ensure_properties_resolved()?;
    let mat = model.element_material(e).ok_or("材料が欠落しています")?;
    let (required_count, lambda_y) = required_uniform_braces(length, sec, mat)
        .map_err(|reason| format!("要素{}: {reason}", elem_id.0))?;
    Ok((length, required_count, lambda_y))
}

fn class_coefficient(name: &str) -> Result<f64, String> {
    match name.trim().to_ascii_uppercase().as_str() {
        "SS400" | "SN400" | "SN400A" | "SN400B" | "SN400C" | "SM400" | "SM400A" | "SM400B"
        | "SM400C" => Ok(170.0),
        "SS490" | "SN490" | "SN490B" | "SN490C" | "SM490" | "SM490A" | "SM490B" | "SM490C"
        | "SM490YA" | "SM490YB" => Ok(130.0),
        _ => Err(format!("材種{name}は400/490級の明示対象外です")),
    }
}

/// 400・490級H形鋼大梁の全長 [mm] から必要均等補剛数と弱軸細長比を返す。
pub fn required_uniform_braces(
    length: f64,
    sec: &Section,
    mat: &Material,
) -> Result<(u32, f64), String> {
    if sepika_core::material_grade::steel_grade_base(&mat.name).is_some() {
        let thickness_mm = sepika_core::material_grade::steel_product_thicknesses(sec)
            .into_iter()
            .flatten()
            .reduce(f64::max);
        if let Some(reason) = thickness_mm
            .and_then(|t| sepika_core::material_grade::steel_f_value_issue(&mat.name, t))
        {
            return Err(reason);
        }
    }
    let coefficient = class_coefficient(&mat.name)?;
    if mat.category != MaterialCategory::Steel || sec.frame_use != Some(FrameSectionUse::Girder) {
        return Err("明示した鋼材・大梁用途が必要です".into());
    }
    let Some(SectionShape::SteelH {
        height,
        width,
        web_thick,
        flange_thick,
        root_r,
    }) = sec.shape.as_ref()
    else {
        return Err("明示SteelH断面以外は対象外です".into());
    };
    for (v, name) in [
        (*height, "H高さ"),
        (*width, "H幅"),
        (*web_thick, "Hウェブ厚"),
        (*flange_thick, "Hフランジ厚"),
        (sec.area, "A"),
        (sec.iz, "Iz"),
        (sec.iy, "Iy"),
        (length, "L"),
        (mat.young, "E"),
    ] {
        positive(v, name)?;
    }
    if 2.0 * flange_thick >= *height || web_thick >= width || sec.iz > sec.iy {
        return Err("H寸法または弱軸Iz規約が不整合です".into());
    }
    if root_r.is_some_and(|r| {
        !r.is_finite()
            || r < 0.0
            || 2.0 * r > height - 2.0 * flange_thick
            || 2.0 * r > width - web_thick
    }) {
        return Err("Hフィレット寸法が不正です".into());
    }

    sepika_core::material_grade::resolve_steel_section_f(sec, Some(mat))?;
    let radius_sq = sec.iz / sec.area;
    positive(radius_sq, "Iz/A")?;
    let radius = radius_sq.sqrt();
    positive(radius, "弱軸二次半径")?;
    let lambda = length / radius;
    positive(lambda, "λy")?;
    let n = ((lambda - coefficient) / 20.0).max(0.0).ceil();
    if !n.is_finite() || n > u32::MAX as f64 {
        return Err("必要数が整数上限を超えます".into());
    }
    Ok((n as u32, lambda))
}

#[derive(Clone, Debug, PartialEq)]
pub struct UniformBracing {
    pub required: u32,
    pub provided: usize,
    pub lambda_y: f64,
    pub evenly_spaced: bool,
}

impl UniformBracing {
    pub fn satisfied(&self) -> bool {
        self.provided >= self.required as usize && self.evenly_spaced
    }
}

/// 実材軸端を含む取付位置 [mm] を対象とする。補剛材の強度・剛性は別途確認する。
pub fn check_uniform_bracing(
    model: &Model,
    elem: &ElementData,
    bounds_mm: &[f64],
) -> Result<UniformBracing, String> {
    let (length_mm, required, lambda_y) = uniform_requirement(model, elem)?;
    if bounds_mm
        .last()
        .is_none_or(|x| (x - length_mm).abs() > 1e-6)
    {
        return Err("補剛区間と大梁の全長が一致しません".into());
    }
    uniform_layout(required, lambda_y, bounds_mm)
}

fn uniform_layout(
    required: u32,
    lambda_y: f64,
    bounds_mm: &[f64],
) -> Result<UniformBracing, String> {
    if bounds_mm.len() < 2
        || bounds_mm[0] != 0.
        || !bounds_mm
            .windows(2)
            .all(|w| w[1].is_finite() && w[1] > w[0])
    {
        return Err("横補剛位置が不正です".into());
    }
    let provided = bounds_mm.len() - 2;
    let interval_mm = bounds_mm[provided + 1] / (provided + 1) as f64;
    let evenly_spaced = required == 0
        || bounds_mm
            .iter()
            .enumerate()
            .all(|(i, x)| (x - i as f64 * interval_mm).abs() <= 1e-6);
    Ok(UniformBracing {
        required,
        provided,
        lambda_y,
        evenly_spaced,
    })
}

#[cfg(test)]
mod uniform_tests {
    use super::*;
    #[test]
    fn required_braces_must_be_at_uniform_positions() {
        assert!(uniform_layout(1, 174., &[0., 2450., 4900.])
            .unwrap()
            .satisfied());
        assert!(!uniform_layout(1, 174., &[0., 2400., 4900.])
            .unwrap()
            .satisfied());
        assert!(!uniform_layout(2, 205., &[0., 2450., 4900.])
            .unwrap()
            .satisfied());
        assert!(uniform_layout(0, 150., &[0., 1300., 4900.])
            .unwrap()
            .satisfied());
    }
}

#[cfg(test)]
use required_uniform_braces as count;

/// 両端の節点に柱が接続する大梁の必要横補剛数を返す。確認できなければ理由を返す。
pub fn resolve_lateral_bracing_reference(
    model: &Model,
    elem_id: ElemId,
) -> LateralBracingReference {
    match resolve(model, elem_id) {
        Ok(result) => result,
        Err(reason) => LateralBracingReference::Unavailable { reason },
    }
}

fn resolve(model: &Model, elem_id: ElemId) -> Result<LateralBracingReference, String> {
    let mut matches = model.elements.iter().filter(|e| e.id == elem_id);
    let e = matches.next().ok_or("大梁の要素IDが欠落しています")?;
    if matches.next().is_some() {
        return Err("要素IDが重複しています".into());
    }
    let (length, required_count, lambda_y) = uniform_requirement(model, e)?;
    let sec = model.element_section(e).ok_or("断面が欠落しています")?;
    let mat = model.element_material(e).ok_or("材料が欠落しています")?;
    Ok(LateralBracingReference::Available {
        required_count,
        length_mm: length,
        governing_element: e.id,
        section: sec.id,
        section_name: sec.name.clone(),
        material_name: mat.name.clone(),
        lambda_y,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{run_member_design_checks, CheckOutcome, MemberDesignCheckOptions};
    use sepika_core::dof::Dof6Mask;
    use sepika_core::ids::MaterialId;
    use sepika_core::model::{ForceRegime, LocalAxis, Node, RigidZone};
    use sepika_element::frame::beam::MemberForces;

    fn material(name: &str) -> Material {
        Material {
            id: MaterialId(0),
            name: name.into(),
            category: MaterialCategory::Steel,
            young: 205000.0,
            poisson: 0.3,
            density: 7.85e-9,
            shear: None,
            fc: None,
            fy: Some(235.0),
            concrete_class: Default::default(),
            approved_rebar: Default::default(),
            strength_factor: None,
        }
    }
    fn section() -> Section {
        let mut sec = SectionShape::SteelH {
            height: 400.0,
            width: 200.0,
            web_thick: 10.0,
            flange_thick: 15.0,
            root_r: Some(0.0),
        }
        .to_section(SectionId(0), "H-reference".into());
        sec.frame_use = Some(FrameSectionUse::Girder);
        sec.material = Some(MaterialId(0));
        sec.area = 10000.0;
        sec.property_basis.area = sepika_core::model::PropertyBasis::Supplied;
        sec.iz = 100_000_000.0;
        sec.iy = 300_000_000.0;
        sec
    }
    fn node(id: u32, x: f64, z: f64) -> Node {
        Node {
            id: NodeId(id),
            coord: [x, 0.0, z],
            restraint: Dof6Mask::FREE,
            mass: None,
            story: None,
            support_spring: None,
        }
    }
    fn element(id: u32, i: u32, j: u32, section: u32) -> ElementData {
        ElementData {
            id: ElemId(id),
            kind: ElementKind::Beam,
            nodes: vec![NodeId(i), NodeId(j)].into_iter().collect(),
            section: Some(SectionId(section)),
            local_axis: LocalAxis {
                ref_vector: [0.0, 0.0, 1.0],
            },
            end_cond: [EndCondition::Fixed; 2],
            force_regime: ForceRegime::default(),
            rigid_zone: RigidZone::default(),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            plastic_zone: None,
            spring: None,
        }
    }
    fn model() -> Model {
        let mut column = section();
        column.id = SectionId(1);
        column.frame_use = Some(FrameSectionUse::Column);
        Model {
            nodes: vec![
                node(0, 0.0, 0.0),
                node(1, 20000.0, 0.0),
                node(2, 0.0, -3000.0),
                node(3, 20000.0, -3000.0),
            ],
            sections: vec![section(), column],
            materials: vec![material("SS400")],
            elements: vec![
                element(0, 0, 1, 0),
                element(1, 2, 0, 1),
                element(2, 3, 1, 1),
            ],
            ..Default::default()
        }
    }
    fn unavailable(model: &Model, reason: &str) {
        match resolve_lateral_bracing_reference(model, ElemId(0)) {
            LateralBracingReference::Unavailable { reason: message } => {
                assert!(message.contains(reason), "{message}")
            }
            other => panic!("{other:?}"),
        }
    }
    #[test]
    fn reference_formula_independent_boundary_expectations() {
        let sec = section();
        for (name, c, at200) in [("SS400", 170.0, 2), ("SS490", 130.0, 4)] {
            for (lambda, n) in [
                (c, 0),
                (c + 1e-8, 1),
                (c + 20.0, 1),
                (c + 20.0 + 1e-8, 2),
                (200.0, at200),
            ] {
                let result = count(lambda * 100.0, &sec, &material(name)).unwrap();
                assert_eq!(result.0, n);
                assert!((result.1 - lambda).abs() < 1e-9);
            }
        }
        assert_eq!(count(9000.0, &sec, &material("SS400")).unwrap(), (0, 90.0));
        assert_eq!(
            count(25000.0, &sec, &material("SS400")).unwrap(),
            (4, 250.0)
        );
    }

    #[test]
    fn reference_uses_the_elements_actual_axis_length() {
        let mut extended = model();
        extended.elements[0].end_offsets_mm = [[0.0; 3], [5000.0, 0.0, 0.0]];
        match resolve_lateral_bracing_reference(&extended, ElemId(0)) {
            LateralBracingReference::Available {
                required_count,
                length_mm,
                lambda_y,
                ..
            } => {
                assert_eq!(required_count, 4);
                assert_eq!(length_mm, 25000.0);
                assert_eq!(lambda_y, 250.0);
            }
            other => panic!("{other:?}"),
        }
    }
    #[test]
    fn reference_material_allowlist_does_not_classify_by_f() {
        for name in [
            "SS400", "SN400", "SN400A", "SN400B", "SN400C", "SM400", "SM400A", "SM400B", "SM400C",
            "SS490", "SN490", "SN490B", "SN490C", "SM490", "SM490A", "SM490B", "SM490C", "SM490YA",
            "SM490YB",
        ] {
            let mut mat = material(name);
            mat.fy = None;
            let n = if name.contains("400") { 2 } else { 4 };
            assert_eq!(count(20000.0, &section(), &mat).unwrap().0, n, "{name}");
            let mut thick = section();
            if let Some(SectionShape::SteelH { flange_thick, .. }) = &mut thick.shape {
                *flange_thick = 50.0;
            }
            assert_eq!(count(20000.0, &thick, &mat).unwrap().0, n, "{name}");
        }
        for name in [
            "FY235", "SS400XYZ", "SN490A", "SM400YA", "SM400YB", "BCP235", "BCR235", "TMCP325",
            "SM520", "SN400ABC",
        ] {
            let mut candidate = section();
            if name == "TMCP325" {
                if let Some(SectionShape::SteelH {
                    web_thick,
                    flange_thick,
                    ..
                }) = &mut candidate.shape
                {
                    *web_thick = 50.0;
                    *flange_thick = 50.0;
                }
            }
            assert!(
                count(20000.0, &candidate, &material(name))
                    .unwrap_err()
                    .contains("対象外"),
                "{name}"
            );
        }
    }
    #[test]
    fn reference_invalid_numbers_shapes_and_strengths_are_never_zero() {
        for value in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            for property in 0..3 {
                let mut sec = section();
                let length = match property {
                    0 => {
                        sec.area = value;
                        20000.0
                    }
                    1 => {
                        sec.iz = value;
                        20000.0
                    }
                    _ => value,
                };
                assert!(count(length, &sec, &material("SS400")).is_err());
            }
            let mut mat = material("SS400");
            mat.fy = Some(value);
            assert!(count(20000.0, &section(), &mat).is_ok());
            let mut sec = section();
            if let Some(SectionShape::SteelH { height, .. }) = &mut sec.shape {
                *height = value;
            }
            assert!(count(20000.0, &sec, &material("SS400")).is_err());
        }
        assert!(count(1e15, &section(), &material("SS400"))
            .unwrap_err()
            .contains("整数上限"));
        let mut sec = section();
        sec.area = f64::MIN_POSITIVE;
        sec.iz = f64::MAX;
        sec.iy = f64::MAX;
        assert!(count(20000.0, &sec, &material("SS400")).is_err());
        let mut sec = section();
        sec.iz = sec.iy * 2.0;
        assert!(count(20000.0, &sec, &material("SS400"))
            .unwrap_err()
            .contains("Iz規約"));
        let mut sec = section();
        sec.shape = None;
        assert!(count(20000.0, &sec, &material("SS400"))
            .unwrap_err()
            .contains("SteelH"));
        sec.shape = Some(SectionShape::SteelBox {
            height: 400.0,
            width: 200.0,
            thick: 10.0,
            horizontal_thick: 10.0,
            corner_r: None,
        });
        assert!(count(20000.0, &sec, &material("SS400")).is_err());
        sec.shape = Some(SectionShape::SteelTee {
            height: 400.0,
            width: 200.0,
            web_thick: 10.0,
            flange_thick: 15.0,
        });
        assert!(count(20000.0, &sec, &material("SS400")).is_err());
        let mut m = model();
        m.sections[0].frame_use = None;
        unavailable(&m, "大梁");
        let mut m = model();
        m.elements[0].end_cond[1] = EndCondition::Pinned;
        unavailable(&m, "Fixed");
        m.elements[0].end_cond[1] = EndCondition::SemiRigid { k_theta: 1e8 };
        unavailable(&m, "Fixed");
    }
    #[test]
    fn 鋼梁と柱の軸応力度は各指定断面の面積を用いる() {
        for usage in [FrameSectionUse::Girder, FrameSectionUse::Column] {
            let mut m = model();
            m.elements.truncate(1);
            m.sections.truncate(1);
            m.sections[0].frame_use = Some(usage);
            if usage == FrameSectionUse::Column {
                m.nodes[1].coord = [0., 0., 3000.];
                m.elements[0].local_axis.ref_vector = [1., 0., 0.];
            }
            for (id, area) in [(1, 20000.), (2, 12500.)] {
                let mut sec = m.sections[0].clone();
                sec.id = SectionId(id);
                sec.area = area;
                m.sections.push(sec);
            }
            m.set_member_end_sections(ElemId(0), [Some(SectionId(1)), Some(SectionId(2))]);
            let forces = MemberForces {
                at: [0., 0.5, 1.]
                    .map(|xi| (xi, [100000., 0., 0., 0., 0., 0.]))
                    .into(),
            };
            let report =
                run_member_design_checks(&m, &[(ElemId(0), forces)], &[], &Default::default())
                    .unwrap();
            let mut stresses = Vec::new();
            for (_, xi, outcome) in &report.member_checks {
                if let CheckOutcome::Checked(result) = outcome {
                    for comparison in result
                        .components
                        .iter()
                        .filter_map(|component| component.section.as_ref())
                    {
                        if let crate::SectionComparison::SteelInteraction { axial_mpa, .. } =
                            &comparison.comparison
                        {
                            stresses.push((*xi, *axial_mpa));
                        }
                    }
                }
            }
            assert_eq!(
                stresses,
                [(0., 5.), (0.5, 10.), (1., 8.)],
                "{usage:?} {:?}",
                report.member_checks
            );
        }
    }
    #[test]
    fn reference_shared_check_entry_preserves_bending_shear_and_lb() {
        let mut m = model();
        let case = sepika_core::ids::LoadCaseId(0);
        m.load_cases.push(sepika_core::model::LoadCase {
            id: case,
            name: "節点荷重".into(),
            kind: sepika_core::model::LoadCaseKind::Dead,
            origin: Default::default(),
            nodal: vec![],
            member: vec![],
        });
        m.steel_design_attrs
            .push(sepika_core::model::SteelDesignAttr {
                elem: ElemId(0),
                lateral_brace_count: None,
                column_lateral_buckling_end_supports: None,
                lb_direct: Some((0.0, 0.0, 0.0)),
                lk_y_direct: None,
                lk_z_direct: None,
                shear_areas_mm2: [None; 2],
            });
        let forces = vec![(
            ElemId(0),
            MemberForces {
                at: vec![
                    (0.0, [0.0, 1000.0, 0.0, 0.0, 0.0, 0.0]),
                    (0.5, [0.0, 1000.0, 0.0, 0.0, 0.0, 10e6]),
                    (1.0, [0.0, 1000.0, 0.0, 0.0, 0.0, 20e6]),
                ],
            },
        )];
        let terms = [(case, 1.0)];
        let options = MemberDesignCheckOptions {
            load: crate::design_load::MemberLoadSource::Response(&terms),
            ..Default::default()
        };
        let report = run_member_design_checks(&m, &forces, &[], &options).unwrap();
        assert_eq!(
            report.lateral_bracing_references,
            vec![(ElemId(0), resolve_lateral_bracing_reference(&m, ElemId(0)))]
        );
        let checked: Vec<_> = report
            .member_checks
            .iter()
            .filter(|(id, _, _)| *id == ElemId(0))
            .map(|(_, _, o)| {
                if let CheckOutcome::Checked(r) = o {
                    assert!(r.detail.contains("（参考）n=2"));
                    assert!(!r.detail.contains("端条件未確認"));
                    assert!(r.detail.contains("実配置・補剛性能は未検定"));
                    assert_eq!(r.components.len(), 2);
                    r.components.iter().map(|c| c.ratio).collect::<Vec<_>>()
                } else {
                    panic!("{o:?}")
                }
            })
            .collect();
        m.elements[0].end_cond[1] = EndCondition::Pinned;
        let unavailable_report = run_member_design_checks(&m, &forces, &[], &options).unwrap();
        for ((_, _, outcome), ratios) in unavailable_report
            .member_checks
            .iter()
            .filter(|(id, _, _)| *id == ElemId(0))
            .zip(checked)
        {
            let CheckOutcome::Checked(result) = outcome else {
                panic!("{outcome:?}")
            };
            assert!(result.detail.contains("算定不能"));
            assert_eq!(
                result
                    .components
                    .iter()
                    .map(|c| c.ratio)
                    .collect::<Vec<_>>(),
                ratios
            );
        }
        m.elements[0].end_cond[1] = EndCondition::Fixed;
        let reference = resolve_lateral_bracing_reference(&m, ElemId(0));
        assert!(matches!(
            reference,
            LateralBracingReference::Available {
                required_count: 2,
                ..
            }
        ));
        m.steel_design_attrs[0].lateral_brace_count = Some(100);
        assert_eq!(resolve_lateral_bracing_reference(&m, ElemId(0)), reference);
        m.steel_design_attrs[0].lb_direct = Some((100.0, 200.0, 300.0));
        assert_eq!(resolve_lateral_bracing_reference(&m, ElemId(0)), reference);
    }
    #[test]
    fn sm520_out_of_range_lateral_bracing_public_resolver_keeps_reason_before_fy_fallback() {
        for name in ["SM520", "SM520B", "SM520C"] {
            for fy in [None, Some(177.0), Some(235.0), Some(335.0), Some(999.0)] {
                let mut model = model();
                model.materials[0].name = name.into();
                model.materials[0].fy = fy;
                model.sections[0].shape = Some(SectionShape::SteelH {
                    height: 1000.0,
                    width: 400.0,
                    web_thick: 100.001,
                    flange_thick: 80.0,
                    root_r: Some(0.0),
                });
                unavailable(&model, "適用範囲");
            }
        }
    }
}
