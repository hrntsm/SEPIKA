//! 材料の区分から部材の構造種別を判定する。

use crate::model::{ElementData, MaterialCategory, Model, Section};
use crate::section_shape::SectionShape;

/// 部材の構造種別。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StructureKind {
    /// 鉄筋コンクリート造。
    Rc,
    /// 鉄骨造。
    S,
}

impl StructureKind {
    /// 表示名。
    pub fn label(self) -> &'static str {
        match self {
            StructureKind::Rc => "RC",
            StructureKind::S => "S",
        }
    }

    /// 鉄骨造か。
    pub fn is_steel_like(self) -> bool {
        matches!(self, StructureKind::S)
    }
}

/// 材料が解決できないときに断面形状から補う構造種別。
///
/// 判定の主は材料の区分だが、材料が未割当の部材まで一律 RC とすると、材料を
/// 付け忘れた鋼部材に RC の剛域が入って架構が硬くなる。形状名の系統は入力の
/// 意図をよく表すため、材料がないときに限ってこれを既定として採る。
pub fn shape_default_kind(shape: &SectionShape) -> StructureKind {
    match shape {
        SectionShape::RcBeamRect { .. }
        | SectionShape::RcColumnRect { .. }
        | SectionShape::RcColumnCircle { .. }
        | SectionShape::RcWall { .. }
        | SectionShape::RcSlab { .. } => StructureKind::Rc,
        SectionShape::SteelH { .. }
        | SectionShape::SteelBox { .. }
        | SectionShape::SteelAngle { .. }
        | SectionShape::SteelChannel { .. }
        | SectionShape::SteelTee { .. }
        | SectionShape::SteelPipe { .. }
        | SectionShape::SteelFlatBar { .. }
        | SectionShape::SteelRoundBar { .. }
        | SectionShape::SteelLipChannel { .. }
        | SectionShape::SteelBuiltH { .. } => StructureKind::S,
    }
}

/// 材料の区分から構造種別を求める。
///
/// 鉄筋は材料としては鋼だが、これを割り当てた線材は S 造ではないため RC とする
/// （RC 断面の配筋は断面側にグレード名として持ち、線材の材料として鉄筋を
/// 割り当てるのは入力の誤り）。
pub fn material_structure_kind(category: MaterialCategory) -> StructureKind {
    match category {
        MaterialCategory::Steel => StructureKind::S,
        MaterialCategory::Concrete | MaterialCategory::Rebar => StructureKind::Rc,
    }
}

/// 断面と材料から構造種別を判定する（モジュール冒頭「判定の順序」）。
pub fn structure_kind_of(
    sec: Option<&Section>,
    category: Option<MaterialCategory>,
) -> StructureKind {
    let shape = sec.and_then(|s| s.shape.as_ref());
    match category {
        Some(category) => material_structure_kind(category),
        None => shape.map_or(StructureKind::Rc, shape_default_kind),
    }
}

/// 要素の構造種別を判定する。
pub fn member_structure_kind(model: &Model, elem: &ElementData) -> StructureKind {
    let sec = model.element_section(elem);
    let category = model.element_material(elem).map(|m| m.category);
    structure_kind_of(sec, category)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ids::{ElemId, MaterialId, SectionId};
    use crate::model::{ElementKind, EndCondition, ForceRegime, LocalAxis, Material};

    fn material(category: MaterialCategory) -> Material {
        Material {
            strength_factor: None,
            concrete_class: Default::default(),
            id: MaterialId(0),
            name: String::new(),
            category,
            young: 205_000.0,
            poisson: 0.3,
            density: 0.0,
            shear: None,
            fc: None,
            fy: None,
        }
    }

    fn section(shape: Option<SectionShape>) -> Section {
        Section {
            frame_use: None,
            id: SectionId(0),
            name: String::new(),
            area: 1.0e4,
            iy: 1.0e8,
            iz: 1.0e8,
            j: 1.0e7,
            depth: 400.0,
            width: 400.0,
            as_y: 4.0e3,
            as_z: 4.0e3,
            floor: None,
            panel_thickness: None,
            thickness: None,
            shape,
            material: None,
            rebar_material: None,
            shear_rebar_material: None,
            property_basis: Default::default(),
        }
    }

    fn model_with(shape: Option<SectionShape>, category: MaterialCategory) -> Model {
        let sec = Section {
            material: Some(crate::ids::MaterialId(0)),
            ..section(shape)
        };
        Model {
            sections: vec![sec],
            materials: vec![material(category)],
            elements: vec![ElementData {
                id: ElemId(0),
                kind: ElementKind::Beam,
                nodes: smallvec::smallvec![crate::ids::NodeId(0), crate::ids::NodeId(1)],
                section: Some(SectionId(0)),
                local_axis: LocalAxis {
                    ref_vector: [0.0, 1.0, 0.0],
                },
                end_cond: [EndCondition::Fixed, EndCondition::Fixed],
                force_regime: ForceRegime::default(),
                rigid_zone: Default::default(),
                end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
                plastic_zone: None,
                spring: None,
            }],
            ..Default::default()
        }
    }

    fn h_shape() -> SectionShape {
        SectionShape::SteelH {
            root_r: Some(0.0),
            height: 400.0,
            width: 200.0,
            web_thick: 8.0,
            flange_thick: 13.0,
        }
    }

    fn rect_shape() -> SectionShape {
        SectionShape::SteelBox {
            height: 400.0,
            width: 400.0,
            thick: 16.0,
            horizontal_thick: 16.0,
            corner_r: Some(0.0),
        }
    }

    fn rc_column_rebar() -> crate::section_shape::RcRectColumnRebar {
        crate::section_shape::RcRectColumnRebar {
            main_dia: crate::section_shape::RebarSize::DiameterMm(25.0),
            x: vec![4],
            y: vec![4],
            cover: 40.0,
            hoop: crate::section_shape::RectColumnHoop {
                dia: crate::section_shape::RebarSize::DiameterMm(10.0),
                pitch: 100.0,
                legs_x: 2,
                legs_y: 2,
            },
        }
    }

    /// 断面形状ではなく材料の区分で判定する。
    /// H 形のコンクリート部材・矩形断面の鋼部材のいずれも正しく分類できる。
    #[test]
    fn test_material_decides_kind_not_shape() {
        let m = model_with(Some(h_shape()), MaterialCategory::Concrete);
        assert_eq!(
            member_structure_kind(&m, &m.elements[0]),
            StructureKind::Rc,
            "H 形でも材料がコンクリートなら RC"
        );

        let m = model_with(Some(rect_shape()), MaterialCategory::Steel);
        assert_eq!(
            member_structure_kind(&m, &m.elements[0]),
            StructureKind::S,
            "矩形でも材料が鋼材なら S"
        );
    }

    /// 断面形状を持たない断面（カタログ数値の直入力）でも材料で判定できる。
    #[test]
    fn test_shapeless_section_uses_material() {
        let m = model_with(None, MaterialCategory::Steel);
        assert_eq!(member_structure_kind(&m, &m.elements[0]), StructureKind::S);

        let m = model_with(None, MaterialCategory::Concrete);
        assert_eq!(member_structure_kind(&m, &m.elements[0]), StructureKind::Rc);
    }

    /// 鉄筋は材料としては鋼だが、割り当てた線材は S 造ではない。
    #[test]
    fn test_rebar_is_not_steel_structure() {
        let m = model_with(Some(h_shape()), MaterialCategory::Rebar);
        assert_eq!(member_structure_kind(&m, &m.elements[0]), StructureKind::Rc);
    }

    /// 材料が未割当の部材は断面形状の系統で補う。
    /// 材料を付け忘れた鋼部材に RC の剛域が入らないようにするための既定。
    #[test]
    fn test_missing_material_falls_back_to_shape() {
        let mut m = model_with(Some(h_shape()), MaterialCategory::Steel);
        m.sections[0].material = None;
        assert_eq!(member_structure_kind(&m, &m.elements[0]), StructureKind::S);

        let rc = SectionShape::RcColumnRect {
            b: 700.0,
            d: 700.0,
            rebar: rc_column_rebar(),
        };
        let mut m = model_with(Some(rc), MaterialCategory::Steel);
        m.sections[0].material = None;
        assert_eq!(member_structure_kind(&m, &m.elements[0]), StructureKind::Rc);
    }

    /// 断面形状も材料もない部材は RC とする。
    #[test]
    fn test_no_section_no_material_is_rc() {
        let mut m = model_with(None, MaterialCategory::Steel);
        m.sections[0].material = None;
        m.elements[0].section = None;
        assert_eq!(member_structure_kind(&m, &m.elements[0]), StructureKind::Rc);
    }
}
