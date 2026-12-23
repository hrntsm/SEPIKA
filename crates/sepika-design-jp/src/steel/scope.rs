use sepika_core::{
    material_grade::{
        certified_steel_thickness_issue, resolve_steel_section_f, steel_grade_base,
        steel_product_shape_issue, steel_product_thicknesses,
    },
    model::{Material, MaterialCategory, Section},
};
/// 材種・製品の適用範囲外を示す。材料割当や板厚そのものの不正は個別の入力検証で扱う。
pub fn steel_design_scope_issue(sec: &Section, mat: &Material) -> Option<String> {
    if mat.category != MaterialCategory::Steel {
        return None;
    }
    let Some(grade) = steel_grade_base(&mat.name) else {
        return Some(format!(
            "鋼材「{}」は基準強度 F の対応リストにありません",
            mat.name.trim()
        ));
    };
    steel_product_shape_issue(&mat.name, sec.shape.as_ref()).or_else(|| {
        steel_product_thicknesses(sec)
            .into_iter()
            .flatten()
            .filter(|t| t.is_finite() && *t > 0.0)
            .find_map(|t| certified_steel_thickness_issue(&mat.name, grade, t))
    })
}

/// 保有水平耐力の判定に必要な鋼部材の材料強度を確認できない場合に、対象と理由を返す。
pub fn steel_holding_material_issue(model: &sepika_core::model::Model) -> Option<String> {
    use sepika_core::model::ElementKind;
    use sepika_core::structure_kind::{member_structure_kind, StructureKind};

    model.elements.iter().find_map(|elem| {
        if !matches!(elem.kind, ElementKind::Beam | ElementKind::Brace)
            || member_structure_kind(model, elem) != StructureKind::S
        {
            return None;
        }
        let strength = model.element_section(elem).ok_or_else(|| "断面が未割当です".to_owned())
            .and_then(|section| resolve_steel_section_f(section, model.element_material(elem)));
        strength.err().map(|reason| format!(
            "部材 ID {} の鋼材強度: {reason}。この増分解析を保有水平耐力・保証設計に採用できません", elem.id.0
        ))
    })
}
