use super::*;
use sepika_core::model::{Material, MaterialPlan, Section};

pub struct SetMaterialPlan(pub MaterialPlan);

impl SetMaterialPlan {
    fn changes(&self, m: &Model) -> Result<Vec<Section>, String> {
        self.0.validate_refs(m)?;
        let mut updates = std::collections::BTreeMap::new();
        for &link in &self.0.links {
            let original = &m.sections[link.section.index()];
            let id = self.0.resolve(original, link)?;
            if link.role.assigned(original) != Some(id) {
                let sec = updates
                    .entry(link.section.index())
                    .or_insert_with(|| original.clone());
                *link.role.slot(sec) = Some(id);
            }
        }
        for sec in updates.values() {
            validate_material_change(m, sec)?;
        }
        Ok(updates.into_values().collect())
    }
}

pub(crate) fn validate_material_change(m: &Model, sec: &Section) -> Result<(), String> {
    if let Some(shape) = &sec.shape {
        let material = |id: MaterialId| m.materials.get(id.index());
        shape.validate_rebar_size_materials(
            sec.rebar_material.and_then(material),
            sec.shear_rebar_material.and_then(material),
        )?;
        if m.wall_plates.iter().any(|p| p.section == Some(sec.id))
            && m.validate_wall_reinforcement(&m.sections[sec.id.index()])
                .is_ok()
        {
            m.validate_wall_reinforcement(sec)?;
        }
    }
    Ok(())
}

impl EditCommand for SetMaterialPlan {
    fn label(&self) -> &str {
        "材料標準と断面の参照"
    }
    fn apply(&self, m: &mut Model) -> Box<dyn EditCommand> {
        let sections = match self.changes(m) {
            Ok(changes) => changes,
            Err(e) => return Box::new(RejectedEdit(e)),
        };
        if self.0 == m.material_plan && sections.is_empty() {
            return Box::new(Noop);
        }
        let undo = swap_plan(m, self.0.clone(), sections);
        if let Err(reason) = m
            .validate_member_end_section_refs()
            .map_err(|e| e.to_string())
            .and_then(|_| m.validate_wall_primary_materials())
        {
            undo.apply(m);
            return Box::new(RejectedEdit(reason));
        }
        undo
    }
}

struct RestoreMaterials(MaterialPlan, Vec<Section>);
pub(super) fn swap_plan(
    m: &mut Model,
    plan: MaterialPlan,
    mut sections: Vec<Section>,
) -> Box<dyn EditCommand> {
    for sec in &mut sections {
        std::mem::swap(&mut m.sections[sec.id.index()], sec);
    }
    Box::new(RestoreMaterials(
        std::mem::replace(&mut m.material_plan, plan),
        sections,
    ))
}
impl EditCommand for RestoreMaterials {
    fn label(&self) -> &str {
        "材料標準の復元"
    }
    fn apply(&self, m: &mut Model) -> Box<dyn EditCommand> {
        swap_plan(m, self.0.clone(), self.1.clone())
    }
}

/// 表入力では材料の追加・種別変更と標準材料の上書きを認めない。
pub fn validate_table_material_changes(before: &Model, after: &Model) -> Result<(), String> {
    if before.materials.len() != after.materials.len() {
        return Err("材料の追加・削除は材料管理から行ってください".into());
    }
    let presets = std::cell::LazyCell::new(sepika_core::material_grade::material_presets);
    for (old, new) in before
        .materials
        .iter()
        .zip(&after.materials)
        .filter(|(a, b)| a != b)
    {
        if old.id != new.id || old.category != new.category {
            return Err("材料番号と種別を確認してください".into());
        }
        if presets.iter().any(|p| p.name == old.name) {
            return Err("SEPIKA 標準の材料は変更できません".into());
        }
        if presets.iter().any(|p| p.name == new.name) {
            return Err("標準材料の名前は使用できません".into());
        }
        validate_material_input(new, after, Some(new.id))?;
    }
    Ok(())
}

/// ユーザー標準を含む材料定義を物件に複製する。既存の同名材料は置き換えない。
pub struct ImportMaterial(pub Material);
impl ImportMaterial {
    pub fn validate(&self, m: &Model) -> Result<(), String> {
        validate_material_input(&self.0, m, None)
    }
}
fn validate_material_input(
    v: &Material,
    m: &Model,
    except: Option<MaterialId>,
) -> Result<(), String> {
    if v.name.trim().is_empty()
        || v.name.trim() != v.name
        || m.materials
            .iter()
            .any(|a| Some(a.id) != except && a.name == v.name)
    {
        return Err("材料名が空欄・前後に空白あり・登録済みのいずれかです".into());
    }
    if !v.young.is_finite()
        || v.young <= 0.
        || !(-1.0..0.5).contains(&v.poisson)
        || v.poisson == -1.
        || !v.density.is_finite()
        || v.density < 0.
        || (!v.supports_approved_rebar_input() && !v.approved_rebar.is_empty())
        || [
            v.fc,
            v.fy,
            v.shear,
            v.strength_factor,
            v.approved_rebar.long_term_n_mm2,
            v.approved_rebar.short_term_n_mm2,
        ]
        .into_iter()
        .flatten()
        .any(|x| !x.is_finite() || x <= 0.)
    {
        return Err("材料の弾性定数・密度・強度・割増係数を確認してください".into());
    }
    v.validate_design_self_weight("材料登録", "物件材料")
}
impl EditCommand for ImportMaterial {
    fn label(&self) -> &str {
        "物件に材料を登録"
    }
    fn apply(&self, m: &mut Model) -> Box<dyn EditCommand> {
        if let Err(reason) = self.validate(m) {
            return Box::new(RejectedEdit(reason));
        }
        let id = MaterialId(m.materials.len() as u32);
        m.materials.push(Material {
            id,
            ..self.0.clone()
        });
        Box::new(DeleteMaterial { id })
    }
}
