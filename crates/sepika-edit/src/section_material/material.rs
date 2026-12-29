//! 材料の編集コマンド（追加・削除・プロパティ編集）。

use super::*;
use sepika_core::model::{ApprovedRebarStrengths, Material, MaterialCategory};

/// 材料追加。末尾に `MaterialId(len)` で追加する（ID＝配列インデックスの不変条件を維持）。
/// 逆操作は材料削除。
pub struct AddMaterial {
    pub name: String,
    /// 材料の区分。部材が S 造か RC 造かはこの値で決まる
    /// （`sepika_core::structure_kind`）。
    pub category: MaterialCategory,
    pub young: f64,
    pub poisson: f64,
    pub density: f64,
    pub fc: Option<f64>,
    pub fy: Option<f64>,
    pub strength_factor: Option<f64>,
    pub concrete_class: sepika_core::units::ConcreteClass,
}

impl EditCommand for AddMaterial {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        for (field, value) in [
            ("E", Some(self.young)),
            ("ν", Some(self.poisson)),
            ("ρ", Some(self.density)),
            ("Fc", self.fc),
            ("Fy", self.fy),
            ("割増", self.strength_factor),
        ] {
            if value.is_some_and(|v| !v.is_finite()) {
                return Box::new(crate::RejectedEdit(format!("材料追加 {field}: 非有限")));
            }
        }
        let new_id = MaterialId(model.materials.len() as u32);
        model.materials.push(sepika_core::model::Material {
            approved_rebar: Default::default(),
            strength_factor: self.strength_factor,
            concrete_class: self.concrete_class,
            id: new_id,
            name: self.name.clone(),
            category: self.category,
            young: self.young,
            poisson: self.poisson,
            density: self.density,
            shear: None,
            fc: self.fc,
            fy: self.fy,
        });
        Box::new(DeleteMaterial { id: new_id })
    }

    fn label(&self) -> &str {
        "材料追加"
    }
}

id_indexed_delete_insert!(
    /// 材料削除。部材から参照中の材料は Noop。逆操作は [`InsertMaterial`]。
    /// ID＝配列インデックスの不変条件を保つため、後続の材料 ID と部材からの参照を繰り上げる。
    DeleteMaterial,
    /// 指定インデックスへ材料を再挿入する（[`DeleteMaterial`] の逆操作専用）。
    InsertMaterial,
    id = MaterialId,
    entity = sepika_core::model::Material,
    vec = materials,
    shift = shift_material_ids,
    guard = material_in_use,
    remap = (MaterialRemoved, MaterialInserted),
    del_label = "材料削除",
    ins_label = "材料削除の取り消し",
);

/// モデル内の全ての `MaterialId` 参照（材料自身の ID を含む）に `f` を適用する。
/// 走査は core 側（[`Model::visit_material_ids`]）が単一情報源として持つ
/// （新フィールド追加時の追随漏れを防ぐ）。
fn shift_material_ids(model: &mut Model, f: impl FnMut(&mut MaterialId)) {
    model.visit_material_ids(f);
}

/// 指定材料を参照している断面が存在するか（削除ガード用）。
fn material_in_use(model: &Model, id: MaterialId) -> bool {
    model.material_plan.rules.iter().any(|r| r.material == id)
        || model
            .sections
            .iter()
            .any(|s| [s.material, s.rebar_material, s.shear_rebar_material].contains(&Some(id)))
}

/// 編集対象の材料プロパティ。
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum MaterialField {
    Young,
    Poisson,
    Density,
    Fc,
    Fy,
    StrengthFactor,
    LongTermF,
    ShortTermF,
}

/// 材料プロパティ変更。指定書の基準強度 [N/mm²] は対象の鉄筋に限り、正の有限値または未指定。
pub struct SetMaterialField {
    pub id: MaterialId,
    pub field: MaterialField,
    pub value: Option<f64>,
}

impl EditCommand for SetMaterialField {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let idx = self.id.index();
        let reject = |reason| {
            Box::new(crate::RejectedEdit(format!(
                "材料 {} {:?}: {reason}",
                self.id.0, self.field
            ))) as Box<dyn EditCommand>
        };
        if idx >= model.materials.len() || model.materials[idx].id != self.id {
            return reject("参照不明");
        }
        if self.field == MaterialField::Young && model.materials[idx].is_standard_concrete() {
            return reject("編集不可");
        }
        if self.value.is_some_and(|v| !v.is_finite()) {
            return reject("非有限");
        }
        if matches!(
            self.field,
            MaterialField::LongTermF | MaterialField::ShortTermF
        ) {
            if !model.materials[idx].supports_approved_rebar_input() {
                return reject("指定書の基準強度を入力できない材種です");
            }
            if self.value.is_some_and(|v| v <= 0.0) {
                return reject("指定書の基準強度には正の値を入力してください");
            }
        }
        if self.value.is_none()
            && matches!(
                self.field,
                MaterialField::Young | MaterialField::Poisson | MaterialField::Density
            )
        {
            return reject("必須空欄");
        }
        let old = replace_material_field(&mut model.materials[idx], self.field, self.value);
        if old.map(f64::to_bits) == self.value.map(f64::to_bits) {
            return Box::new(Noop);
        }
        Box::new(RestoreMaterialField {
            id: self.id,
            field: self.field,
            value: old,
        })
    }

    fn label(&self) -> &str {
        "材料プロパティ変更"
    }
}

/// Undo/Redo専用。入力検査を再適用せず、読み込んだ元値のbitも復元する。
struct RestoreMaterialField {
    id: MaterialId,
    field: MaterialField,
    value: Option<f64>,
}
impl EditCommand for RestoreMaterialField {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let Some(mat) = model
            .materials
            .get_mut(self.id.index())
            .filter(|m| m.id == self.id)
        else {
            return Box::new(Noop);
        };
        let old = replace_material_field(mat, self.field, self.value);
        Box::new(Self {
            id: self.id,
            field: self.field,
            value: old,
        })
    }
    fn label(&self) -> &str {
        "材料プロパティ変更"
    }
}

fn replace_material_field(
    mat: &mut sepika_core::model::Material,
    field: MaterialField,
    value: Option<f64>,
) -> Option<f64> {
    match field {
        MaterialField::Young => {
            let replacement = value.unwrap_or(mat.young);
            Some(std::mem::replace(&mut mat.young, replacement))
        }
        MaterialField::Poisson => {
            let replacement = value.unwrap_or(mat.poisson);
            Some(std::mem::replace(&mut mat.poisson, replacement))
        }
        MaterialField::Density => {
            let replacement = value.unwrap_or(mat.density);
            Some(std::mem::replace(&mut mat.density, replacement))
        }
        MaterialField::Fc => std::mem::replace(&mut mat.fc, value),
        MaterialField::Fy => std::mem::replace(&mut mat.fy, value),
        MaterialField::StrengthFactor => std::mem::replace(&mut mat.strength_factor, value),
        MaterialField::LongTermF => {
            std::mem::replace(&mut mat.approved_rebar.long_term_n_mm2, value)
        }
        MaterialField::ShortTermF => {
            std::mem::replace(&mut mat.approved_rebar.short_term_n_mm2, value)
        }
    }
}

/// 材料名変更。
pub struct SetMaterialName {
    pub id: MaterialId,
    pub name: String,
}

impl EditCommand for SetMaterialName {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let idx = self.id.index();
        if idx >= model.materials.len() || model.materials[idx].id != self.id {
            return Box::new(Noop);
        }
        let mat = &mut model.materials[idx];
        if self.name == mat.name {
            return Box::new(Noop);
        }
        let old = RestoreMaterialIdentity::take(mat, self.label());
        mat.name.clone_from(&self.name);
        old
    }

    fn label(&self) -> &str {
        "材料名変更"
    }
}

/// 材料の区分変更（鋼材・鉄筋・コンクリート）。
///
/// 区分は部材の構造種別を決めるため、変更すると剛域長・仕口パネルの対象・
/// 断面検定の式がまとめて変わる。
pub struct SetMaterialCategory {
    pub id: MaterialId,
    pub category: MaterialCategory,
}

impl EditCommand for SetMaterialCategory {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let idx = self.id.index();
        if idx >= model.materials.len() || model.materials[idx].id != self.id {
            return Box::new(Noop);
        }
        if model
            .material_plan
            .rules
            .iter()
            .any(|r| r.material == self.id && r.scope.category != self.category)
        {
            return Box::new(RejectedEdit(
                "標準で使用中の材料区分は変更できません".into(),
            ));
        }
        let mat = &mut model.materials[idx];
        if self.category == mat.category {
            return Box::new(Noop);
        }
        let old = RestoreMaterialIdentity::take(mat, self.label());
        mat.category = self.category;
        old
    }

    fn label(&self) -> &str {
        "材料区分変更"
    }
}

struct RestoreMaterialIdentity {
    id: MaterialId,
    name: String,
    category: MaterialCategory,
    approved_rebar: ApprovedRebarStrengths,
    label: String,
}

impl RestoreMaterialIdentity {
    fn take(mat: &mut Material, label: &str) -> Box<Self> {
        Box::new(Self {
            id: mat.id,
            name: mat.name.clone(),
            category: mat.category,
            approved_rebar: std::mem::take(&mut mat.approved_rebar),
            label: label.into(),
        })
    }
}

impl EditCommand for RestoreMaterialIdentity {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let Some(mat) = model
            .materials
            .get_mut(self.id.index())
            .filter(|m| m.id == self.id)
        else {
            return Box::new(Noop);
        };
        let old = Self::take(mat, self.label());
        mat.name.clone_from(&self.name);
        mat.category = self.category;
        mat.approved_rebar = self.approved_rebar;
        old
    }

    fn label(&self) -> &str {
        &self.label
    }
}
