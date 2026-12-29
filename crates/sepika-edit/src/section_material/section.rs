//! 断面の編集コマンド（追加・削除・複製・形状/プロパティ編集）。

use super::*;
use sepika_core::ids::*;
use sepika_core::model::{PropertyBasis, Section};
use sepika_core::section_shape::SectionShape;

fn validate_shape_input(shape: &SectionShape) -> Result<(), String> {
    shape.validate_wall_bars()?;
    shape.validate_corner_radius_input()?;
    shape.validate_rebar().map_err(|e| e.to_string())
}

fn refresh_section_materials(model: &Model, candidate: &mut Section) -> Result<(), String> {
    model.material_plan.refresh(candidate)?;
    super::plan::validate_material_change(model, candidate)?;
    model.validate_section_update(candidate)
}

fn register_section(model: &mut Model, mut section: Section) -> Box<dyn EditCommand> {
    if let Err(reason) = sepika_core::model::validate_section_geometry(&section)
        .and_then(|_| section.registered_use())
    {
        return Box::new(RejectedEdit(reason));
    }
    if sepika_core::model::section_key_taken(&model.sections, section.key(), None) {
        return Box::new(Noop);
    }
    let id = SectionId(model.sections.len() as u32);
    section.id = id;
    model.sections.push(section);
    Box::new(DeleteSection { id })
}

/// 断面プロパティ変更（名称・A・Iy・Iz・J 等）。
pub struct SetSectionField {
    pub id: SectionId,
    pub field: SectionField,
    pub value: f64,
}

/// 編集対象の断面プロパティ。
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SectionField {
    Area,
    Iy,
    Iz,
    J,
    Depth,
    Width,
    AsY,
    AsZ,
    /// 仕口パネルの板厚 `[mm]`（ダイアフラム補強・ダブラープレートによる増厚の
    /// 明示指定）。0 以下は未入力として扱い、柱の断面形状から算定する。
    PanelThickness,
}

impl SectionField {
    /// 方向別に編集できる鋼断面の初期剛性用 As [mm²] と算定元。AsY は局所 Qz、AsZ は局所 Qy。
    pub fn steel_shear_area_mm2(self, section: &Section) -> Option<(f64, PropertyBasis)> {
        if !section.shape.as_ref()?.supports_steel_shear_area_input() {
            return None;
        }
        match self {
            Self::AsY => Some((section.as_y, section.property_basis.as_y)),
            Self::AsZ => Some((section.as_z, section.property_basis.as_z)),
            _ => None,
        }
    }
}

/// 鋼断面の初期剛性用 As を指定した方向だけ現在の寸法から再算定する。
pub struct ResetSectionShearArea {
    pub id: SectionId,
    pub field: SectionField,
}

impl EditCommand for ResetSectionShearArea {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let Some(section) = model
            .sections
            .get(self.id.index())
            .filter(|s| s.id == self.id)
        else {
            return Box::new(Noop);
        };
        let Some((as_y, as_z)) = section
            .shape
            .as_ref()
            .and_then(SectionShape::steel_shear_areas_mm2)
        else {
            return Box::new(RejectedEdit(
                "この断面のせん断有効断面積は自動に戻せません".into(),
            ));
        };
        let value = match self.field {
            SectionField::AsY => as_y,
            SectionField::AsZ => as_z,
            _ => return Box::new(Noop),
        };
        SetSectionField {
            id: self.id,
            field: self.field,
            value,
        }
        .apply_with_basis(model, PropertyBasis::Shape)
    }

    fn label(&self) -> &str {
        "せん断有効断面積を自動に戻す"
    }
}

impl EditCommand for SetSectionField {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        self.apply_with_basis(model, PropertyBasis::Supplied)
    }

    fn label(&self) -> &str {
        "断面プロパティ変更"
    }
}

impl SetSectionField {
    fn apply_with_basis(&self, model: &mut Model, source: PropertyBasis) -> Box<dyn EditCommand> {
        let idx = self.id.index();
        if idx >= model.sections.len() || model.sections[idx].id != self.id {
            return Box::new(Noop);
        }
        let sec = &mut model.sections[idx];
        if let Some(current) = self.field.steel_shear_area_mm2(sec) {
            if !self.value.is_finite() || self.value <= 0.0 {
                return Box::new(RejectedEdit(
                    "せん断有効断面積は正の有限値 [mm²] が必要です".into(),
                ));
            }
            if current == (self.value, source) {
                return Box::new(Noop);
            }
        }
        let old = sec.clone();
        match self.field {
            SectionField::Area => sec.area = self.value,
            SectionField::Iy => sec.iy = self.value,
            SectionField::Iz => sec.iz = self.value,
            SectionField::J => sec.j = self.value,
            SectionField::Depth => sec.depth = self.value,
            SectionField::Width => sec.width = self.value,
            SectionField::AsY => sec.as_y = self.value,
            SectionField::AsZ => sec.as_z = self.value,
            SectionField::PanelThickness => {
                sec.panel_thickness = (self.value > 0.0).then_some(self.value);
            }
        }
        let basis = &mut sec.property_basis;
        match self.field {
            SectionField::Area => basis.area = PropertyBasis::Supplied,
            SectionField::Iy => basis.iy = PropertyBasis::Supplied,
            SectionField::Iz => basis.iz = PropertyBasis::Supplied,
            SectionField::J => basis.j = PropertyBasis::Supplied,
            SectionField::Depth => basis.depth = PropertyBasis::Supplied,
            SectionField::Width => basis.width = PropertyBasis::Supplied,
            SectionField::AsY => basis.as_y = source,
            SectionField::AsZ => basis.as_z = source,
            SectionField::PanelThickness => {}
        }
        if matches!(self.field, SectionField::Width | SectionField::Depth) {
            if let Err(reason) = model.validate_section_update(&model.sections[idx]) {
                model.sections[idx] = old;
                return Box::new(RejectedEdit(reason));
            }
        }
        Box::new(RestoreSection { old })
    }
}

/// 断面の符号と階の変更。
///
/// 断面の同一性キーは符号＋階なので、既存の断面と同じ組合せになる変更は
/// [`Noop`] として拒否する（モデル側の不変条件を GUI 以外の呼び出し元に対しても守る）。
/// 呼び出し側は事前に [`sepika_core::model::section_key_taken`] で判定し、
/// 利用者へ理由を示したうえでコマンドを発行しないことが望ましい。
pub struct SetSectionName {
    pub id: SectionId,
    pub name: String,
    pub floor: Option<String>,
}

impl EditCommand for SetSectionName {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let idx = self.id.index();
        if idx >= model.sections.len() || model.sections[idx].id != self.id {
            return Box::new(Noop);
        }
        if sepika_core::model::section_key_taken(
            &model.sections,
            (self.name.as_str(), self.floor.as_deref()),
            Some(idx),
        ) {
            return Box::new(Noop);
        }
        let mut candidate = model.sections[idx].clone();
        candidate.name = self.name.clone();
        candidate.floor = self.floor.clone();
        if let Err(e) = refresh_section_materials(model, &mut candidate) {
            return Box::new(RejectedEdit(e));
        }
        let old = std::mem::replace(&mut model.sections[idx], candidate);
        Box::new(RestoreSection { old })
    }

    fn label(&self) -> &str {
        "断面符号・階変更"
    }
}

/// 断面形状を新規追加（UI-3 の新規断面作成）。
///
/// 符号＋階が既存の断面と衝突する追加は [`Noop`] として拒否する。
pub struct AddSectionShape {
    pub shape: sepika_core::section_shape::SectionShape,
    pub new_id: SectionId,
    pub name: String,
    pub floor: Option<String>,
    pub frame_use: Option<sepika_core::model::FrameSectionUse>,
}

impl EditCommand for AddSectionShape {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        if self.new_id.index() != model.sections.len() {
            return Box::new(crate::RejectedEdit(format!(
                "SectionId({}): 新規断面の ID が末尾と一致しません",
                self.new_id.0
            )));
        }
        if let Err(reason) = validate_shape_input(&self.shape) {
            return Box::new(crate::RejectedEdit(reason));
        }
        let mut candidate = match if self.shape.has_unequal_box_thickness() {
            self.shape.input_section(self.new_id, self.name.clone())
        } else {
            self.shape.try_to_section(self.new_id, self.name.clone())
        } {
            Ok(candidate) => candidate,
            Err(reason) => return Box::new(crate::RejectedEdit(reason)),
        };
        candidate.frame_use = self.frame_use;
        candidate.floor = self.floor.clone();
        register_section(model, candidate)
    }

    fn label(&self) -> &str {
        "断面形状追加"
    }
}

/// 断面形状を変更し、符号・階・材料割当を維持する。
/// RC梁柱で配筋以外の形状と用途が同じなら、断面性能・算定元・仕口パネル板厚も維持する。
pub struct EditSectionShape {
    pub section: SectionId,
    pub new_shape: sepika_core::section_shape::SectionShape,
    pub frame_use: Option<sepika_core::model::FrameSectionUse>,
}

/// フィレット半径・角Rを変更する。直接入力・カタログ性能と材料・用途は維持する。
pub struct SetSectionSurfaceRadius {
    pub section: SectionId,
    pub radius_mm: Option<f64>,
}

impl EditCommand for SetSectionSurfaceRadius {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let Some(section) = model.sections.get_mut(self.section.index()) else {
            return Box::new(Noop);
        };
        if section.id != self.section {
            return Box::new(Noop);
        }
        if self.radius_mm.is_none()
            && matches!(
                section.shape,
                Some(sepika_core::section_shape::SectionShape::SteelBox { .. })
            )
        {
            return Box::new(crate::RejectedEdit(
                "角形断面の角部外半径（角R）が未設定です。溶接組立BOXの直角は0を明示してください"
                    .into(),
            ));
        }
        let old = section.clone();
        let Ok(updated) = section.with_surface_radius(self.radius_mm) else {
            return Box::new(Noop);
        };
        *section = updated;
        Box::new(RestoreSection { old })
    }

    fn label(&self) -> &str {
        "フィレット半径・角R変更"
    }
}

impl EditCommand for EditSectionShape {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        if let Err(reason) = validate_shape_input(&self.new_shape) {
            return Box::new(crate::RejectedEdit(reason));
        }
        let idx = self.section.index();
        if idx >= model.sections.len() || model.sections[idx].id != self.section {
            return Box::new(Noop);
        }
        let mut candidate = sepika_core::model::Section {
            shape: Some(self.new_shape.clone()),
            frame_use: self.frame_use,
            ..model.sections[idx].clone()
        };
        if let Err(reason) = sepika_core::model::validate_section_geometry(&candidate)
            .and_then(|_| refresh_section_materials(model, &mut candidate))
        {
            return Box::new(crate::RejectedEdit(reason));
        }
        let old = model.sections[idx].clone();
        if matches!(self.new_shape, SectionShape::SteelRoundBar { .. })
            && old.shape.as_ref() == Some(&self.new_shape)
        {
            model.sections[idx] = candidate;
            return Box::new(RestoreSection { old });
        }
        let without_radius = |shape: &sepika_core::section_shape::SectionShape| {
            let mut dimensions = shape.clone();
            let radius = match &mut dimensions {
                sepika_core::section_shape::SectionShape::SteelH { root_r, .. } => root_r.take(),
                sepika_core::section_shape::SectionShape::SteelBox { corner_r, .. } => {
                    corner_r.take()
                }
                _ => return None,
            };
            Some((dimensions, radius))
        };
        let radius_only = old
            .shape
            .as_ref()
            .and_then(without_radius)
            .zip(without_radius(&self.new_shape))
            .filter(|(old, new)| old.0 == new.0)
            .map(|(_, new)| new.1);
        if let Some(radius) = radius_only {
            let Ok(mut updated) = old.with_surface_radius(radius) else {
                return Box::new(Noop);
            };
            updated.frame_use = self.frame_use;
            updated.material = candidate.material;
            updated.rebar_material = candidate.rebar_material;
            updated.shear_rebar_material = candidate.shear_rebar_material;
            model.sections[idx] = updated;
            return Box::new(RestoreSection { old });
        }
        let mut new_sec = match if self.new_shape.has_unequal_box_thickness() {
            self.new_shape.input_section(self.section, old.name.clone())
        } else {
            self.new_shape
                .try_to_section(self.section, old.name.clone())
        } {
            Ok(section) => section,
            Err(reason) => return Box::new(crate::RejectedEdit(reason)),
        };
        new_sec.floor = old.floor.clone();
        new_sec.frame_use = self.frame_use;
        new_sec.material = candidate.material;
        new_sec.rebar_material = candidate.rebar_material;
        new_sec.shear_rebar_material = candidate.shear_rebar_material;
        model.sections[idx] = if old.frame_use == self.frame_use
            && old
                .shape
                .as_ref()
                .is_some_and(|shape| same_geometry_ignoring_rebar(shape, &self.new_shape))
        {
            candidate
        } else {
            new_sec
        };
        Box::new(RestoreSection { old })
    }

    fn label(&self) -> &str {
        "断面形状変更"
    }
}

fn same_geometry_ignoring_rebar(
    old: &sepika_core::section_shape::SectionShape,
    new: &sepika_core::section_shape::SectionShape,
) -> bool {
    use sepika_core::section_shape::SectionShape::*;

    if std::mem::discriminant(old) != std::mem::discriminant(new) {
        return false;
    }
    let dimensions = |shape: &sepika_core::section_shape::SectionShape| match *shape {
        RcBeamRect { b, d, rebar: _ } | RcColumnRect { b, d, rebar: _ } => Some((b, d)),
        RcColumnCircle { d, rebar: _ } => Some((d, d)),
        _ => None,
    };
    dimensions(old).is_some_and(|old_dimensions| dimensions(new) == Some(old_dimensions))
}

/// 断面データを指定した Section で復元する（EditSectionShape の逆操作）。
pub struct RestoreSection {
    pub old: sepika_core::model::Section,
}

impl EditCommand for RestoreSection {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let idx = self.old.id.index();
        if idx >= model.sections.len() || model.sections[idx].id != self.old.id {
            return Box::new(Noop);
        }
        if let Err(reason) = model.validate_section_update(&self.old) {
            return Box::new(crate::RejectedEdit(reason));
        }
        let replaced = std::mem::replace(&mut model.sections[idx], self.old.clone());
        Box::new(RestoreSection { old: replaced })
    }

    fn label(&self) -> &str {
        "断面復元"
    }
}

/// カタログから選んだ断面（数値直入力）を末尾へ追加する。
///
/// 断面性能はカタログの表値をそのまま用いるため形状からは作れず、
/// [`AddSectionShape`] とは別の経路になる。符号＋階が既存の断面と衝突する追加は
/// [`Noop`] として拒否する。
pub struct AddCatalogSection {
    pub section: sepika_core::model::Section,
}

impl EditCommand for AddCatalogSection {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        if let Some(shape) = &self.section.shape {
            if let Err(reason) = validate_shape_input(shape) {
                return Box::new(crate::RejectedEdit(reason));
            }
        }
        register_section(model, self.section.clone())
    }

    fn label(&self) -> &str {
        "カタログ断面追加"
    }
}

/// 鋼材カタログの表値で更新する。符号・階・用途と材料指定を維持する。
pub struct EditCatalogSection {
    pub section: sepika_core::model::Section,
}
impl EditCommand for EditCatalogSection {
    fn label(&self) -> &str {
        "規格寸法の変更"
    }
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let mut next = self.section.clone();
        let Some(old) = model.section(next.id) else {
            return Box::new(RejectedEdit("更新する断面がありません".into()));
        };
        if !old.shape.as_ref().is_some_and(|s| s.is_steel())
            || !next.shape.as_ref().is_some_and(|s| s.is_steel())
            || next.property_basis != Default::default()
        {
            return Box::new(RejectedEdit(
                "鋼材カタログの表値と変更対象を確認してください".into(),
            ));
        }
        if let Some(shape) = &next.shape {
            if let Err(reason) = validate_shape_input(shape) {
                return Box::new(RejectedEdit(reason));
            }
        }
        next.name.clone_from(&old.name);
        next.floor.clone_from(&old.floor);
        next.frame_use = old.frame_use;
        next.material = old.material;
        next.rebar_material = old.rebar_material;
        next.shear_rebar_material = old.shear_rebar_material;
        if next.shape == old.shape {
            next.panel_thickness = old.panel_thickness;
        }
        if let Err(reason) = sepika_core::model::validate_section_geometry(&next)
            .and_then(|_| refresh_section_materials(model, &mut next))
        {
            return Box::new(RejectedEdit(reason));
        }
        if *old == next {
            return Box::new(Noop);
        }
        let i = next.id.index();
        Box::new(RestoreSection {
            old: std::mem::replace(&mut model.sections[i], next),
        })
    }
}

/// 複製断面の符号を、符号＋階が既存の断面と衝突しないように決める。
/// `C1(複製)` を起点に、埋まっていれば `C1(複製2)`・`C1(複製3)`… と後ろへ送る。
fn unique_duplicate_name(
    sections: &[sepika_core::model::Section],
    base: &str,
    floor: Option<&str>,
) -> String {
    let first = format!("{base}(複製)");
    if !sepika_core::model::section_key_taken(sections, (first.as_str(), floor), None) {
        return first;
    }
    let mut n = 2u32;
    loop {
        let candidate = format!("{base}(複製{n})");
        if !sepika_core::model::section_key_taken(sections, (candidate.as_str(), floor), None) {
            return candidate;
        }
        n += 1;
    }
}

/// 部材が参照する断面を複製し、部材に新断面を割り当てる。
pub struct DuplicateSectionForMember {
    pub member: ElemId,
}

impl EditCommand for DuplicateSectionForMember {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let elem_idx = self.member.index();
        let Some(elem) = model.elements.get(elem_idx).filter(|e| e.id == self.member) else {
            return Box::new(Noop);
        };
        let Some(sid) = elem.section else {
            return Box::new(Noop);
        };
        let Some(orig) = model.sections.get(sid.index()).filter(|s| s.id == sid) else {
            return Box::new(Noop);
        };
        if orig.validate_element_use(elem.kind).is_err() {
            return Box::new(Noop);
        }
        let new_id = SectionId(model.sections.len() as u32);
        let mut new_sec = orig.clone();
        new_sec.id = new_id;
        new_sec.name = unique_duplicate_name(&model.sections, &orig.name, orig.floor.as_deref());
        model.material_plan.copy_links(sid, new_id);
        model.sections.push(new_sec);
        model.elements[elem_idx].section = Some(new_id);
        with_id_changes(
            Box::new(RestoreElementSectionAndDeleteSection {
                elem: self.member,
                old_section: Some(sid),
                new_section: new_id,
            }),
            vec![IdChange::SectionInserted(new_id)],
        )
    }

    fn label(&self) -> &str {
        "部材断面複製"
    }
}

struct RestoreElementSectionAndDeleteSection {
    elem: ElemId,
    old_section: Option<SectionId>,
    new_section: SectionId,
}

impl EditCommand for RestoreElementSectionAndDeleteSection {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let elem_idx = self.elem.index();
        if elem_idx >= model.elements.len() || model.elements[elem_idx].id != self.elem {
            return Box::new(Noop);
        }
        let new_idx = self.new_section.index();
        if new_idx >= model.sections.len() || model.sections[new_idx].id != self.new_section {
            return Box::new(Noop);
        }
        model.elements[elem_idx].section = self.old_section;
        model
            .material_plan
            .links
            .retain(|l| l.section != self.new_section);
        model.sections.remove(new_idx);
        let removed_id = self.new_section;
        shift_section_ids(model, |sid| {
            if sid.0 > removed_id.0 {
                sid.0 -= 1;
            }
        });
        with_id_changes(
            Box::new(DuplicateSectionForMember { member: self.elem }),
            vec![IdChange::SectionRemoved(self.new_section)],
        )
    }

    fn label(&self) -> &str {
        "部材断面複製解除"
    }
}

id_indexed_delete_insert!(
    /// 断面削除。部材・床板・壁版から参照中は Noop とする
    /// （先に割当を解除するか、UI 側でボタンを無効化する）。
    /// ID＝配列インデックスの不変条件を保つため、削除後は後続の断面 ID と
    /// 部材からの参照を 1 つずつ繰り上げる。
    DeleteSection,
    /// 断面追加（DeleteSection の逆操作）。後続の断面 ID・参照を 1 つ繰り下げてから挿入する。
    AddSection,
    id = SectionId,
    entity = sepika_core::model::Section,
    vec = sections,
    shift = shift_section_ids,
    guard = section_in_use,
    validate_insert = |model: &Model, section: &sepika_core::model::Section| {
        section.registered_use()?;
        if sepika_core::model::section_key_taken(&model.sections, section.key(), None) {
            return Err(format!(
                "断面「{}」の符号と階は既に登録されています",
                section.display_name()
            ));
        }
        Ok(())
    },
    remap = (SectionRemoved, SectionInserted),
    del_label = "断面削除",
    ins_label = "断面追加",
);

/// モデル内の全ての `SectionId` 参照（断面自身の ID を含む）に `f` を適用する。
/// 走査は core 側（[`Model::visit_section_ids`]）が単一情報源として持つ
/// （新フィールド追加時の追随漏れを防ぐ）。
fn shift_section_ids(model: &mut Model, f: impl FnMut(&mut SectionId)) {
    model.visit_section_ids(f);
}

fn section_in_use(model: &Model, id: SectionId) -> bool {
    DeleteSection { id }.blocked_reason(model).is_some()
}

impl DeleteSection {
    /// 参照中で削除できない場合は理由を返す。参照がなければ `None` を返す。
    /// 断面 ID の実在は検証しない。
    pub fn blocked_reason(&self, model: &Model) -> Option<&'static str> {
        if model
            .floor_load_sets
            .values()
            .any(|s| s.section == Some(self.id))
        {
            return Some("床荷重の組合せが参照しています");
        }
        if model.edge_slabs.iter().any(|slab| slab.section == self.id) {
            return Some("張出し床板が参照しています");
        }
        if model
            .material_plan
            .links
            .iter()
            .any(|l| l.section == self.id)
        {
            return Some("材料の標準参照を解除してください");
        }
        if model.section_bases.iter().any(|b| b.section == self.id) {
            return Some("標準柱脚を解除してください");
        }
        if model
            .section_splices
            .iter()
            .any(|row| row.section == self.id)
        {
            return Some("継手仕様を解除してください");
        }
        let member = model.elements.iter().any(|e| e.section == Some(self.id))
            || model
                .member_end_sections
                .iter()
                .any(|row| row.sections.contains(&Some(self.id)))
            || model.slabs.iter().any(|s| s.section() == Some(self.id))
            || model.wall_plates.iter().any(|p| p.section == Some(self.id))
            || model
                .beams()
                .chain(model.posts())
                .any(|sm| sm.section == Some(self.id));
        member.then_some("部材・小梁・二次部材・床・壁版から参照中のため削除できません")
    }
}

#[cfg(test)]
mod corner_radius_input_tests {
    use super::*;
    use sepika_core::{model::FrameSectionUse, section_shape::SectionShape};
    #[test]
    fn box_radius_missing_rejects_all_setting_commands_without_changing_model_or_history() {
        {
            let shape = {
                SectionShape::SteelBox {
                    height: 300.0,
                    width: 300.0,
                    thick: 12.0,
                    horizontal_thick: 12.0,
                    corner_r: Some(0.0),
                }
            };
            let mut m = Model::default();
            let mut history = crate::UndoStack::new();
            assert!(history.run(
                &mut m,
                Box::new(AddSectionShape {
                    shape: shape.clone(),
                    new_id: SectionId(0),
                    name: "BOX".into(),
                    floor: None,
                    frame_use: Some(FrameSectionUse::Column)
                })
            ));
            assert!(history.run(
                &mut m,
                Box::new(SetSectionName {
                    id: SectionId(0),
                    name: "変更".into(),
                    floor: None
                })
            ));
            history.undo(&mut m);
            let mut unknown = shape;
            match &mut unknown {
                SectionShape::SteelBox { corner_r, .. } => *corner_r = None,
                _ => unreachable!(),
            }
            let mut catalog = m.sections[0].clone();
            catalog.id = SectionId(1);
            catalog.name = "CAT".into();
            catalog.shape = Some(unknown.clone());
            let commands: Vec<Box<dyn EditCommand>> = vec![
                Box::new(AddSectionShape {
                    shape: unknown.clone(),
                    new_id: SectionId(1),
                    name: "追加".into(),
                    floor: None,
                    frame_use: Some(FrameSectionUse::Column),
                }),
                Box::new(EditSectionShape {
                    section: SectionId(0),
                    new_shape: unknown,
                    frame_use: Some(FrameSectionUse::Column),
                }),
                Box::new(SetSectionSurfaceRadius {
                    section: SectionId(0),
                    radius_mm: None,
                }),
                Box::new(AddCatalogSection { section: catalog }),
            ];
            for command in commands {
                let before = m.clone();
                let revision = history.revision();
                let states = (history.can_undo(), history.can_redo());
                assert!(!history.run(&mut m, command));
                assert!(history.last_error().unwrap().contains("角部外半径"));
                assert!(m.eq_ignoring_dofmap(&before));
                assert_eq!(history.revision(), revision);
                assert_eq!((history.can_undo(), history.can_redo()), states);
            }
            history.redo(&mut m);
            assert_eq!(m.sections[0].name, "変更");
            history.undo(&mut m);
            assert_eq!(m.sections[0].name, "BOX");
        }
    }
    #[test]
    fn explicit_zero_box_and_shapes_without_corner_radius_remain_settable() {
        assert!(SectionShape::SteelH {
            height: 300.0,
            width: 150.0,
            web_thick: 8.0,
            flange_thick: 12.0,
            root_r: None
        }
        .validate_corner_radius_input()
        .is_ok());
        let shapes = [
            SectionShape::SteelBox {
                height: 300.0,
                width: 300.0,
                thick: 12.0,
                horizontal_thick: 12.0,
                corner_r: Some(0.0),
            },
            SectionShape::SteelPipe {
                outer_dia: 216.3,
                thick: 8.2,
            },
        ];
        for shape in shapes {
            let mut m = Model::default();
            let mut history = crate::UndoStack::new();
            assert!(history.run(
                &mut m,
                Box::new(AddSectionShape {
                    shape: shape.clone(),
                    new_id: SectionId(0),
                    name: "入力".into(),
                    floor: None,
                    frame_use: Some(FrameSectionUse::Column)
                })
            ));
            history.undo(&mut m);
            assert!(m.sections.is_empty());
            history.redo(&mut m);
            assert_eq!(m.sections[0].shape, Some(shape));
        }
    }
}

#[cfg(test)]
mod section_edit_tests {
    use super::*;
    use sepika_core::model::FrameSectionUse;
    use sepika_core::section_shape::{BeamStirrup, RcBeamRebar, RebarSize, SectionShape};

    #[test]
    fn 画面を通さない登録と更新でも断面内に収まらない主筋を拒否する() {
        let id = SectionId(0);
        let mut model = Model::default();
        let usage = Some(FrameSectionUse::Girder);
        let invalid = SectionShape::RcBeamRect {
            b: 200.,
            d: 600.,
            rebar: RcBeamRebar {
                main_dia: RebarSize::DiameterMm(25.),
                top: vec![20],
                bottom: vec![4],
                cover: 40.,
                stirrup: BeamStirrup {
                    dia: RebarSize::DiameterMm(13.),
                    pitch: 100.,
                    legs: 2,
                },
            },
        };
        let add = AddSectionShape {
            new_id: id,
            shape: invalid.clone(),
            name: "G1".into(),
            frame_use: usage,
            floor: None,
        };
        assert!(add.apply(&mut model).rejection().is_some());
        assert!(model.sections.is_empty());
        let mut valid = invalid.clone();
        if let SectionShape::RcBeamRect { b, rebar, .. } = &mut valid {
            *b = 500.;
            rebar.top = vec![4];
        }
        let mut original = valid.to_section(id, "G1".into());
        original.frame_use = usage;
        model.sections.push(original.clone());
        let edit = EditSectionShape {
            section: id,
            new_shape: invalid,
            frame_use: usage,
        };
        assert!(edit.apply(&mut model).rejection().is_some());
        assert_eq!(model.section(id), Some(&original));
    }

    #[test]
    fn 配筋変更は直接指定した断面性能と仕口パネル板厚を維持して取り消せる() {
        let mut shape = SectionShape::RcBeamRect {
            b: 400.,
            d: 700.,
            rebar: RcBeamRebar {
                main_dia: RebarSize::DiameterMm(22.),
                top: vec![3],
                bottom: vec![3],
                cover: 40.,
                stirrup: BeamStirrup {
                    dia: RebarSize::DiameterMm(10.),
                    pitch: 100.,
                    legs: 2,
                },
            },
        };
        let id = SectionId(0);
        let mut original = shape.to_section(id, "G1".into());
        original.frame_use = Some(FrameSectionUse::Girder);
        original.panel_thickness = Some(15.);
        original.property_basis = Default::default();
        original.iy = 10_000_000_000.;
        let mut model = Model::default();
        model.sections.push(original.clone());
        if let SectionShape::RcBeamRect { rebar, .. } = &mut shape {
            rebar.top = vec![4, 2];
        }
        let edit = EditSectionShape {
            section: id,
            new_shape: shape.clone(),
            frame_use: original.frame_use,
        };
        let inverse = edit.apply(&mut model);
        let mut expected = original.clone();
        expected.shape = Some(shape);
        assert_eq!(model.section(id), Some(&expected));
        inverse.apply(&mut model);
        assert_eq!(model.section(id), Some(&original));
    }
}
