//! 部材への断面・材料・履歴則・制振ダンパーの割当編集コマンド。

use super::*;
use sepika_core::ids::*;
use sepika_core::model::RcCutoffLengths;

/// 部材の断面割当変更。
///
/// 未割当なら用途を確定する。異用途への直接差替えは拒否し、`None` で明示解除する。
pub struct SetElementSection {
    pub elem: ElemId,
    pub section: Option<SectionId>,
}

impl EditCommand for SetElementSection {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let idx = self.elem.index();
        if idx >= model.elements.len() || model.elements[idx].id != self.elem {
            return Box::new(Noop);
        }
        if let Some(reason) =
            crate::refs::rc_element_section_error(model, &model.elements[idx], self.section)
        {
            return Box::new(RejectedEdit(reason));
        }
        let old = model.elements[idx].section;
        if model.has_member_end_sections(&model.elements[idx])
            || model.rc_member_cutoff(self.elem).is_some()
        {
            let mut candidate = model.elements[idx].clone();
            candidate.section = self.section;
            if let Err(reason) = model.validate_element_section_usage(&candidate) {
                return Box::new(RejectedEdit(reason.to_string()));
            }
        }
        model.elements[idx].section = self.section;
        Box::new(SetElementSection {
            elem: self.elem,
            section: old,
        })
    }

    fn label(&self) -> &str {
        "部材断面割当変更"
    }
}

/// i 端・j 端の順に断面を指定する。省略した端では中央断面を使う。
pub struct SetMemberEndSections {
    pub elem: ElemId,
    pub sections: [Option<SectionId>; 2],
}

impl EditCommand for SetMemberEndSections {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        if model.girder_run(self.elem).is_some() {
            return Box::new(RejectedEdit(
                "一本材の端部断面は符号単位で指定してください。個別割当は分離後に変更できます"
                    .into(),
            ));
        }
        let sections = model.member_end_sections(self.elem);
        if sections == self.sections || model.element(self.elem).is_none() {
            return Box::new(Noop);
        }
        if let Err(reason) = model.validate_member_end_sections(self.elem, self.sections) {
            return Box::new(RejectedEdit(reason.to_string()));
        }
        model.set_member_end_sections(self.elem, self.sections);
        Box::new(Self {
            elem: self.elem,
            sections,
        })
    }

    fn label(&self) -> &str {
        "端部断面割当変更"
    }
}

/// 柱・大梁の打切り実長 \[mm\] の変更。未指定に戻すと明示入力を解除する。
pub struct SetRcMemberCutoff {
    pub elem: ElemId,
    pub lengths_mm: Option<RcCutoffLengths>,
}

impl EditCommand for SetRcMemberCutoff {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let old = model.rc_member_cutoff(self.elem);
        let validation = match self.lengths_mm {
            Some(RcCutoffLengths::Girder(values)) => {
                model.validate_rc_girder_cutoff_lengths(self.elem, values)
            }
            Some(RcCutoffLengths::Column(values)) => {
                model.validate_rc_column_cutoff_lengths(self.elem, values)
            }
            None => Ok(()),
        };
        if let Err(reason) = validation {
            return Box::new(RejectedEdit(reason.to_string()));
        }
        model.set_rc_member_cutoff(self.elem, self.lengths_mm);
        if model.rc_member_cutoff(self.elem) == old {
            return Box::new(Noop);
        }
        Box::new(Self {
            elem: self.elem,
            lengths_mm: old,
        })
    }

    fn label(&self) -> &str {
        "RC主筋の打切り実長変更"
    }
}

/// 断面の材料割当変更。
///
/// **材料は断面が持つ**（`Section::material` ほか）。役割ごとに欄が分かれており、
/// どれを変更するかは [`SectionMaterialRole`] で指定する。
///
/// 実在しない材料を指定した場合は何もしない（`Noop`。crate::refs の規約）。
pub struct SetSectionMaterial {
    pub section: sepika_core::ids::SectionId,
    pub role: SectionMaterialRole,
    pub material: Option<sepika_core::ids::MaterialId>,
}

pub use sepika_core::model::SectionMaterialRole;

impl EditCommand for SetSectionMaterial {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let idx = self.section.index();
        if idx >= model.sections.len() || model.sections[idx].id != self.section {
            return Box::new(Noop);
        }
        if !crate::refs::material_ref_ok(model, self.material) {
            return Box::new(Noop);
        }
        if let Some(shape) = &model.sections[idx].shape {
            let material = self.material.and_then(|id| model.materials.get(id.index()));
            let main_rebar = material.filter(|_| self.role == SectionMaterialRole::Rebar);
            let shear_rebar = material.filter(|_| self.role == SectionMaterialRole::ShearRebar);
            if let Err(reason) = shape.validate_rebar_size_materials(main_rebar, shear_rebar) {
                return Box::new(crate::RejectedEdit(reason));
            }
        }
        let mut candidate = model.sections[idx].clone();
        *self.role.slot(&mut candidate) = self.material;
        if model
            .wall_plates
            .iter()
            .any(|p| p.section == Some(self.section))
            && model
                .validate_wall_reinforcement(&model.sections[idx])
                .is_ok()
        {
            if let Err(reason) = model.validate_wall_reinforcement(&candidate) {
                return Box::new(RejectedEdit(reason));
            }
        }
        if let Err(reason) = model.validate_section_update(&candidate) {
            return Box::new(RejectedEdit(reason));
        }
        if model.material_plan.link(self.section, self.role).is_some() {
            let mut plan = model.material_plan.clone();
            plan.links
                .retain(|l| l.section != self.section || l.role != self.role);
            return super::plan::swap_plan(model, plan, vec![candidate]);
        }
        let slot = self.role.slot(&mut model.sections[idx]);
        let old = std::mem::replace(slot, self.material);
        Box::new(SetSectionMaterial {
            section: self.section,
            role: self.role,
            material: old,
        })
    }

    fn label(&self) -> &str {
        "断面材料割当変更"
    }
}

/// 柱・大梁の非線形解析方式を変更する。
pub struct SetMemberForceRegime {
    pub elem: ElemId,
    pub method: sepika_core::model::ForceRegime,
}

impl EditCommand for SetMemberForceRegime {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let Some(elem) = model.elements.get_mut(self.elem.index()).filter(|elem| {
            elem.id == self.elem
                && elem.kind == sepika_core::model::ElementKind::Beam
                && elem.force_regime != self.method
        }) else {
            return Box::new(Noop);
        };
        Box::new(Self {
            elem: self.elem,
            method: std::mem::replace(&mut elem.force_regime, self.method),
        })
    }

    fn label(&self) -> &str {
        "部材の非線形解析方式変更"
    }
}

/// 部材の履歴則（復元力特性）変更（各履歴則の原典による）。
/// 鋼材端 N–M 連成ばねの対象となる部材には適用しない。
/// `HysteresisModel::Auto` を指定すると個別指定を解除し既定へ戻す。
pub struct SetMemberHysteresis {
    pub elem: ElemId,
    pub rule: sepika_core::model::HysteresisModel,
}

impl EditCommand for SetMemberHysteresis {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let Some(elem) = model
            .elements
            .get(self.elem.index())
            .filter(|elem| elem.id == self.elem)
        else {
            return Box::new(Noop);
        };
        if model.uses_steel_nm_end_springs(elem) {
            return Box::new(Noop);
        }
        let old = model.set_member_hysteresis(self.elem, self.rule);
        Box::new(SetMemberHysteresis {
            elem: self.elem,
            rule: old.unwrap_or(sepika_core::model::HysteresisModel::Auto),
        })
    }

    fn label(&self) -> &str {
        "部材履歴則変更"
    }
}

/// 部材の履歴則（時刻歴応答解析用スロット）変更。`None` は明示指定の解除。
pub struct SetMemberHysteresisTh {
    pub elem: ElemId,
    pub rule_th: Option<sepika_core::model::HysteresisModel>,
}

impl EditCommand for SetMemberHysteresisTh {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let idx = self.elem.index();
        if idx >= model.elements.len() || model.elements[idx].id != self.elem {
            return Box::new(Noop);
        }
        if model.uses_steel_nm_end_springs(&model.elements[idx]) {
            return Box::new(Noop);
        }
        let old = model.set_member_hysteresis_th(self.elem, self.rule_th);
        Box::new(SetMemberHysteresisTh {
            elem: self.elem,
            rule_th: old,
        })
    }

    fn label(&self) -> &str {
        "部材履歴則変更(時刻歴)"
    }
}

/// 制振ダンパーの特性（Kd・C0・α）変更（制振部材の力学モデル: Maxwell モデル等）。
/// `props=None` で指定を解除する。
pub struct SetDamperProps {
    pub elem: ElemId,
    pub props: Option<sepika_core::model::DamperProps>,
}

impl EditCommand for SetDamperProps {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let idx = self.elem.index();
        if idx >= model.elements.len() || model.elements[idx].id != self.elem {
            return Box::new(Noop);
        }
        let old = model.set_damper_props(self.elem, self.props);
        Box::new(SetDamperProps {
            elem: self.elem,
            props: old,
        })
    }

    fn label(&self) -> &str {
        "制振ダンパー特性変更"
    }
}

/// RC梁の逆対称基準の明示選択。未指定は採用αyの自動接続を許可しない。
pub struct SetMemberRcBeamReference {
    pub elem: ElemId,
    pub reference: Option<sepika_core::model::RcBeamReference>,
}

impl EditCommand for SetMemberRcBeamReference {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let idx = self.elem.index();
        if idx >= model.elements.len() || model.elements[idx].id != self.elem {
            return Box::new(Noop);
        }
        let old = model.set_member_rc_beam_reference(self.elem, self.reference);
        Box::new(Self {
            elem: self.elem,
            reference: old,
        })
    }
    fn label(&self) -> &str {
        "RC梁基準変更"
    }
}

/// 矩形RC大梁の長期せん断ひび割れを許容する指定を変更する。
pub struct SetMemberRcBeamLongShearCracking {
    elem: ElemId,
    allow: bool,
    insertion_index: Option<usize>,
}

impl SetMemberRcBeamLongShearCracking {
    pub fn new(elem: ElemId, allow: bool) -> Self {
        Self {
            elem,
            allow,
            insertion_index: None,
        }
    }
}

impl EditCommand for SetMemberRcBeamLongShearCracking {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        if model.element(self.elem).is_none()
            || self.allow
                && self.insertion_index.is_none()
                && !model.can_set_rc_beam_long_shear_cracking(self.elem)
        {
            return Box::new(Noop);
        }
        let entries = &mut model.rc_beam_long_shear_cracking;
        let old_position = entries.iter().position(|attr| attr.elem == self.elem);
        match (self.allow, old_position) {
            (true, None) => {
                let position = self
                    .insertion_index
                    .unwrap_or(entries.len())
                    .min(entries.len());
                entries.insert(
                    position,
                    sepika_core::model::RcBeamLongShearCracking { elem: self.elem },
                );
            }
            (false, Some(position)) => {
                entries.remove(position);
            }
            _ => return Box::new(Noop),
        }
        Box::new(Self {
            elem: self.elem,
            allow: old_position.is_some(),
            insertion_index: old_position,
        })
    }

    fn label(&self) -> &str {
        "RC梁の長期せん断ひび割れ許容を変更"
    }
}

pub struct SetSlabAttachment {
    setting: sepika_core::model::GirderSlabSetting,
    index: Option<usize>,
}
impl SetSlabAttachment {
    pub fn new(setting: sepika_core::model::GirderSlabSetting) -> Self {
        Self {
            setting,
            index: None,
        }
    }
}
impl EditCommand for SetSlabAttachment {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let elem = self.setting.elem;
        let setting = model.girder_slab(elem);
        if self.setting == setting
            || !self.setting.valid_factor()
            || !model.is_girder(elem)
            || self.setting.sides.is_some() && !model.is_rc_rect_girder(elem)
        {
            return Box::new(Noop);
        }
        let attrs = &mut model.girder_slabs;
        let index = attrs.iter().position(|a| a.elem == elem);
        if let Some(i) = index {
            attrs.remove(i);
        }
        if self.setting.sides.is_some()
            || self.setting.perimeter != sepika_core::model::PerimeterMode::Auto
        {
            attrs.insert(
                self.index.or(index).unwrap_or(attrs.len()).min(attrs.len()),
                self.setting,
            );
        }
        Box::new(Self { setting, index })
    }
    fn label(&self) -> &str {
        "大梁のスラブ取付きを変更"
    }
}
