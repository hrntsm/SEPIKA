use super::*;
use crate::error::CoreError;
use crate::section_shape::SectionShape;
use crate::structure_kind::{shape_default_kind, structure_kind_of, StructureKind};

/// 柱・大梁の部材軸に沿った断面位置。
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash)]
pub enum MemberPosition {
    I,
    Center,
    J,
}

impl MemberPosition {
    /// 0 は i 端、1 は j 端。それ以外は panic する。
    pub fn end(end: usize) -> Self {
        [Self::I, Self::J][end]
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
#[serde(deny_unknown_fields)]
pub struct MemberEndSections {
    pub elem: ElemId,
    /// i 端・j 端の順。各端の未指定は中央断面に従う。
    pub sections: [Option<SectionId>; 2],
}

impl Model {
    /// 主架構で節点に接続する柱の反対端節点。柱の向きは問わない。
    pub fn connected_column_other_nodes(&self, id: NodeId) -> impl Iterator<Item = &Node> {
        self.elements.iter().filter_map(move |element| {
            let [a, b] = element.nodes.as_slice() else {
                return None;
            };
            let other = if *a == id {
                *b
            } else if *b == id {
                *a
            } else {
                return None;
            };
            if !element.kind.is_primary_frame_support()
                || self.element_section(element)?.frame_use != Some(FrameSectionUse::Column)
            {
                return None;
            }
            self.node(other)
        })
    }

    /// 両端が柱に接続する RC 大梁のうち、構造最下端や段差基礎の梁を除く。
    /// 実柱面と内法長さの成立は別に確認する。
    pub fn is_general_rc_girder(&self, elem: &ElementData) -> bool {
        if elem.kind != ElementKind::Beam
            || elem.nodes.len() != 2
            || !self.element_section(elem).is_some_and(|s| {
                s.frame_use == Some(FrameSectionUse::Girder)
                    && matches!(s.shape, Some(SectionShape::RcBeamRect { .. }))
            })
        {
            return false;
        }
        let base_mm = self.base_elevation();
        elem.nodes.iter().all(|&id| {
            let Some(node) = self.node(id) else {
                return false;
            };
            let z_mm = node.coord[2];
            if !z_mm.is_finite() || z_mm <= base_mm + 1e-6 {
                return false;
            }
            // 基礎を階に含めないモデルでは、最初の登録階に上階の大梁が属する。
            let first_story = match node.story.or_else(|| self.explicit_story_of_node(id)) {
                Some(story) => story == StoryId(0),
                None => self
                    .stories
                    .first()
                    .and_then(Story::sl_mm)
                    .is_some_and(|sl| z_mm <= sl),
            };
            let needs_lower_column = first_story
                || self
                    .support_node(id)
                    .is_some_and(|s| s.has_support(crate::dof::Dof::Uz));
            self.connected_column_other_nodes(id)
                .any(|other| !needs_lower_column || other.coord[2] < z_mm - DIAPHRAGM_LEVEL_TOL_MM)
        })
    }

    fn member_section_id_at(
        &self,
        elem: &ElementData,
        position: MemberPosition,
    ) -> Option<SectionId> {
        let end = match position {
            MemberPosition::I => 0,
            MemberPosition::Center => return elem.section,
            MemberPosition::J => 1,
        };
        self.member_end_sections(elem.id)[end].or(elem.section)
    }

    /// 柱・大梁の断面。未指定端は中央を使い、指定先が欠落している場合は `None`。
    pub fn member_section_at(
        &self,
        elem: &ElementData,
        position: MemberPosition,
    ) -> Option<&Section> {
        self.section(self.member_section_id_at(elem, position)?)
    }

    /// 指定した接合節点に接する端の断面。節点が両端のどちらにもない場合は `None`。
    pub fn member_section_at_node(&self, elem: &ElementData, node: NodeId) -> Option<&Section> {
        let end = elem.nodes.iter().take(2).position(|&id| id == node)?;
        self.member_section_at(elem, MemberPosition::end(end))
    }

    /// 指定位置の断面 ID を持つ部材。断面が変わらない場合は元の部材を借用する。
    pub fn member_at_position<'a>(
        &self,
        elem: &'a ElementData,
        position: MemberPosition,
    ) -> std::borrow::Cow<'a, ElementData> {
        let section = self.member_section_id_at(elem, position);
        let mut member = std::borrow::Cow::Borrowed(elem);
        if section != elem.section {
            member.to_mut().section = section;
        }
        member
    }

    pub fn has_member_end_sections(&self, elem: &ElementData) -> bool {
        self.member_end_sections(elem.id)
            .iter()
            .any(Option::is_some)
    }

    /// i 端・j 端の明示指定を返す。未指定端は `None`。
    pub fn member_end_sections(&self, id: ElemId) -> [Option<SectionId>; 2] {
        let mut ends = self
            .member_end_sections
            .iter()
            .find(|attr| attr.elem == id)
            .map_or([None; 2], |attr| attr.sections);
        if let Some(r) = self.girder_run(id) {
            for (k, outer) in r.outer_ends(id).into_iter().enumerate() {
                if !outer {
                    ends[k] = None;
                }
            }
        }
        ends
    }

    /// 両端とも未指定にすると個別指定を解除する。
    pub fn set_member_end_sections(&mut self, id: ElemId, sections: [Option<SectionId>; 2]) {
        if sections == [None; 2] {
            self.member_end_sections.retain(|attr| attr.elem != id);
        } else if let Some(attr) = self
            .member_end_sections
            .iter_mut()
            .find(|attr| attr.elem == id)
        {
            attr.sections = sections;
        } else {
            let index = self
                .member_end_sections
                .iter()
                .position(|entry| entry.elem > id)
                .unwrap_or(self.member_end_sections.len());
            self.member_end_sections
                .insert(index, MemberEndSections { elem: id, sections });
        }
    }

    /// 端部断面・打切り長さ指定の重複、参照先、中央断面との整合を検査する。
    pub fn validate_member_end_section_refs(&self) -> Result<(), CoreError> {
        self.validate_member_end_section_ids()?;
        for entry in &self.rc_member_cutoffs {
            self.validate_rc_cutoff(entry.elem, entry.lengths_mm)?;
        }
        for attr in &self.member_end_sections {
            self.validate_member_end_sections(attr.elem, attr.sections)?;
        }
        Ok(())
    }

    pub(super) fn validate_member_end_section_ids(&self) -> Result<(), CoreError> {
        let mut seen = std::collections::HashSet::new();
        for entry in &self.rc_member_cutoffs {
            if !seen.insert(entry.elem) {
                return Err(CoreError::DuplicateId(format!(
                    "RC打切り長さ -> 部材 {}",
                    entry.elem.0
                )));
            }
            if self.element(entry.elem).is_none() {
                return Err(CoreError::DanglingRef(format!(
                    "RC打切り長さ -> 部材 {}",
                    entry.elem.0
                )));
            }
        }
        seen.clear();
        for attr in &self.member_end_sections {
            if !seen.insert(attr.elem) {
                return Err(CoreError::DuplicateId(format!(
                    "部材の端部断面 -> 部材 {}",
                    attr.elem.0
                )));
            }
            if self.element(attr.elem).is_none() {
                return Err(CoreError::DanglingRef(format!(
                    "部材の端部断面 -> 部材 {}",
                    attr.elem.0
                )));
            }
            for id in attr.sections.iter().flatten() {
                if self.section(*id).is_none() {
                    return Err(CoreError::DanglingRef(format!(
                        "ElemId({}) の端部 -> SectionId({})",
                        attr.elem.0, id.0
                    )));
                }
            }
        }
        Ok(())
    }

    /// 柱・大梁の端部断面候補を、中央断面の用途・構造種別と照合する。
    pub fn validate_member_end_sections(
        &self,
        id: ElemId,
        sections: [Option<SectionId>; 2],
    ) -> Result<(), CoreError> {
        let elem = self
            .element(id)
            .ok_or_else(|| CoreError::DanglingRef(format!("部材の端部断面 -> 部材 {}", id.0)))?;
        self.check_member_end_sections(elem, sections, None)
    }

    pub(super) fn check_member_end_sections(
        &self,
        elem: &ElementData,
        sections: [Option<SectionId>; 2],
        updated: Option<&Section>,
    ) -> Result<(), CoreError> {
        if sections == [None; 2] {
            return Ok(());
        }
        let invalid = |reason: &str| {
            CoreError::InvalidInput(format!("ElemId({}) の端部断面: {reason}", elem.id.0))
        };
        if elem.kind != ElementKind::Beam {
            return Err(invalid("柱・大梁にのみ指定できます"));
        }
        let resolve = |id| {
            updated
                .filter(|s| s.id == id)
                .or_else(|| self.section(id))
                .ok_or_else(|| {
                    CoreError::DanglingRef(format!("ElemId({}) -> SectionId({})", elem.id.0, id.0))
                })
        };
        let center = resolve(
            elem.section
                .ok_or_else(|| invalid("中央断面が未指定です"))?,
        )?;
        center
            .validate_element_use(elem.kind)
            .map_err(|reason| invalid(&reason))?;
        let kind = |s: &Section| {
            let category = s
                .material
                .and_then(|id| self.materials.get(id.index()))
                .map(|mat| mat.category);
            if s.shape.is_none() && category.is_none() {
                return Err(invalid(
                    "断面形状と材料がともに未指定で構造種別を判定できません",
                ));
            }
            let kind = structure_kind_of(Some(s), category);
            if s.shape
                .as_ref()
                .is_some_and(|shape| shape_default_kind(shape) != kind)
            {
                return Err(invalid("材料の構造種別と断面形状が一致しません"));
            }
            Ok(kind)
        };
        let center_kind = kind(center)?;
        for (name, id) in ["i", "j"].into_iter().zip(sections) {
            let Some(id) = id else {
                continue;
            };
            let end = resolve(id)?;
            end.validate_element_use(elem.kind)
                .map_err(|reason| invalid(&reason))?;
            if end.frame_use != center.frame_use || kind(end)? != center_kind {
                return Err(invalid(&format!(
                    "{name} 端の用途・構造種別は中央に合わせてください"
                )));
            }
            if center_kind == StructureKind::Rc && center.frame_use == Some(FrameSectionUse::Girder)
            {
                let dimensions = |s: &Section| match &s.shape {
                    Some(SectionShape::RcBeamRect { b, d, .. }) => Some((*b, *d, s.width, s.depth)),
                    _ => None,
                };
                if dimensions(center).is_none()
                    || dimensions(center) != dimensions(end)
                    || center.material != end.material
                    || center.rebar_material != end.rebar_material
                    || center.shear_rebar_material != end.shear_rebar_material
                {
                    return Err(invalid(&format!(
                        "RC大梁の{name} 端と中央には同じ幅・せい・材料のRC矩形梁断面が必要です"
                    )));
                }
            }
        }
        Ok(())
    }
}
