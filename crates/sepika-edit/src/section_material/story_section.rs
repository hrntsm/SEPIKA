use super::{AddSection, EditSectionShape, SetElementSection, SetMemberEndSections};
use crate::{CompositeCommand, EditCommand};
use sepika_core::ids::{ElemId, SectionId};
use sepika_core::model::{FrameSectionUse, Model};
use sepika_core::section_shape::SectionShape;
use std::collections::HashSet;

pub struct SetEdgeSlabs(pub Vec<sepika_core::model::EdgeSlab>);

impl EditCommand for SetEdgeSlabs {
    fn label(&self) -> &str {
        "張出し床板"
    }
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        if self.0 == model.edge_slabs {
            return Box::new(crate::Noop);
        }
        let old = std::mem::replace(&mut model.edge_slabs, self.0.clone());
        if let Err(reason) = model.resolve_edge_slabs() {
            model.edge_slabs = old;
            return Box::new(crate::RejectedEdit(reason));
        }
        Box::new(Self(old))
    }
}

pub struct SetBraceJoints(pub Vec<sepika_core::model::BraceJoints>);
pub struct SetMemberSplices(pub Vec<sepika_core::model::MemberSplices>);
pub struct SetSectionSplices(pub Vec<sepika_core::model::SectionSplice>);

macro_rules! splice_command {
    ($command:ident, $rows:ident, $name:literal) => {
        impl EditCommand for $command {
            fn label(&self) -> &str {
                $name
            }
            fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
                if self.0 == model.$rows {
                    return Box::new(crate::Noop);
                }
                let old = std::mem::replace(&mut model.$rows, self.0.clone());
                if let Err(reason) = model.validate_splice_refs() {
                    model.$rows = old;
                    return Box::new(crate::RejectedEdit(reason));
                }
                Box::new(Self(old))
            }
        }
    };
}
splice_command!(SetBraceJoints, brace_joints, "ブレースの接合部");
splice_command!(SetMemberSplices, member_splices, "鉄骨部材の継手位置");
splice_command!(SetSectionSplices, section_splices, "鉄骨断面の継手仕様");

/// 断面リストの端部条件を一度に確定する。
pub struct SetGirderProfiles(pub Vec<sepika_core::model::GirderEndProfile>);

impl EditCommand for SetGirderProfiles {
    fn label(&self) -> &str {
        "大梁の端部断面長・ハンチ長"
    }
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        if self.0 == model.girder_profiles {
            return Box::new(crate::Noop);
        }
        let old = std::mem::replace(&mut model.girder_profiles, self.0.clone());
        if let Err(reason) = model.resolve_girder_profiles() {
            model.girder_profiles = old;
            return Box::new(crate::RejectedEdit(reason));
        }
        Box::new(Self(old))
    }
}

/// 選択部材の所属階で同じ中央断面を使う主架構の寸法変更。入力を変えた場合は作り直す。
pub struct StorySectionEdit {
    pub target: SectionId,
    pub floor: String,
    pub members: HashSet<ElemId>,
    pub created: bool,
    pub command: CompositeCommand,
}

impl StorySectionEdit {
    /// 同じ階・符号で異なる断面が競合する場合や、変更が対象外に及ぶ場合は拒否する。
    pub fn plan(model: &Model, member: ElemId, new_shape: SectionShape) -> Result<Self, String> {
        Self::plan_inner(model, member, Some(new_shape))
    }

    pub fn separate(model: &Model, member: ElemId) -> Result<Self, String> {
        Self::plan_inner(model, member, None)
    }

    fn plan_inner(
        model: &Model,
        member: ElemId,
        new_shape: Option<SectionShape>,
    ) -> Result<Self, String> {
        let elem = model.element(member).ok_or("部材がありません")?;
        let source = model
            .element_section(elem)
            .ok_or("中央断面を指定してください")?;
        if !matches!(
            source.frame_use,
            Some(FrameSectionUse::Girder | FrameSectionUse::Column | FrameSectionUse::Brace)
        ) {
            return Err("階別断面の作成・変更は柱・大梁・ブレースが対象です".into());
        }
        let nodes = model.node_stories();
        let story = model
            .input_member_story(elem, &nodes)
            .ok_or("選択部材の所属階を確認できません")?;
        let floor = &model
            .stories
            .iter()
            .find(|s| s.id == story)
            .ok_or("所属階がありません")?
            .name;
        if floor.trim().is_empty() || model.stories.iter().filter(|s| s.name == *floor).count() != 1
        {
            return Err("所属階の名前が空欄または重複しています".into());
        }
        let created = source.floor.as_ref() != Some(floor);
        if model
            .sections
            .iter()
            .any(|s| s.id != source.id && s.key() == (&source.name, Some(floor.as_str())))
        {
            return Err(format!(
                "{}（{floor}）は登録済みです。断面の割当を確認してください",
                source.name
            ));
        }
        let mut members = HashSet::new();
        let mut children: Vec<Box<dyn EditCommand>> = vec![];
        let target = if created {
            let mut section = source.clone();
            section.floor = Some(floor.clone());
            section.id = SectionId(model.sections.len() as u32);
            let id = section.id;
            children.push(Box::new(AddSection {
                index: id.index(),
                old: section,
            }));
            let mut plan = model.material_plan.clone();
            plan.copy_links(source.id, id);
            if plan != model.material_plan {
                children.push(Box::new(super::SetMaterialPlan(plan)));
            }
            id
        } else {
            source.id
        };
        for e in &model.elements {
            let Some(sec) = model.element_section(e) else {
                continue;
            };
            if sec.name != source.name {
                continue;
            }
            if model.input_member_story(e, &nodes) != Some(story) {
                if !created && sec.id == target {
                    return Err("この階の断面を他階または所属階未確定の部材が参照しています。割当を確認してください".into());
                }
                continue;
            }
            if sec.id != source.id {
                return Err(format!(
                    "{floor}の{}に異なる中央断面が混在しています。割当を確認してください",
                    source.name
                ));
            }
            members.insert(e.id);
            if created {
                children.push(Box::new(SetElementSection {
                    elem: e.id,
                    section: Some(target),
                }));
            }
        }
        for row in &model.member_end_sections {
            if !row.sections.contains(&Some(source.id)) {
                continue;
            }
            if !members.contains(&row.elem) {
                if !created {
                    return Err(
                        "変更対象外の部材の端部がこの断面を参照しています。割当を確認してください"
                            .into(),
                    );
                }
            } else if created {
                let sections = row.sections.map(|s| {
                    if s == Some(source.id) {
                        Some(target)
                    } else {
                        s
                    }
                });
                children.push(Box::new(SetMemberEndSections {
                    elem: row.elem,
                    sections,
                }));
            }
        }
        if let Some(new_shape) = new_shape {
            new_shape.validate_surface_radius()?;
            children.push(Box::new(EditSectionShape {
                section: target,
                new_shape,
                frame_use: source.frame_use,
            }));
        }
        Ok(Self {
            target,
            floor: floor.clone(),
            members,
            created,
            command: CompositeCommand {
                label: "階別断面の変更".into(),
                children,
            },
        })
    }
}
