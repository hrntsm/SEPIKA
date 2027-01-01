use sepika_core::model::{FrameSectionUse, SecondaryMemberKind};
use sepika_core::section_shape::SectionShape;

#[path = "rc_section_model.rs"]
mod rc_section_model;
use rc_section_model::RcKind;

pub(crate) fn purpose_shapes() -> [(
    SectionShape,
    FrameSectionUse,
    SecondaryMemberKind,
    &'static str,
); 3] {
    [
        (
            RcKind::Beam.shape(0.0),
            FrameSectionUse::Girder,
            SecondaryMemberKind::Post,
            "RC 梁用断面は大梁・小梁専用",
        ),
        (
            RcKind::RectColumn.shape(0.0),
            FrameSectionUse::Column,
            SecondaryMemberKind::Beam,
            "RC 柱用断面は柱・間柱専用",
        ),
        (
            RcKind::CircleColumn.shape(0.0),
            FrameSectionUse::Column,
            SecondaryMemberKind::Beam,
            "RC 柱用断面は柱・間柱専用",
        ),
    ]
}
