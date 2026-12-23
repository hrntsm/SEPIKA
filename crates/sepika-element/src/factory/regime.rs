//! 柱・大梁に採用する解析方式。

use sepika_core::model::{
    AnalysisKind, ElementData, ElementKind, ForceRegime, FrameSectionUse, Model,
};

/// 柱・大梁の解析方式。適用可否は入力診断と合わせて確認する。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FrameAnalysisMethod {
    Elastic,
    ConcentratedSpring,
    Fiber,
}

pub(super) fn frame_analysis_method(
    data: &ElementData,
    model: &Model,
    kind: Option<AnalysisKind>,
) -> Option<FrameAnalysisMethod> {
    match data.kind {
        ElementKind::Beam
            if kind.is_none() || crate::frame::beam::is_elastic_wall_girder(model, data) =>
        {
            Some(FrameAnalysisMethod::Elastic)
        }
        ElementKind::Beam => Some(match model.member_force_regime(data) {
            ForceRegime::ConcentratedSpring => FrameAnalysisMethod::ConcentratedSpring,
            ForceRegime::Fiber => FrameAnalysisMethod::Fiber,
            ForceRegime::ByRole => unreachable!("部材用途の解決後"),
        }),
        _ => None,
    }
}

pub(super) fn is_column_member(data: &ElementData, model: &Model) -> bool {
    data.section
        .and_then(|id| model.sections.get(id.index()))
        .and_then(|section| section.frame_use)
        == Some(FrameSectionUse::Column)
}
