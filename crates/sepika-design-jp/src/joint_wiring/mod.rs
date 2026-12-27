//! 節点単位の断面検定（柱梁接合部・パネルゾーン・耐震壁）の
//! 入力組み立て（令82条・各構造規準の断面検定）。
//!
//! `Model` と部材内力から入力を組み立てて一括実行する。

mod common;
mod rc_joint;
mod rc_joint_hoops;
mod steel_panel;
mod wall;

pub use self::common::ForcesAt;
use self::common::MemberInfo;
pub use self::rc_joint::ds::{
    rc_beam_face_capacity, rc_beam_face_yield, rc_joint_ds_checks, RcJointDsCheck,
    RcJointDsHistory, RC_JOINT_MIN_ALPHA,
};

use crate::{CheckOutcome, LoadTerm, MemberKind};
use sepika_core::adjacency::NodeAdjacency;
use sepika_core::ids::{ElemId, NodeId};
use sepika_core::model::Model;

#[derive(
    Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize,
)]
pub enum PanelAxis {
    Strong,
    Weak,
    Combined,
}

#[derive(
    Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize,
)]
pub struct PanelIssue {
    beams: Vec<ElemId>,
    cause: PanelCause,
}

#[derive(
    Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize,
)]
enum PanelCause {
    InvalidInput,
    BeamInapplicable,
}

impl PanelIssue {
    pub fn new(
        plane: &sepika_core::panel_zone::PanelPlane,
        error: &sepika_core::panel_zone::PanelJointError,
    ) -> Self {
        use sepika_core::panel_zone::PanelJointError;
        let mut beams: Vec<_> = plane.beams.iter().map(|b| b.element).collect();
        beams.sort_unstable();
        let cause = match error {
            PanelJointError::InvalidInput(_) => PanelCause::InvalidInput,
            PanelJointError::BeamInapplicable(_) => PanelCause::BeamInapplicable,
        };
        Self { beams, cause }
    }
}

#[derive(
    Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize,
)]
pub enum RcJointRole {
    Assessment,
    Reference,
    SeparateReview,
}

/// 同じ節点の構面・梁側・検定用途を区別する。RCの軸は柱局所 y=0、z=1。
#[derive(
    Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Hash, serde::Serialize, serde::Deserialize,
)]
pub enum JointKind {
    RcShear {
        axis: usize,
        positive_side: Option<bool>,
        role: RcJointRole,
    },
    RcInput,
    RcBeam(ElemId),
    RcBiaxial,
    RcHoop,
    RcHoopRecommendation,
    RcUltimate,
    EccentricColumn,
    Panel {
        axis: Option<PanelAxis>,
        issue: Option<PanelIssue>,
    },
    PanelSeparateReview(PanelAxis),
    PanelScope,
}

#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct JointCheck {
    pub node: NodeId,
    pub kind: JointKind,
    pub label: String,
    pub outcome: CheckOutcome,
    pub seismic_scope: Option<crate::steel_route_two::SeismicScope>,
}

impl JointCheck {
    pub fn new(
        node: NodeId,
        kind: JointKind,
        label: impl Into<String>,
        outcome: CheckOutcome,
    ) -> Self {
        Self {
            node,
            kind,
            label: label.into(),
            outcome,
            seismic_scope: None,
        }
    }

    pub fn is_reference(&self) -> bool {
        matches!(self.outcome, CheckOutcome::Checked(_))
            && matches!(
                self.kind,
                JointKind::RcShear {
                    role: RcJointRole::Reference,
                    ..
                }
            )
    }

    pub fn is_hoop_recommendation(&self) -> bool {
        matches!(self.outcome, CheckOutcome::Skipped { .. })
            && self.kind == JointKind::RcHoopRecommendation
    }

    pub fn is_assessment(&self) -> bool {
        !self.is_reference() && !self.is_hoop_recommendation()
    }

    pub fn is_panel(&self) -> bool {
        matches!(
            self.kind,
            JointKind::Panel { .. } | JointKind::PanelSeparateReview(_)
        )
    }

    pub fn skipped_panel_issue(&self) -> Option<&PanelIssue> {
        match (&self.kind, &self.outcome) {
            (JointKind::Panel { issue, .. }, CheckOutcome::Skipped { .. }) => issue.as_ref(),
            _ => None,
        }
    }
}

/// 荷重応答に依存しないRC柱梁接合部帯筋の配置間隔算定結果のラベル。
pub const RC_JOINT_HOOP_RECOMMENDATION_LABEL: &str = "接合部帯筋(RC)（算定値）";

/// 静的検定の適用範囲を示す共通の案内。節点固有の未検定理由には使わない。
pub const RC_JOINT_ULTIMATE_STATIC_NOTICE: &str = "静的検定では接合部終局を判定しません。Ds算定時の保証設計は保有水平耐力の検討で確認してください。静的応力だけでは検討目的・設計状態、検討方向別の梁降伏型、上下柱せん断力と材料・配筋・定着の成立を確認できません。";

pub const RC_JOINT_BIAXIAL_NOTE: &str =
    "同一の設計加力状態における二方向の需要が確定できないため、解15.38の二軸相関は別途照査";

/// モデルと部材内力から節点単位の検定を一括実行する。
///
/// 戻り値: `(節点, 種別ラベル, 検定結果/検定不能)` のリスト。
pub fn collect_joint_checks(
    model: &Model,
    member_forces: &[(ElemId, ForcesAt<'_>)],
    term: LoadTerm,
) -> Vec<(NodeId, String, CheckOutcome)> {
    collect_joint_checks_with_panel_moments(model, member_forces, &[], term)
}

/// `panel_moments` には、仕口パネルをモデル化した接合部で解析が出力した
/// せん断モーメント `{MSX, MSY}` [N·mm] を節点ごとに渡す。該当する節点の
/// S造仕口パネル検定は、柱2主軸へ仕事共役な逆変換で復元する。
/// パネル要素を持たない節点の短期検定には、照査対象の実フェース位置の断面力が必要。
/// 標準形式と方向別のフランジ高さ・dbが不整合な軸は理由付き未算定。
pub fn collect_joint_checks_with_panel_moments(
    model: &Model,
    member_forces: &[(ElemId, ForcesAt<'_>)],
    panel_moments: &[(NodeId, [f64; 2])],
    term: LoadTerm,
) -> Vec<(NodeId, String, CheckOutcome)> {
    let mut out = Vec::new();
    wall::check_walls(
        &wall::WallCheckContext::new(model, term, None),
        member_forces,
        member_forces,
        &mut out,
    );
    out.extend(
        collect_frame_joint_checks(model, member_forces, panel_moments, term)
            .into_iter()
            .map(|check| (check.node, check.label, check.outcome)),
    );
    out
}

/// 柱梁接合部とパネルの検定。壁は壁版ごとの検定結果で扱う。
pub fn collect_frame_joint_checks(
    model: &Model,
    member_forces: &[(ElemId, ForcesAt<'_>)],
    panel_moments: &[(NodeId, [f64; 2])],
    term: LoadTerm,
) -> Vec<JointCheck> {
    collect_joint_checks_impl(
        model,
        member_forces,
        panel_moments,
        Default::default(),
        term,
        &mut Vec::new(),
    )
}

pub(crate) fn collect_joint_checks_impl(
    model: &Model,
    member_forces: &[(ElemId, ForcesAt<'_>)],
    panel_moments: &[(NodeId, [f64; 2])],
    steel_panel_faces: steel_panel::PanelFaceInputs<'_>,
    term: LoadTerm,
    diagnostics: &mut Vec<sepika_core::diagnostic::Diagnostic>,
) -> Vec<JointCheck> {
    let mut out = Vec::new();

    let members = member_infos(model, member_forces);
    let adjacency = (term == LoadTerm::Short).then(|| NodeAdjacency::primary_frame(model));
    let panel_loads = adjacency.as_ref().map(|_| {
        (
            steel_panel::horizontal_point_loads(model, steel_panel_faces.terms),
            steel_panel::all_point_loads(model, steel_panel_faces.terms),
        )
    });

    for node in &model.nodes {
        let nid = node.id;
        if let Some(adjacency) = &adjacency {
            rc_joint::check_rc_joint(model, adjacency, member_forces, nid, &mut out);
        }
        rc_joint::check_rc_joint_ultimate(model, nid, &mut out);
        let cols: Vec<&MemberInfo> = members
            .iter()
            .filter(|m| m.is_column() && m.elem.nodes.contains(&nid))
            .collect();
        let beams: Vec<&MemberInfo> = members
            .iter()
            .filter(|m| m.is_beam_horiz() && m.elem.nodes.contains(&nid))
            .collect();
        if !beams.is_empty() {
            if let Some(column) = model.elements.iter().find(|element| {
                element.nodes.contains(&nid)
                    && element.end_offsets_mm != [[0.0; 3]; 2]
                    && model.element_section(element).is_some_and(|section| {
                        section.frame_use == Some(sepika_core::model::FrameSectionUse::Column)
                    })
            }) {
                if sepika_core::structure_kind::member_structure_kind(model, column).is_steel_like()
                {
                    out.push(JointCheck::new(
                        nid,
                        JointKind::EccentricColumn,
                        "柱梁接合部",
                        CheckOutcome::Skipped {
                            reason: format!(
                                "接合部 ID {}・柱 ID {}: 非0XYZ偏心柱の柱梁接合部式は未対応です",
                                nid.0, column.id.0
                            ),
                        },
                    ));
                }
                continue;
            }
        }
        let panel_moment = panel_moments
            .iter()
            .find(|(n, _)| *n == nid)
            .map(|(_, m)| *m);

        steel_panel::check_s_panel(
            model,
            &cols,
            &beams,
            nid,
            panel_moment,
            (
                &steel_panel_faces,
                adjacency
                    .as_ref()
                    .zip(panel_loads.as_ref())
                    .map(|(adjacency, (horizontal, all))| (adjacency, horizontal, all)),
            ),
            (&mut out, diagnostics),
        );
    }

    out
}

pub(crate) use steel_panel::PanelFaceInputs;

#[cfg(test)]
mod tests;

fn member_infos<'a>(
    model: &'a Model,
    member_forces: &'a [(ElemId, ForcesAt<'a>)],
) -> Vec<MemberInfo<'a>> {
    let mut members: Vec<MemberInfo<'_>> = Vec::new();
    for (eid, forces) in member_forces {
        let Some(elem) = model.element(*eid) else {
            continue;
        };
        if elem.nodes.len() < 2 {
            continue;
        }
        let sec = model.element_section(elem);
        let mat = model.element_material(elem);
        let (Some(sec), Some(_)) = (sec, mat) else {
            continue;
        };
        let length = model.member_length(elem);
        if length < 1e-9 {
            continue;
        }
        let Ok(member_kind) = MemberKind::try_of_element(elem, model) else {
            continue;
        };
        members.push(MemberInfo {
            elem,
            sec,
            forces,
            member_kind,
        });
    }

    members
}

/// 壁版・生成壁要素から候補を列挙し、種別ごとの未検定理由を保持する。
pub fn collect_wall_design_checks(
    model: &Model,
    member_forces: &[(ElemId, ForcesAt<'_>)],
    term: LoadTerm,
    index: Option<&sepika_core::wall_expand::WallExpansionIndex>,
    case: &str,
    load_terms: Option<&[(sepika_core::ids::LoadCaseId, f64)]>,
) -> Vec<crate::wall_check::WallCheck> {
    collect_wall_design_checks_for_case(
        model,
        member_forces,
        WallDesignInputs {
            term,
            index,
            case,
            load_terms,
            safety: None,
        },
    )
}

#[derive(Clone, Copy)]
pub(crate) struct WallDesignInputs<'a> {
    pub term: LoadTerm,
    pub index: Option<&'a sepika_core::wall_expand::WallExpansionIndex>,
    pub case: &'a str,
    pub load_terms: Option<&'a [(sepika_core::ids::LoadCaseId, f64)]>,
    pub safety:
        Option<Result<wall::WallSafetyReference<'a>, (crate::wall_check::WallSkipKind, &'a str)>>,
}

pub fn collect_wall_safety_checks(
    model: &Model,
    member_forces: &[(ElemId, sepika_element::frame::beam::MemberForces)],
    index: Option<&sepika_core::wall_expand::WallExpansionIndex>,
    case: &str,
    load_terms: Option<&[(sepika_core::ids::LoadCaseId, f64)]>,
    settings: crate::wall_check::WallSafetySettings,
    gravity: Result<
        &[(ElemId, sepika_element::frame::beam::MemberForces)],
        (crate::wall_check::WallSkipKind, &str),
    >,
) -> Vec<crate::wall_check::WallCheck> {
    let response: Vec<_> = member_forces
        .iter()
        .map(|(id, f)| (*id, f.at.as_slice()))
        .collect();
    let safety = match settings.confirmed() {
        Ok((route, factor)) => gravity.map(|forces| wall::WallSafetyReference {
            forces,
            route,
            factor,
        }),
        Err(issue) => Err(issue),
    };
    collect_wall_design_checks_for_case(
        model,
        &response,
        WallDesignInputs {
            term: LoadTerm::Short,
            index,
            case,
            load_terms,
            safety: Some(safety),
        },
    )
}

pub(crate) fn collect_wall_design_checks_for_case(
    model: &Model,
    member_forces: &[(ElemId, ForcesAt<'_>)],
    inputs: WallDesignInputs<'_>,
) -> Vec<crate::wall_check::WallCheck> {
    wall::collect_wall_design_checks(model, member_forces, inputs)
}

pub(crate) use steel_panel::validate_steel_panel_inputs;
