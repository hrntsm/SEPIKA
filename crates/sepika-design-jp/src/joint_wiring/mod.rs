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

/// 荷重応答に依存しないRC柱梁接合部帯筋の配置間隔算定結果のラベル。
pub const RC_JOINT_HOOP_RECOMMENDATION_LABEL: &str = "接合部帯筋(RC)（算定値）";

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
    collect_joint_checks_impl(
        model,
        member_forces,
        panel_moments,
        Default::default(),
        term,
        true,
    )
}

pub(crate) fn collect_joint_checks_impl(
    model: &Model,
    member_forces: &[(ElemId, ForcesAt<'_>)],
    panel_moments: &[(NodeId, [f64; 2])],
    steel_panel_faces: steel_panel::PanelFaceInputs<'_>,
    term: LoadTerm,
    include_walls: bool,
) -> Vec<(NodeId, String, CheckOutcome)> {
    let mut out = Vec::new();

    let members = member_infos(model, member_forces);
    let adjacency = (term == LoadTerm::Short).then(|| NodeAdjacency::primary_frame(model));
    let panel_loads = adjacency
        .as_ref()
        .map(|_| steel_panel::horizontal_point_loads(model, steel_panel_faces.terms));
    if include_walls {
        wall::check_walls(
            &wall::WallCheckContext::new(model, term, None),
            member_forces,
            member_forces,
            &mut out,
        );
    }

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
                    out.push((
                        nid,
                        "柱梁接合部".into(),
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
                adjacency.as_ref().zip(panel_loads.as_ref()),
            ),
            &mut out,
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
        let (Some(sec), Some(mat)) = (sec, mat) else {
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
            mat,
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
    pub safety: Option<Result<wall::WallSafetyReference<'a>, &'a str>>,
}

pub fn collect_wall_safety_checks(
    model: &Model,
    member_forces: &[(ElemId, sepika_element::frame::beam::MemberForces)],
    index: Option<&sepika_core::wall_expand::WallExpansionIndex>,
    case: &str,
    load_terms: Option<&[(sepika_core::ids::LoadCaseId, f64)]>,
    settings: crate::wall_check::WallSafetySettings,
    gravity: Result<&[(ElemId, sepika_element::frame::beam::MemberForces)], &str>,
) -> Vec<crate::wall_check::WallCheck> {
    let response: Vec<_> = member_forces
        .iter()
        .map(|(id, f)| (*id, f.at.as_slice()))
        .collect();
    let safety = settings.confirmed().and_then(|(route, factor)| {
        gravity.map(|forces| wall::WallSafetyReference {
            forces,
            route,
            factor,
        })
    });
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
