use sepika_core::dof::Dof6Mask;
use sepika_core::ids::{ElemId, NodeId};
use sepika_core::model::{ElementData, ElementKind, EndCondition, ForceRegime, LocalAxis, Node};

/// 補間テスト用の節点を作る（拘束なし・付加情報なし）。
pub fn test_node(id: u32, coord: [f64; 3]) -> Node {
    Node {
        id: NodeId(id),
        coord,
        restraint: Dof6Mask::FREE,
        mass: None,
        story: None,
        support_spring: None,
    }
}

/// 補間テスト用の 2 節点梁要素を作る。
pub fn test_beam(id: u32, i: u32, j: u32) -> ElementData {
    ElementData {
        id: ElemId(id),
        kind: ElementKind::Beam,
        nodes: [NodeId(i), NodeId(j)].into_iter().collect(),
        section: None,
        local_axis: LocalAxis {
            ref_vector: [0.0, 0.0, 1.0],
        },
        end_cond: [EndCondition::Fixed, EndCondition::Fixed],
        force_regime: ForceRegime::default(),
        rigid_zone: Default::default(),
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        plastic_zone: None,
        spring: None,
    }
}
