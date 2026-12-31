//! 節点 → 接続する線材要素の隣接関係。
//!
//! 剛域の自動算定・仕口パネルの生成・座屈長さ係数の剛度比・モデル化図の描画は、
//! いずれも「この節点にどの線材が取り付くか」を繰り返し引く。節点ごとに全要素を
//! 走査すると `O(節点数 × 要素数)` になるため、隣接関係を 1 回だけ構築して共有する。
//!
//! # 分類前の素の隣接関係だけを持つ
//!
//! 用途ごとに必要な分類が異なるため、本モジュールは**分類しない**。
//!
//! - 剛域は「概ね直交する部材」（材軸の内積で判定）
//! - 剛度比 `G` は「柱・梁」（材軸の鉛直成分で判定）
//! - 仕口パネルは「柱・はり・斜材」（同上、ただし斜材を独立に扱う）
//!
//! 分類済みで持つと、どの分類軸で持つかを 1 つに決めねばならず、結局どこかが
//! 自前で再分類する。共有できるのは構築コストなので、そこだけを共有する。
//!
//! # 対象は線材のみ
//!
//! 標準の [`NodeAdjacency::build`] は [`ElementKind::Beam`] を収める。耐震壁等が混ざると、
//! 剛域の直交材探索へ壁の名目せいが紛れ込む（「耐震壁周辺の柱・梁の剛域は
//! 考慮しない」という方針に反する）。

use crate::ids::NodeId;
use crate::model::{ElementData, ElementKind, Model};
use std::collections::HashMap;

/// 節点 → その節点に接続する線材要素の添字。
#[derive(Clone, Debug, Default)]
pub struct NodeAdjacency {
    by_node: HashMap<usize, Vec<usize>>,
}

impl NodeAdjacency {
    /// モデル全体から 1 回だけ構築する（`O(要素数)`）。
    pub fn build(model: &Model) -> Self {
        Self::build_matching(model, |kind| matches!(kind, ElementKind::Beam))
    }

    /// 梁・柱の主架構線材を収める。節点ごとの添字はモデルの要素順。
    pub fn primary_frame(model: &Model) -> Self {
        Self::build_matching(model, ElementKind::is_primary_frame_support)
    }

    fn build_matching(model: &Model, accepts: impl Fn(ElementKind) -> bool) -> Self {
        Self::from_nodes(model.elements.iter().enumerate().filter_map(|(i, e)| {
            let nodes = e.nodes.get(..2)?;
            accepts(e.kind).then_some((i, nodes))
        }))
    }

    /// 自重用の柱梁を要素順に収める。接続先の検査があるため、不正な節点数でも全接続を残す。
    pub fn self_weight(model: &Model) -> Self {
        Self::from_nodes(
            model
                .elements
                .iter()
                .enumerate()
                .filter_map(|(i, e)| e.kind.is_weight_frame().then_some((i, e.nodes.as_slice()))),
        )
    }

    fn from_nodes<'a>(elements: impl Iterator<Item = (usize, &'a [NodeId])>) -> Self {
        let mut by_node: HashMap<usize, Vec<usize>> = HashMap::new();
        for (ei, nodes) in elements {
            for n in nodes {
                let list = by_node.entry(n.index()).or_default();
                if list.last() != Some(&ei) {
                    list.push(ei);
                }
            }
        }
        Self { by_node }
    }

    /// 節点 `node` に接続する線材要素の添字（接続がなければ空）。
    pub fn indices_at(&self, node: NodeId) -> &[usize] {
        self.by_node
            .get(&node.index())
            .map(|v| v.as_slice())
            .unwrap_or(&[])
    }

    /// 節点 `node` に接続する線材要素（添字を解決したもの）。
    pub fn elements_at<'a>(
        &'a self,
        model: &'a Model,
        node: NodeId,
    ) -> impl Iterator<Item = &'a ElementData> + Clone + 'a {
        self.indices_at(node)
            .iter()
            .filter_map(move |&ei| model.elements.get(ei))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::dof::Dof6Mask;
    use crate::ids::{ElemId, SectionId};
    use crate::model::{EndCondition, ForceRegime, LocalAxis, Node};

    fn node(id: u32) -> Node {
        Node {
            id: NodeId(id),
            coord: [id as f64 * 1000.0, 0.0, 0.0],
            restraint: Dof6Mask::FREE,
            mass: None,
            story: None,
            support_spring: None,
        }
    }

    fn elem(id: u32, kind: ElementKind, nodes: &[u32]) -> ElementData {
        ElementData {
            id: ElemId(id),
            kind,
            nodes: nodes.iter().map(|&n| NodeId(n)).collect(),
            section: Some(SectionId(0)),
            local_axis: LocalAxis {
                ref_vector: [0.0, 1.0, 0.0],
            },
            end_cond: [EndCondition::Fixed, EndCondition::Fixed],
            force_regime: ForceRegime::default(),
            rigid_zone: Default::default(),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            plastic_zone: None,
            spring: None,
        }
    }

    fn model() -> Model {
        Model {
            nodes: (0..4).map(node).collect(),
            elements: vec![
                elem(0, ElementKind::Beam, &[0, 1]),
                elem(1, ElementKind::Beam, &[1, 2]),
                elem(2, ElementKind::Wall, &[0, 1, 2, 3]),
                elem(3, ElementKind::Beam, &[3]),
            ],
            ..Default::default()
        }
    }

    #[test]
    fn 線材の添字と部材を接続先ごとに入力順で返す() {
        let mut m = model();
        m.elements[0].id = ElemId(8);
        let adj = NodeAdjacency::build(&m);
        assert_eq!(adj.indices_at(NodeId(0)), &[0]);
        assert_eq!(adj.indices_at(NodeId(1)), &[0, 1], "共有節点は 2 本");
        assert_eq!(adj.indices_at(NodeId(2)), &[1]);
        assert!(
            adj.indices_at(NodeId(3)).is_empty(),
            "壁・単節点要素は入らない"
        );
        let ids: Vec<_> = adj.elements_at(&m, NodeId(1)).map(|e| e.id).collect();
        assert_eq!(ids, [ElemId(8), ElemId(1)]);
        assert!(adj.indices_at(NodeId(99)).is_empty());
        assert_eq!(adj.elements_at(&m, NodeId(99)).count(), 0);
    }

    #[test]
    fn 自重用は単節点や中間節点を含め同じ部材を一度だけ拾う() {
        let mut m = model();
        m.elements.push(elem(4, ElementKind::Beam, &[1, 2, 3, 1]));
        m.elements.push(elem(5, ElementKind::Brace, &[1, 3]));
        let adj = NodeAdjacency::self_weight(&m);
        assert_eq!(adj.indices_at(NodeId(1)), [0, 1, 4]);
        assert_eq!(adj.indices_at(NodeId(3)), [3, 4]);
        assert!(NodeAdjacency::primary_frame(&m)
            .indices_at(NodeId(3))
            .is_empty());
    }
}
