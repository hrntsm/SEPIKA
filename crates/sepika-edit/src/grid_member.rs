//! 既存節点・格子点を指定した梁の追加。

use crate::{AddMember, AddNode, CompositeCommand, EditCommand};
use sepika_core::dof::Dof6Mask;
use sepika_core::geom::{default_local_ref_vector, is_vertical_pair};
use sepika_core::ids::{ElemId, NodeId};
use sepika_core::model::{ElementData, ElementKind, EndCondition, ForceRegime, LocalAxis, Model};

/// 格子点は手入力の重複確認より広い範囲で既存節点にまとめる。
const NODE_MERGE_TOL_MM: f64 = 1.0;

/// 梁の端点。格子点の座標は全体座標系 \[mm\]。
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum SnapPoint {
    /// 既存の節点。
    Node(NodeId),
    /// 節点のない格子点（部材の生成とあわせて節点を作る）。
    Grid([f64; 3]),
}

/// スナップ点を節点 ID へ解決する。節点のない格子点は `pending` へ積み、
/// [`AddNode`] が末尾へ追加したときの ID を先に返す。
///
/// 既存節点と同じ座標の格子点はその節点を使い回し、二重節点を作らない。
/// `pending` 内の重複も同じ規則で畳む。
fn resolve(model: &Model, pending: &mut Vec<[f64; 3]>, point: SnapPoint) -> NodeId {
    let c = match point {
        SnapPoint::Node(n) => return n,
        SnapPoint::Grid(c) => c,
    };
    if let Some(n) = model.nodes.iter().find(|n| same_coord(n.coord, c)) {
        return n.id;
    }
    if let Some(i) = pending.iter().position(|p| same_coord(*p, c)) {
        return NodeId((model.nodes.len() + i) as u32);
    }
    pending.push(c);
    NodeId((model.nodes.len() + pending.len() - 1) as u32)
}

/// 2 点が同じ位置か（[`NODE_MERGE_TOL_MM`] 以内）。
fn same_coord(a: [f64; 3], b: [f64; 3]) -> bool {
    (0..3).all(|k| (a[k] - b[k]).abs() <= NODE_MERGE_TOL_MM)
}

/// 各軸の差が 1 mm 以内の節点を再利用し、新規節点と梁をまとめて追加する。
/// 同一節点になるときは None、異なるときはコマンドと追加予定の部材 ID を返す。
pub fn beam_command(
    model: &Model,
    a: SnapPoint,
    b: SnapPoint,
) -> Option<(CompositeCommand, ElemId)> {
    let mut pending: Vec<[f64; 3]> = Vec::new();
    let na = resolve(model, &mut pending, a);
    let nb = resolve(model, &mut pending, b);
    if na == nb {
        return None;
    }
    let ref_vector = default_local_ref_vector(is_vertical(model, &pending, na, nb));
    let mut children: Vec<Box<dyn EditCommand>> = pending
        .iter()
        .map(|c| {
            Box::new(AddNode {
                coord: *c,
                restraint: Dof6Mask::FREE,
            }) as Box<dyn EditCommand>
        })
        .collect();
    let elem_id = ElemId(model.elements.len() as u32);
    children.push(Box::new(AddMember {
        elem: ElementData {
            id: elem_id,
            kind: ElementKind::Beam,
            nodes: [na, nb].into_iter().collect(),
            section: None,
            local_axis: LocalAxis { ref_vector },
            end_cond: [EndCondition::Fixed, EndCondition::Fixed],
            force_regime: ForceRegime::default(),
            rigid_zone: Default::default(),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            plastic_zone: None,
            spring: None,
        },
    }));
    Some((
        CompositeCommand {
            label: "梁追加".to_string(),
            children,
        },
        elem_id,
    ))
}

/// 材軸が鉛直か（[`is_vertical_pair`] と同規約）。
///
/// まだモデルに無い節点は `pending` 側から座標を引く（`AddNode` は末尾へ追加する
/// ため、`model.nodes.len()` 以降の ID が `pending` の添字に対応する）。
fn is_vertical(model: &Model, pending: &[[f64; 3]], a: NodeId, b: NodeId) -> bool {
    let coord = |n: NodeId| -> Option<[f64; 3]> {
        match model.nodes.get(n.index()) {
            Some(nd) => Some(nd.coord),
            None => pending.get(n.index() - model.nodes.len()).copied(),
        }
    };
    let (Some(ca), Some(cb)) = (coord(a), coord(b)) else {
        return false;
    };
    is_vertical_pair(ca, cb)
}

#[cfg(test)]
mod tests {
    use super::*;
    use sepika_core::frame_gen::{frame_model, FrameSpec};

    #[test]
    fn test_beam_between_existing_nodes() {
        let mut model = frame_model(&FrameSpec::default()).unwrap();
        let n_nodes = model.nodes.len();
        let n_elems = model.elements.len();
        let (cmd, id) = beam_command(
            &model,
            SnapPoint::Node(NodeId(0)),
            SnapPoint::Node(NodeId(5)),
        )
        .expect("別の節点なので梁を作れる");
        cmd.apply(&mut model);
        assert_eq!(model.nodes.len(), n_nodes);
        assert_eq!(model.elements.len(), n_elems + 1);
        assert_eq!(id, ElemId(n_elems as u32));
        assert!(model.validate().is_ok(), "{:?}", model.validate());
    }

    #[test]
    fn test_grid_point_creates_node_in_one_undo() {
        let spec = FrameSpec {
            with_girders: false,
            with_slabs: false,
            ..FrameSpec::default()
        };
        let mut model = frame_model(&spec).unwrap();
        let n_nodes = model.nodes.len();
        let n_elems = model.elements.len();
        let a = SnapPoint::Grid([20000.0, 0.0, 4000.0]);
        let b = SnapPoint::Grid([20000.0, 6000.0, 4000.0]);
        let (cmd, _) = beam_command(&model, a, b).unwrap();
        let inverse = cmd.apply(&mut model);
        assert_eq!(model.nodes.len(), n_nodes + 2);
        assert_eq!(model.elements.len(), n_elems + 1);
        assert!(model.validate().is_ok(), "{:?}", model.validate());

        inverse.apply(&mut model);
        assert_eq!(model.nodes.len(), n_nodes);
        assert_eq!(model.elements.len(), n_elems);
        assert!(model.validate().is_ok(), "{:?}", model.validate());
    }

    #[test]
    fn test_grid_point_reuses_existing_node() {
        let mut model = frame_model(&FrameSpec::default()).unwrap();
        let n_nodes = model.nodes.len();
        let c0 = model.nodes[0].coord;
        let (cmd, _) = beam_command(
            &model,
            SnapPoint::Grid(c0),
            SnapPoint::Grid([20000.0, 0.0, 4000.0]),
        )
        .unwrap();
        cmd.apply(&mut model);
        assert_eq!(model.nodes.len(), n_nodes + 1, "重なる 1 点は再利用する");
        let elem = model.elements.last().unwrap();
        assert_eq!(elem.nodes[0], NodeId(0));
    }

    #[test]
    fn test_same_point_is_rejected() {
        let model = frame_model(&FrameSpec::default()).unwrap();
        assert!(beam_command(
            &model,
            SnapPoint::Node(NodeId(0)),
            SnapPoint::Node(NodeId(0))
        )
        .is_none());
        let c0 = model.nodes[0].coord;
        assert!(beam_command(&model, SnapPoint::Node(NodeId(0)), SnapPoint::Grid(c0)).is_none());
    }

    #[test]
    fn test_vertical_member_uses_x_reference() {
        let mut model = frame_model(&FrameSpec::default()).unwrap();
        let (cmd, id) = beam_command(
            &model,
            SnapPoint::Grid([20000.0, 0.0, 4000.0]),
            SnapPoint::Grid([20000.0, 0.0, 7500.0]),
        )
        .unwrap();
        cmd.apply(&mut model);
        assert_eq!(
            model.elements[id.index()].local_axis.ref_vector,
            [1.0, 0.0, 0.0]
        );

        let (cmd, id) = beam_command(
            &model,
            SnapPoint::Grid([20000.0, 0.0, 4000.0]),
            SnapPoint::Grid([20000.0, 6000.0, 4000.0]),
        )
        .unwrap();
        cmd.apply(&mut model);
        assert_eq!(
            model.elements[id.index()].local_axis.ref_vector,
            [0.0, 0.0, 1.0]
        );
        assert!(model.validate().is_ok(), "{:?}", model.validate());
    }

    #[test]
    fn 格子点は各軸差が一ミリ以内なら同じ節点とする() {
        let model = Model::default();
        let start = SnapPoint::Grid([0.0; 3]);
        assert!(beam_command(&model, start, SnapPoint::Grid([1.0, -1.0, 1.0])).is_none());
        assert!(beam_command(&model, start, SnapPoint::Grid([1.01, 0.0, 0.0])).is_some());
    }
}
