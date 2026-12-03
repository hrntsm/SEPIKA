//! UI 描画用の代表応答記録と層間変形角の集計。
//!
//! - [`prepare_history`] — 記録方向と節点の選択
//! - [`record_history_step`] — 1 ステップ分の代表応答記録
//! - [`update_story_drift`] — 層間変形角（各層最大値）の更新

use super::config::GroundMotion;
use super::result::ResponseHistory;
use sepika_core::dof::{DofMap, DOF_PER_NODE};
use sepika_core::model::Model;

/// 記録方向と節点を選び、空の代表応答履歴と方向別の合計質量を返す。
/// `m_r` は X・Y 順の質量行列と影響ベクトルの積。
pub(super) fn prepare_history(
    model: &Model,
    dofmap: &DofMap,
    wave: &GroundMotion,
    m_r: [&[f64]; 2],
) -> (ResponseHistory, f64) {
    let sum_x: f64 = wave.accel_x.iter().map(|v| v.abs()).sum();
    let record_dir_y = wave
        .accel_y
        .as_ref()
        .is_some_and(|accel_y| accel_y.iter().map(|v| v.abs()).sum::<f64>() > sum_x);
    let dir_idx = usize::from(record_dir_y);
    let history = ResponseHistory {
        node: pick_record_node(model, dofmap, dir_idx),
        record_dir_y,
        ..Default::default()
    };
    let mut mass = 0.0;
    for ni in 0..model.nodes.len() {
        if let Some(a) = dofmap.active(ni * DOF_PER_NODE + dir_idx) {
            mass += m_r[dir_idx][a as usize];
        }
    }
    (history, mass)
}

/// 記録節点を選ぶ: 記録方向（`dir_idx`: 0=X, 1=Y）が自由な節点のうち
/// 最も標高(Z)が高いもの。
fn pick_record_node(
    model: &Model,
    dofmap: &DofMap,
    dir_idx: usize,
) -> Option<sepika_core::ids::NodeId> {
    model
        .nodes
        .iter()
        .filter(|n| {
            dofmap
                .active(n.id.index() * DOF_PER_NODE + dir_idx)
                .is_some()
        })
        .max_by(|a, b| {
            a.coord[2]
                .partial_cmp(&b.coord[2])
                .unwrap_or(std::cmp::Ordering::Equal)
        })
        .map(|n| n.id)
}

/// 層の上端・下端それぞれの代表節点（その階の所属節点の先頭）。
///
/// 下端が基部の階であっても同じ規則で引く。
fn layer_end_nodes(
    model: &Model,
    layer: &sepika_core::model::Layer,
) -> (
    Option<sepika_core::ids::NodeId>,
    Option<sepika_core::ids::NodeId>,
) {
    let first_of = |sid: sepika_core::ids::StoryId| {
        model
            .stories
            .get(sid.index())
            .and_then(|s| s.node_ids.first().copied())
    };
    (first_of(layer.top), first_of(layer.bottom))
}

/// 最上層の現在の層間変形角（符号付き、記録方向 `dir_idx`）。層が未定義なら 0。
fn current_top_drift(model: &Model, dofmap: &DofMap, u_free: &[f64], dir_idx: usize) -> f64 {
    let layers = model.layers();
    let Some(layer) = layers.last() else {
        return 0.0;
    };
    if layer.height <= 0.0 {
        return 0.0;
    }
    let (top, bot) = layer_end_nodes(model, layer);
    if let (Some(tn), Some(bn)) = (top, bot) {
        (node_disp(u_free, dofmap, tn, dir_idx) - node_disp(u_free, dofmap, bn, dir_idx))
            / layer.height
    } else {
        0.0
    }
}

/// 1 ステップ分の代表応答を記録する。
/// `rmr` は記録方向の合計質量、`ma_free` は自由 DOF 空間の相対慣性力。
/// `ground_accel` は X・Y 順の地動加速度 [mm/s²]。
pub(super) fn record_history_step(
    history: &mut ResponseHistory,
    model: &Model,
    dofmap: &DofMap,
    rmr: f64,
    u_free: &[f64],
    ma_free: &[f64],
    ground_accel: (f64, f64),
) {
    let dir_idx = usize::from(history.record_dir_y);
    let (x, y) = ground_accel;
    let xg = if history.record_dir_y { y } else { x };
    let disp = history
        .node
        .map(|n| node_disp(u_free, dofmap, n, dir_idx))
        .unwrap_or(0.0);
    history.node_disp.push(disp);
    let mut sum_ma = 0.0;
    for ni in 0..model.nodes.len() {
        if let Some(a) = dofmap.active(ni * DOF_PER_NODE + dir_idx) {
            sum_ma += ma_free.get(a as usize).copied().unwrap_or(0.0);
        }
    }
    history.base_shear.push(-(sum_ma + xg * rmr));
    history
        .top_drift_angle
        .push(current_top_drift(model, dofmap, u_free, dir_idx));
}

/// 層間変形角を更新する（各層の最大値を追跡）。X 方向の水平変位差／階高。
pub(super) fn update_story_drift(
    model: &Model,
    dofmap: &DofMap,
    u_free: &[f64],
    story_drift_angle: &mut [f64],
) {
    for layer in model.layers() {
        let Some(slot) = story_drift_angle.get_mut(layer.index) else {
            break;
        };
        if layer.height <= 0.0 {
            continue;
        }
        let (top, bot) = layer_end_nodes(model, &layer);
        if let (Some(tn), Some(bn)) = (top, bot) {
            let du = (node_disp(u_free, dofmap, tn, 0) - node_disp(u_free, dofmap, bn, 0)).abs();
            let angle = du / layer.height;
            if angle > *slot {
                *slot = angle;
            }
        }
    }
}

/// 節点の並進自由度 `dir_idx`（0=X, 1=Y, 2=Z）の相対変位を返す。
fn node_disp(
    u_free: &[f64],
    dofmap: &DofMap,
    node_id: sepika_core::ids::NodeId,
    dir_idx: usize,
) -> f64 {
    let ni = node_id.index();
    let g = ni * DOF_PER_NODE + dir_idx;
    if let Some(a) = dofmap.active(g) {
        u_free[a as usize]
    } else {
        0.0
    }
}
