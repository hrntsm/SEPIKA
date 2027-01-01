//! 層・全体の応答量算定。
//!
//! - [`compute_story_drift`] — 層間変位
//! - [`story_heights`] — 階高（elevation の隣接差分）
//! - [`max_story_drift_angle`] — 全層の最大層間変形角
//! - [`story_reference_node`] — 階を代表する節点（剛床マスター、なければ最重量節点）
//! - [`get_roof_disp`] / [`get_roof_dof`] — 屋根（最上階の代表節点）の変位・DOF

use crate::statics::analysis::SeismicDir;
use sepika_core::dof::DofMap;
use sepika_core::ids::NodeId;
use sepika_core::model::{Model, Story};

/// 階を代表する節点。
///
/// 剛床がある階はマスター、なければ質量最大の節点（同点は ID 最小）を返す。
/// 代表を採れない階は `None`。
pub fn story_reference_node(model: &Model, story: &Story) -> Option<NodeId> {
    if let Some(dia) = model.diaphragms_of(story.id).next() {
        return Some(dia.master);
    }
    story
        .node_ids
        .iter()
        .filter_map(|nid| model.nodes.get(nid.index()))
        .max_by(|a, b| {
            let ma = a.mass.map(|m| m[0]).unwrap_or(0.0);
            let mb = b.mass.map(|m| m[0]).unwrap_or(0.0);
            ma.total_cmp(&mb).then(b.id.0.cmp(&a.id.0))
        })
        .map(|n| n.id)
}

/// 層間変位を階の代表節点の水平変位差から求める。
///
/// 代表がない／拘束済みの階は変位 0 とみなす。
pub(crate) fn compute_story_drift(
    model: &Model,
    dofmap: &DofMap,
    total_disp: &[f64],
    dir: SeismicDir,
) -> Vec<f64> {
    story_drifts_by(model, dir, |node, axis| {
        dofmap
            .active(node.index() * 6 + axis)
            .and_then(|a| total_disp.get(a as usize).copied())
    })
}

/// 各層の上下階の代表節点の変位差 \[mm\]。指定方向の節点変位 \[mm\] を取得できない場合は 0 とする。
pub fn story_drifts_by(
    model: &Model,
    dir: SeismicDir,
    displacement: impl Fn(NodeId, usize) -> Option<f64>,
) -> Vec<f64> {
    let dir_idx = dir.horizontal_index();
    let disp_of = |sid: sepika_core::ids::StoryId| -> f64 {
        model
            .stories
            .get(sid.index())
            .and_then(|story| story_reference_node(model, story))
            .and_then(|node| displacement(node, dir_idx))
            .unwrap_or(0.0)
    };
    model
        .layers()
        .iter()
        .map(|l| disp_of(l.top) - disp_of(l.bottom))
        .collect()
}

/// 各層の階高 [mm]（[`sepika_core::model::Layer::height`]）。
/// 逆転・重複入力による非正値は 0 とする（層間変形角の算定では 0 除算を避けるため
/// [`max_story_drift_angle`] 側で高さ 0 の層を判定対象外にする）。
pub(crate) fn story_heights(model: &Model) -> Vec<f64> {
    model.layers().iter().map(|l| l.height.max(0.0)).collect()
}

fn drift_angle_rad(drift_mm: f64, height_mm: f64) -> f64 {
    drift_mm / height_mm
}

impl super::CapacityPoint {
    /// 代表節点の符号付き層間変形角 \[rad\]。層番号は下から0始まり。欠測・無効階高は None。
    pub fn story_angle_rad(&self, layer: &sepika_core::model::Layer) -> Option<f64> {
        let drift_mm = *self.story_drift.get(layer.index)?;
        if !layer.height.is_finite() || layer.height <= 0. {
            return None;
        }
        let angle = drift_angle_rad(drift_mm, layer.height);
        angle.is_finite().then_some(angle)
    }
}

/// 全層の最大層間変形角 [rad]（|層間変位| / 階高 の最大値）。
/// 階高 0 以下の層（標高の逆転・重複入力）は判定対象外とする。
pub(crate) fn max_story_drift_angle(drifts: &[f64], heights: &[f64]) -> f64 {
    drifts
        .iter()
        .zip(heights.iter())
        .filter(|(_, &h)| h > 0.0)
        .map(|(&d, &h)| drift_angle_rad(d, h).abs())
        .fold(0.0_f64, f64::max)
}

pub(crate) fn get_roof_disp(
    total_disp: &[f64],
    model: &Model,
    dofmap: &DofMap,
    dir: SeismicDir,
) -> f64 {
    get_roof_dof(model, dofmap, dir)
        .and_then(|idx| total_disp.get(idx))
        .copied()
        .unwrap_or(0.0)
}

pub(crate) fn get_roof_dof(model: &Model, dofmap: &DofMap, dir: SeismicDir) -> Option<usize> {
    let dir_idx = dir.horizontal_index();
    if let Some(story) = model.stories.last() {
        if let Some(node) = story_reference_node(model, story) {
            let g = node.index() * 6 + dir_idx;
            return dofmap.active(g).map(|a| a as usize);
        }
    }
    None
}
