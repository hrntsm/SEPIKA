//! 3D ビューの立体グリッド（通り芯 × 階レベル）の描画と、格子点へのスナップ。
//!
//! 通り芯は構造計算に用いない識別用のデータだが、モデリングの下敷きとしては有用で
//! ある。通りと階が決まっていれば柱・大梁を置く位置は格子点に限られるため、そこへ
//! スナップできると節点を 1 つずつ作らずに部材を引ける。
//!
//! # 何を描くか
//!
//! **各レベルの平面格子だけ**を描き、鉛直線は描かない。鉛直線は柱と重なる位置に
//! 引かれるため、柱のある架構では情報が増えず線だけが増える。通り名は最下レベルの
//! 端にだけ添える（全レベルに繰り返すと文字だらけになる）。
//!
//! # スナップの規則
//!
//! 格子点（通りの交点 × 階レベル）をピックの候補に加え、**既存節点を優先**する。
//! 同じ位置に節点を重ねて作ると、見た目では気づけない二重節点ができるためである。
//! 節点のない格子点を選んだ場合は、部材の生成と同じ 1 回の undo で節点も作る。

use sepika_core::frame_gen::{space_grid, GridLine, SpaceGrid};
use sepika_core::model::Model;
pub use sepika_edit::grid_member::SnapPoint;

use super::Projector;
use crate::theme;

/// 格子点のピック許容距離 [px]（既存節点のピックと同じ）。
pub const GRID_PICK_THRESHOLD: f32 = 10.0;

/// 立体グリッドを描けるか（通り芯と階の両方があるか）。
pub fn has_grid(model: &Model) -> bool {
    !space_grid(model).is_empty()
}

/// 平面格子を描く（各レベルの X 通り・Y 通りの線と、最下レベルの通り名）。
pub fn draw(painter: &egui::Painter, proj: &Projector, model: &Model) {
    let grid = space_grid(model);
    if grid.is_empty() {
        return;
    }
    let (x0, x1) = span(&grid.x_lines);
    let (y0, y1) = span(&grid.y_lines);
    let stroke = egui::Stroke::new(1.0_f32, theme::GRAY_300);
    for lv in &grid.levels {
        let z = lv.elevation;
        for gx in &grid.x_lines {
            let seg = [
                proj.project([gx.coord, y0, z]),
                proj.project([gx.coord, y1, z]),
            ];
            painter.line_segment(seg, stroke);
        }
        for gy in &grid.y_lines {
            let seg = [
                proj.project([x0, gy.coord, z]),
                proj.project([x1, gy.coord, z]),
            ];
            painter.line_segment(seg, stroke);
        }
    }

    let Some(base) = grid.levels.first() else {
        return;
    };
    let z = base.elevation;
    let pad = ((x1 - x0).max(y1 - y0) * 0.04).max(500.0);
    let font = egui::FontId::proportional(11.0);
    for gx in &grid.x_lines {
        painter.text(
            proj.project([gx.coord, y0 - pad, z]),
            egui::Align2::CENTER_CENTER,
            &gx.name,
            font.clone(),
            theme::GRAY_600,
        );
    }
    for gy in &grid.y_lines {
        painter.text(
            proj.project([x0 - pad, gy.coord, z]),
            egui::Align2::CENTER_CENTER,
            &gy.name,
            font.clone(),
            theme::GRAY_600,
        );
    }
}

/// 格子線列の両端の座標（昇順に並んでいる前提。空なら 0）。
fn span(lines: &[GridLine]) -> (f64, f64) {
    let lo = lines.first().map(|l| l.coord).unwrap_or(0.0);
    let hi = lines.last().map(|l| l.coord).unwrap_or(0.0);
    (lo, hi)
}

/// クリック位置を、既存節点または格子点へスナップする。
///
/// 既存節点が許容距離内にあればそれを優先し、無ければ格子点を探す。どちらも
/// 見つからなければ `None`。
pub fn pick(
    model: &Model,
    proj: &Projector,
    pts: &[egui::Pos2],
    node_visible: &[bool],
    click: egui::Pos2,
) -> Option<SnapPoint> {
    if let Some((i, d)) = super::pick::pick_nearest_node(pts, node_visible, click) {
        if d <= GRID_PICK_THRESHOLD {
            return Some(SnapPoint::Node(model.nodes[i].id));
        }
    }
    nearest_grid_point(&space_grid(model), proj, click).map(SnapPoint::Grid)
}

/// 画面上でクリック位置にもっとも近い格子点の座標（許容距離内のみ）。
fn nearest_grid_point(grid: &SpaceGrid, proj: &Projector, click: egui::Pos2) -> Option<[f64; 3]> {
    let mut best: Option<([f64; 3], f32)> = None;
    for p in grid.points() {
        let d = (proj.project(p) - click).length();
        if d <= GRID_PICK_THRESHOLD && best.is_none_or(|(_, bd)| d < bd) {
            best = Some((p, d));
        }
    }
    best.map(|(p, _)| p)
}

#[cfg(test)]
mod tests {
    use super::*;
    use sepika_core::frame_gen::{frame_model, FrameSpec};

    #[test]
    fn test_grid_requires_axes() {
        assert!(has_grid(&frame_model(&FrameSpec::default()).unwrap()));
        assert!(!has_grid(&Model::default()));
    }
}
