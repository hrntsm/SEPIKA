//! 検定比図（部材検定・節点検定の検定比による着色）の描画。
//!
//! 部材・節点は [`theme::check_ratio_color`] の連続グラデーション
//! （≤0.8 淡緑→緑／≤1.0 黄→アンバー／>1.0 赤=NG）で着色する。判定境界
//! （0.8／1.0）では検定表（`design_view.rs`）の3色規約と同じ色相へ切り替わる
//! ため、表と3Dビューの見え方は判定レベルの粒度で一貫する。
//!
//! 数値ラベルは全部材に出すと過密で読めなくなるため、既定では注意域以上
//! （検定比 ≥ [`LABEL_MIN_RATIO`]）の部材にのみ表示し、それ未満は色の濃淡
//! だけで余裕度を示す（`app.ui.view.check_ratio_label_all` で全表示に切り替え可能）。
//!
//! 着色対象は [`CheckRatioFilter`]（最大＝全式の max、または特定の検定式のみ）で
//! 切り替えられ、部材内の検定位置ごとに正方形マーカーを重ねる「位置別マーカー」、
//! ホバー時に位置×式の内訳を見せるツールチップも提供する。
//!
//! 検定不能（[`CheckOutcome::Skipped`]）の位置は、検定式フィルタ適用後は
//! いずれも `None`（対象外）として扱う。
//! 未検定位置を含む部材は、他位置の適合値へ集約せずグレーで表示する。
//! 確認済みのNGがある場合は、そのNGと未検定位置の存在を表示する。

use crate::app::design_batch::{CheckTarget, Envelope};
use sepika_design_jp::design_batch::governing_column_assumption;
use sepika_design_jp::ratio_for_filter;
#[cfg(test)]
use sepika_design_jp::CheckResult;
use std::collections::HashMap;

use crate::app::{App, MemberChecks};
use crate::theme;
use sepika_core::ids::{ElemId, NodeId};
use sepika_design_jp::{joint_wiring::JointCheck, steel_route_two::PositionCheck};
use sepika_design_jp::{CheckComponent, CheckKind, CheckOutcome};

use super::CheckRatioFilter;

/// 部材中点の数値ラベルを表示する下限の検定比（注意域の境界）。
/// これ未満の部材はラベルを描かず、色のグラデーション
/// （[`theme::check_ratio_color`]）だけで余裕度を示す。
pub(super) const LABEL_MIN_RATIO: f64 = 0.8;

/// `CheckKind` の定義順で、フィルタ選択肢・ツールチップの列順を揃える。
const ALL_KINDS: [CheckKind; 7] = [
    CheckKind::Bending,
    CheckKind::Shear,
    CheckKind::Bond,
    CheckKind::AxialBending,
    CheckKind::Axial,
    CheckKind::Deflection,
    CheckKind::Provision,
];

/// 与えられた検定結果群の `components` に実際に現れる `CheckKind` を、定義順で
/// 重複なく返す（純粋関数）。ツールバーの検定式フィルタ選択肢・ツールチップの
/// 列を「結果に現れる式だけ」に絞るために使う（RC モデルで「軸」等の無関係な
/// 選択肢が並ばないようにする）。
pub(super) fn available_check_kinds<'a, I>(components_iter: I) -> Vec<CheckKind>
where
    I: IntoIterator<Item = &'a [CheckComponent]>,
{
    let mut present = [false; ALL_KINDS.len()];
    for comps in components_iter {
        for c in comps {
            if let Some(idx) = ALL_KINDS.iter().position(|k| *k == c.kind) {
                present[idx] = true;
            }
        }
    }
    ALL_KINDS
        .iter()
        .copied()
        .zip(present)
        .filter_map(|(k, p)| p.then_some(k))
        .collect()
}

/// 部材中点に数値ラベルを描くかを判定する（純粋関数）。
///
/// 既定（`label_all == false`）では注意域以上（検定比 ≥ [`LABEL_MIN_RATIO`]）
/// の部材のみ描き、それ未満は色のグラデーションだけで表す（全部材に数値を
/// 出すと3Dビュー上で文字が重なり読めなくなるため）。`label_all == true`
/// なら検定比によらず常に描く。
pub(super) fn should_label(ratio: f64, label_all: bool) -> bool {
    label_all || ratio >= LABEL_MIN_RATIO
}

/// 節点検定マーカー（ひし形）の半径 [px]。OK 判定用。
pub(super) const NODE_MARKER_RADIUS: f32 = 7.0;
/// 節点検定マーカーの半径 [px]。NG は一回り大きくして目立たせる。
pub(super) const NODE_MARKER_RADIUS_NG: f32 = 9.0;
/// 節点検定のホバー判定しきい値 [px]（マーカーより少し広く取る）。
pub(super) const NODE_HOVER_THRESHOLD: f32 = 10.0;

pub(super) struct CheckView<'a> {
    pub app: &'a App,
    pub state: Result<(), String>,
}
#[cfg(test)]
fn checked_view(app: &App) -> CheckView<'_> {
    CheckView {
        app,
        state: app.require_design_input(),
    }
}

/// ホバー位置に最も近い「検定結果を持つ節点」を返す（`(節点 index, 距離)`）。
///
/// 部材のホバー判定（`pick_nearest_member`）と同じ方針で、しきい値の判定は
/// 呼び出し側が行う。検定結果を持たない節点は候補にしない。
///
/// ホバー判定は毎フレーム走るため、検定を持つ節点は先に集合へ集めてから走査する
/// （節点ごとに検定リストを線形探索すると O(節点数 × 検定数) になる）。
pub(super) fn pick_nearest_checked_node(
    view: &CheckView<'_>,
    pts: &[egui::Pos2],
    pos: egui::Pos2,
    frame_filter: super::FrameFilter,
    scope: crate::app::CheckScope,
) -> Option<(usize, f32)> {
    view.state.as_ref().ok()?;
    let app = view.app;
    let results = app.session.core.scoped.results.as_ref()?;
    let checked: std::collections::HashSet<NodeId> = results
        .frames(scope)
        .flat_map(|(_, frame)| {
            frame
                .joint_checks
                .iter()
                .map(|j| j.node)
                .chain(frame.wall_checks.iter().filter_map(|w| w.node))
        })
        .collect();
    let mut best: Option<(usize, f32)> = None;
    for (idx, node) in app.session.core.model.nodes.iter().enumerate() {
        if idx >= pts.len() || !checked.contains(&node.id) || !frame_filter.shows_node(idx) {
            continue;
        }
        let d = pts[idx].distance(pos);
        if best.is_none_or(|(_, bd)| d < bd) {
            best = Some((idx, d));
        }
    }
    best
}

/// 節点 `node` の検定詳細（種別・検定比・判定・根拠）をポインタ位置に表示する。
pub(super) fn show_node_check_tooltip(
    ui: &egui::Ui,
    app: &App,
    node: NodeId,
    envelope: &Envelope<'_>,
) {
    let Some(results) = app.session.core.scoped.results.as_ref() else {
        return;
    };
    if results.check_all_combinations {
        show_envelope_tooltip(ui, results, envelope, CheckTarget::Joint(node));
        return;
    }
    let rows: Vec<&JointCheck> = results
        .joint_checks
        .iter()
        .filter(|j| j.node == node)
        .collect();
    let wall_rows: Vec<_> = results
        .wall_checks
        .iter()
        .filter(|w| w.node == Some(node))
        .cloned()
        .collect();
    if rows.is_empty() && wall_rows.is_empty() {
        return;
    }
    #[allow(deprecated)]
    egui::show_tooltip_at_pointer(
        ui.ctx(),
        ui.layer_id(),
        egui::Id::new("node_check_tooltip"),
        |ui| {
            ui.label(format!("節点 {}", node.0));
            crate::design_view::wall_checks_ui(ui, &wall_rows);
            egui::Grid::new("node_check_tooltip_grid")
                .striped(true)
                .show(ui, |ui| {
                    ui.strong("種別");
                    ui.strong("検定比");
                    ui.strong("判定");
                    ui.strong("根拠");
                    ui.end_row();
                    for j in rows {
                        ui.label(&j.label);
                        match &j.outcome {
                            CheckOutcome::Checked(cr)
                                if sepika_design_jp::checked_ratio(cr).is_none() =>
                            {
                                ui.label("-");
                                ui.colored_label(theme::GRAY_600, "未評価");
                                ui.label(crate::app::INVALID_CHECK_COMPONENTS);
                            }
                            CheckOutcome::Checked(cr) => {
                                ui.label(format!(
                                    "{:.2}",
                                    sepika_design_jp::checked_ratio(cr).unwrap()
                                ));
                                if !sepika_design_jp::evaluate_check(cr).complete {
                                    ui.colored_label(theme::PARETO_RED, "NG（未評価あり）");
                                } else if j.is_reference() {
                                    ui.colored_label(theme::GRAY_600, "参考");
                                } else if cr.ok() {
                                    ui.colored_label(theme::GOOD_GREEN, "OK");
                                } else {
                                    ui.colored_label(theme::PARETO_RED, "NG");
                                }
                                let mut detail = cr.basis.clone();
                                if let Some(scope) =
                                    j.seismic_scope.as_ref().map(|s| s.description())
                                {
                                    detail.push_str(" / ");
                                    detail.push_str(scope);
                                }
                                for c in &cr.components {
                                    if !c.detail.is_empty() {
                                        detail.push_str(" / ");
                                        detail.push_str(&c.detail);
                                    }
                                }
                                ui.label(detail);
                            }
                            CheckOutcome::Skipped { reason } => {
                                ui.label("-");
                                let status = if j.is_hoop_recommendation() {
                                    "算定値"
                                } else {
                                    "検定不能"
                                };
                                ui.colored_label(theme::GRAY_600, status);
                                if let Some(scope) = &j.seismic_scope {
                                    ui.label(format!("{}\n{reason}", scope.description()));
                                } else {
                                    ui.label(reason);
                                }
                            }
                        }
                        ui.end_row();
                    }
                });
        },
    );
}

/// 部材中点ラベルの文字列を組み立てる（純粋関数）。支配式が分かる場合
/// （フィルタ=最大かつ components が非空）は「1.13 せん断」のように併記し、
/// それ以外（フィルタ=特定式、または components が空の部材）は数値のみ。
pub(super) fn mid_label_text(ratio: f64, dominant: Option<CheckKind>) -> String {
    match dominant {
        Some(k) => format!("{:.2} {}", ratio, k.label()),
        None => format!("{:.2}", ratio),
    }
}

/// 部材 `elem_id` の全検定位置（`xi` 昇順）を返す（純粋関数。ホバー詳細
/// ツールチップの表データ生成に使う）。`member_checks` は部材単位に
/// グループ化済みのため、線形走査ではなく直接引ける。
pub(super) fn elem_check_positions(
    member_checks: &[MemberChecks],
    elem_id: ElemId,
) -> &[PositionCheck] {
    member_checks
        .iter()
        .find(|m| m.elem == elem_id)
        .map(|m| m.positions.as_slice())
        .unwrap_or(&[])
}

/// ホバー詳細ツールチップの1行分（1検定位置）の判定表示。
pub(super) enum RowVerdict {
    Ok,
    Ng,
    NgUnrated,
    /// 検定不能（理由）。
    Skipped(String),
}

/// ホバー詳細ツールチップの1行分（1検定位置）のデータ。
pub(super) struct TooltipRow {
    /// 検定位置 xi ∈ [0,1]
    pub xi: f64,
    /// 列（`kinds`）に対応する検定比。該当式がない列・検定不能の行は `None`。
    pub values: Vec<Option<f64>>,
    pub verdict: RowVerdict,
}

/// 部材1本分の「位置×式」ツールチップ表データを生成する（純粋関数）。
/// `positions` は当該部材の全検定位置（[`elem_check_positions`] の戻り値）。
///
/// 戻り値は `(列に出す式の集合＝出現順の CheckKind, 各行データ)`。
/// 検定不能（[`CheckOutcome::Skipped`]）の位置は列の判定には寄与せず
/// （`available_check_kinds` には含めない）、行の判定は
/// [`RowVerdict::Skipped`] になる。
pub(super) fn build_tooltip_rows(positions: &[PositionCheck]) -> (Vec<CheckKind>, Vec<TooltipRow>) {
    let slenderness_reason = positions
        .iter()
        .find_map(|p| p.outcome.rc_column_slenderness_reason());
    let kinds = available_check_kinds(positions.iter().filter_map(|p| match &p.outcome {
        CheckOutcome::Checked(cr) if sepika_design_jp::checked_ratio(cr).is_some() => {
            Some(cr.components.as_slice())
        }
        CheckOutcome::Checked(_) => None,
        CheckOutcome::Skipped { .. } => None,
    }));
    let rows = positions
        .iter()
        .map(|p| match &p.outcome {
            CheckOutcome::Checked(cr) if sepika_design_jp::checked_ratio(cr).is_none() => {
                TooltipRow {
                    xi: p.xi,
                    values: vec![None; kinds.len()],
                    verdict: RowVerdict::Skipped(crate::app::INVALID_CHECK_COMPONENTS.into()),
                }
            }
            CheckOutcome::Checked(cr) => {
                let values = kinds.iter().map(|k| cr.max_ratio_for_kind(*k)).collect();
                TooltipRow {
                    xi: p.xi,
                    values,
                    verdict: if let Some(reason) = slenderness_reason {
                        if cr.ok() {
                            RowVerdict::Skipped(reason.to_owned())
                        } else {
                            RowVerdict::NgUnrated
                        }
                    } else if !sepika_design_jp::evaluate_check(cr).complete {
                        RowVerdict::NgUnrated
                    } else if cr.ok() {
                        RowVerdict::Ok
                    } else {
                        RowVerdict::Ng
                    },
                }
            }
            CheckOutcome::Skipped { reason } => TooltipRow {
                xi: p.xi,
                values: vec![None; kinds.len()],
                verdict: RowVerdict::Skipped(reason.clone()),
            },
        })
        .collect();
    (kinds, rows)
}

/// 検定比図を描く。`pts` は `viewer_panel` で計算済みの節点スクリーン座標
/// （`app.session.core.model.nodes` と同じ順序）。
pub(super) fn draw_check_ratio_with_view<'a>(
    view: &crate::viewer::ViewportState,
    painter: &egui::Painter,
    checks: CheckView<'a>,
    model: &sepika_core::model::Model,
    pts: &[egui::Pos2],
    proj: &super::Projector<'_>,
    frame_filter: super::FrameFilter,
) -> Option<Envelope<'a>> {
    let app = checks.app;
    if let Err(reason) = checks.state {
        painter.text(
            painter.clip_rect().min + egui::vec2(10.0, 10.0),
            egui::Align2::LEFT_TOP,
            reason,
            egui::FontId::proportional(14.0),
            theme::WARN_TEXT,
        );
        return None;
    }
    let results = app.session.core.scoped.results.as_ref()?;
    let filter = view.check_ratio_filter;
    let envelope = results.envelope(view.check_scope, filter);
    let batch = results.check_all_combinations;
    if envelope.failed > 0 {
        painter.text(
            painter.clip_rect().left_bottom() + egui::vec2(10., -10.),
            egui::Align2::LEFT_BOTTOM,
            format!("{} 組合せが未算定・期間未判定", envelope.failed),
            egui::FontId::proportional(14.),
            theme::WARN_TEXT,
        );
    }
    if (batch && envelope.targets.is_empty())
        || !batch
            && results.member_checks.is_empty()
            && results.joint_checks.is_empty()
            && results.wall_checks.is_empty()
    {
        draw_no_result_legend(painter);
        return None;
    }

    if batch {
        let mut offsets = HashMap::new();
        for (&target, max) in &envelope.targets {
            let CheckTarget::Wall(_, _, Some(node), _) = target else {
                continue;
            };
            let Some(idx) = model.nodes.iter().position(|n| n.id == node) else {
                continue;
            };
            if idx >= pts.len() || !frame_filter.shows_node(idx) {
                continue;
            }
            let offset = offsets.entry(node).or_insert(0);
            let value = max
                .displayed()
                .map_or_else(String::new, |(r, _)| format!("{r:.2}"));
            painter.text(
                pts[idx] + egui::vec2(12., 14. * *offset as f32),
                egui::Align2::LEFT_TOP,
                format!("{} {value} {}", target.label(), max.verdict()),
                egui::FontId::proportional(11.),
                theme::GRAY_600,
            );
            *offset += 1;
        }
    }
    for (offset, wall) in results.wall_checks.iter().filter(|_| !batch).enumerate() {
        let Some((idx, _)) = wall.node.and_then(|id| {
            app.session
                .core
                .model
                .nodes
                .iter()
                .enumerate()
                .find(|(_, n)| n.id == id)
        }) else {
            continue;
        };
        if idx >= pts.len() || !frame_filter.shows_node(idx) {
            continue;
        }
        let status = match &wall.outcome {
            CheckOutcome::Checked(cr) => sepika_design_jp::checked_ratio(cr)
                .map_or_else(|| "未評価".into(), |ratio| format!("{ratio:.2}")),
            CheckOutcome::Skipped { .. } => {
                if wall.seismic_target {
                    "未検定".into()
                } else {
                    "対象外".into()
                }
            }
        };
        painter.text(
            pts[idx] + egui::vec2(12.0, 14.0 * offset as f32),
            egui::Align2::LEFT_TOP,
            format!("{} {}", wall.label(), status),
            egui::FontId::proportional(11.0),
            theme::GRAY_600,
        );
    }
    let markers = view.check_ratio_markers;
    let label_all = view.check_ratio_label_all;

    let labels = crate::app::CheckPositionLabels::new(&app.session.core.model);
    let mut elem_ratios = HashMap::new();
    let mut node_ratios = HashMap::new();
    let mut incomplete_nodes = std::collections::HashSet::new();
    for (&target, max) in &envelope.targets {
        match target {
            CheckTarget::Member(id) => {
                if let Some(pair) = max.displayed() {
                    elem_ratios.insert(id, pair);
                }
            }
            CheckTarget::Joint(id) => {
                if max.incomplete {
                    incomplete_nodes.insert(id);
                }
                if let Some(pair) = max.displayed() {
                    node_ratios.insert(id, pair);
                }
            }
            _ => {}
        }
    }
    for elem in &model.elements {
        if !frame_filter.shows(elem.id) {
            continue;
        }
        let Some(maximum) = envelope.targets.get(&CheckTarget::Member(elem.id)) else {
            continue;
        };
        let incomplete = maximum.incomplete;
        let Some(&(ratio, ok)) = elem_ratios.get(&elem.id) else {
            if incomplete && elem.nodes.len() == 2 {
                if let Some([p0, p1]) = super::primary_screen_ends(model, elem, pts, proj) {
                    painter.line_segment([p0, p1], egui::Stroke::new(4.0_f32, theme::GRAY_600));
                    painter.text(
                        p0.lerp(p1, 0.5),
                        egui::Align2::CENTER_BOTTOM,
                        "未検定",
                        egui::FontId::proportional(11.0),
                        theme::GRAY_700,
                    );
                }
            }
            continue;
        };
        let color = theme::check_ratio_color(ratio);

        if elem.kind == sepika_core::model::ElementKind::Wall && elem.nodes.len() >= 3 {
            let poly: Vec<egui::Pos2> = elem
                .nodes
                .iter()
                .filter_map(|n| {
                    let idx = n.index();
                    (idx < pts.len()).then(|| pts[idx])
                })
                .collect();
            if poly.len() == elem.nodes.len() {
                painter.add(egui::Shape::convex_polygon(
                    poly,
                    theme::translucent(color, 70),
                    egui::Stroke::new(2.0_f32, color),
                ));
            }
            continue;
        }

        if elem.nodes.len() < 2 {
            continue;
        }
        let n0 = elem.nodes[0].index();
        let n1 = elem.nodes[1].index();
        if n0 >= pts.len() || n1 >= pts.len() {
            continue;
        }
        let Some([p0, p1]) = super::primary_screen_ends(model, elem, pts, proj) else {
            continue;
        };
        let width = if ok { 4.0_f32 } else { 5.0_f32 };
        painter.line_segment([p0, p1], egui::Stroke::new(width, color));

        if markers {
            for (xi, r) in envelope.markers(elem.id) {
                let mx = p0.x + (p1.x - p0.x) * xi as f32;
                let my = p0.y + (p1.y - p0.y) * xi as f32;
                let mcolor = theme::check_ratio_color(r);
                const MARK: f32 = 7.0;
                let mrect =
                    egui::Rect::from_center_size(egui::pos2(mx, my), egui::vec2(MARK, MARK));
                painter.rect_filled(mrect, 0.0, mcolor);
                painter.rect_stroke(
                    mrect,
                    0.0,
                    egui::Stroke::new(1.0_f32, theme::WHITE),
                    egui::StrokeKind::Middle,
                );
                if r > 1.0 {
                    painter.text(
                        egui::pos2(mrect.max.x + 2.0, mrect.min.y),
                        egui::Align2::LEFT_BOTTOM,
                        format!("{:.2}", r),
                        egui::FontId::proportional(10.0),
                        theme::PARETO_RED,
                    );
                }
            }
        }

        if !should_label(ratio, label_all) {
            continue;
        }

        let Some(winner) = maximum.governing else {
            continue;
        };
        let governing = winner.position;
        let dominant = (filter == CheckRatioFilter::Max).then_some(winner.component.kind);
        let ratio_label = mid_label_text(ratio, dominant);
        let ratio_label = if let Some(name) = governing.and_then(|p| labels.name(elem.id, p.xi)) {
            format!("{name} {ratio_label}")
        } else {
            ratio_label
        };
        let ratio_label = if let Some(index) = winner.index {
            format!("{ratio_label} {}", results.check_name(Some(index)))
        } else {
            ratio_label
        };
        let mid = egui::pos2((p0.x + p1.x) * 0.5, (p0.y + p1.y) * 0.5);
        let (font_size, label_color) = if ok {
            (11.0, theme::GRAY_700)
        } else {
            (12.0, theme::PARETO_RED)
        };
        painter.text(
            mid,
            egui::Align2::CENTER_BOTTOM,
            if incomplete {
                format!("{ratio_label}（未検定あり）")
            } else {
                ratio_label
            },
            egui::FontId::proportional(font_size),
            label_color,
        );
    }

    for (idx, node) in app.session.core.model.nodes.iter().enumerate() {
        if idx >= pts.len() || !frame_filter.shows_node(idx) {
            continue;
        }
        if incomplete_nodes.contains(&node.id) {
            let p = pts[idx];
            let r = NODE_MARKER_RADIUS;
            let diamond = vec![
                egui::pos2(p.x, p.y - r),
                egui::pos2(p.x + r, p.y),
                egui::pos2(p.x, p.y + r),
                egui::pos2(p.x - r, p.y),
            ];
            let known_ng = node_ratios
                .get(&node.id)
                .filter(|(_, ok)| !ok)
                .map(|(ratio, _)| *ratio);
            painter.add(egui::Shape::convex_polygon(
                diamond,
                known_ng.map_or(theme::GRAY_600, theme::check_ratio_color),
                egui::Stroke::new(1.5_f32, theme::VIEW_BG),
            ));
            painter.text(
                p + egui::vec2(r + 2.0, 0.0),
                egui::Align2::LEFT_CENTER,
                known_ng.map_or_else(
                    || "未算定".into(),
                    |ratio| format!("{ratio:.2} NG（未算定あり）"),
                ),
                egui::FontId::proportional(11.0),
                theme::GRAY_700,
            );
            continue;
        }
        let Some(&(ratio, ok)) = node_ratios.get(&node.id) else {
            continue;
        };
        let p = pts[idx];
        let color = theme::check_ratio_color(ratio);
        let r = if ok {
            NODE_MARKER_RADIUS
        } else {
            NODE_MARKER_RADIUS_NG
        };
        let diamond = vec![
            egui::pos2(p.x, p.y - r),
            egui::pos2(p.x + r, p.y),
            egui::pos2(p.x, p.y + r),
            egui::pos2(p.x - r, p.y),
        ];
        painter.add(egui::Shape::convex_polygon(
            diamond,
            color,
            egui::Stroke::new(1.5_f32, theme::VIEW_BG),
        ));
        if label_all || !ok {
            let (font_size, label_color) = if ok {
                (11.0, theme::GRAY_700)
            } else {
                (12.0, theme::PARETO_RED)
            };
            painter.text(
                egui::pos2(p.x, p.y - r - 1.0),
                egui::Align2::CENTER_BOTTOM,
                format!("{:.2}", ratio),
                egui::FontId::proportional(font_size),
                label_color,
            );
        }
    }

    draw_legend(painter, app, &envelope, filter, markers, label_all);
    Some(envelope)
}

/// B-3: 部材 `elem_id` の検定詳細（位置×式）をポインタ位置にツールチップ表示する。
pub(super) fn show_check_tooltip(
    ui: &egui::Ui,
    app: &App,
    elem_id: ElemId,
    envelope: &Envelope<'_>,
) {
    let Some(results) = app.session.core.scoped.results.as_ref() else {
        return;
    };
    if results.check_all_combinations {
        show_envelope_tooltip(ui, results, envelope, CheckTarget::Member(elem_id));
        return;
    }
    let positions = elem_check_positions(&results.member_checks, elem_id);
    let advisory = results
        .rc_column_ductility_advisories
        .iter()
        .find(|row| row.elem == elem_id);
    if positions.is_empty() && advisory.is_none() {
        return;
    }
    let basis = positions.first().map(|row| match &row.outcome {
        CheckOutcome::Checked(cr) => cr.basis.as_str(),
        CheckOutcome::Skipped { reason } => reason.as_str(),
    });
    let (kinds, rows) = build_tooltip_rows(positions);
    let labels = crate::app::CheckPositionLabels::new(&app.session.core.model);

    #[allow(deprecated)]
    egui::show_tooltip_at_pointer(
        ui.ctx(),
        ui.layer_id(),
        egui::Id::new("check_ratio_tooltip"),
        |ui| {
            if let Some(basis) = basis {
                ui.label(format!("部材 #{} ({basis})", elem_id.0));
            } else {
                ui.label(format!("部材 #{}", elem_id.0));
            }
            if let Some(note) = governing_column_assumption(positions) {
                ui.label(format!("最大検定比の算定条件　{note}"));
            }
            let mut scopes = std::collections::BTreeSet::new();
            for position in positions {
                if let Some(scope) = position.scope_description() {
                    if scopes.insert(scope) {
                        ui.add(egui::Label::new(scope).wrap());
                    }
                }
            }
            if let Some(advisory) = advisory {
                ui.label("RC柱の短期圧縮靱性推奨（許容応力度検定とは別）");
                ui.add(
                    egui::Label::new(crate::design_view::rc_column_ductility_summary(advisory))
                        .wrap(),
                );
            }
            if positions.is_empty() {
                return;
            }
            egui::Grid::new("check_ratio_tooltip_grid")
                .striped(true)
                .show(ui, |ui| {
                    ui.label("検定位置");
                    for k in &kinds {
                        ui.label(k.label());
                    }
                    ui.label("判定");
                    ui.end_row();
                    for row in &rows {
                        ui.label(labels.detail(elem_id, row.xi));
                        for v in &row.values {
                            match v {
                                Some(r) => {
                                    ui.colored_label(theme::status_color(*r), format!("{r:.2}"));
                                }
                                None => {
                                    ui.label("-");
                                }
                            }
                        }
                        match &row.verdict {
                            RowVerdict::Ok => {
                                ui.label("OK");
                            }
                            RowVerdict::NgUnrated => {
                                ui.colored_label(theme::PARETO_RED, "NG（未評価あり）");
                            }
                            RowVerdict::Ng => {
                                ui.colored_label(theme::PARETO_RED, "NG");
                            }
                            RowVerdict::Skipped(reason) => {
                                ui.colored_label(theme::GRAY_600, format!("検定不能（{reason}）"));
                            }
                        }
                        ui.end_row();
                    }
                });
        },
    );
}

/// 検定結果がない場合の案内表示。
fn show_envelope_tooltip(
    ui: &egui::Ui,
    results: &crate::app::ResultsBundle,
    envelope: &Envelope<'_>,
    target: CheckTarget,
) {
    #[allow(deprecated)]
    egui::show_tooltip_at_pointer(ui.ctx(), ui.layer_id(), egui::Id::new("envelope"), |ui| {
        let mut show = |label: String, max: &crate::app::design_batch::Maximum| {
            if let Some(g) = max.governing {
                let case = results.check_name(g.index);
                ui.label(format!(
                    "{label}　{}　{:.4}　{}　{case}",
                    g.component.kind.label(),
                    g.component.ratio,
                    max.verdict()
                ));
                ui.label(&g.component.detail);
            } else {
                ui.label(format!("{label}　{}", max.verdict()));
            }
        };
        for (&key, max) in &envelope.targets {
            if key == target
                || matches!((key,target),(CheckTarget::Wall(_,_,Some(n),_),CheckTarget::Joint(id)) if n==id)
            {
                show(key.label(), max);
            }
        }
        if let CheckTarget::Member(id) = target {
            for (&bits, max) in envelope.positions.get(&id).into_iter().flatten() {
                show(format!("ξ={:.4}", f64::from_bits(bits)), max);
            }
        }
    });
}

fn draw_no_result_legend(painter: &egui::Painter) {
    painter.text(
        egui::pos2(
            painter.clip_rect().min.x + 10.0,
            painter.clip_rect().min.y + 10.0,
        ),
        egui::Align2::LEFT_TOP,
        "検定結果がありません。解析タブから静的解析を実行してください。",
        egui::FontId::proportional(14.0),
        theme::GRAY_600,
    );
}

/// 検定式フィルタの表示名（凡例タイトル用）。
fn filter_label(filter: CheckRatioFilter) -> &'static str {
    match filter {
        CheckRatioFilter::Max => "最大",
        CheckRatioFilter::Kind(k) => k.label(),
    }
}

/// 凡例のカラーバー（検定比 0.0〜1.0 の連続グラデーション＋NG の単色見本）を
/// 左上 `(x0, y0)` に描き、描いた領域の下端 y 座標を返す。
///
/// NG（>1.0）は連続値ではなく単色（赤）のため、グラデーションのバーには含めず
/// 右隣に独立した色見本として並べる。
fn draw_ratio_color_bar(painter: &egui::Painter, x0: f32, y0: f32) -> f32 {
    const BAR_W: f32 = 160.0;
    const BAR_H: f32 = 10.0;
    const STRIPS: usize = 32;
    const SWATCH: f32 = 12.0;

    for i in 0..STRIPS {
        let ratio = (i as f64 + 0.5) / STRIPS as f64;
        let sx0 = x0 + (i as f32 / STRIPS as f32) * BAR_W;
        let sx1 = x0 + ((i + 1) as f32 / STRIPS as f32) * BAR_W;
        painter.rect_filled(
            egui::Rect::from_min_max(egui::pos2(sx0, y0), egui::pos2(sx1, y0 + BAR_H)),
            0.0,
            theme::check_ratio_color(ratio),
        );
    }

    let ng_x = x0 + BAR_W + 10.0;
    painter.rect_filled(
        egui::Rect::from_min_size(egui::pos2(ng_x, y0), egui::vec2(SWATCH, BAR_H)),
        0.0,
        theme::PARETO_RED,
    );
    let font = egui::FontId::proportional(11.0);
    painter.text(
        egui::pos2(ng_x + SWATCH + 4.0, y0),
        egui::Align2::LEFT_TOP,
        ">1.0 NG",
        font.clone(),
        theme::GRAY_600,
    );

    let ty = y0 + BAR_H + 1.0;
    let tick = painter.text(
        egui::pos2(x0, ty),
        egui::Align2::LEFT_TOP,
        "0",
        font.clone(),
        theme::GRAY_600,
    );
    painter.text(
        egui::pos2(x0 + BAR_W * 0.8, ty),
        egui::Align2::CENTER_TOP,
        "0.8",
        font.clone(),
        theme::GRAY_600,
    );
    painter.text(
        egui::pos2(x0 + BAR_W, ty),
        egui::Align2::RIGHT_TOP,
        "1.0",
        font.clone(),
        theme::GRAY_600,
    );
    let untested = painter.text(
        egui::pos2(ng_x, ty),
        egui::Align2::LEFT_TOP,
        "未検定・検定不能: グレー",
        font,
        theme::GRAY_600,
    );
    tick.max.y.max(untested.max.y)
}

/// ビュー左上に検定比図の凡例（対象・最大値・NG件数・カラーバー・陳腐化注記）を描く。
#[allow(clippy::too_many_arguments)]
fn draw_legend(
    painter: &egui::Painter,
    app: &App,
    envelope: &Envelope,
    filter: CheckRatioFilter,
    markers: bool,
    label_all: bool,
) {
    let rect = painter.clip_rect();
    let x0 = rect.min.x + 10.0;
    let mut y = rect.min.y + 10.0;

    let max_ratio = envelope
        .targets
        .iter()
        .filter_map(|(target, max)| {
            if matches!(target, CheckTarget::Wall(..)) {
                max.governing
                    .and_then(|g| ratio_for_filter(g.outcome, filter).map(|v| v.0))
            } else {
                max.displayed().map(|v| v.0)
            }
        })
        .reduce(f64::max);
    let ng_count = envelope
        .targets
        .values()
        .filter(|m| m.displayed().is_some_and(|v| !v.1))
        .count();
    let title_rect = painter.text(
        egui::pos2(x0, y),
        egui::Align2::LEFT_TOP,
        format!(
            "検定比図 (対象: {}, 算定済み範囲のmax={}, NG {}件)",
            filter_label(filter),
            max_ratio
                .map(|r| format!("{r:.2}"))
                .unwrap_or_else(|| "-".into()),
            ng_count
        ),
        egui::FontId::proportional(14.0),
        theme::GRAY_700,
    );
    y = title_rect.max.y + 4.0;
    if let Some(results) = &app.session.core.scoped.results {
        if !results.member_checks.is_empty() {
            let scope = painter.text(
                egui::pos2(x0, y),
                egui::Align2::LEFT_TOP,
                sepika_design_jp::MEMBER_TORSION_CHECK_SCOPE,
                egui::FontId::proportional(12.0),
                theme::GRAY_600,
            );
            y = scope.max.y + 4.0;
            if let Some(scope) = results
                .member_checks
                .iter()
                .flat_map(|member| &member.positions)
                .find_map(|position| position.seismic_scope.as_ref().map(|s| s.overview()))
            {
                let scope = painter.text(
                    egui::pos2(x0, y),
                    egui::Align2::LEFT_TOP,
                    scope,
                    egui::FontId::proportional(12.0),
                    theme::GRAY_600,
                );
                y = scope.max.y + 4.0;
            }
        }
        if !results.check_all_combinations && !results.wall_checks.is_empty() {
            let s = crate::app::displayed_wall_summary(&results.wall_checks);
            let text = painter.text(
                egui::pos2(x0, y),
                egui::Align2::LEFT_TOP,
                format!(
                    "壁 {} 枚 / 検定 {} 件：合格 {}・NG {}・未検定 {} / 対象外 {}",
                    s.n_walls, s.n_checks, s.n_ok, s.n_ng, s.n_skipped, s.n_outside
                ),
                egui::FontId::proportional(12.0),
                theme::GRAY_600,
            );
            y = text.max.y + 4.0;
        }
    }

    y = draw_ratio_color_bar(painter, x0, y) + 4.0;

    let mut note = if label_all {
        "数値ラベル: 全部材".to_string()
    } else {
        format!("数値ラベル: 検定比 {:.1} 以上のみ", LABEL_MIN_RATIO)
    };
    if markers {
        note.push_str("　■ 検定位置（NG は数値付き）");
    }
    let note_rect = painter.text(
        egui::pos2(x0, y),
        egui::Align2::LEFT_TOP,
        note,
        egui::FontId::proportional(11.0),
        theme::GRAY_600,
    );
    y = note_rect.max.y + 4.0;

    let node_count = envelope
        .targets
        .iter()
        .filter(|(t, m)| matches!(t, CheckTarget::Joint(_)) && m.displayed().is_some())
        .count();
    if node_count > 0 {
        painter.text(
            egui::pos2(x0, y),
            egui::Align2::LEFT_TOP,
            format!(
                "◆ 節点検定 {} 箇所（接合部・仕口パネル・耐震壁）　ホバーで種別と根拠を表示",
                node_count
            ),
            egui::FontId::proportional(11.0),
            theme::GRAY_600,
        );
    }
}

#[cfg(test)]
#[allow(clippy::too_many_arguments)]
pub(super) fn draw_check_ratio(
    painter: &egui::Painter,
    app: &App,
    model: &sepika_core::model::Model,
    pts: &[egui::Pos2],
    frame_filter: super::FrameFilter,
) {
    let camera = super::CameraState::default();
    let proj = super::Projector::new([0.0; 3], &camera, 1.0, [0.0; 2]);
    draw_check_ratio_with_view(
        &app.ui.view.viewport,
        painter,
        checked_view(app),
        model,
        pts,
        &proj,
        frame_filter,
    );
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rc_column_biaxial_stress_and_shear_are_drawn_after_real_analysis() {
        use crate::app::rc_column_boundary_tests::{input, reference};
        use sepika_core::ids::LoadCaseId;

        for circle in [false, true] {
            for (shear_n, shear_ng) in [(10_000.0, false), (1_000_000.0, true)] {
                let mut model =
                    input::column_model(circle, 1.01 * reference::axial_limit_n(circle));
                model.load_cases[0].nodal[0].values[0] = shear_n;
                let mut app = App::default();
                assert!(app.load_model(model));
                app.run_preparation();
                app.run_linear_static(LoadCaseId(0));
                assert!(
                    app.session.core.scoped.last_error.is_none(),
                    "{:?}",
                    app.session.core.scoped.last_error
                );

                let checks = &app.current_design_results().unwrap().member_checks;
                let positions = elem_check_positions(checks, ElemId(0));
                let (kinds, rows) = build_tooltip_rows(positions);
                assert_eq!(kinds, [CheckKind::Shear, CheckKind::AxialBending]);
                assert_eq!(rows.len(), 4);
                assert!(rows.iter().any(|row| row.xi == 0.5 && matches!(&row.verdict, RowVerdict::Skipped(reason) if reason.contains("細長さは別途照査"))));
                for xi in [0.0, 0.5, 1.0] {
                    let row = rows
                        .iter()
                        .find(|row| row.xi == xi && matches!(row.verdict, RowVerdict::NgUnrated))
                        .unwrap();
                    assert_eq!(row.values.len(), 2);
                    assert_eq!(row.values[0].unwrap() > 1.0, shear_ng);
                    assert!(row.values[1].unwrap() > 1.0);
                }
                let ratios = member_ratios_for_filter(checks, CheckRatioFilter::Max);
                assert_eq!(ratios.len(), 1);
                assert!(!ratios[&ElemId(0)].1);
                let axial_ratios = member_ratios_for_filter(
                    checks,
                    CheckRatioFilter::Kind(CheckKind::AxialBending),
                );
                assert_eq!(axial_ratios.len(), 1);
                assert!(!axial_ratios[&ElemId(0)].1);

                let context = egui::Context::default();
                let mut labels = Vec::new();
                for _ in 0..2 {
                    let output = context.run_ui(
                        egui::RawInput {
                            screen_rect: Some(egui::Rect::from_min_size(
                                egui::Pos2::ZERO,
                                egui::vec2(1600.0, 1000.0),
                            )),
                            events: vec![egui::Event::PointerMoved(egui::pos2(100.0, 175.0))],
                            ..Default::default()
                        },
                        |ui| {
                            draw_check_ratio(
                                ui.painter(),
                                &app,
                                &app.session.core.model,
                                &[egui::pos2(100.0, 300.0), egui::pos2(100.0, 50.0)],
                                Default::default(),
                            );
                            show_check_tooltip(ui, &app, ElemId(0), &Default::default());
                        },
                    );
                    labels.extend(output.shapes.iter().filter_map(|shape| match &shape.shape {
                        egui::Shape::Text(text) => Some(text.galley.text().to_owned()),
                        _ => None,
                    }));
                }
                assert!(
                    labels.iter().any(|label| label.contains("NG 1件")),
                    "{labels:?}"
                );
                assert!(
                    labels
                        .iter()
                        .any(|label| label == CheckKind::AxialBending.label())
                        && labels.iter().any(|label| label == "NG（未評価あり）")
                        && labels.iter().any(|label| label.contains("未検定あり"))
                        && !labels.iter().any(|label| label == "OK"),
                    "{labels:?}"
                );
            }
        }
    }

    #[test]
    fn rc_column_tension_and_biaxial_stress_ng_are_drawn_after_real_analysis() {
        mod boundary {
            include!(concat!(
                env!("CARGO_MANIFEST_DIR"),
                "/../sepika-design-jp/tests/fixtures/rc_column_axial_boundary_model.rs"
            ));
        }
        mod input {
            include!(concat!(
                env!("CARGO_MANIFEST_DIR"),
                "/../sepika-design-jp/tests/fixtures/rc_column_tension_model.rs"
            ));
        }
        for circle in [false, true] {
            for moments in [[0.0, 0.0], [1_000_000.0, 2_000_000.0]] {
                let mut app = App::default();
                app.load_model(input::tension_model(
                    boundary::column_model(circle, 0.0),
                    1_000_000.0,
                    moments,
                ));
                app.run_preparation();
                app.run_linear_static(sepika_core::ids::LoadCaseId(0));
                assert!(
                    app.session.core.scoped.last_error.is_none(),
                    "{:?}",
                    app.session.core.scoped.last_error
                );
                let checks = &app.current_design_results().unwrap().member_checks;
                let (kinds, rows) = build_tooltip_rows(&checks[0].positions);
                assert_eq!(rows.len(), 4);
                let axis = kinds
                    .iter()
                    .position(|kind| *kind == CheckKind::AxialBending)
                    .unwrap();
                for xi in [0.0, 0.5, 1.0] {
                    assert!(rows.iter().any(|row| row.xi == xi
                        && matches!(row.verdict, RowVerdict::NgUnrated)
                        && row.values[axis].is_some_and(|ratio| ratio > 2.0)));
                }
                assert!(
                    member_ratios_for_filter(checks, CheckRatioFilter::Max)[&ElemId(0)].0 > 2.0
                );
                let output = egui::Context::default().run_ui(Default::default(), |ui| {
                    draw_check_ratio(
                        ui.painter(),
                        &app,
                        &app.session.core.model,
                        &[egui::pos2(100.0, 300.0), egui::pos2(100.0, 50.0)],
                        Default::default(),
                    );
                    show_check_tooltip(ui, &app, ElemId(0), &Default::default());
                });
                let labels: Vec<_> = output
                    .shapes
                    .iter()
                    .filter_map(|shape| match &shape.shape {
                        egui::Shape::Text(text) => Some(text.galley.text()),
                        _ => None,
                    })
                    .collect();
                assert!(
                    labels.iter().any(|label| label.contains("NG 1件")),
                    "{labels:?}"
                );
                assert!(
                    !labels.iter().any(|label| label.contains("0.00 OK")),
                    "{labels:?}"
                );
            }
        }
    }

    #[test]
    fn rc_beam_asymmetric_draws_shear_and_bending_failures_after_real_analysis() {
        mod input {
            include!(concat!(
                env!("CARGO_MANIFEST_DIR"),
                "/../sepika-design-jp/tests/fixtures/rc_beam_asymmetric_model.rs"
            ));
        }
        let mut app = App::default();
        let mut model = input::model(true);
        model.load_cases[0].nodal[0].values[1] = 150_000.0;
        app.load_model(model);
        app.run_preparation();
        app.run_linear_static(sepika_core::ids::LoadCaseId(0));
        assert!(
            app.session.core.scoped.last_error.is_none(),
            "{:?}",
            app.session.core.scoped.last_error
        );
        let checks = &app.current_design_results().unwrap().member_checks;
        let (kinds, rows) = build_tooltip_rows(&checks[0].positions);
        let shear_column = kinds
            .iter()
            .position(|kind| *kind == CheckKind::Shear)
            .unwrap();
        let bending_column = kinds
            .iter()
            .position(|kind| *kind == CheckKind::Bending)
            .unwrap();
        for xi in [0.0, 0.5, 1.0] {
            assert!(rows.iter().any(|row| row.xi == xi
                && matches!(&row.verdict, RowVerdict::Ng)
                && row.values[shear_column].is_some_and(|ratio| ratio > 1.0)));
            assert!(rows.iter().any(|row| row.xi == xi
                && matches!(&row.verdict, RowVerdict::Ng)
                && row.values[bending_column].is_some_and(|ratio| ratio > 1.0)));
        }
        assert!(!member_ratios_for_filter(checks, CheckRatioFilter::Max)[&ElemId(0)].1);

        let ctx = egui::Context::default();
        let output = ctx.run_ui(Default::default(), |ui| {
            draw_check_ratio(
                ui.painter(),
                &app,
                &app.session.core.model,
                &[egui::pos2(100.0, 300.0), egui::pos2(350.0, 300.0)],
                Default::default(),
            );
        });
        let labels: Vec<_> = output
            .shapes
            .iter()
            .filter_map(|shape| match &shape.shape {
                egui::Shape::Text(text) => Some(text.galley.text()),
                _ => None,
            })
            .collect();
        assert!(
            labels.iter().any(|label| label.contains("NG 1件")),
            "{labels:?}"
        );
        assert!(
            !labels.iter().any(|label| label.contains("OK")),
            "{labels:?}"
        );
    }

    #[test]
    fn rc_beam_above_fc60_draws_unchecked_bending_reason_and_independent_shear_ng() {
        mod input {
            include!(concat!(
                env!("CARGO_MANIFEST_DIR"),
                "/../sepika-design-jp/tests/fixtures/rc_beam_asymmetric_model.rs"
            ));
        }
        let mut app = App::default();
        let mut model = input::model(false);
        let concrete = model.sections[0].material.unwrap().index();
        model.materials[concrete].fc = Some(60.0_f64.next_up());
        model.load_cases[0].nodal[0].values[1] = 150_000.0;
        assert!(app.load_model(model));
        app.run_preparation();
        app.run_linear_static(sepika_core::ids::LoadCaseId(0));
        assert!(
            app.session.core.scoped.last_error.is_none(),
            "{:?}",
            app.session.core.scoped.last_error
        );

        let ctx = egui::Context::default();
        let mut labels = Vec::new();
        for _ in 0..2 {
            let output = ctx.run_ui(
                egui::RawInput {
                    screen_rect: Some(egui::Rect::from_min_size(
                        egui::Pos2::ZERO,
                        egui::vec2(1600.0, 1000.0),
                    )),
                    events: vec![egui::Event::PointerMoved(egui::pos2(225.0, 300.0))],
                    ..Default::default()
                },
                |ui| {
                    draw_check_ratio(
                        ui.painter(),
                        &app,
                        &app.session.core.model,
                        &[egui::pos2(100.0, 300.0), egui::pos2(350.0, 300.0)],
                        Default::default(),
                    );
                    show_check_tooltip(ui, &app, ElemId(0), &Default::default());
                },
            );
            labels.extend(output.shapes.iter().filter_map(|shape| match &shape.shape {
                egui::Shape::Text(text) => Some(text.galley.text().to_owned()),
                _ => None,
            }));
        }
        assert!(
            labels.iter().any(|label| label.contains("NG 1件")),
            "{labels:?}"
        );
        assert!(
            labels.iter().any(|label| label.contains("未検定あり")),
            "{labels:?}"
        );
        assert!(
            labels
                .iter()
                .any(|label| label.starts_with("検定不能（RC 梁曲げ")
                    && label.contains("設計用ヤング係数比")
                    && label.contains("60 N/mm²以下")),
            "{labels:?}"
        );
        assert!(
            labels.iter().any(|label| label == CheckKind::Shear.label()),
            "{labels:?}"
        );
        assert!(labels.iter().any(|label| label == "NG"), "{labels:?}");
        assert!(
            !labels
                .iter()
                .any(|label| label == CheckKind::Bending.label() || label == "OK"),
            "{labels:?}"
        );
    }

    #[test]
    fn unconfirmed_slenderness_prevents_passing_color_for_a_rc_cantilever_column() {
        mod input {
            include!(concat!(
                env!("CARGO_MANIFEST_DIR"),
                "/../sepika-design-jp/tests/fixtures/rc_column_axial_boundary_model.rs"
            ));
        }
        mod reference {
            include!(concat!(
                env!("CARGO_MANIFEST_DIR"),
                "/../sepika-design-jp/tests/fixtures/rc_column_axial_boundary_reference.rs"
            ));
        }
        for circle in [false, true] {
            let mut app = App::default();
            app.load_model(input::column_model(
                circle,
                0.50 * reference::axial_limit_n(circle),
            ));
            app.run_preparation();
            app.run_linear_static(sepika_core::ids::LoadCaseId(0));
            assert!(
                app.session.core.scoped.last_error.is_none(),
                "{:?}",
                app.session.core.scoped.last_error
            );
            let checks = &app.current_design_results().unwrap().member_checks;
            let (_, rows) = build_tooltip_rows(&checks[0].positions);
            assert!(!rows.is_empty());
            assert!(rows.iter().all(|row| matches!(
                &row.verdict,
                RowVerdict::Skipped(reason) if reason.contains("細長さは別途照査")
            )));
            for filter in [
                CheckRatioFilter::Max,
                CheckRatioFilter::Kind(CheckKind::AxialBending),
            ] {
                assert!(!member_ratios_for_filter(checks, filter).contains_key(&ElemId(0)));
                let frame = crate::app::FrameChecks {
                    member_checks: checks.to_vec(),
                    ..Default::default()
                };
                assert!(Envelope::for_frame(&frame, filter)
                    .markers(ElemId(0))
                    .next()
                    .is_none());
            }
            let ctx = egui::Context::default();
            let output = ctx.run_ui(Default::default(), |ui| {
                draw_check_ratio(
                    ui.painter(),
                    &app,
                    &app.session.core.model,
                    &[egui::pos2(100.0, 300.0), egui::pos2(100.0, 50.0)],
                    Default::default(),
                );
                show_check_tooltip(ui, &app, ElemId(0), &Default::default());
            });
            let labels: Vec<_> = output
                .shapes
                .iter()
                .filter_map(|shape| match &shape.shape {
                    egui::Shape::Text(text) => Some(text.galley.text()),
                    _ => None,
                })
                .collect();
            assert!(
                labels.iter().any(|label| label.contains("未検定")),
                "{labels:?}"
            );
            assert!(
                !labels.iter().any(|label| label.contains("1.00 OK")),
                "{labels:?}"
            );
        }
    }

    #[test]
    fn usd_main_bar_reason_and_independent_ng_survive_saved_gui_check() {
        use sepika_core::ids::{LoadCaseId, MaterialId};

        mod input {
            include!(concat!(
                env!("CARGO_MANIFEST_DIR"),
                "/../sepika-design-jp/tests/fixtures/rc_beam_asymmetric_model.rs"
            ));
        }
        for (grade, family, fy) in [
            ("USD590", "USD590", 590.0),
            ("USD590A", "USD590", 590.0),
            ("USD590B", "USD590", 590.0),
            ("USD685", "USD685", 685.0),
            ("USD685A", "USD685", 685.0),
            ("USD685B", "USD685", 685.0),
        ] {
            let mut model = input::model(false);
            let mut main = model.materials[1].clone();
            main.id = MaterialId(2);
            main.name = grade.into();
            main.fy = Some(fy);
            model.sections[0].rebar_material = Some(main.id);
            model.materials.push(main);
            model.load_cases[0].nodal[0].values[1] = 150_000.0;

            let mut app = App::default();
            assert!(app.load_model(model));
            app.run_preparation();
            app.run_linear_static(LoadCaseId(0));
            let results = app.current_design_results().unwrap();
            assert_eq!(
                results.design_contract_version,
                Some(sepika_core::result_contract::DESIGN_CONTRACT_VERSION)
            );
            let expected = serde_json::to_value(&results.member_checks).unwrap();
            let path =
                std::env::temp_dir().join(format!("sepika-991-{}.ovika", uuid::Uuid::new_v4()));
            app.save_project_to(path.clone());
            let mut loaded = App::default();
            loaded.open_project_from(path.clone());
            std::fs::remove_file(path).unwrap();
            let restored = loaded.current_design_results().unwrap();
            assert_eq!(
                serde_json::to_value(&restored.member_checks).unwrap(),
                expected
            );

            let ctx = egui::Context::default();
            let mut labels = Vec::new();
            for _ in 0..2 {
                let output = ctx.run_ui(
                    egui::RawInput {
                        screen_rect: Some(egui::Rect::from_min_size(
                            egui::Pos2::ZERO,
                            egui::vec2(2400.0, 1200.0),
                        )),
                        events: vec![egui::Event::PointerMoved(egui::pos2(30.0, 30.0))],
                        ..Default::default()
                    },
                    |ui| show_check_tooltip(ui, &loaded, ElemId(0), &Default::default()),
                );
                labels.extend(
                    output
                        .shapes
                        .into_iter()
                        .filter_map(|shape| match shape.shape {
                            egui::Shape::Text(text) => Some(text.galley.job.text.clone()),
                            _ => None,
                        }),
                );
            }
            assert!(
                labels.iter().any(|label| label.starts_with("部材 #0")),
                "{labels:?}"
            );
            assert!(
                labels.iter().any(|label| label.contains("検定不能")
                    && label.contains("断面「G1」")
                    && label.contains(&format!("{family}系主筋の認定に基づく許容応力度"))),
                "{labels:?}"
            );
            assert!(labels.iter().any(|label| label == "NG"), "{labels:?}");
            assert!(
                !labels.iter().any(|label| label == "OK" || label == "曲げ"),
                "{labels:?}"
            );
        }
    }

    #[test]
    fn eccentric_girder_check_lines_and_position_markers_are_drawn_on_physical_axis() {
        let mut app = crate::app::design_input_tests::pure_bending();
        app.session.core.model.sections[0].frame_use =
            Some(sepika_core::model::FrameSectionUse::Girder);
        app.session.core.model.elements[0].end_offsets_mm = [[0.0, 1000.0, 0.0]; 2];
        app.run_linear_static(sepika_core::ids::LoadCaseId(0));
        assert!(app.require_design_input().is_ok());
        let camera = super::super::CameraState::default();
        let proj = super::super::Projector::new([3000.0, 0.0, 0.0], &camera, 0.1, [400.0, 300.0]);
        let pts = app
            .session
            .core
            .model
            .nodes
            .iter()
            .map(|n| proj.project(n.coord))
            .collect::<Vec<_>>();
        let expected = super::super::primary_screen_ends(
            &app.session.core.model,
            &app.session.core.model.elements[0],
            &pts,
            &proj,
        )
        .unwrap();
        assert_ne!(expected, [pts[0], pts[1]]);
        let ctx = egui::Context::default();
        let output = ctx.run_ui(Default::default(), |ui| {
            draw_check_ratio_with_view(
                &app.ui.view.viewport,
                ui.painter(),
                checked_view(&app),
                &app.session.core.model,
                &pts,
                &proj,
                Default::default(),
            );
        });
        assert!(output.shapes.iter().any(|shape| matches!(&shape.shape, egui::Shape::LineSegment { points, stroke } if points == &expected && stroke.width >= 4.0)), "expected {expected:?}, shapes {:?}", output.shapes);
        let hinges = [false, true].map(|end_j| {
            super::super::hinge::hinge_marker_screen_pos(
                &app.session.core.model.elements[0],
                &app.session.core.model,
                &pts,
                &proj,
                end_j,
            )
            .unwrap()
        });
        assert!(hinges[0].distance(expected[0].lerp(expected[1], 0.1)) < 1e-3);
        assert!(hinges[1].distance(expected[0].lerp(expected[1], 0.9)) < 1e-3);
    }

    #[test]
    fn shared_brace_marker_uses_the_filtered_maximum_in_either_row_order() {
        let mut app = crate::app::design_input_tests::pure_bending();
        let rows = [(1.16253, 0.2), (0.90352, 0.6)].map(|(bending, shear)| PositionCheck {
            seismic_scope: None,
            xi: 0.5,
            outcome: checked(
                bending,
                vec![
                    CheckComponent {
                        section: None,
                        kind: CheckKind::Bending,
                        ratio: bending,
                        detail: String::new(),
                    },
                    CheckComponent {
                        section: None,
                        kind: CheckKind::Shear,
                        ratio: shear,
                        detail: String::new(),
                    },
                ],
            ),
        });
        let camera = super::super::CameraState::default();
        let proj = super::super::Projector::new([3000.0, 0.0, 0.0], &camera, 0.1, [400.0, 300.0]);
        let pts = app
            .session
            .core
            .model
            .nodes
            .iter()
            .map(|n| proj.project(n.coord))
            .collect::<Vec<_>>();
        let [i, j] = super::super::primary_screen_ends(
            &app.session.core.model,
            &app.session.core.model.elements[0],
            &pts,
            &proj,
        )
        .unwrap();
        let expected_position = i.lerp(j, 0.5);
        let ctx = egui::Context::default();

        for reverse in [false, true] {
            let mut positions = rows.to_vec();
            if reverse {
                positions.reverse();
            }
            app.session
                .core
                .scoped
                .results
                .as_mut()
                .unwrap()
                .member_checks = vec![MemberChecks {
                elem: ElemId(0),
                positions,
            }];
            let positions = elem_check_positions(
                &app.current_design_results().unwrap().member_checks,
                ElemId(0),
            );
            assert_eq!(build_tooltip_rows(positions).1.len(), 2);
            for (filter, ratio) in [
                (CheckRatioFilter::Max, 1.16253),
                (CheckRatioFilter::Kind(CheckKind::Bending), 1.16253),
                (CheckRatioFilter::Kind(CheckKind::Shear), 0.6),
            ] {
                let view = crate::viewer::ViewportState {
                    check_ratio_filter: filter,
                    check_ratio_markers: true,
                    ..Default::default()
                };
                let output = ctx.run_ui(Default::default(), |ui| {
                    draw_check_ratio_with_view(
                        &view,
                        ui.painter(),
                        checked_view(&app),
                        &app.session.core.model,
                        &pts,
                        &proj,
                        Default::default(),
                    );
                });
                let fills = output
                    .shapes
                    .iter()
                    .filter_map(|shape| match &shape.shape {
                        egui::Shape::Rect(r)
                            if r.rect.center().distance(expected_position) < 1e-3
                                && r.rect.width() == 7.0
                                && r.fill != egui::Color32::TRANSPARENT =>
                        {
                            Some(r.fill)
                        }
                        _ => None,
                    })
                    .collect::<Vec<_>>();
                assert_eq!(fills, [theme::check_ratio_color(ratio)]);
                assert_eq!(
                    output
                        .shapes
                        .iter()
                        .filter(|shape| matches!(&shape.shape,
                    egui::Shape::Text(text) if text.galley.job.text == "1.16"
                            && text.pos.x > expected_position.x + 1.0))
                        .count(),
                    usize::from(ratio > 1.0)
                );
            }
        }
    }

    #[test]
    fn rounded_box_tooltip_shows_incomplete_shear_without_a_passing_ratio() {
        let app = crate::app::shear_area_acceptance_tests::rounded_box_girder();
        let checks = &app.current_design_results().unwrap().member_checks;
        let positions = elem_check_positions(checks, ElemId(0));
        assert!(!positions.is_empty());
        for position in positions {
            assert_eq!(
                ratio_for_filter(&position.outcome, CheckRatioFilter::Kind(CheckKind::Shear)),
                None
            );
        }
        let (kinds, rows) = build_tooltip_rows(positions);
        assert!(kinds.is_empty());
        assert!(rows.iter().all(|row| matches!(&row.verdict, RowVerdict::Skipped(reason) if reason.contains("せん断力の断面形状・方向"))));
    }

    #[test]
    fn design602_actual_ratio_drawing_and_tooltip_hide_old_values() {
        let mut app = crate::app::design_input_tests::pure_bending();
        app.ui.view.check_ratio_label_all = true;
        let ctx = egui::Context::default();
        let labels = |app: &App| {
            ctx.run_ui(egui::RawInput::default(), |ui| {
                draw_check_ratio(
                    ui.painter(),
                    app,
                    &app.session.core.model,
                    &[egui::pos2(0.0, 0.0), egui::pos2(100.0, 0.0)],
                    Default::default(),
                );
            })
            .shapes
            .iter()
            .filter_map(|shape| match &shape.shape {
                egui::Shape::Text(text) => Some(text.galley.job.text.clone()),
                _ => None,
            })
            .collect::<Vec<_>>()
        };
        assert!(labels(&app).iter().any(|text| text.contains("0.80")));
        crate::app::design_input_tests::edit_steel_grade(&mut app);
        app.session.run_time_history_sample();
        let text = labels(&app);
        assert!(!text.iter().any(|text| text.contains("0.80")), "{text:?}");
        assert!(text
            .iter()
            .any(|text| text.contains("不一致") || text.contains("一致しません")));
        let output = ctx.run_ui(egui::RawInput::default(), |ui| {
            show_check_tooltip(ui, &app, ElemId(0), &Default::default());
            show_node_check_tooltip(ui, &app, NodeId(0), &Default::default());
        });
        assert!(!output.shapes.iter().any(|shape| matches!(&shape.shape,
            egui::Shape::Text(text) if text.galley.job.text.contains("0.80"))));
        assert!(pick_nearest_checked_node(
            &checked_view(&app),
            &[egui::Pos2::ZERO; 2],
            egui::Pos2::ZERO,
            Default::default(),
            Default::default()
        )
        .is_none());
    }

    fn checked(ratio: f64, components: Vec<CheckComponent>) -> CheckOutcome {
        CheckOutcome::Checked(CheckResult {
            basis: "テスト規準".to_string(),
            detail: String::new(),
            components: if components.is_empty() {
                vec![CheckComponent {
                    section: None,
                    kind: CheckKind::Bending,
                    ratio,
                    detail: String::new(),
                }]
            } else {
                components
            },
        })
    }

    fn skipped(reason: &str) -> CheckOutcome {
        CheckOutcome::Skipped {
            reason: reason.to_string(),
        }
    }

    #[test]
    fn assumed_column_factor_only_labels_the_maximum_when_it_governs() {
        let assumed = PositionCheck {
            seismic_scope: None,
            xi: 0.0,
            outcome: checked(
                0.0,
                vec![CheckComponent {
                    section: None,
                    kind: CheckKind::AxialBending,
                    ratio: 1.02,
                    detail: "fbX=192.3854 N/mm²。C=1.0（仮定）".into(),
                }],
            ),
        };
        for (ratio, note) in [
            (0.9, Some("C=1.0（仮定）")),
            (1.02, Some("C=1.0（仮定）")),
            (1.1, None),
        ] {
            let positions = [
                assumed.clone(),
                PositionCheck {
                    seismic_scope: None,
                    xi: 0.5,
                    outcome: checked(ratio, vec![]),
                },
            ];
            assert_eq!(governing_column_assumption(&positions), note);
        }
    }

    pub fn incomplete_joint_nodes<'a>(
        items: impl IntoIterator<Item = (NodeId, &'a CheckOutcome)>,
    ) -> std::collections::HashSet<NodeId> {
        items
            .into_iter()
            .filter_map(|(node, outcome)| {
                sepika_design_jp::check_is_unrated(outcome).then_some(node)
            })
            .collect()
    }

    pub fn has_unrated_positions(positions: &[PositionCheck]) -> bool {
        positions
            .iter()
            .any(|p| sepika_design_jp::check_is_unrated(&p.outcome))
    }

    pub(super) fn member_ratios_for_filter(
        checks: &[crate::app::MemberChecks],
        filter: CheckRatioFilter,
    ) -> HashMap<ElemId, (f64, bool)> {
        let frame = crate::app::FrameChecks {
            member_checks: checks.to_vec(),
            ..Default::default()
        };
        Envelope::for_frame(&frame, filter)
            .targets
            .into_iter()
            .filter_map(|(target, max)| {
                let CheckTarget::Member(id) = target else {
                    return None;
                };
                Some((id, max.displayed()?))
            })
            .collect()
    }
    pub(super) fn joint_ratios_for_filter(
        checks: &[JointCheck],
        filter: CheckRatioFilter,
    ) -> (
        HashMap<NodeId, (f64, bool)>,
        std::collections::HashSet<NodeId>,
    ) {
        let frame = crate::app::FrameChecks {
            joint_checks: checks.to_vec(),
            ..Default::default()
        };
        let mut values = HashMap::new();
        let mut incomplete = std::collections::HashSet::new();
        for (target, max) in Envelope::for_frame(&frame, filter).targets {
            if let CheckTarget::Joint(id) = target {
                if let Some(v) = max.displayed() {
                    values.insert(id, v);
                }
                if max.incomplete {
                    incomplete.insert(id);
                }
            }
        }
        (values, incomplete)
    }

    #[test]
    fn maxima_separate_members_and_joints_and_exclude_absent_kinds() {
        let mut frame = crate::app::FrameChecks::default();
        assert!(Envelope::for_frame(&frame, CheckRatioFilter::Max)
            .targets
            .is_empty());
        for (i, ratios) in [[0.5, 0.9, 0.3], [0.5, 1.2, 0.3]].into_iter().enumerate() {
            frame.member_checks.push(crate::app::MemberChecks {
                elem: ElemId(i as u32),
                positions: [0., 0.5, 1.]
                    .into_iter()
                    .zip(ratios)
                    .map(|(xi, r)| PositionCheck {
                        xi,
                        seismic_scope: None,
                        outcome: checked(r, vec![]),
                    })
                    .collect(),
            });
        }
        for (id, r) in [(0, 0.7), (1, 0.95), (0, 1.1)] {
            frame.joint_checks.push(JointCheck {
                node: NodeId(id),
                kind: sepika_design_jp::joint_wiring::JointKind::RcInput,
                label: String::new(),
                seismic_scope: None,
                outcome: checked(r, vec![]),
            });
        }
        let e = Envelope::for_frame(&frame, CheckRatioFilter::Max);
        assert_eq!(
            e.targets[&CheckTarget::Member(ElemId(0))].displayed(),
            Some((0.9, true))
        );
        assert_eq!(
            e.targets[&CheckTarget::Member(ElemId(1))].displayed(),
            Some((1.2, false))
        );
        assert_eq!(
            e.targets[&CheckTarget::Joint(NodeId(0))].displayed(),
            Some((1.1, false))
        );
        assert_eq!(
            e.targets[&CheckTarget::Joint(NodeId(1))].displayed(),
            Some((0.95, true))
        );
        assert!(
            Envelope::for_frame(&frame, CheckRatioFilter::Kind(CheckKind::Shear))
                .overall
                .displayed()
                .is_none()
        );
    }

    /// 出現した kind のみを CheckKind の定義順で返す。
    #[test]
    fn available_check_kinds_returns_present_kinds_in_definition_order() {
        let comps: Vec<Vec<CheckComponent>> = vec![
            vec![CheckComponent {
                section: None,
                kind: CheckKind::Shear,
                ratio: 0.5,
                detail: String::new(),
            }],
            vec![CheckComponent {
                section: None,
                kind: CheckKind::Bending,
                ratio: 0.6,
                detail: String::new(),
            }],
        ];
        let kinds = available_check_kinds(comps.iter().map(|c| c.as_slice()));
        assert_eq!(kinds, vec![CheckKind::Bending, CheckKind::Shear]);
    }

    /// 無関係な式（例: 軸力のみのモデルに存在しない「たわみ」）は含まれない。
    #[test]
    fn available_check_kinds_excludes_absent_kinds() {
        let comps: Vec<Vec<CheckComponent>> = vec![vec![CheckComponent {
            section: None,
            kind: CheckKind::Axial,
            ratio: 0.3,
            detail: String::new(),
        }]];
        let kinds = available_check_kinds(comps.iter().map(|c| c.as_slice()));
        assert_eq!(kinds, vec![CheckKind::Axial]);
    }

    /// 空入力は空の結果を返す。
    #[test]
    fn available_check_kinds_empty_input() {
        let kinds = available_check_kinds(std::iter::empty::<&[CheckComponent]>());
        assert!(kinds.is_empty());
    }

    /// 既定では注意域の境界（0.8）以上の部材にのみ数値ラベルを描く。
    #[test]
    fn should_label_only_at_or_above_threshold_by_default() {
        assert!(!should_label(0.0, false));
        assert!(!should_label(0.79, false));
        assert!(should_label(LABEL_MIN_RATIO, false));
        assert!(should_label(0.81, false));
        assert!(should_label(1.5, false));
    }

    /// 全表示（label_all）では検定比によらず常に描く。
    #[test]
    fn should_label_all_shows_every_ratio() {
        assert!(should_label(0.0, true));
        assert!(should_label(0.79, true));
        assert!(should_label(1.5, true));
    }

    /// 支配式が分かる場合は数値と式名を併記する。
    #[test]
    fn mid_label_text_with_dominant() {
        assert_eq!(mid_label_text(1.13, Some(CheckKind::Shear)), "1.13 せん断");
    }

    /// 支配式がない場合（フィルタ=特定式、または内訳なし）は数値のみ。
    #[test]
    fn mid_label_text_without_dominant() {
        assert_eq!(mid_label_text(0.82, None), "0.82");
    }

    /// 指定した部材の検定位置のみを xi 順そのままに抽出する。
    #[test]
    fn elem_check_positions_filters_by_elem_id() {
        let a = ElemId(0);
        let b = ElemId(1);
        let member_checks = vec![
            MemberChecks {
                elem: a,
                positions: vec![
                    PositionCheck {
                        seismic_scope: None,
                        xi: 0.0,
                        outcome: checked(0.5, vec![]),
                    },
                    PositionCheck {
                        seismic_scope: None,
                        xi: 1.0,
                        outcome: checked(0.9, vec![]),
                    },
                ],
            },
            MemberChecks {
                elem: b,
                positions: vec![PositionCheck {
                    seismic_scope: None,
                    xi: 0.0,
                    outcome: checked(1.5, vec![]),
                }],
            },
        ];
        let positions = elem_check_positions(&member_checks, a);
        assert_eq!(positions.len(), 2);
        assert_eq!(positions[0].xi, 0.0);
        assert_eq!(positions[1].xi, 1.0);
    }

    /// 検定位置のない部材は空スライスを返す。
    #[test]
    fn elem_check_positions_unknown_elem_returns_empty() {
        let member_checks: Vec<MemberChecks> = vec![];
        let positions = elem_check_positions(&member_checks, ElemId(9));
        assert!(positions.is_empty());
    }

    /// 位置×式の表データが、出現した式を列に、位置ごとの値・判定を行に持つ。
    #[test]
    fn build_tooltip_rows_builds_table() {
        let positions = vec![
            PositionCheck {
                seismic_scope: None,
                xi: 0.0,
                outcome: checked(
                    0.5,
                    vec![
                        CheckComponent {
                            section: None,
                            kind: CheckKind::Bending,
                            ratio: 0.5,
                            detail: String::new(),
                        },
                        CheckComponent {
                            section: None,
                            kind: CheckKind::Shear,
                            ratio: 0.4,
                            detail: String::new(),
                        },
                    ],
                ),
            },
            PositionCheck {
                seismic_scope: None,
                xi: 0.5,
                outcome: checked(
                    1.13,
                    vec![CheckComponent {
                        section: None,
                        kind: CheckKind::Shear,
                        ratio: 1.13,
                        detail: String::new(),
                    }],
                ),
            },
        ];
        let (kinds, rows) = build_tooltip_rows(&positions);
        assert_eq!(kinds, vec![CheckKind::Bending, CheckKind::Shear]);
        assert_eq!(rows.len(), 2);
        assert_eq!(rows[0].values, vec![Some(0.5), Some(0.4)]);
        assert!(matches!(rows[0].verdict, RowVerdict::Ok));
        assert_eq!(rows[1].values, vec![None, Some(1.13)]);
        assert!(matches!(rows[1].verdict, RowVerdict::Ng));
    }

    /// 検定不能の位置は列の判定には寄与せず、行の判定は Skipped(理由) になる。
    #[test]
    fn build_tooltip_rows_skipped_position() {
        let positions = vec![PositionCheck {
            seismic_scope: None,
            xi: 0.0,
            outcome: skipped("Fc 未設定"),
        }];
        let (kinds, rows) = build_tooltip_rows(&positions);
        assert!(kinds.is_empty());
        assert_eq!(rows.len(), 1);
        assert!(rows[0].values.is_empty());
        match &rows[0].verdict {
            RowVerdict::Skipped(reason) => assert_eq!(reason, "Fc 未設定"),
            _ => panic!("expected Skipped"),
        }
    }

    /// 検定位置がなければ表も空。
    #[test]
    fn build_tooltip_rows_empty_positions() {
        let (kinds, rows) = build_tooltip_rows(&[]);
        assert!(kinds.is_empty());
        assert!(rows.is_empty());
    }

    /// 節点検定を持つ節点だけがホバー候補になり、最も近い節点が返る。
    /// 検定結果を持たない節点は、より近くても候補にならない。
    #[test]
    fn pick_nearest_checked_node_ignores_unchecked_nodes() {
        use sepika_core::model::Node;

        let mut app = App::default();
        let node = |id: u32, x: f64| Node {
            id: NodeId(id),
            coord: [x, 0.0, 0.0],
            restraint: sepika_core::dof::Dof6Mask::FREE,
            mass: None,
            story: None,
            support_spring: None,
        };
        app.session.core.model.nodes = vec![node(0, 0.0), node(1, 1000.0), node(2, 2000.0)];

        let mut results = crate::app::ResultsBundle::default();
        for id in [0u32, 2] {
            results.joint_checks.push(JointCheck {
                node: NodeId(id),
                label: "パネルゾーン(S)".into(),
                kind: sepika_design_jp::joint_wiring::JointKind::Panel {
                    axis: None,
                    issue: None,
                },
                seismic_scope: None,
                outcome: checked(0.5, vec![]),
            });
        }
        app.session.core.scoped.results = Some(results);
        app.session.certify_design_fixture();

        let pts = [
            egui::pos2(0.0, 0.0),
            egui::pos2(10.0, 0.0),
            egui::pos2(100.0, 0.0),
        ];

        let hit = pick_nearest_checked_node(
            &checked_view(&app),
            &pts,
            egui::pos2(11.0, 0.0),
            Default::default(),
            Default::default(),
        )
        .expect("ヒット");
        assert_eq!(hit.0, 0, "検定を持たない節点は候補にしない");

        let hit = pick_nearest_checked_node(
            &checked_view(&app),
            &pts,
            egui::pos2(98.0, 0.0),
            Default::default(),
            Default::default(),
        )
        .expect("ヒット");
        assert_eq!(hit.0, 2);
        assert!(hit.1 <= NODE_HOVER_THRESHOLD);
    }

    #[test]
    fn node_markers_and_hover_follow_story_and_axis_frames() {
        use sepika_core::frame::{build_frame, FrameTarget};
        use sepika_core::ids::StoryId;
        use sepika_core::model::{Axis, AxisGroup, AxisGroupKind, AxisSource, Node, Story};

        let mut app = App::default();
        app.ui.view.check_ratio_label_all = true;
        app.session.core.model.nodes = (0..8)
            .map(|id| Node {
                id: NodeId(id),
                coord: [
                    if id < 4 { 0.0 } else { 4000.0 },
                    f64::from(id % 4) * 2000.0,
                    if id < 4 { 3000.0 } else { 0.0 },
                ],
                restraint: sepika_core::dof::Dof6Mask::FREE,
                mass: None,
                story: None,
                support_spring: None,
            })
            .collect();
        app.session.core.model.stories = vec![
            Story::new(StoryId(0), "1FL".into(), Some(0.0), Some(0.0)),
            Story::new(StoryId(1), "2FL".into(), Some(3000.0), Some(0.0)),
        ];
        app.session.core.model.axes = vec![AxisGroup {
            name: "X".into(),
            kind: AxisGroupKind::Parallel {
                origin: [0.0, 0.0],
                angle_deg: 270.0,
            },
            axes: vec![Axis {
                name: "X1".into(),
                distance: Some(0.0),
                nodes: vec![],
                source: AxisSource::Auto,
            }],
        }];
        let mut results = crate::app::ResultsBundle::default();
        for id in 0..8 {
            results.joint_checks.push(JointCheck {
                node: NodeId(id),
                label: format!("検討面{id}"),
                kind: sepika_design_jp::joint_wiring::JointKind::RcInput,
                seismic_scope: None,
                outcome: match id % 4 {
                    0 => checked(0.6, vec![]),
                    1 | 3 => checked(1.2, vec![]),
                    _ => skipped("接合部の入力不足"),
                },
            });
            if id % 4 == 3 {
                results.joint_checks.push(JointCheck {
                    node: NodeId(id),
                    label: format!("未評価面{id}"),
                    kind: sepika_design_jp::joint_wiring::JointKind::RcInput,
                    seismic_scope: None,
                    outcome: skipped("接合部の入力不足"),
                });
            }
        }
        app.session.core.scoped.results = Some(results);
        app.session.certify_design_fixture();
        let before = rmp_serde::to_vec_named(&app.session.core.scoped.results).unwrap();
        let pts: Vec<_> = (0..8)
            .map(|id| {
                egui::pos2(
                    300.0 + (id % 4) as f32 * 200.0,
                    400.0 + (id / 4) as f32 * 200.0,
                )
            })
            .collect();
        let frames = [
            None,
            build_frame(&app.session.core.model, FrameTarget::Story(StoryId(1))),
            build_frame(
                &app.session.core.model,
                FrameTarget::Axis { group: 0, axis: 0 },
            ),
        ];
        assert!(frames[1..].iter().all(Option::is_some));
        for (view_index, frame) in frames.iter().enumerate() {
            let filter = super::super::FrameFilter::new(frame.as_ref());
            let visible_count = if view_index == 0 { 8 } else { 4 };
            let ctx = egui::Context::default();
            let output = ctx.run_ui(Default::default(), |ui| {
                draw_check_ratio_with_view(
                    &app.ui.view.viewport,
                    ui.painter(),
                    checked_view(&app),
                    &app.session.core.model,
                    &pts,
                    &super::super::Projector::new(
                        [0.0; 3],
                        &super::super::CameraState::default(),
                        1.0,
                        [0.0; 2],
                    ),
                    filter,
                );
            });
            let markers: Vec<_> = output
                .shapes
                .iter()
                .filter_map(|shape| {
                    if let egui::Shape::Path(path) = &shape.shape {
                        (path.points.len() == 4 && path.closed).then_some(path)
                    } else {
                        None
                    }
                })
                .collect();
            assert_eq!(markers.len(), visible_count);
            for (index, &point) in pts.iter().enumerate() {
                let marker = markers
                    .iter()
                    .find(|path| path.visual_bounding_rect().center() == point);
                assert_eq!(marker.is_some(), index < visible_count);
                if let Some(marker) = marker {
                    let color = match index % 4 {
                        0 => theme::check_ratio_color(0.6),
                        2 => theme::GRAY_600,
                        _ => theme::check_ratio_color(1.2),
                    };
                    assert_eq!(marker.fill, color);
                }
                let ctx = egui::Context::default();
                let mut text = String::new();
                let mut hovered = None;
                for _ in 0..2 {
                    let output = ctx.run_ui(
                        egui::RawInput {
                            screen_rect: Some(egui::Rect::from_min_size(
                                egui::Pos2::ZERO,
                                egui::vec2(1600.0, 1000.0),
                            )),
                            events: vec![egui::Event::PointerMoved(point)],
                            ..Default::default()
                        },
                        |ui| {
                            if let Some((hit, distance)) = pick_nearest_checked_node(
                                &checked_view(&app),
                                &pts,
                                ui.input(|i| i.pointer.hover_pos()).unwrap(),
                                filter,
                                Default::default(),
                            ) {
                                if distance <= NODE_HOVER_THRESHOLD {
                                    hovered = Some(hit);
                                    show_node_check_tooltip(
                                        ui,
                                        &app,
                                        app.session.core.model.nodes[hit].id,
                                        &Default::default(),
                                    );
                                }
                            }
                        },
                    );
                    for shape in &output.shapes {
                        if let egui::Shape::Text(t) = &shape.shape {
                            text.push_str(t.galley.text());
                        }
                    }
                }
                assert_eq!(hovered, (index < visible_count).then_some(index));
                if index < visible_count {
                    assert!(text.contains(&format!("検討面{index}")), "{text}");
                    match index % 4 {
                        0 => assert!(text.contains("0.60") && text.contains("OK"), "{text}"),
                        1 => assert!(text.contains("1.20") && text.contains("NG"), "{text}"),
                        2 => assert!(
                            text.contains("検定不能") && text.contains("接合部の入力不足"),
                            "{text}"
                        ),
                        _ => assert!(
                            text.contains("1.20")
                                && text.contains("NG")
                                && text.contains("接合部の入力不足"),
                            "{text}"
                        ),
                    }
                } else {
                    assert!(text.is_empty(), "{text}");
                }
            }
            let labels: Vec<_> = output
                .shapes
                .iter()
                .filter_map(|s| match &s.shape {
                    egui::Shape::Text(t) => Some(t.galley.text()),
                    _ => None,
                })
                .collect();
            assert_eq!(
                labels
                    .iter()
                    .filter(|text| **text == "1.20 NG（未算定あり）")
                    .count(),
                visible_count / 4
            );
            assert_eq!(
                labels.iter().filter(|text| **text == "未算定").count(),
                visible_count / 4
            );
        }
        assert_eq!(
            before,
            rmp_serde::to_vec_named(&app.session.core.scoped.results).unwrap()
        );
    }

    /// 検定結果がまったくなければホバー候補もない。
    #[test]
    fn pick_nearest_checked_node_without_results() {
        let app = App::default();
        assert!(pick_nearest_checked_node(
            &checked_view(&app),
            &[egui::pos2(0.0, 0.0)],
            egui::pos2(0.0, 0.0),
            Default::default(),
            Default::default()
        )
        .is_none());
    }
    #[test]
    fn wall_ng_real_egui_legend_matches_ratio_filter() {
        use sepika_core::ids::WallPlateId;
        use sepika_design_jp::wall_check::{WallCheck, WallCheckKind};
        let mut app = App::default();
        app.session.core.model = crate::sample::portal_frame();
        let mut results = crate::app::ResultsBundle::default();
        results.wall_checks.push(WallCheck {
            plate: Some(WallPlateId(0)),
            elem: Some(ElemId(10)),
            node: Some(NodeId(0)),
            case: "case:0".into(),
            kind: WallCheckKind::AllowableShear,
            reference_skeleton: None,
            shear_method: None,
            seismic_target: true,
            seismic_scope: None,
            skip_kind: None,
            outcome: checked(
                1.25,
                vec![CheckComponent {
                    section: None,
                    kind: CheckKind::Shear,
                    ratio: 1.25,
                    detail: String::new(),
                }],
            ),
        });
        app.session.core.scoped.results = Some(results);
        app.session.certify_design_fixture();
        for (filter, expected) in [
            (CheckRatioFilter::Max, "max=1.25, NG 1件"),
            (CheckRatioFilter::Kind(CheckKind::Shear), "max=1.25, NG 1件"),
            (CheckRatioFilter::Kind(CheckKind::Bending), "max=-, NG 0件"),
        ] {
            app.ui.view.check_ratio_filter = filter;
            let context = egui::Context::default();
            let output = context.run_ui(egui::RawInput::default(), |ui| {
                draw_check_ratio(
                    ui.painter(),
                    &app,
                    &app.session.core.model,
                    &[egui::pos2(100.0, 100.0); 4],
                    Default::default(),
                );
            });
            let title = output
                .shapes
                .iter()
                .filter_map(|s| match &s.shape {
                    egui::Shape::Text(t) => Some(t.galley.job.text.as_str()),
                    _ => None,
                })
                .find(|text| text.starts_with("検定比図 (対象:"))
                .unwrap();
            assert!(title.contains(expected), "{title}");
        }
    }

    #[test]
    fn wall_tooltip_real_egui_keeps_two_walls_on_same_node_and_empty_max() {
        use sepika_core::ids::WallPlateId;
        use sepika_design_jp::wall_check::{WallCheck, WallCheckKind, WallSkipKind};
        let mut app = App::default();
        app.session.core.model = crate::sample::portal_frame();
        let mut results = crate::app::ResultsBundle::default();
        for id in [0, 1] {
            results.wall_checks.push(WallCheck {
                plate: Some(WallPlateId(id)),
                elem: Some(ElemId(10 + id)),
                node: Some(NodeId(0)),
                case: "combo:2:DL+E".into(),
                kind: WallCheckKind::AllowableShear,
                reference_skeleton: None,
                shear_method: None,
                seismic_target: true,
                seismic_scope: None,
                skip_kind: Some(WallSkipKind::NotImplemented),
                outcome: skipped("純鋼板の国内検定式未確定"),
            });
        }
        app.session.core.scoped.results = Some(results);
        app.session.certify_design_fixture();
        let hit = pick_nearest_checked_node(
            &checked_view(&app),
            &[egui::pos2(10.0, 10.0); 4],
            egui::pos2(10.0, 10.0),
            Default::default(),
            Default::default(),
        )
        .unwrap();
        assert_eq!(hit.0, 0);
        let context = egui::Context::default();
        let mut text = String::new();
        for _ in 0..2 {
            let output = context.run_ui(
                egui::RawInput {
                    screen_rect: Some(egui::Rect::from_min_size(
                        egui::Pos2::ZERO,
                        egui::vec2(3000.0, 1000.0),
                    )),
                    events: vec![egui::Event::PointerMoved(egui::pos2(30.0, 30.0))],
                    ..Default::default()
                },
                |ui| show_node_check_tooltip(ui, &app, NodeId(0), &Default::default()),
            );
            text.push_str(
                &output
                    .shapes
                    .iter()
                    .filter_map(|s| match &s.shape {
                        egui::Shape::Text(t) => Some(t.galley.job.text.as_str()),
                        _ => None,
                    })
                    .collect::<Vec<_>>()
                    .join("\n"),
            );
        }
        for expected in [
            "壁版 0 / 要素 10",
            "壁版 1 / 要素 11",
            "combo:2:DL+E",
            "未検定 2",
            "最大検定比 -",
            "純鋼板の国内検定式未確定",
        ] {
            assert!(text.contains(expected), "{expected}: {text}");
        }
        let empty = CheckOutcome::Checked(CheckResult {
            basis: String::new(),
            detail: String::new(),
            components: vec![],
        });
        assert_eq!(ratio_for_filter(&empty, CheckRatioFilter::Max), None);
    }
    #[test]
    fn panel_505_joint_marker_does_not_hide_one_skipped_plane() {
        let checked = CheckOutcome::Checked(CheckResult {
            basis: String::new(),
            detail: String::new(),
            components: vec![CheckComponent {
                section: None,
                kind: CheckKind::Shear,
                ratio: 0.5,
                detail: String::new(),
            }],
        });
        let skipped = CheckOutcome::Skipped {
            reason: "段違い接合".into(),
        };
        for items in [
            vec![(NodeId(0), &checked), (NodeId(0), &skipped)],
            vec![(NodeId(0), &skipped), (NodeId(0), &checked)],
        ] {
            assert!(incomplete_joint_nodes(items).contains(&NodeId(0)));
        }
        assert!(incomplete_joint_nodes([(NodeId(0), &checked)]).is_empty());
    }

    #[test]
    fn rc_joint_reference_and_hoop_recommendation_have_no_verdict_in_the_viewer() {
        let checks = vec![
            JointCheck {
                node: NodeId(0),
                label: "接合部(RC)（参考）".into(),
                kind: sepika_design_jp::joint_wiring::JointKind::RcShear {
                    axis: 0,
                    positive_side: None,
                    role: sepika_design_jp::joint_wiring::RcJointRole::Reference,
                },
                seismic_scope: None,
                outcome: CheckOutcome::Checked(CheckResult {
                    basis: "偏心の影響は別途照査".into(),
                    detail: String::new(),
                    components: vec![CheckComponent {
                        section: None,
                        kind: CheckKind::Shear,
                        ratio: 1.3,
                        detail: String::new(),
                    }],
                }),
            },
            JointCheck {
                node: NodeId(0),
                label: "接合部帯筋(RC)（算定値）".into(),
                kind: sepika_design_jp::joint_wiring::JointKind::RcHoopRecommendation,
                seismic_scope: None,
                outcome: skipped("D10 間隔 120 mm 以下"),
            },
        ];
        let (hoop_ratios, hoop_incomplete) =
            joint_ratios_for_filter(&checks[1..], CheckRatioFilter::Max);
        assert!(hoop_ratios.is_empty() && hoop_incomplete.is_empty());
        for filter in [
            CheckRatioFilter::Max,
            CheckRatioFilter::Kind(CheckKind::Shear),
            CheckRatioFilter::Kind(CheckKind::Provision),
        ] {
            let (ratios, incomplete) = joint_ratios_for_filter(&checks, filter);
            assert!(ratios.is_empty());
            assert!(incomplete.contains(&NodeId(0)));
        }
        let mut app = App::default();
        app.session.core.scoped.results = Some(crate::app::ResultsBundle {
            unassigned: crate::app::FrameChecks {
                joint_checks: checks,
                ..Default::default()
            },
            ..Default::default()
        });
        app.session.certify_design_fixture();
        let ctx = egui::Context::default();
        let mut text = String::new();
        for _ in 0..2 {
            let output = ctx.run_ui(
                egui::RawInput {
                    screen_rect: Some(egui::Rect::from_min_size(
                        egui::Pos2::ZERO,
                        egui::vec2(1600.0, 1000.0),
                    )),
                    events: vec![egui::Event::PointerMoved(egui::pos2(30.0, 30.0))],
                    ..Default::default()
                },
                |ui| show_node_check_tooltip(ui, &app, NodeId(0), &Default::default()),
            );
            for shape in output.shapes {
                if let egui::Shape::Text(t) = shape.shape {
                    text.push_str(t.galley.text());
                }
            }
        }
        for visible in [
            "1.30",
            "参考",
            "偏心の影響は別途照査",
            "算定値",
            "D10 間隔 120 mm 以下",
        ] {
            assert!(text.contains(visible), "{visible}: {text}");
        }
        for hidden in ["OK", "NG", "1.00"] {
            assert!(!text.contains(hidden), "{hidden}: {text}");
        }
    }
}

#[cfg(test)]
mod issue901_tests {
    use super::tests::member_ratios_for_filter;
    use super::*;
    #[test]
    fn issue901_failed_provision_survives_all_filters_and_mixed_positions() {
        let failure = CheckOutcome::Checked(CheckResult {
            basis: "令65条".into(),
            detail: String::new(),
            components: vec![CheckComponent {
                section: None,
                kind: CheckKind::Provision,
                ratio: 1.0000005,
                detail: "λ=200.0001 > 法定上限200（応力度比ではありません）".into(),
            }],
        });
        let success = CheckOutcome::Checked(CheckResult {
            basis: String::new(),
            detail: String::new(),
            components: vec![CheckComponent {
                section: None,
                kind: CheckKind::Bending,
                ratio: 0.2,
                detail: String::new(),
            }],
        });
        for filter in std::iter::once(CheckRatioFilter::Max)
            .chain(ALL_KINDS.into_iter().map(CheckRatioFilter::Kind))
        {
            let checks = vec![MemberChecks {
                elem: ElemId(0),
                positions: vec![
                    PositionCheck {
                        seismic_scope: None,
                        xi: 0.0,
                        outcome: success.clone(),
                    },
                    PositionCheck {
                        seismic_scope: None,
                        xi: 0.5,
                        outcome: failure.clone(),
                    },
                    PositionCheck {
                        seismic_scope: None,
                        xi: 1.0,
                        outcome: CheckOutcome::Skipped {
                            reason: "主軸未確認".into(),
                        },
                    },
                ],
            }];
            let aggregate = member_ratios_for_filter(&checks, filter);
            assert_eq!(aggregate[&ElemId(0)], (1.0000005, false));
            assert_eq!(
                theme::check_ratio_color(aggregate[&ElemId(0)].0),
                theme::PARETO_RED
            );
        }
    }

    fn angle_app() -> App {
        use sepika_core::ids::{LoadCaseId, MaterialId, SectionId};
        use sepika_core::model::{
            FrameSectionUse, LoadCase, LoadCaseKind, LoadCombination, NodalLoad,
        };
        let base = crate::app::design_input_tests::pure_bending();
        let mut model = base.core.model.clone();
        model.materials[0].name = "SS400".into();
        model.nodes[1].coord = [6000.0, 0.0, 0.0];
        let mut section = sepika_core::section_shape::SectionShape::SteelAngle {
            leg_a: 100.0,
            leg_b: 100.0,
            thick: 10.0,
        }
        .to_section(SectionId(0), "L100x100x10".into());
        section.frame_use = Some(FrameSectionUse::Girder);
        section.material = Some(MaterialId(0));
        model.sections = vec![section];
        model.load_cases = vec![
            LoadCase {
                origin: Default::default(),
                id: LoadCaseId(0),
                name: "G0".into(),
                kind: LoadCaseKind::Dead,
                nodal: vec![],
                member: vec![],
            },
            LoadCase {
                origin: Default::default(),
                id: LoadCaseId(1),
                name: "P0".into(),
                kind: LoadCaseKind::Live,
                nodal: vec![],
                member: vec![],
            },
            LoadCase {
                origin: Default::default(),
                id: LoadCaseId(2),
                name: "W".into(),
                kind: LoadCaseKind::Wind,
                nodal: vec![NodalLoad::manual(
                    NodeId(1),
                    [1000.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                )],
                member: vec![],
            },
        ];
        model.combinations = [1.0, -1.0]
            .into_iter()
            .enumerate()
            .map(|(i, factor)| LoadCombination {
                id: sepika_core::ids::LoadCombinationId(i as u32),
                display_only: false,
                name: format!("G+P+{factor}W"),
                terms: vec![
                    (LoadCaseId(0), 1.0),
                    (LoadCaseId(1), 1.0),
                    (LoadCaseId(2), factor),
                ],
            })
            .collect();
        let mut app = App::default();
        app.load_model(model);
        app.session.core.analysis_cfg.threads = 1;
        app.run_combination(0);
        assert!(
            app.session.core.scoped.last_error.is_none(),
            "{:?}",
            app.session.core.scoped.last_error
        );
        app.ui.view.check_ratio_label_all = true;
        app
    }
    fn render_two_node_checks(app: &mut App) -> egui::FullOutput {
        egui::Context::default().run_ui(Default::default(), |ui| {
            draw_check_ratio(
                ui.painter(),
                app,
                &app.session.core.model,
                &[egui::pos2(100.0, 500.0), egui::pos2(500.0, 500.0)],
                Default::default(),
            );
            crate::design_view::design_table(ui, app);
        })
    }
    fn is_gray_member(output: &egui::FullOutput) -> bool {
        let colors: Vec<_> = output
            .shapes
            .iter()
            .filter_map(|s| match &s.shape {
                egui::Shape::LineSegment { points, stroke }
                    if *points == [egui::pos2(100.0, 500.0), egui::pos2(500.0, 500.0)] =>
                {
                    Some(stroke.color)
                }
                _ => None,
            })
            .collect();
        colors == [theme::GRAY_600]
    }
    fn has_text(shape: &egui::Shape, text: &str) -> bool {
        match shape {
            egui::Shape::Text(t) => t.galley.text().contains(text),
            egui::Shape::Vec(parts) => parts.iter().any(|p| has_text(p, text)),
            _ => false,
        }
    }
    #[test]
    fn issue901_angle_mixed_positions_draw_unknown_gray_and_keep_reasons_for_all_filters() {
        use sepika_element::frame::beam::MemberForces;
        let mut app = angle_app();
        let mf = MemberForces {
            at: vec![
                (0.0, [1000.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
                (0.5, [-1000.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
                (1.0, [0.0; 6]),
            ],
        };
        let report = sepika_design_jp::run_member_design_checks(
            &app.session.core.model,
            &[(ElemId(0), mf)],
            &[],
            &Default::default(),
        )
        .unwrap();
        assert_eq!(report.member_checks.len(), 3);
        app.session
            .core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .member_checks = crate::app::group_member_checks(
            sepika_design_jp::steel_route_two::ScopedReport::from(report).member_checks,
        );
        let checks = &app.current_design_results().unwrap().member_checks;
        assert_eq!(
            checks[0]
                .positions
                .iter()
                .filter(|p| matches!(p.outcome, CheckOutcome::Checked(_)))
                .count(),
            2
        );
        let (_, rows) = build_tooltip_rows(&checks[0].positions);
        assert!(rows.iter().any(|r| matches!(&r.verdict, RowVerdict::Skipped(reason) if reason.contains("山形鋼") && reason.contains("主軸"))));
        for filter in std::iter::once(CheckRatioFilter::Max)
            .chain(ALL_KINDS.into_iter().map(CheckRatioFilter::Kind))
        {
            app.ui.view.check_ratio_filter = filter;
            assert!(!member_ratios_for_filter(
                &app.current_design_results().unwrap().member_checks,
                filter
            )
            .contains_key(&ElemId(0)));
            let rendered = render_two_node_checks(&mut app);
            assert!(is_gray_member(&rendered));
            assert!(rendered
                .shapes
                .iter()
                .any(|s| has_text(&s.shape, "圧縮山形鋼")));
        }
    }
    #[test]
    fn issue901_angle_selected_combinations_do_not_reuse_tension_success_for_compression() {
        let mut app = angle_app();
        assert!(
            member_ratios_for_filter(
                &app.current_design_results().unwrap().member_checks,
                CheckRatioFilter::Max
            )[&ElemId(0)]
                .1
        );
        assert!(!is_gray_member(&render_two_node_checks(&mut app)));
        app.run_combination(1);
        assert!(
            app.session.core.scoped.last_error.is_none(),
            "{:?}",
            app.session.core.scoped.last_error
        );
        assert!(app.current_design_results().unwrap().member_checks[0].positions.iter().all(|p| matches!(&p.outcome, CheckOutcome::Skipped { reason } if reason.contains("主軸"))));
        for filter in std::iter::once(CheckRatioFilter::Max)
            .chain(ALL_KINDS.into_iter().map(CheckRatioFilter::Kind))
        {
            app.ui.view.check_ratio_filter = filter;
            assert!(is_gray_member(&render_two_node_checks(&mut app)));
        }
        app.run_combination(0);
        app.ui.view.check_ratio_filter = CheckRatioFilter::Max;
        assert!(
            member_ratios_for_filter(
                &app.current_design_results().unwrap().member_checks,
                CheckRatioFilter::Max
            )[&ElemId(0)]
                .1
        );
        assert!(!is_gray_member(&render_two_node_checks(&mut app)));
    }
}

#[cfg(test)]
mod incomplete_evidence_tests {
    use super::tests::{
        has_unrated_positions, incomplete_joint_nodes, joint_ratios_for_filter,
        member_ratios_for_filter,
    };
    use super::*;

    fn rendered_wall_checks(
        app: &App,
        checks: &[sepika_design_jp::wall_check::WallCheck],
        surface: usize,
    ) -> String {
        let ctx = egui::Context::default();
        let mut labels = String::new();
        for _ in 0..2 {
            let output = ctx.run_ui(Default::default(), |ui| {
                if surface == 0 {
                    crate::design_view::wall_checks_ui(ui, checks);
                } else {
                    draw_legend(
                        ui.painter(),
                        app,
                        &app.session
                            .core
                            .scoped
                            .results
                            .as_ref()
                            .unwrap()
                            .envelope(Default::default(), CheckRatioFilter::Max),
                        CheckRatioFilter::Max,
                        true,
                        false,
                    );
                }
            });
            for shape in &output.shapes {
                if let egui::Shape::Text(t) = &shape.shape {
                    labels.push_str(t.galley.text());
                }
            }
        }
        labels
    }
    #[test]
    fn malformed_components_are_unrated_in_diagram_filters_and_tooltips() {
        for ratio in [None, Some(f64::NAN), Some(f64::INFINITY), Some(-0.5)] {
            let outcome = CheckOutcome::Checked(CheckResult {
                basis: String::new(),
                detail: String::new(),
                components: ratio
                    .map(|ratio| CheckComponent {
                        section: None,
                        kind: CheckKind::AxialBending,
                        ratio,
                        detail: String::new(),
                    })
                    .into_iter()
                    .collect(),
            });
            assert_eq!(ratio_for_filter(&outcome, CheckRatioFilter::Max), None);
            assert_eq!(
                ratio_for_filter(&outcome, CheckRatioFilter::Kind(CheckKind::AxialBending)),
                None
            );
            let (_, rows) = build_tooltip_rows(&[PositionCheck {
                seismic_scope: None,
                xi: 0.5,
                outcome,
            }]);
            assert!(matches!(rows[0].verdict, RowVerdict::Skipped(_)));
            assert!(rows[0].values.iter().all(Option::is_none));
        }
    }
    fn outcome(ratio: Option<f64>) -> CheckOutcome {
        CheckOutcome::Checked(CheckResult {
            basis: String::new(),
            detail: String::new(),
            components: ratio
                .map(|ratio| CheckComponent {
                    section: None,
                    kind: CheckKind::Bending,
                    ratio,
                    detail: String::new(),
                })
                .into_iter()
                .collect(),
        })
    }

    #[test]
    fn mixed_and_all_malformed_components_never_make_members_or_nodes_fully_ok() {
        for invalid in [None, Some(f64::NAN), Some(f64::INFINITY), Some(-0.5)] {
            for ratios in [
                [Some(0.6), invalid],
                [invalid, invalid],
                [Some(1.2), invalid],
            ] {
                let positions: Vec<_> = ratios
                    .into_iter()
                    .enumerate()
                    .map(|(i, r)| PositionCheck {
                        seismic_scope: None,
                        xi: i as f64,
                        outcome: outcome(r),
                    })
                    .collect();
                assert!(has_unrated_positions(&positions));
                let checks = [MemberChecks {
                    elem: ElemId(2),
                    positions,
                }];
                let incomplete = incomplete_joint_nodes(
                    checks[0].positions.iter().map(|p| (NodeId(3), &p.outcome)),
                );
                assert!(incomplete.contains(&NodeId(3)));
                let joints: Vec<_> = checks[0]
                    .positions
                    .iter()
                    .map(|p| JointCheck {
                        node: NodeId(3),
                        label: String::new(),
                        kind: sepika_design_jp::joint_wiring::JointKind::RcInput,
                        seismic_scope: None,
                        outcome: p.outcome.clone(),
                    })
                    .collect();
                for filter in [
                    CheckRatioFilter::Max,
                    CheckRatioFilter::Kind(CheckKind::Bending),
                ] {
                    let members = member_ratios_for_filter(&checks, filter);
                    assert!(!members.get(&ElemId(2)).is_some_and(|(_, ok)| *ok));
                    if ratios[0] == Some(1.2) {
                        assert_eq!(members.get(&ElemId(2)), Some(&(1.2, false)));
                    }
                    let (nodes, unrated) = joint_ratios_for_filter(&joints, filter);
                    assert!(unrated.contains(&NodeId(3)));
                    assert!(!nodes.get(&NodeId(3)).is_some_and(|(_, ok)| *ok));
                    if ratios[0] == Some(1.2) {
                        assert_eq!(nodes.get(&NodeId(3)), Some(&(1.2, false)));
                    }
                }
            }
        }
    }

    #[test]
    fn mixed_and_all_malformed_outcomes_draw_unrated_member_and_node_markers() {
        for invalid in [None, Some(f64::NAN), Some(f64::INFINITY), Some(-0.5)] {
            for first in [Some(0.6), invalid, Some(1.2)] {
                let mut app = App::default();
                let mut model = crate::sample::portal_frame();
                model.panel_zone = sepika_core::model::PanelZoneMode::None;
                assert!(app.load_model(model));
                app.run_linear_static(sepika_core::ids::LoadCaseId(0));
                app.run_design_check();
                let bundle = app.session.core.scoped.results.as_mut().unwrap();
                bundle.member_checks = vec![MemberChecks {
                    elem: ElemId(2),
                    positions: vec![
                        PositionCheck {
                            seismic_scope: None,
                            xi: 0.0,
                            outcome: outcome(first),
                        },
                        PositionCheck {
                            seismic_scope: None,
                            xi: 1.0,
                            outcome: outcome(invalid),
                        },
                    ],
                }];
                bundle.joint_checks = vec![
                    JointCheck {
                        node: NodeId(3),
                        label: "面A".into(),
                        kind: sepika_design_jp::joint_wiring::JointKind::RcInput,
                        seismic_scope: None,
                        outcome: outcome(first),
                    },
                    JointCheck {
                        node: NodeId(3),
                        label: "面B".into(),
                        kind: sepika_design_jp::joint_wiring::JointKind::RcInput,
                        seismic_scope: None,
                        outcome: outcome(invalid),
                    },
                ];
                let before = rmp_serde::to_vec_named(&app.session.core.scoped.results).unwrap();
                let ctx = egui::Context::default();
                let output = ctx.run_ui(egui::RawInput::default(), |ui| {
                    draw_check_ratio(
                        ui.painter(),
                        &app,
                        &app.session.core.model,
                        &[
                            egui::pos2(50.0, 200.0),
                            egui::pos2(350.0, 200.0),
                            egui::pos2(50.0, 50.0),
                            egui::pos2(350.0, 50.0),
                        ],
                        Default::default(),
                    )
                });
                let labels: Vec<_> = output
                    .shapes
                    .iter()
                    .filter_map(|s| {
                        if let egui::Shape::Text(t) = &s.shape {
                            Some(t.galley.text())
                        } else {
                            None
                        }
                    })
                    .collect();
                assert!(labels.iter().any(|l| l.contains("未検定")), "{labels:?}");
                assert!(labels.iter().any(|l| l.contains("未算定")), "{labels:?}");
                if first == Some(1.2) {
                    assert!(labels.iter().any(|l| l.contains("1.20 NG")), "{labels:?}");
                }
                assert!(!labels.iter().any(|l| l.contains("0.60")), "{labels:?}");
                assert_eq!(
                    before,
                    rmp_serde::to_vec_named(&app.session.core.scoped.results).unwrap()
                );
            }
        }
    }
    #[test]
    fn malformed_wall_components_are_unrated_in_table_and_legend_without_hiding_known_ng() {
        use sepika_design_jp::wall_check::{WallCheck, WallCheckKind, WallCheckSummary};
        for invalid in [None, Some(f64::NAN), Some(f64::INFINITY), Some(-0.5)] {
            for first in [Some(0.6), Some(1.2), invalid] {
                let checks: Vec<_> = [first, invalid]
                    .into_iter()
                    .map(|ratio| WallCheck {
                        plate: None,
                        elem: Some(ElemId(2)),
                        node: Some(NodeId(3)),
                        case: "ケース".into(),
                        kind: WallCheckKind::AllowableShear,
                        shear_method: None,
                        seismic_target: true,
                        seismic_scope: None,
                        skip_kind: None,
                        outcome: outcome(ratio),
                        reference_skeleton: None,
                    })
                    .collect();
                let before = rmp_serde::to_vec_named(&checks).unwrap();
                let displayed = crate::app::displayed_wall_checks(&checks);
                let summary = WallCheckSummary::from_checks(displayed.as_ref());
                assert_eq!(summary.n_ok_walls, 0);
                assert!(summary.n_skipped >= 1);
                if first == Some(0.6) {
                    assert_eq!((summary.n_ok, summary.n_ng, summary.n_skipped), (1, 0, 1));
                    assert_eq!(summary.n_skipped_walls, 1);
                } else if first == Some(1.2) {
                    assert_eq!((summary.n_ok, summary.n_ng, summary.n_skipped), (0, 1, 1));
                    assert_eq!(summary.n_ng_walls, 1);
                } else {
                    assert_eq!((summary.n_ok, summary.n_ng, summary.n_skipped), (0, 0, 2));
                    assert_eq!(summary.max_ratio, None);
                }
                let mut app = App::default();
                app.session.core.scoped.results = Some(crate::app::ResultsBundle {
                    unassigned: crate::app::FrameChecks {
                        wall_checks: checks.clone(),
                        ..Default::default()
                    },
                    ..Default::default()
                });
                for surface in 0..2 {
                    let labels = rendered_wall_checks(&app, &checks, surface);
                    assert!(
                        labels.contains(&format!(
                            "合格 {}・NG {}・未検定 {}",
                            summary.n_ok, summary.n_ng, summary.n_skipped
                        )),
                        "入口 {surface}: {labels}"
                    );
                    let maximum = if surface == 0 {
                        summary.max_ratio.map_or_else(
                            || "最大検定比 -".into(),
                            |ratio| format!("最大検定比 {ratio:.4}"),
                        )
                    } else {
                        summary
                            .max_ratio
                            .map_or_else(|| "max=-".into(), |ratio| format!("max={ratio:.2}"))
                    };
                    assert!(labels.contains(&maximum), "入口 {surface}: {labels}");
                }
                assert_eq!(before, rmp_serde::to_vec_named(&checks).unwrap());
                assert_eq!(
                    before,
                    rmp_serde::to_vec_named(
                        &app.session
                            .core
                            .scoped
                            .results
                            .as_ref()
                            .unwrap()
                            .wall_checks
                    )
                    .unwrap()
                );
            }
        }
    }
    #[test]
    fn same_position_partial_ng_survives_filters_tooltips_and_wall_table_and_legend() {
        use sepika_design_jp::wall_check::{WallCheck, WallCheckKind, WallCheckSummary};
        for invalid in [f64::NAN, f64::INFINITY, -0.5] {
            for valid in [Some(1.2), Some(0.6), None] {
                let mut components = vec![CheckComponent {
                    section: None,
                    kind: CheckKind::Shear,
                    ratio: invalid,
                    detail: String::new(),
                }];
                if let Some(ratio) = valid {
                    components.push(CheckComponent {
                        section: None,
                        kind: CheckKind::Bending,
                        ratio,
                        detail: String::new(),
                    });
                }
                let outcome = CheckOutcome::Checked(CheckResult {
                    basis: String::new(),
                    detail: String::new(),
                    components,
                });
                let positions = vec![PositionCheck {
                    seismic_scope: None,
                    xi: 0.5,
                    outcome: outcome.clone(),
                }];
                assert!(has_unrated_positions(&positions));
                let expected = valid.filter(|r| *r > 1.0).map(|r| (r, false));
                assert_eq!(ratio_for_filter(&outcome, CheckRatioFilter::Max), expected);
                assert_eq!(
                    ratio_for_filter(&outcome, CheckRatioFilter::Kind(CheckKind::Bending)),
                    expected
                );
                let members = member_ratios_for_filter(
                    &[MemberChecks {
                        elem: ElemId(2),
                        positions: positions.clone(),
                    }],
                    CheckRatioFilter::Max,
                );
                assert_eq!(members.get(&ElemId(2)).copied(), expected);
                let (nodes, incomplete) = joint_ratios_for_filter(
                    &[JointCheck {
                        node: NodeId(3),
                        label: String::new(),
                        kind: sepika_design_jp::joint_wiring::JointKind::RcInput,
                        seismic_scope: None,
                        outcome: outcome.clone(),
                    }],
                    CheckRatioFilter::Max,
                );
                assert!(incomplete.contains(&NodeId(3)));
                assert_eq!(nodes.get(&NodeId(3)).copied(), expected);
                let (_, tooltip) = build_tooltip_rows(&positions);
                if valid == Some(1.2) {
                    assert!(matches!(tooltip[0].verdict, RowVerdict::NgUnrated));
                    assert!(tooltip[0].values.contains(&Some(1.2)));
                } else {
                    assert!(matches!(tooltip[0].verdict, RowVerdict::Skipped(_)));
                }
                let mut diagram = App::default();
                let mut model = crate::sample::portal_frame();
                model.panel_zone = sepika_core::model::PanelZoneMode::None;
                assert!(diagram.load_model(model));
                diagram.run_linear_static(sepika_core::ids::LoadCaseId(0));
                diagram.run_design_check();
                let bundle = diagram.session.core.scoped.results.as_mut().unwrap();
                bundle.member_checks = vec![MemberChecks {
                    elem: ElemId(2),
                    positions: positions.clone(),
                }];
                bundle.joint_checks = vec![JointCheck {
                    node: NodeId(3),
                    label: String::new(),
                    kind: sepika_design_jp::joint_wiring::JointKind::RcInput,
                    seismic_scope: None,
                    outcome: outcome.clone(),
                }];
                let ctx = egui::Context::default();
                let output = ctx.run_ui(Default::default(), |ui| {
                    draw_check_ratio(
                        ui.painter(),
                        &diagram,
                        &diagram.core.model,
                        &[
                            egui::pos2(50.0, 200.0),
                            egui::pos2(350.0, 200.0),
                            egui::pos2(50.0, 50.0),
                            egui::pos2(350.0, 50.0),
                        ],
                        Default::default(),
                    )
                });
                let labels: String = output
                    .shapes
                    .iter()
                    .filter_map(|s| {
                        if let egui::Shape::Text(t) = &s.shape {
                            Some(t.galley.text())
                        } else {
                            None
                        }
                    })
                    .collect();
                assert!(
                    labels.contains("未検定") && labels.contains("未算定"),
                    "{labels}"
                );
                assert_eq!(labels.contains("1.20 NG"), valid == Some(1.2), "{labels}");
                assert!(!labels.contains("0.60"), "{labels}");
                let checks = vec![WallCheck {
                    plate: None,
                    elem: Some(ElemId(2)),
                    node: Some(NodeId(3)),
                    case: "partial".into(),
                    kind: WallCheckKind::AllowableShear,
                    shear_method: None,
                    seismic_target: true,
                    seismic_scope: None,
                    skip_kind: None,
                    outcome,
                    reference_skeleton: None,
                }];
                let original = rmp_serde::to_vec_named(&checks).unwrap();
                let displayed = crate::app::displayed_wall_checks(&checks);
                let summary = WallCheckSummary::from_checks(displayed.as_ref());
                assert_eq!(
                    (summary.n_ok, summary.n_ng, summary.n_skipped),
                    (0, usize::from(valid == Some(1.2)), 1)
                );
                assert_eq!(summary.max_ratio, valid.filter(|r| *r > 1.0));
                let mut app = App::default();
                app.session.core.scoped.results = Some(crate::app::ResultsBundle {
                    unassigned: crate::app::FrameChecks {
                        wall_checks: checks.clone(),
                        ..Default::default()
                    },
                    ..Default::default()
                });
                for surface in 0..2 {
                    let labels = rendered_wall_checks(&app, &checks, surface);
                    assert!(labels.contains("壁 1 枚 / 検定 1 件"), "{labels}");
                    assert!(
                        labels.contains(&format!(
                            "合格 0・NG {}・未検定 1",
                            usize::from(valid == Some(1.2))
                        )),
                        "{labels}"
                    );
                }
                assert_eq!(original, rmp_serde::to_vec_named(&checks).unwrap());
            }
        }
    }
    #[test]
    fn wall_counts_preserve_original_target_scope_with_outside_and_partial_ng() {
        use sepika_design_jp::wall_check::{WallCheck, WallCheckKind};
        for (targets, partial_ng, count, outside, ng, unrated) in [
            ([true, false], false, 1, 1, 0, 0),
            ([false, false], false, 0, 2, 0, 0),
            ([true, false], true, 1, 1, 1, 1),
        ] {
            let checks: Vec<_> = targets
                .into_iter()
                .map(|target| {
                    let mut result = outcome(Some(if partial_ng { 1.2 } else { 0.6 }));
                    if partial_ng {
                        if let CheckOutcome::Checked(cr) = &mut result {
                            cr.components.push(CheckComponent {
                                section: None,
                                kind: CheckKind::Shear,
                                ratio: f64::NAN,
                                detail: String::new(),
                            });
                        }
                    }
                    WallCheck {
                        plate: None,
                        elem: Some(ElemId(2)),
                        node: Some(NodeId(3)),
                        case: String::new(),
                        kind: WallCheckKind::AllowableShear,
                        shear_method: None,
                        seismic_target: target,
                        seismic_scope: None,
                        skip_kind: None,
                        outcome: result,
                        reference_skeleton: None,
                    }
                })
                .collect();
            let before = rmp_serde::to_vec_named(&checks).unwrap();
            let summary = crate::app::displayed_wall_summary(&checks);
            assert_eq!(
                (
                    summary.n_checks,
                    summary.n_outside,
                    summary.n_ng,
                    summary.n_skipped
                ),
                (count, outside, ng, unrated)
            );
            assert_eq!(summary.n_walls, usize::from(count > 0));
            let mut app = App::default();
            app.session.core.scoped.results = Some(crate::app::ResultsBundle {
                unassigned: crate::app::FrameChecks {
                    wall_checks: checks.clone(),
                    ..Default::default()
                },
                ..Default::default()
            });
            for surface in 0..2 {
                let labels = rendered_wall_checks(&app, &checks, surface);
                assert!(
                    labels.contains(&format!(
                        "壁 {} 枚 / 検定 {count} 件",
                        usize::from(count > 0)
                    )),
                    "{surface}: {labels}"
                );
                assert!(
                    labels.contains(&format!("NG {ng}・未検定 {unrated} / 対象外 {outside}")),
                    "{surface}: {labels}"
                );
            }
            assert_eq!(before, rmp_serde::to_vec_named(&checks).unwrap());
        }
    }
}
