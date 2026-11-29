//! 時刻歴モード（[`super::ViewMode::TimeHistory`]）で部材をクリックした際に開く
//! 詳細ウィンドウ。
//!
//! - ブレース・ダンパー・節点ばねの履歴ループは軸力と軸方向相対変位を表示する。
//!   零長の節点ばねでは、全体座標系での成分別表示に切り替わる。
//!   梁・柱の履歴ループは材端モーメントと材端回転角を表示する。
//!   現在フレームの位置をループ上にマーカー表示し、フレームスライダーと連動する。

use crate::app::App;
use crate::theme;
use sepika_core::geom::vec3::dist as member_len3;
use sepika_core::ids::ElemId;
use sepika_core::model::ElementKind;
use sepika_core::units::to_display::{force_kn, moment_kn_m};
use sepika_element::frame::beam::MemberForces;
use sepika_element::transform::LocalFrame;
use sepika_solver::dynamic::timehistory::ThRecording;

/// ループ表示の分類（要素種別による）。
#[derive(Clone, Copy, PartialEq, Eq)]
enum LoopKind {
    /// 軸力系（ブレース・ダンパー・節点ばね）: N - δ
    Axial,
    /// 梁・柱（曲げ材）: M - θ
    Flexural,
    /// 上記以外（壁・パネルゾーン等）: ループ表示非対応
    Unsupported,
}

fn loop_kind_of(kind: &ElementKind) -> LoopKind {
    match kind {
        ElementKind::Brace { .. } | ElementKind::Damper | ElementKind::NodalSpring => {
            LoopKind::Axial
        }
        ElementKind::Beam => LoopKind::Flexural,
        ElementKind::Wall | ElementKind::PanelZone => LoopKind::Unsupported,
    }
}

/// 要素種別の日本語表示名。
fn kind_label(kind: &ElementKind) -> &'static str {
    match kind {
        ElementKind::Beam => "梁・柱",
        ElementKind::Wall => "耐震壁",
        ElementKind::PanelZone => "パネルゾーン",
        ElementKind::Brace { .. } => "ブレース",
        ElementKind::NodalSpring => "節点ばね",
        ElementKind::Damper => "ダンパー",
    }
}

/// 軸力系要素の軸方向相対変位 δ [mm]（引張を正）。
///
/// 両端節点の変位差（並進成分のみ）を、未変形材軸方向（i→j の単位ベクトル）へ
/// 射影する。部材長が 1e-9 mm 未満の場合は 0 を返す。
pub(super) fn axial_relative_disp(
    p_i: [f64; 3],
    p_j: [f64; 3],
    d_i: [f64; 6],
    d_j: [f64; 6],
) -> f64 {
    let len = member_len3(p_i, p_j);
    if len < 1e-9 {
        return 0.0;
    }
    let ex = [
        (p_j[0] - p_i[0]) / len,
        (p_j[1] - p_i[1]) / len,
        (p_j[2] - p_i[2]) / len,
    ];
    let du = [d_j[0] - d_i[0], d_j[1] - d_i[1], d_j[2] - d_i[2]];
    du[0] * ex[0] + du[1] * ex[1] + du[2] * ex[2]
}

/// 3 次元ベクトルの内積。
use sepika_core::geom::vec3::dot as dot3;

/// 軸力系要素の荷重変形ループで表示する成分。
/// `MemberForces::at` の力成分の並び `[N,Qy,Qz,Mx,My,Mz]` の先頭 3 つに対応する。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AxialComponent {
    /// 軸方向（局所 x）。`MemberForces` の N。
    Axial,
    /// せん断 y（局所 y）。`MemberForces` の Qy。
    ShearY,
    /// せん断 z（局所 z）。`MemberForces` の Qz。
    ShearZ,
}

impl AxialComponent {
    /// `MemberForces::at` の力配列 `[N,Qy,Qz,Mx,My,Mz]` の添字（0..3）。
    /// 零長の節点ばねでは全体座標系の X・Y・Z 成分に対応する。
    fn axis_index(self) -> usize {
        match self {
            Self::Axial => 0,
            Self::ShearY => 1,
            Self::ShearZ => 2,
        }
    }

    /// プロットの軸ラベル `(横軸=δ, 縦軸=力)`。
    fn axis_labels(self) -> (&'static str, &'static str) {
        match self {
            Self::Axial => ("δ [mm]", "N [kN]"),
            Self::ShearY => ("δy [mm]", "Qy [kN]"),
            Self::ShearZ => ("δz [mm]", "Qz [kN]"),
        }
    }

    /// 成分切替 UI のラベル。
    fn selector_label(self) -> &'static str {
        match self {
            Self::Axial => "軸(N-δ)",
            Self::ShearY => "せん断y(Qy-δy)",
            Self::ShearZ => "せん断z(Qz-δz)",
        }
    }
}

/// 梁・柱の材端回転角（弦からのたわみ角）[rad] を返す `(ry_i, rz_i, ry_j, rz_j)`。
///
/// `sepika-solver` の増分解析（`nonlinear::pushover::member_response`）と同じ
/// 算定式: 局所たわみ v（ey 方向）・w（ez 方向）の弦回転を節点回転の局所成分から
/// 差し引く（x-y 面: θz-(v_j-v_i)/L、x-z 面: θy+(w_j-w_i)/L）。剛体回転（層間変形
/// による部材全体の傾き）を除いた「材端の回転」が M-θ 履歴として意味を持つため。
pub(super) fn beam_end_rotations(
    p_i: [f64; 3],
    p_j: [f64; 3],
    ref_vector: [f64; 3],
    d_i: [f64; 6],
    d_j: [f64; 6],
) -> Option<(f64, f64, f64, f64)> {
    let length = member_len3(p_i, p_j);
    if length < 1e-9 {
        return Some((0.0, 0.0, 0.0, 0.0));
    }
    let frame = LocalFrame::from_nodes(p_i, p_j, ref_vector).ok()?;
    let ey = frame.rot[1];
    let ez = frame.rot[2];
    let u_i = [d_i[0], d_i[1], d_i[2]];
    let u_j = [d_j[0], d_j[1], d_j[2]];
    let r_i = [d_i[3], d_i[4], d_i[5]];
    let r_j = [d_j[3], d_j[4], d_j[5]];
    let chord_v = (dot3(u_j, ey) - dot3(u_i, ey)) / length;
    let chord_w = (dot3(u_j, ez) - dot3(u_i, ez)) / length;
    let ry_i = dot3(r_i, ey) + chord_w;
    let rz_i = dot3(r_i, ez) - chord_v;
    let ry_j = dot3(r_j, ey) + chord_w;
    let rz_j = dot3(r_j, ez) - chord_v;
    Some((ry_i, rz_i, ry_j, rz_j))
}

/// 当該要素の内力が 1 フレームでも記録されているか（要素種別によっては
/// `state_member_forces`/`recover_forces` が `None` を返し続け、記録が存在しない）。
fn elem_has_force_recording(rec: &ThRecording, elem_idx: usize) -> bool {
    rec.member_forces
        .iter()
        .any(|frame| frame.get(elem_idx).is_some_and(|o| o.is_some()))
}

/// 時刻歴詳細ウィンドウ（`app.ui.scoped.th_detail_elem` があれば表示）。
pub(crate) fn show_th_detail_window_at(ui: &egui::Ui, app: &mut App, view: &super::ViewportState) {
    let Some(elem_id) = app.ui.scoped.th_detail_elem else {
        return;
    };
    let mut open = true;
    let window = egui::Window::new(format!("時刻歴詳細: 部材 #{}", elem_id.0))
        .id(egui::Id::new("th_detail_window"))
        .resizable(true)
        .collapsible(true)
        .default_size([460.0, 640.0])
        .open(&mut open)
        .show(ui.ctx(), |ui| {
            egui::ScrollArea::vertical().show(ui, |ui| {
                draw_th_detail_content_at(ui, app, elem_id, view.th_frame, view);
            });
        });
    if let Some(window) = window {
        crate::theme::window_outline(&window.response);
    }
    if !open {
        app.ui.scoped.th_detail_elem = None;
    }
}

/// `app.ui.view.th_detail_axis_z` は一時的にローカル変数へ取り出し、`ThRecording` の
/// 借用（`app.core.scoped.results` 由来。フレーム数×要素数の内力を持つため複製すると重い）と
/// `app: &mut App` の同時使用を避け、最後にまとめて書き戻す
/// （§実装内容2 のループ本体は `app.core.model`／`app.core.scoped.results` の共有参照のみで完結する）。
fn draw_th_detail_content_at(
    ui: &mut egui::Ui,
    app: &mut App,
    elem_id: ElemId,
    frame: usize,
    view: &super::ViewportState,
) {
    if app.core.scoped.staleness.results_stale {
        ui.colored_label(
            theme::WARN_TEXT,
            "⚠ モデルが編集されています。解析を再実行してください\
             （履歴は前回解析時点のままのため非表示にしています）。",
        );
        return;
    }
    let Some(th_result) = view.spatial_result(app) else {
        ui.colored_label(theme::GRAY_600, "時刻歴の詳細記録がありません。");
        return;
    };
    if view.spatial_case_id(app).is_some_and(|id| {
        app.require_result_input(crate::app::ResultInputKey::TimeHistory(id))
            .is_err()
    }) {
        ui.colored_label(
            theme::WARN_TEXT,
            "選択中の時刻歴結果の生成入力と現在のモデルの一致を確認できません。解析を再実行してください。",
        );
        return;
    }
    let display = super::wall_expanded_view_model(&app.core.model);
    let Some(elem_idx) = display.elements.iter().position(|e| e.id == elem_id) else {
        ui.colored_label(theme::GRAY_600, "この部材はモデルから削除されています。");
        return;
    };
    let elem = &display.elements[elem_idx];
    let Some(recording) = th_result.recording.as_ref() else {
        ui.colored_label(
            theme::GRAY_600,
            "時刻歴の詳細記録がないため、内力履歴を表示できません。確認するには解析を再実行してください。",
        );
        return;
    };
    let Some(axis) = super::member_axis_endpoints(elem, display.as_ref()) else {
        ui.colored_label(theme::GRAY_600, "材軸端点を取得できません。");
        return;
    };
    let (p_i, p_j) = (axis.p_i, axis.p_j);
    let (n0, n1) = (axis.n0, axis.n1);

    ui.label(format!("部材 #{}（{}）", elem_id.0, kind_label(&elem.kind)));
    let n_frames = recording.frame_time.len();
    let frame = frame.min(n_frames.saturating_sub(1));
    if let Some(t) = recording.frame_time.get(frame) {
        ui.label(format!(
            "現在フレーム: {frame}/{} (t={:.3}s)",
            n_frames.saturating_sub(1),
            t
        ));
    }
    ui.separator();

    ui.strong("荷重変形関係の履歴ループ");
    let mut axis_z = app.ui.view.th_detail_axis_z;
    let mut axial_component = match app.ui.scoped.th_detail_axial_component {
        Some((id, c)) if id == elem_id => c,
        _ => AxialComponent::Axial,
    };
    match loop_kind_of(&elem.kind) {
        LoopKind::Axial => draw_axial_loop(
            ui,
            recording,
            elem_id,
            elem_idx,
            n0,
            n1,
            p_i,
            p_j,
            frame,
            &mut axial_component,
        ),
        LoopKind::Flexural => draw_flexural_loop(
            ui,
            recording,
            elem_id,
            elem_idx,
            n0,
            n1,
            p_i,
            p_j,
            elem.local_axis.ref_vector,
            frame,
            &mut axis_z,
        ),
        LoopKind::Unsupported if matches!(elem.kind, ElementKind::Wall) => {
            if elem_has_force_recording(recording, elem_idx) {
                draw_flexural_loop(
                    ui,
                    recording,
                    elem_id,
                    elem_idx,
                    n0,
                    n1,
                    p_i,
                    p_j,
                    elem.local_axis.ref_vector,
                    frame,
                    &mut axis_z,
                );
            } else {
                ui.colored_label(theme::GRAY_600, "この耐震壁の内力は記録されていません。");
            }
        }
        LoopKind::Unsupported => {
            ui.colored_label(
                theme::GRAY_600,
                "この要素種別はループ表示に対応していません。",
            );
        }
    }

    app.ui.view.th_detail_axis_z = axis_z;
    app.ui.scoped.th_detail_axial_component = Some((elem_id, axial_component));
}

/// 軸力系要素（ブレース・ダンパー・節点ばね）の荷重変形ループ。
/// 零長の節点ばねは節点変位と内力の全体座標成分を表示する。
#[allow(clippy::too_many_arguments)]
fn draw_axial_loop(
    ui: &mut egui::Ui,
    rec: &ThRecording,
    elem_id: ElemId,
    elem_idx: usize,
    n0: usize,
    n1: usize,
    p_i: [f64; 3],
    p_j: [f64; 3],
    cur_frame: usize,
    component: &mut AxialComponent,
) {
    if !elem_has_force_recording(rec, elem_idx) {
        ui.colored_label(theme::GRAY_600, "この部材の内力は記録されていません。");
        return;
    }
    let zero_length = member_len3(p_i, p_j) < 1e-9;
    if zero_length {
        ui.horizontal(|ui| {
            ui.label("成分:");
            for c in [
                AxialComponent::ShearY,
                AxialComponent::ShearZ,
                AxialComponent::Axial,
            ] {
                ui.selectable_value(component, c, c.selector_label());
            }
        });
    }
    let component = if zero_length {
        *component
    } else {
        AxialComponent::Axial
    };

    let point = |f: usize| -> Option<[f64; 2]> {
        axial_point(rec, elem_idx, n0, n1, p_i, p_j, component, f)
    };
    let series: Vec<[f64; 2]> = (0..rec.frame_time.len()).filter_map(point).collect();
    let current = point(cur_frame);
    let (xlabel, ylabel) = component.axis_labels();

    egui_plot::Plot::new(format!("th_axial_{}", elem_id.0))
        .x_axis_label(xlabel)
        .y_axis_label(ylabel)
        .height(220.0)
        .show(ui, |plot_ui| {
            plot_ui.line(
                egui_plot::Line::new("荷重変形関係", egui_plot::PlotPoints::from(series))
                    .color(theme::DATA_BLUE)
                    .width(1.5_f32),
            );
            if let Some(p) = current {
                plot_ui.points(
                    egui_plot::Points::new("現在フレーム", egui_plot::PlotPoints::from(vec![p]))
                        .color(theme::PARETO_RED)
                        .radius(5.0_f32)
                        .shape(egui_plot::MarkerShape::Circle),
                );
            }
        });
}

/// フレーム `f` の変位 [mm] と力 [kN] を返す。内力か変位が欠けていれば `None`。
#[allow(clippy::too_many_arguments)]
fn axial_point(
    rec: &ThRecording,
    elem_idx: usize,
    n0: usize,
    n1: usize,
    p_i: [f64; 3],
    p_j: [f64; 3],
    component: AxialComponent,
    f: usize,
) -> Option<[f64; 2]> {
    let mf = rec.member_forces.get(f)?.get(elem_idx)?.as_ref()?;
    let force = force_kn(mf.at.first()?.1[component.axis_index()]);
    let disp_frame = rec.node_disp.get(f)?;
    let d_i = *disp_frame.get(n0)?;
    let d_j = *disp_frame.get(n1)?;
    let delta = if member_len3(p_i, p_j) < 1e-9 {
        let axis = component.axis_index();
        d_j[axis] - d_i[axis]
    } else {
        axial_relative_disp(p_i, p_j, d_i, d_j)
    };
    Some([delta, force])
}

/// 梁・柱の M-θ ループ（i端・j端、強軸/弱軸切替可能）。
///
/// `axis_z`（表示中の曲げ軸）は呼び出し側（`App::th_detail_axis_z`）が保持する
/// 状態をローカル変数として受け渡す。`ThRecording` の借用（`app.core.scoped.results` 由来）と
/// `app: &mut App` の同時使用を避けるため、`App` そのものは受け取らない。
#[allow(clippy::too_many_arguments)]
fn draw_flexural_loop(
    ui: &mut egui::Ui,
    rec: &ThRecording,
    elem_id: ElemId,
    elem_idx: usize,
    n0: usize,
    n1: usize,
    p_i: [f64; 3],
    p_j: [f64; 3],
    ref_vector: [f64; 3],
    cur_frame: usize,
    axis_z: &mut bool,
) {
    if !elem_has_force_recording(rec, elem_idx) {
        ui.colored_label(theme::GRAY_600, "この部材の内力は記録されていません。");
        return;
    }
    ui.horizontal(|ui| {
        ui.label("成分:");
        ui.selectable_value(axis_z, true, "強軸(Mz-θz)");
        ui.selectable_value(axis_z, false, "弱軸(My-θy)");
    });
    let axis_z = *axis_z;

    let point = |f: usize| -> Option<([f64; 2], [f64; 2])> {
        flexural_points(rec, elem_idx, n0, n1, p_i, p_j, ref_vector, axis_z, f)
    };
    let mut i_pts = Vec::with_capacity(rec.frame_time.len());
    let mut j_pts = Vec::with_capacity(rec.frame_time.len());
    for f in 0..rec.frame_time.len() {
        if let Some((pi, pj)) = point(f) {
            i_pts.push(pi);
            j_pts.push(pj);
        }
    }
    let current = point(cur_frame);
    let axis_label = if axis_z { "z" } else { "y" };

    egui_plot::Plot::new(format!("th_flex_{}", elem_id.0))
        .x_axis_label(format!("θ{axis_label} [rad]"))
        .y_axis_label(format!("M{axis_label} [kN·m]"))
        .legend(egui_plot::Legend::default())
        .height(240.0)
        .show(ui, |plot_ui| {
            plot_ui.line(
                egui_plot::Line::new("i端", egui_plot::PlotPoints::from(i_pts))
                    .color(theme::DATA_BLUE)
                    .width(1.5_f32),
            );
            plot_ui.line(
                egui_plot::Line::new("j端", egui_plot::PlotPoints::from(j_pts))
                    .color(theme::PARETO_RED)
                    .width(1.5_f32),
            );
            if let Some((pi, pj)) = current {
                plot_ui.points(
                    egui_plot::Points::new("i端(現在)", egui_plot::PlotPoints::from(vec![pi]))
                        .color(theme::DATA_BLUE)
                        .radius(5.0_f32)
                        .shape(egui_plot::MarkerShape::Circle),
                );
                plot_ui.points(
                    egui_plot::Points::new("j端(現在)", egui_plot::PlotPoints::from(vec![pj]))
                        .color(theme::PARETO_RED)
                        .radius(5.0_f32)
                        .shape(egui_plot::MarkerShape::Circle),
                );
            }
        });
}

/// フレーム `f` の i端・j端 (θ[rad], M[kN·m]) を求める（強軸/弱軸は `axis_z` で選択）。
#[allow(clippy::too_many_arguments)]
fn flexural_points(
    rec: &ThRecording,
    elem_idx: usize,
    n0: usize,
    n1: usize,
    p_i: [f64; 3],
    p_j: [f64; 3],
    ref_vector: [f64; 3],
    axis_z: bool,
    f: usize,
) -> Option<([f64; 2], [f64; 2])> {
    let mf = rec.member_forces.get(f)?.get(elem_idx)?.as_ref()?;
    let (mi, mj) = end_moments(mf, axis_z)?;
    let disp_frame = rec.node_disp.get(f)?;
    let d_i = *disp_frame.get(n0)?;
    let d_j = *disp_frame.get(n1)?;
    let (ry_i, rz_i, ry_j, rz_j) = beam_end_rotations(p_i, p_j, ref_vector, d_i, d_j)?;
    let (theta_i, theta_j) = if axis_z { (rz_i, rz_j) } else { (ry_i, ry_j) };
    Some(([theta_i, moment_kn_m(mi)], [theta_j, moment_kn_m(mj)]))
}

/// `MemberForces::at` から i端（最小 pos）・j端（最大 pos）の材端モーメント
/// M[N·mm]（強軸Mz/弱軸My、「節点端モーメント」規約）を取り出す（高-1）。
///
/// `MemberForces::at` の値そのものは「断面内力」規約であり、i端（ξ<0.5）側は
/// `sepika_element::frame::beam::forces::member_forces_from_end_forces` が
/// 節点モーメントの符号を反転して格納している
/// （切断法で連続な内力場にするための反転。j端は反転なし）。
/// 一方、`beam_end_rotations` が返す θ（弦からのたわみ角）はヒンジ詳細
/// （`viewer::hinge`）・増分解析の応答抽出（`nonlinear::pushover::member_response`）
/// と同じ「節点端モーメント」規約（反転なし）を前提に算定している。
/// このため i端だけ符号を再反転し、θ と対にできる規約へ揃える
/// （反転しないと i端の M-θ 勾配の符号がヒンジ詳細と逆転する）。
fn end_moments(mf: &MemberForces, axis_z: bool) -> Option<(f64, f64)> {
    let i_at = mf
        .at
        .iter()
        .min_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal))?;
    let j_at = mf
        .at
        .iter()
        .max_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal))?;
    let idx = if axis_z { 5 } else { 4 };
    Some((-i_at.1[idx], j_at.1[idx]))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn axial_relative_disp_rigid_translation_is_zero() {
        let p_i = [0.0, 0.0, 0.0];
        let p_j = [1000.0, 0.0, 0.0];
        let d = [5.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        assert!((axial_relative_disp(p_i, p_j, d, d)).abs() < 1e-9);
    }

    /// j 端だけ材軸方向(X)へ 2mm 動けば δ=+2mm（引張伸び）。
    #[test]
    fn axial_relative_disp_elongation_positive() {
        let p_i = [0.0, 0.0, 0.0];
        let p_j = [1000.0, 0.0, 0.0];
        let d_i = [0.0; 6];
        let d_j = [2.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        let delta = axial_relative_disp(p_i, p_j, d_i, d_j);
        assert!((delta - 2.0).abs() < 1e-9);
    }

    /// 材軸に直交する変位は軸方向相対変位に寄与しない。
    #[test]
    fn axial_relative_disp_transverse_disp_ignored() {
        let p_i = [0.0, 0.0, 0.0];
        let p_j = [1000.0, 0.0, 0.0];
        let d_i = [0.0; 6];
        let d_j = [0.0, 3.0, 0.0, 0.0, 0.0, 0.0];
        assert!(axial_relative_disp(p_i, p_j, d_i, d_j).abs() < 1e-9);
    }

    /// ゼロ長部材は 0 を返す（材軸が定まらない防御的ケース）。
    #[test]
    fn axial_relative_disp_zero_length_returns_zero() {
        let p = [1.0, 2.0, 3.0];
        let d = [1.0, 0.0, 0.0, 0.0, 0.0, 0.0];
        assert_eq!(axial_relative_disp(p, p, [0.0; 6], d), 0.0);
    }

    // ref_vector=[0,1,0]のX軸材ではey=全体Y・ez=全体Zとなり、回転成分の手計算をそのまま比較できる。

    /// 剛体並進（弦回転も端部回転もゼロ）なら材端回転もゼロ。
    #[test]
    fn beam_end_rotations_rigid_translation_is_zero() {
        let p_i = [0.0, 0.0, 0.0];
        let p_j = [1000.0, 0.0, 0.0];
        let d = [0.0, 1.0, 0.0, 0.0, 0.0, 0.0];
        let (ry_i, rz_i, ry_j, rz_j) = beam_end_rotations(p_i, p_j, [0.0, 1.0, 0.0], d, d).unwrap();
        assert!(ry_i.abs() < 1e-9);
        assert!(rz_i.abs() < 1e-9);
        assert!(ry_j.abs() < 1e-9);
        assert!(rz_j.abs() < 1e-9);
    }

    /// 弦回転どおりに材端が回転していれば（弦に沿った素直な傾き、曲げなし）、
    /// 弦成分が打ち消し合い材端回転（たわみ角）はゼロになる。
    #[test]
    fn beam_end_rotations_matching_chord_cancels() {
        let p_i = [0.0, 0.0, 0.0];
        let p_j = [1000.0, 0.0, 0.0];
        // j 端を Y 方向へ 10mm 変位（弦回転 = 10/1000 = 0.01 rad、Z軸=ez まわり）。
        // 両端の節点回転（Z軸まわり）も同じ弦回転角にしておくと、曲率ゼロの
        // 剛体的な傾きになり、たわみ角は両端とも 0 になるはず。
        let chord = 10.0 / 1000.0;
        let d_i = [0.0, 0.0, 0.0, 0.0, 0.0, chord];
        let d_j = [0.0, 10.0, 0.0, 0.0, 0.0, chord];
        let (_, rz_i, _, rz_j) = beam_end_rotations(p_i, p_j, [0.0, 1.0, 0.0], d_i, d_j).unwrap();
        assert!(rz_i.abs() < 1e-9, "rz_i={rz_i}");
        assert!(rz_j.abs() < 1e-9, "rz_j={rz_j}");
    }

    /// 弦は動かず材端だけ回転していれば、その回転がそのままたわみ角になる。
    #[test]
    fn beam_end_rotations_pure_end_rotation() {
        let p_i = [0.0, 0.0, 0.0];
        let p_j = [1000.0, 0.0, 0.0];
        let d_i = [0.0; 6];
        let d_j = [0.0, 0.0, 0.0, 0.0, 0.0, 0.02];
        let (_, rz_i, _, rz_j) = beam_end_rotations(p_i, p_j, [0.0, 1.0, 0.0], d_i, d_j).unwrap();
        assert!(rz_i.abs() < 1e-9);
        assert!((rz_j - 0.02).abs() < 1e-9);
    }

    #[test]
    fn loop_kind_of_classifies_axial_and_flexural() {
        assert!(matches!(
            loop_kind_of(&ElementKind::Brace {
                tension_only: false
            }),
            LoopKind::Axial
        ));
        assert!(matches!(
            loop_kind_of(&ElementKind::Damper),
            LoopKind::Axial
        ));
        assert!(matches!(
            loop_kind_of(&ElementKind::NodalSpring),
            LoopKind::Axial
        ));
        assert!(matches!(
            loop_kind_of(&ElementKind::Beam),
            LoopKind::Flexural
        ));
        assert!(matches!(
            loop_kind_of(&ElementKind::Wall),
            LoopKind::Unsupported
        ));
    }

    #[test]
    fn zero_length_spring_loop_uses_global_translation_and_force_components() {
        let recording = ThRecording {
            frame_time: vec![0.0],
            node_disp: vec![vec![
                [1.0, 2.0, 3.0, 0.0, 0.0, 0.0],
                [3.0, 6.0, 0.0, 0.0, 0.0, 0.0],
            ]],
            member_forces: vec![vec![Some(MemberForces {
                at: vec![(0.0, [1000.0, 2000.0, -3000.0, 0.0, 0.0, 0.0])],
            })]],
            ..Default::default()
        };
        for (component, expected) in [
            (AxialComponent::Axial, [2.0, 1.0]),
            (AxialComponent::ShearY, [4.0, 2.0]),
            (AxialComponent::ShearZ, [-3.0, -3.0]),
        ] {
            assert_eq!(
                axial_point(&recording, 0, 0, 1, [0.0; 3], [0.0; 3], component, 0),
                Some(expected)
            );
        }
    }

    /// テスト用の弾性梁要素（X 軸材、ref_vector=[0,1,0]。`beam_end_rotations` の
    /// テストと同じ設定で ey=グローバルY・ez=グローバルZ とし、期待値を
    /// 手計算しやすくする）。`sepika_element::frame::beam::tests::make_test_beam`
    /// と同じ諸元。
    fn cantilever_test_beam() -> sepika_element::frame::beam::BeamElement {
        let mut model = crate::sample::portal_frame();
        model.nodes[2].coord = [0.0, 0.0, 0.0];
        model.nodes[3].coord = [1000.0, 0.0, 0.0];
        model.elements[2].local_axis.ref_vector = [0.0, 1.0, 0.0];
        sepika_element::frame::beam::BeamElement::new(&model.elements[2], &model)
    }

    /// 高-1: `flexural_points` の i端 M-θ 勾配が正になること（節点端モーメント
    /// 規約への統一を検証）。
    ///
    /// i端固定・j端自由の弾性片持ち梁（強軸 Mz 面）相当の変位を与える。荷重
    /// パラメータ P に対する理論たわみ・たわみ角 `v_j=PL³/3EI`・`θ_j=PL²/2EI`
    /// を節点変位として与え（`d_i=0`）、`BeamElement::recover_forces`（FE の
    /// 弾性解＝静定片持ち梁の理論解と一致）で内力を復元する。
    ///
    /// P を増加させた複数フレームで i端の (θ_i, M_i) を `flexural_points` から
    /// 取り出し、隣接フレーム間の勾配 ΔM/Δθ が正であることを確認する
    /// （修正前は `end_moments` が i端で符号反転しておらず、断面内力規約のまま
    /// θ と符号が逆転し負勾配になっていた）。
    #[test]
    fn flexural_points_i_end_slope_is_positive_for_elastic_cantilever() {
        let beam = cantilever_test_beam();
        let p_i = [0.0, 0.0, 0.0];
        let p_j = [1000.0, 0.0, 0.0];
        let ref_vector = [0.0, 1.0, 0.0];
        let l = 1000.0_f64;
        let ei = beam.e * beam.iz;

        let loads = [1.0_f64, 2.0, 3.0];
        let mut frame_time = Vec::new();
        let mut node_disp = Vec::new();
        let mut member_forces = Vec::new();
        for (f, &p) in loads.iter().enumerate() {
            let v_j = p * l.powi(3) / (3.0 * ei);
            let theta_j = p * l.powi(2) / (2.0 * ei);
            let d_i = [0.0; 6];
            let d_j = [0.0, v_j, 0.0, 0.0, 0.0, theta_j];
            let u_elem: [f64; 12] = [
                d_i[0], d_i[1], d_i[2], d_i[3], d_i[4], d_i[5], d_j[0], d_j[1], d_j[2], d_j[3],
                d_j[4], d_j[5],
            ];
            let mf = beam.recover_forces(&u_elem);
            frame_time.push(f as f64);
            node_disp.push(vec![d_i, d_j]);
            member_forces.push(vec![Some(mf)]);
        }
        let rec = ThRecording {
            frame_time,
            node_disp,
            member_forces,
            ..Default::default()
        };

        let mut i_pts = Vec::new();
        for f in 0..loads.len() {
            let (pi, _pj) = flexural_points(&rec, 0, 0, 1, p_i, p_j, ref_vector, true, f)
                .expect("各フレームに内力・変位の記録があるはず");
            i_pts.push(pi);
        }

        for w in i_pts.windows(2) {
            let d_theta = w[1][0] - w[0][0];
            let d_m = w[1][1] - w[0][1];
            assert!(
                d_theta.abs() > 1e-12,
                "theta_i が変化していません: {i_pts:?}"
            );
            let slope = d_m / d_theta;
            assert!(
                slope > 0.0,
                "i端の M-θ 勾配が正ではありません: slope={slope} i_pts={i_pts:?}"
            );
        }
    }

    #[test]
    fn 不正な参照方向の梁端回転は生成しない() {
        assert!(beam_end_rotations(
            [0.0, 0.0, 0.0],
            [1000.0, 0.0, 0.0],
            [f64::NAN, 0.0, 0.0],
            [0.0; 6],
            [0.0; 6],
        )
        .is_none());
    }
}
