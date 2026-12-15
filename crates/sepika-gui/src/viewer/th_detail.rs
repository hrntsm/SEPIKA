//! 時刻歴モード（[`super::ViewMode::TimeHistory`]）で部材をクリックした際に開く
//! 詳細ウィンドウ。
//!
//! - ブレース・ダンパー・節点ばねの履歴ループは軸力と軸方向相対変位を表示する。
//!   零長の節点ばねでは、全体座標系での成分別表示に切り替わる。
//!   梁・柱の履歴ループは材端モーメントと材端回転角を表示する。
//!   現在フレームの位置をループ上にマーカー表示し、フレームスライダーと連動する。

use crate::app::App;
use crate::theme;
use sepika_core::ids::ElemId;
use sepika_core::model::ElementKind;
use sepika_core::units::to_display::{force_kn, moment_kn_m};
use sepika_solver::dynamic::timehistory::{
    member_axis_endpoints, MemberAxisEndpoints, ThRecording,
};

/// ループ表示の分類（要素種別による）。
#[derive(Clone, Copy, PartialEq, Eq)]
enum LoopKind {
    /// 軸力系（ブレース・ダンパー・節点ばね）: N - δ
    Axial,
    /// 梁・柱・壁柱（曲げ材）: M - θ
    Flexural,
    /// 上記以外（パネルゾーン）: ループ表示非対応
    Unsupported,
}

fn loop_kind_of(kind: &ElementKind) -> LoopKind {
    match kind {
        ElementKind::Brace { .. } | ElementKind::Damper | ElementKind::NodalSpring => {
            LoopKind::Axial
        }
        ElementKind::Beam | ElementKind::Wall => LoopKind::Flexural,
        ElementKind::PanelZone => LoopKind::Unsupported,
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
/// 借用（`app.session.core.scoped.results` 由来。フレーム数×要素数の内力を持つため複製すると重い）と
/// `app: &mut App` の同時使用を避け、最後にまとめて書き戻す
/// （§実装内容2 のループ本体は `app.session.core.model`／`app.session.core.scoped.results` の共有参照のみで完結する）。
fn draw_th_detail_content_at(
    ui: &mut egui::Ui,
    app: &mut App,
    elem_id: ElemId,
    frame: usize,
    view: &super::ViewportState,
) {
    if app.session.core.scoped.staleness.results_stale {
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
    let display = super::wall_expanded_view_model(&app.session.core.model);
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
    let Some(axis) = member_axis_endpoints(elem_idx, display.as_ref()) else {
        ui.colored_label(theme::GRAY_600, "材軸端点を取得できません。");
        return;
    };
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
    let kind = loop_kind_of(&elem.kind);
    if kind != LoopKind::Unsupported && !axis.has_force_recording(recording) {
        let message = if elem.kind == ElementKind::Wall {
            "この耐震壁の内力は記録されていません。"
        } else {
            "この部材の内力は記録されていません。"
        };
        ui.colored_label(theme::GRAY_600, message);
    } else {
        match kind {
            LoopKind::Axial => {
                draw_axial_loop(ui, recording, elem_id, &axis, frame, &mut axial_component)
            }
            LoopKind::Flexural => {
                draw_flexural_loop(ui, recording, elem_id, &axis, frame, &mut axis_z)
            }
            LoopKind::Unsupported => {
                ui.colored_label(
                    theme::GRAY_600,
                    "この要素種別はループ表示に対応していません。",
                );
            }
        }
    }
    app.ui.view.th_detail_axis_z = axis_z;
    app.ui.scoped.th_detail_axial_component = Some((elem_id, axial_component));
}

/// 軸力系要素（ブレース・ダンパー・節点ばね）の荷重変形ループ。
/// 零長の節点ばねは節点変位と内力の全体座標成分を表示する。
fn draw_axial_loop(
    ui: &mut egui::Ui,
    rec: &ThRecording,
    elem_id: ElemId,
    axis: &MemberAxisEndpoints,
    cur_frame: usize,
    component: &mut AxialComponent,
) {
    let zero_length = axis.is_zero_length();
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
        let [delta, force] = axis.axial_point(rec, component.axis_index(), f)?;
        Some([delta, force_kn(force)])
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

/// 梁・柱の M-θ ループ（i端・j端、強軸/弱軸切替可能）。
///
/// `axis_z`（表示中の曲げ軸）は呼び出し側（`App::th_detail_axis_z`）が保持する
/// 状態をローカル変数として受け渡す。`ThRecording` の借用（`app.session.core.scoped.results` 由来）と
/// `app: &mut App` の同時使用を避けるため、`App` そのものは受け取らない。
fn draw_flexural_loop(
    ui: &mut egui::Ui,
    rec: &ThRecording,
    elem_id: ElemId,
    axis: &MemberAxisEndpoints,
    cur_frame: usize,
    axis_z: &mut bool,
) {
    ui.horizontal(|ui| {
        ui.label("成分:");
        ui.selectable_value(axis_z, true, "強軸(Mz-θz)");
        ui.selectable_value(axis_z, false, "弱軸(My-θy)");
    });
    let axis_z = *axis_z;

    let point = |f: usize| -> Option<([f64; 2], [f64; 2])> {
        let ([ti, mi], [tj, mj]) = axis.flexural_points(rec, axis_z, f)?;
        Some(([ti, moment_kn_m(mi)], [tj, moment_kn_m(mj)]))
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

#[cfg(test)]
mod tests {
    use super::*;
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
            LoopKind::Flexural
        ));
    }

    #[test]
    fn flexural_points_i_end_slope_is_positive_for_elastic_cantilever() {
        let mut model = crate::sample::portal_frame();
        model.nodes[2].coord = [0.0, 0.0, 0.0];
        model.nodes[3].coord = [1000.0, 0.0, 0.0];
        model.elements[2].local_axis.ref_vector = [0.0, 1.0, 0.0];
        let beam = sepika_element::frame::beam::BeamElement::new(&model.elements[2], &model);
        let axis = member_axis_endpoints(2, &model).unwrap();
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
            node_disp.push(vec![[0.0; 6], [0.0; 6], d_i, d_j]);
            member_forces.push(vec![None, None, Some(mf)]);
        }
        let rec = ThRecording {
            frame_time,
            node_disp,
            member_forces,
            ..Default::default()
        };

        let mut i_pts = Vec::new();
        for f in 0..loads.len() {
            let (pi, _pj) = axis
                .flexural_points(&rec, true, f)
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
}
