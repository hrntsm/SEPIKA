//! ビューアの主操作と、現在の表示モードに対応する操作 UI。

use crate::app::App;
use crate::theme;

use super::playback::{advance_play_time, frame_at_time};
use super::{check_ratio, lumped};

use super::{
    CheckRatioFilter, CmqComponent, ForceComponent, ForceComponents, ModelingAnalysis, ViewMode,
};

mod primary;

#[cfg(test)]
mod tests;

/// 描画領域の上に置く操作 UI を描き、変更を `app` へ書き戻す。
pub(super) fn view_controls_with_view(
    view: &mut crate::viewer::ViewportState,
    ui: &mut egui::Ui,
    app: &mut App,
) -> Option<Result<(), String>> {
    view.capture_result_sources(app);
    primary::primary_controls_with_view(view, ui, app);
    let sources = view.clone();
    let mode = view.view_mode;
    if mode == ViewMode::Hinge
        || mode == ViewMode::Modeling
            && app.ui.scoped.modeling_analysis == ModelingAnalysis::Incremental
    {
        ui.horizontal_wrapped(|ui| {
            ui.label("加力方向:");
            for direction in [
                sepika_app::analysis::SeismicDir::X,
                sepika_app::analysis::SeismicDir::Y,
            ] {
                if app.pushover_for(direction).is_some()
                    && ui
                        .selectable_value(
                            &mut view.pushover_dir,
                            Some(direction),
                            format!("{direction:?}"),
                        )
                        .changed()
                {
                    view.hinge_step = None;
                }
            }
            if let Some(step) = view.hinge_step.filter(|_| mode == ViewMode::Hinge) {
                ui.label(format!("表示 step {step} まで"));
                if ui.button("最終へ").clicked() {
                    view.hinge_step = None;
                }
            }
        });
    }

    if matches!(mode, ViewMode::Force | ViewMode::Deformed) {
        let options = app.result_display_options();
        if view.static_case_locked {
            let label = options
                .iter()
                .find(|(key, _)| Some(*key) == view.static_key)
                .map_or("取得不能", |(_, label)| label.as_str());
            ui.label(format!("荷重状態: {label}（上部の共通指定）"));
        } else if !options.is_empty() {
            egui::ComboBox::from_id_salt("viewport_static_case")
                .selected_text(
                    options
                        .iter()
                        .find(|(key, _)| Some(*key) == view.static_key)
                        .map_or("結果を選択", |(_, label)| label.as_str()),
                )
                .show_ui(ui, |ui| {
                    for (key, label) in options {
                        if ui
                            .selectable_value(&mut view.static_key, Some(key), label)
                            .clicked()
                        {
                            view.static_unavailable = false;
                        }
                    }
                });
        }
    }
    if mode == ViewMode::Cmq {
        egui::ComboBox::from_id_salt("viewport_load_case")
            .selected_text(
                view.cmq_load_case(app)
                    .map_or("荷重ケース", |case| case.name.as_str()),
            )
            .show_ui(ui, |ui| {
                for case in &app.session.state().model.load_cases {
                    ui.selectable_value(&mut view.load_case, Some(case.id), &case.name);
                }
            });
    }
    let mut mode_idx = view.view_mode_idx;
    let mut force_components = view.force_components;
    let mut cmq_component = view.cmq_component;
    let mut cmq_axes = view.cmq_axes;
    let mut check_ratio_filter = view.check_ratio_filter;
    let mut modeling_analysis = app.ui.scoped.modeling_analysis;
    if mode == ViewMode::Cmq {
        ui.horizontal_wrapped(|ui| {
            ui.label("成分:");
            ui.selectable_value(&mut cmq_component, CmqComponent::C, "C(モーメント)");
            ui.selectable_value(&mut cmq_component, CmqComponent::M, "M(中央)");
            ui.selectable_value(&mut cmq_component, CmqComponent::Q, "Q(せん断)");
            ui.separator();
            ui.label("軸:");
            ui.checkbox(&mut cmq_axes.ey, "強軸(ey)");
            ui.checkbox(&mut cmq_axes.ez, "弱軸(ez)");
            ui.separator();
            let case_label = view
                .cmq_load_case(app)
                .map(|lc| lc.name.clone())
                .unwrap_or_else(|| "(荷重ケースなし)".to_string());
            ui.label(format!("荷重ケース: {case_label}"));
        });
    }
    if mode == ViewMode::Modeling {
        ui.horizontal_wrapped(|ui| {
            ModelingAnalysis::selector(ui, &mut modeling_analysis);
            ui.separator();
            ui.add_enabled(
                false,
                egui::Label::new(
                    egui::RichText::new("部材の色＝解析上の要素モデル。○=端部ピン／□=半剛")
                        .size(11.0),
                ),
            );
        });
        if let Err(reason) = app.prepared_frame_analysis() {
            ui.label(reason);
        }
    }
    if mode == ViewMode::Force {
        ui.horizontal_wrapped(|ui| {
            ui.label("成分:");
            for c in ForceComponent::ALL {
                ui.checkbox(
                    force_components.flag_mut(c),
                    egui::RichText::new(c.label()).color(super::force_color(c)),
                );
            }
            ui.separator();
            if ui.button("N図").clicked() {
                force_components = ForceComponents::PRESET_N;
            }
            if ui.button("Q図").clicked() {
                force_components = ForceComponents::PRESET_Q;
            }
            if ui.button("M図").clicked() {
                force_components = ForceComponents::PRESET_M;
            }
        });
        ui.horizontal_wrapped(|ui| {
            ui.toggle_value(&mut view.overlay_deform, "変形表示");
            ui.toggle_value(&mut view.diagram_contour, "コンター");
            if view.diagram_contour {
                let mut colormap = view.contour_colormap;
                egui::ComboBox::from_id_salt("contour_colormap")
                    .selected_text(colormap.label())
                    .show_ui(ui, |ui| {
                        for cm in [
                            theme::ColorMap::Viridis,
                            theme::ColorMap::Plasma,
                            theme::ColorMap::Turbo,
                            theme::ColorMap::Jet,
                            theme::ColorMap::BlueWhiteRed,
                        ] {
                            ui.selectable_value(&mut colormap, cm, cm.label());
                        }
                    });
                view.contour_colormap = colormap;
            }
            ui.toggle_value(&mut view.diagram_values, "値を表示")
                .on_hover_text(
                    "各部材の両端部と中央（ξ=0・0.5・1.0）の値を kN・kN·m で表示します\
                     （その成分の最大値の 1% 未満は表示しません）。",
                );
        });
    }
    let design = (mode == ViewMode::CheckRatio).then(|| app.require_design_input());
    if let Some(state) = &design {
        fn checked_components(
            outcome: &sepika_app::design::CheckOutcome,
        ) -> Option<&[sepika_app::design::CheckComponent]> {
            match outcome {
                sepika_app::design::CheckOutcome::Checked(cr) => Some(cr.components.as_slice()),
                sepika_app::design::CheckOutcome::Skipped { .. } => None,
            }
        }
        use crate::app::CheckScope;
        let available_kinds = app
            .session
            .state()
            .scoped
            .results
            .as_ref()
            .filter(|_| state.is_ok())
            .map(|r| {
                if r.check_all_combinations {
                    let scope = &mut view.check_scope;
                    let selected = match *scope {
                        CheckScope::All => "全組合せ最大",
                        CheckScope::Long => "長期最大",
                        CheckScope::Short => "短期最大",
                        CheckScope::Combination(id) => r
                            .check_index(id)
                            .map_or("未選択", |i| r.check_name(Some(i))),
                    };
                    egui::ComboBox::from_label("検定比の集約範囲")
                        .selected_text(selected)
                        .show_ui(ui, |ui| {
                            ui.selectable_value(scope, CheckScope::All, "全組合せ最大");
                            ui.selectable_value(scope, CheckScope::Long, "長期最大");
                            ui.selectable_value(scope, CheckScope::Short, "短期最大");
                            for (i, row) in r.design_rows.iter().enumerate() {
                                if let (Some(_), Some(id)) = (row.checks(), row.combination_id()) {
                                    ui.selectable_value(
                                        scope,
                                        CheckScope::Combination(id),
                                        r.check_name(Some(i)),
                                    );
                                }
                            }
                        });
                }
                check_ratio::available_check_kinds(r.frames(view.check_scope).flat_map(
                    |(_, frame)| {
                        frame
                            .member_checks
                            .iter()
                            .flat_map(|m| &m.positions)
                            .filter_map(|p| checked_components(&p.outcome))
                            .chain(
                                frame
                                    .joint_checks
                                    .iter()
                                    .filter(|j| j.is_assessment())
                                    .filter_map(|j| checked_components(&j.outcome)),
                            )
                            .chain(
                                frame
                                    .wall_checks
                                    .iter()
                                    .filter_map(|w| checked_components(&w.outcome)),
                            )
                    },
                ))
            })
            .unwrap_or_default();
        ui.horizontal_wrapped(|ui| {
            ui.label("検定式:");
            ui.selectable_value(&mut check_ratio_filter, CheckRatioFilter::Max, "最大");
            for k in &available_kinds {
                ui.selectable_value(
                    &mut check_ratio_filter,
                    CheckRatioFilter::Kind(*k),
                    k.label(),
                );
            }
            ui.separator();
            ui.checkbox(&mut view.check_ratio_markers, "位置別マーカー");
            ui.checkbox(&mut view.check_ratio_label_all, "全部材に数値ラベル")
                .on_hover_text(
                    "既定では検定比 0.8 以上の部材にのみ数値ラベルを表示し、\
                     それ未満は色の濃淡（グラデーション）で余裕度を示します。",
                );
        });
    }
    if mode == ViewMode::Mode {
        let n_modes = app
            .session
            .state()
            .scoped
            .results
            .as_ref()
            .and_then(|r| r.modal.as_ref())
            .map(|m| m.period.len())
            .unwrap_or(0);
        if n_modes > 0 {
            ui.horizontal(|ui| {
                ui.label("モード:");
                let mut idx = mode_idx.min(n_modes - 1);
                ui.add(egui::Slider::new(&mut idx, 0..=n_modes - 1).text(""));
                mode_idx = idx;
                if let Some(t) = app
                    .session
                    .state()
                    .scoped
                    .results
                    .as_ref()
                    .and_then(|r| r.modal.as_ref())
                    .and_then(|m| m.period.get(idx))
                {
                    ui.label(format!("T={:.3} s", t));
                }
            });
        }
    }
    if mode == ViewMode::LumpedMode {
        let n_modes = view
            .lumped_result(app)
            .map(|m| m.modal.period.len())
            .unwrap_or(0);
        if n_modes > 0 {
            ui.horizontal(|ui| {
                ui.label("モード:");
                let mut idx = mode_idx.min(n_modes - 1);
                ui.add(egui::Slider::new(&mut idx, 0..=n_modes - 1).text(""));
                mode_idx = idx;
                if let Some(t) = view
                    .lumped_result(app)
                    .and_then(|m| m.modal.period.get(idx))
                {
                    ui.label(format!("T={:.3} s", t));
                }
            });
        }
    }
    if lumped::is_lumped_view(mode) {
        ui.horizontal(|ui| {
            ui.checkbox(&mut view.lumped_show_frame, "骨組を重ねる");
        });
    }
    if mode == ViewMode::TimeHistory
        || mode == ViewMode::Modeling && modeling_analysis == ModelingAnalysis::TimeHistory
    {
        let label = match &view.spatial_source {
            Some(super::viewport::SpatialResultSource::Case(id, _)) => app
                .session
                .state()
                .model
                .vibration_cases
                .iter()
                .find(|case| case.id == *id)
                .map_or("取得不能", |case| case.name.as_str()),
            _ => "既存の時刻歴結果",
        };
        egui::ComboBox::from_id_salt("viewport_spatial_case").selected_text(label).show_ui(ui, |ui| {
            for case in &app.session.state().model.vibration_cases {
                if app.session.state().scoped.results.as_ref().and_then(|bundle| bundle.time_history_for(case.id)).is_some()
                    && ui.selectable_label(matches!(&view.spatial_source, Some(super::viewport::SpatialResultSource::Case(id, _)) if *id == case.id), &case.name).clicked() {
                    view.select_spatial_case(app, case.id);
                }
            }
        });
    }
    if lumped::is_lumped_view(mode) {
        let label = match &view.lumped_source {
            Some(super::viewport::LumpedResultSource::Case(id, _)) => app
                .session
                .state()
                .model
                .lumped_vibration_cases
                .iter()
                .find(|case| case.id == *id)
                .map_or("取得不能", |case| case.name.as_str()),
            _ => "既存の質点系結果",
        };
        egui::ComboBox::from_id_salt("viewport_lumped_case").selected_text(label).show_ui(ui, |ui| {
            for case in &app.session.state().model.lumped_vibration_cases {
                if app.session.state().scoped.results.as_ref().and_then(|bundle| bundle.lumped_result_for(case.id)).is_some()
                    && ui.selectable_label(matches!(&view.lumped_source, Some(super::viewport::LumpedResultSource::Case(id, _)) if *id == case.id), &case.name).clicked() {
                    view.select_lumped_case(app, case.id);
                }
            }
        });
    }
    if mode == ViewMode::TimeHistory {
        if app.session.state().scoped.staleness.results_stale {
            ui.colored_label(
                theme::WARN_TEXT,
                "⚠ モデルが編集されています。解析を再実行してください\
                 （変形アニメーション・部材クリックは無効化しています）。",
            );
        } else if let Some(recording) = sources
            .spatial_result(app)
            .and_then(|t| t.recording.as_ref())
        {
            let n_frames = recording.frame_time.len();
            if n_frames > 0 {
                let duration = recording.frame_time.last().copied().unwrap_or(0.0);
                view.th_frame = view.th_frame.min(n_frames - 1);
                ui.horizontal_wrapped(|ui| {
                    if ui
                        .button(if view.th_playing { "⏸" } else { "▶" })
                        .on_hover_text("再生 / 一時停止")
                        .clicked()
                    {
                        view.th_playing = !view.th_playing;
                    }
                    ui.label("速度:");
                    for s in [0.25_f32, 0.5, 1.0, 2.0] {
                        ui.selectable_value(&mut view.th_speed, s, format!("×{s}"));
                    }
                    ui.separator();
                    let mut frame = view.th_frame;
                    if ui
                        .add(egui::Slider::new(&mut frame, 0..=n_frames - 1).text(""))
                        .changed()
                    {
                        view.th_frame = frame;
                        view.th_play_time = recording.frame_time[frame];
                    }
                    let t = recording.frame_time[view.th_frame];
                    ui.label(format!("t={:.2}s / {:.2}s", t, duration));
                });
                if view.th_playing {
                    let dt = ui.input(|i| i.stable_dt);
                    view.th_play_time =
                        advance_play_time(view.th_play_time, dt, view.th_speed, duration);
                    view.th_frame = frame_at_time(&recording.frame_time, view.th_play_time);
                    ui.ctx().request_repaint();
                }
            } else {
                ui.label("時刻歴の記録フレームがありません。");
            }
        } else {
            ui.label("時刻歴の詳細記録がありません（再解析すると記録されます）。");
        }
    }
    if mode == ViewMode::LumpedTimeHistory {
        if let Some(th) = sources.lumped_result(app).and_then(|l| l.response.as_ref()) {
            let n_frames = th.time.len();
            if n_frames > 0 {
                let duration = th.time.last().copied().unwrap_or(0.0);
                view.th_frame = view.th_frame.min(n_frames - 1);
                ui.horizontal_wrapped(|ui| {
                    if ui.button(if view.th_playing { "⏸" } else { "▶" }).clicked() {
                        view.th_playing = !view.th_playing;
                    }
                    ui.label("速度:");
                    for s in [0.25_f32, 0.5, 1.0, 2.0] {
                        ui.selectable_value(&mut view.th_speed, s, format!("×{s}"));
                    }
                    let mut frame = view.th_frame;
                    if ui
                        .add(egui::Slider::new(&mut frame, 0..=n_frames - 1).text(""))
                        .changed()
                    {
                        view.th_frame = frame;
                        view.th_play_time = th.time.get(frame).copied().unwrap_or(0.0);
                        view.th_playing = false;
                    }
                    ui.label(format!("t={:.3} s", view.th_play_time));
                });
                if view.th_playing {
                    let dt = ui.input(|i| i.stable_dt);
                    view.th_play_time =
                        advance_play_time(view.th_play_time, dt, view.th_speed, duration);
                    view.th_frame = frame_at_time(&th.time, view.th_play_time);
                    ui.ctx().request_repaint();
                }
            }
        } else {
            ui.colored_label(theme::GRAY_600, "質点系時刻歴の結果がありません。");
        }
    }
    let show_deform_options = matches!(
        mode,
        ViewMode::Deformed
            | ViewMode::Mode
            | ViewMode::TimeHistory
            | ViewMode::LumpedMode
            | ViewMode::LumpedTimeHistory
    ) || (mode == ViewMode::Force && view.overlay_deform);
    if show_deform_options {
        ui.horizontal(|ui| {
            ui.toggle_value(&mut view.show_beam_interpolation, "内部たわみ")
                .on_hover_text(
                    "梁を内部たわみ（Hermite 曲線）で描き、床・二次部材も曲線に追従。\
                     OFF で梁を直線（弦）にし全体の変形を見る",
                );
            ui.separator();
            ui.label("変形倍率:");
            if let Some(scale) = view.fixed_deform_scale {
                ui.label(format!("{scale}倍（比較共通の絶対倍率）"));
            } else {
                ui.add(
                    egui::Slider::new(&mut view.deform_scale_factor, 0.1..=10.0)
                        .logarithmic(true)
                        .text("×（自動比）"),
                );
                if ui.button("リセット").clicked() {
                    view.deform_scale_factor = 1.0;
                }
            }
        });
    }

    view.view_mode = mode;
    view.view_mode_idx = mode_idx;
    view.force_components = force_components;
    view.cmq_component = cmq_component;
    view.cmq_axes = cmq_axes;
    view.check_ratio_filter = check_ratio_filter;
    app.ui.scoped.modeling_analysis = modeling_analysis;
    design
}

#[cfg(test)]
pub(super) fn view_controls(ui: &mut egui::Ui, app: &mut App) {
    let mut view = std::mem::take(&mut app.ui.view.viewport);
    view_controls_with_view(&mut view, ui, app);
    app.ui.view.viewport = view;
}
