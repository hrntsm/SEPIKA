//! `App` の egui パネル描画メソッド。
//!
//! サブモジュール: `navigator`（左ナビ）、`draw_tools`（作成パレット）、
//! `preparation`（①準備計算）、`analysis`（静的・固有値・増分・時刻歴の各解析実行）、
//! `activity_bar`（左右アイコン列）、`results`（結果タブ）、
//! `inspector`（インスペクタ）、`status_bar`（ステータスバー）。
//! 薄いタブスイッチャー・ファイルダイアログは本モジュール（ハブ）に残す。

mod activity_bar;
mod analysis;
pub(crate) mod draw_tools;
pub(crate) mod inspector;
mod navigator;
mod preparation;
mod report;
mod results;
mod status_bar;

use super::*;

/// ドック/パネル切替アイコンの共通クリック挙動。
/// 対象ドックが開いていて対象パネルが既にアクティブなら閉じて `false` を返す。
/// それ以外はドックを開いて `true` を返す（呼び出し側は `true` のときのみ
/// 対象パネル/タブをアクティブにする）。
pub(crate) fn toggle_dock_icon(dock_open: &mut bool, is_active: bool) -> bool {
    if *dock_open && is_active {
        *dock_open = false;
        false
    } else {
        *dock_open = true;
        true
    }
}

/// 左右アクティビティバーの幅（スロット＋外側アクセント線）。
pub(crate) fn activity_bar_width() -> f32 {
    activity_bar::activity_bar_width()
}

/// 左右アクティビティバーのパネル枠（blue-200）。
pub(crate) fn activity_bar_frame() -> egui::Frame {
    activity_bar::activity_bar_frame()
}

impl App {
    /// 「開く…」ダイアログを表示して読み込む。
    pub(crate) fn open_project_dialog(&mut self) {
        if let Some(path) = rfd::FileDialog::new()
            .add_filter("OVIKA (SEPIKA Project)", &["ovika"])
            .pick_file()
        {
            self.open_project_from(path);
        }
    }

    /// 保存する。`force_ask` またはパス未設定時はダイアログで保存先を尋ねる。
    pub(crate) fn save_project_dialog(&mut self, force_ask: bool) {
        let path = if force_ask {
            None
        } else {
            self.session.state().scoped.project_path.clone()
        };
        let path = path.or_else(|| {
            rfd::FileDialog::new()
                .add_filter("OVIKA (SEPIKA Project)", &["ovika"])
                .set_file_name("model.ovika")
                .save_file()
        });
        if let Some(path) = path {
            self.save_project_to(path);
        }
    }

    /// モデルタブ：サブタブ切替で節点/部材/断面/材料を編集するテーブルを表示。
    pub(crate) fn model_tab_panel(&mut self, ui: &mut egui::Ui) {
        ui.horizontal_wrapped(|ui| {
            let subs = [
                ("節点", ModelTab::Nodes),
                ("境界条件", ModelTab::BoundaryConditions),
                ("部材", ModelTab::Members),
                ("断面", ModelTab::Sections),
                ("材料", ModelTab::Materials),
                ("スラブ", ModelTab::Slabs),
                ("壁版", ModelTab::WallPlates),
                ("S造検定属性", ModelTab::SteelAttrs),
                ("通り芯", ModelTab::Axes),
            ];
            for (label, sub) in &subs {
                let sel = self.ui.view.model_tab == *sub;
                if ui.selectable_label(sel, *label).clicked() {
                    self.ui.view.model_tab = *sub;
                }
            }
        });
        ui.separator();
        match self.ui.view.model_tab {
            ModelTab::Nodes => crate::tables::nodes::nodes_table(ui, self),
            ModelTab::BoundaryConditions => {
                crate::tables::nodes::boundary_condition_panel(ui, self)
            }
            ModelTab::Members => crate::tables::members::members_table(ui, self),
            ModelTab::Sections => {
                crate::tables::sections::sections_table(ui, self);
                ui.add_space(8.0);
                crate::section_editor::catalog_section_panel(ui, self);
                ui.add_space(8.0);
                crate::section_editor::section_editor_panel(ui, self);
                ui.add_space(8.0);
                crate::damper_def_editor::damper_def_panel(ui, self);
            }
            ModelTab::Materials => crate::tables::materials::materials_table(ui, self),
            ModelTab::Slabs => crate::tables::slabs::slabs_table(ui, self),
            ModelTab::WallPlates => crate::tables::wall_plates::wall_plates_table(ui, self),
            ModelTab::SteelAttrs => crate::tables::steel_attrs::steel_attrs_table(ui, self),
            ModelTab::Axes => crate::tables::axes::axes_table(ui, self),
        }
    }
    /// 結果タブの「表示対象」ドロップダウン用の選択肢（キーと表示名）を収集する。
    /// 静的ケース（ユーザー荷重・地震静的）に続けて荷重組合せを並べる。
    /// ラベルはナビゲータの葉ノードと揃える（[`super::nav_results`]）。
    pub(crate) fn result_display_options(&self) -> Vec<(StaticKey, String)> {
        let mut opts = Vec::new();
        if let Some(r) = &self.session.state().scoped.results {
            for (key, _) in r.statics.iter() {
                let label = match key {
                    StaticCaseKey::User(id) => {
                        let nm = self
                            .session
                            .state()
                            .model
                            .load_cases
                            .iter()
                            .find(|lc| lc.id == *id)
                            .map(|lc| lc.name.as_str())
                            .unwrap_or("");
                        super::nav_results::user_static_label(nm)
                    }
                    StaticCaseKey::Seismic(dir) => {
                        super::nav_results::seismic_static_label(*dir).to_string()
                    }
                };
                opts.push((StaticKey::Case(*key), label));
            }
            for (i, (name, _)) in r.combos.iter().enumerate() {
                opts.push((StaticKey::Combo(i), name.clone()));
            }
        }
        opts
    }
    /// 設計タブ：検定表（許容応力度・保有水平耐力）と MN 相関曲面ビューを切り替える。
    pub(crate) fn design_tab_panel(&mut self, ui: &mut egui::Ui) {
        let result_options = self.result_display_options();
        let current_key = self.ui.scoped.nav.focus_result.or(self
            .session
            .state()
            .scoped
            .last_static);
        let mut design_input = None;
        ui.horizontal(|ui| {
            let sel_table = self.ui.view.design_view == DesignView::Table;
            let sel_ult = self.ui.view.design_view == DesignView::Ultimate;
            let sel_mn = self.ui.view.design_view == DesignView::MnSurface;
            if ui.selectable_label(sel_table, "検定表").clicked() {
                self.ui.view.design_view = DesignView::Table;
            }
            if ui.selectable_label(sel_ult, "終局検定").clicked() {
                self.ui.view.design_view = DesignView::Ultimate;
            }
            if ui
                .selectable_label(sel_mn, "MN相関曲面（断面参考）")
                .on_hover_text(
                    "断面単体の参考図です。解析の採用方式・適用可否・解析結果を示しません。",
                )
                .clicked()
            {
                self.ui.view.design_view = DesignView::MnSurface;
            }
            if !result_options.is_empty() {
                ui.separator();
                ui.label("応力図:");
                let cur_label = current_key
                    .and_then(|k| result_options.iter().find(|(o, _)| *o == k))
                    .map(|(_, l)| l.clone())
                    .unwrap_or_else(|| "（選択）".to_string());
                egui::ComboBox::from_id_salt("design_display_selector")
                    .selected_text(cur_label)
                    .show_ui(ui, |ui| {
                        for (opt_key, label) in &result_options {
                            if ui
                                .selectable_label(current_key == Some(*opt_key), label)
                                .clicked()
                            {
                                self.select_displayed_result(*opt_key);
                            }
                        }
                    });
                let checked = self
                    .session
                    .state()
                    .scoped
                    .results
                    .as_ref()
                    .and_then(|r| r.detail_key());
                let label = result_options
                    .iter()
                    .find(|(k, _)| Some(*k) == checked)
                    .map_or("未選択", |(_, s)| s.as_str());
                ui.label(format!("検定詳細: {label}"));
                let input = self.design_input_with_load_state();
                match &input {
                    Ok(Some(state)) => {
                        let term = match state.duration {
                            sepika_app::design::LoadDuration::Long => "長期",
                            sepika_app::design::LoadDuration::Short => "短期",
                        };
                        let scope = if state.combination {
                            "組合せ"
                        } else {
                            "単独ケース（法令組合せ未検定）"
                        };
                        ui.label(format!("許容応力度: {term} / {scope}"));
                    }
                    _ => {
                        ui.label("許容応力度: 未判定")
                            .on_hover_text("検定の荷重状態が未判定です");
                    }
                }
                design_input = Some(input.map(|_| ()));
            }
        });
        ui.separator();
        match self.ui.view.design_view {
            DesignView::Table => {
                let state = design_input.unwrap_or_else(|| self.require_design_input());
                crate::design_view::design_table_with_input(ui, self, state);
            }
            DesignView::Ultimate => crate::ultimate_view::ultimate_table(ui, self),
            DesignView::MnSurface => crate::mn_view::mn_surface_panel(ui, self),
        }
    }
    /// 計算書と診断の保存、CSV のプレビューと保存。
    pub(crate) fn report_tab_panel(&mut self, ui: &mut egui::Ui) {
        crate::theme::panel_heading(ui, "レポート", "条件・実行結果");
        let options = &mut self.ui.scoped.report_options;
        let before = *options;
        ui.collapsing("計算書の出力条件", |ui| {
            use sepika_app::app::ReportRoute::*;
            ui.label("記載事項の照合用。ルートの成立や法令への適合は判定しません。");
            for (label, route) in [
                ("X方向", &mut options.route_x),
                ("Y方向", &mut options.route_y),
            ] {
                ui.horizontal_wrapped(|ui| {
                    ui.label(label);
                    for (v, name) in [
                        (Unspecified, "未指定"),
                        (Route1, "ルート1"),
                        (Route2, "ルート2"),
                        (Route3, "ルート3"),
                    ] {
                        ui.selectable_value(route, v, name);
                    }
                });
            }
            ui.label("概要・入力・実行記録・計算診断・記載事項一覧は常に収録します。");
            ui.horizontal_wrapped(|ui| {
                ui.checkbox(&mut options.analysis, "応力解析・支点反力図");
                ui.checkbox(&mut options.checks, "断面検定・床板等");
                ui.checkbox(&mut options.drift, "層間変形角");
                ui.checkbox(&mut options.metrics, "剛性率・偏心率等");
                ui.checkbox(&mut options.holding, "保有水平耐力");
            });
            ui.label("保有水平耐力は設計画面で判定して記録した方向・符号を収録します。");
        });
        let preview = &mut self.ui.scoped.report_preview;
        if before != *options {
            *preview = None;
        }
        if ui.button("記載状況を確認・更新").clicked() {
            match self.session.preview_calculation_report(*options) {
                Ok(rows) => *preview = Some(rows),
                Err(reason) => {
                    *preview = None;
                    self.session
                        .report_error(format!("記載事項の照合に失敗しました　{reason}"));
                }
            }
        }
        if let Some(rows) = preview {
            report::preview(ui, rows);
            if ui.button("確認結果を閉じる").clicked() {
                *preview = None;
            }
        }
        if ui
            .button("計算書の抜粋を保存…（HTML・SVG・JSON・Markdown）")
            .clicked()
        {
            if let Some(path) = rfd::FileDialog::new()
                .add_filter("計算書", &["zip"])
                .set_file_name("calculation-report.zip")
                .save_file()
            {
                if let Err(reason) = self
                    .session
                    .save_calculation_report_with_options(&path, *options)
                {
                    self.session
                        .report_error(format!("計算書の保存に失敗しました　{reason}"));
                }
            }
            return;
        }
        ui.label("記録済みの結果を ZIP に保存します。展開後に index.html を開いてください。未算定・未検定の項目は補いません。");
        ui.horizontal(|ui| {
            for (title, ext) in [("診断CSVを保存…", "csv"), ("計算書の診断章を保存…", "html")]
            {
                if ui.button(title).clicked() {
                    if let Some(path) = rfd::FileDialog::new()
                        .add_filter(title, &[ext])
                        .set_file_name(format!("diagnostics.{ext}"))
                        .save_file()
                    {
                        let text = if ext == "csv" {
                            self.session.diagnostic_csv()
                        } else {
                            self.session.diagnostic_chapter()
                        };
                        self.session.save_report(&path, &text);
                    }
                }
            }
        });
        if !crate::summary::has_report_content(&self.session.state().scoped.results) {
            ui.colored_label(
                crate::theme::UI_MUTED,
                "解析結果がありません。入力と診断を計算書の抜粋として保存できます。",
            );
            return;
        }
        ui.collapsing("解析結果の CSV プレビュー・保存", |ui| {
            let csv = crate::summary::build_report_csv(self);
            ui.horizontal(|ui| {
                if ui.button("💾 CSV エクスポート…").clicked() {
                    if let Some(path) = rfd::FileDialog::new()
                        .add_filter("CSV", &["csv"])
                        .set_file_name("report.csv")
                        .save_file()
                    {
                        self.update_session(|session| session.save_report_csv(&path, &csv));
                    }
                }
                if ui.button("📋 クリップボードへコピー").clicked() {
                    ui.ctx().copy_text(csv.clone());
                }
            });
            ui.separator();
            egui::ScrollArea::vertical().show(ui, |ui| {
                ui.add(
                    egui::TextEdit::multiline(&mut csv.as_str())
                        .font(egui::TextStyle::Monospace)
                        .desired_width(f32::INFINITY),
                );
            });
        });
    }
}
