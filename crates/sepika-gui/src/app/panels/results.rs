//! 結果タブ画面（スイッチャー・増分結果・質点系）。

use super::*;
use crate::table_util::Col;
use sepika_app::units::to_display::{force_kn, moment_kn_m, stiffness_kn_per_mm};

impl App {
    /// 結果タブ：3Dビューア と 時刻歴グラフを切替。
    pub(crate) fn results_tab_panel_with_view(
        &mut self,
        ui: &mut egui::Ui,
        view: &mut crate::viewer::ViewportState,
    ) {
        crate::theme::panel_heading(ui, "解析結果", "参照専用");
        self.unset_regions_banner(ui);
        let result_options = self.result_display_options();
        let current_key = if view.static_unavailable {
            None
        } else {
            view.static_key.or(self.ui.scoped.nav.focus_result).or(self
                .session
                .state()
                .scoped
                .last_static)
        };
        let mut selected_result: Option<StaticKey> = None;
        ui.horizontal(|ui| {
            let sel_spatial = self.ui.view.results_view == ResultsView::Spatial;
            let sel_th = self.ui.view.results_view == ResultsView::TimeHistory;
            let sel_po = self.ui.view.results_view == ResultsView::Pushover;
            let sel_lm = self.ui.view.results_view == ResultsView::LumpedMass;
            if ui.selectable_label(sel_spatial, "3D/応力図").clicked() {
                self.ui.view.results_view = ResultsView::Spatial;
            }
            if ui.selectable_label(sel_th, "時刻歴").clicked() {
                self.ui.view.results_view = ResultsView::TimeHistory;
            }
            if ui.selectable_label(sel_po, "増分解析").clicked() {
                self.ui.view.results_view = ResultsView::Pushover;
            }
            if ui.selectable_label(sel_lm, "質点系").clicked() {
                self.ui.view.results_view = ResultsView::LumpedMass;
            }
            ui.separator();
            if let Some(r) = &self.session.state().scoped.results {
                ui.label(format!("静的ケース数: {}", r.statics.len()));
                if let Some(m) = &r.modal {
                    let t1 = m.period.first().copied().unwrap_or(0.0);
                    ui.label(format!("固有周期 T1: {:.3} s", t1));
                }
                let n_checks = self
                    .current_design_results()
                    .map_or(0, |r| r.member_check_position_count());
                ui.label(format!("検定結果数: {}", n_checks));
            } else {
                ui.colored_label(crate::theme::UI_MUTED, "▷ 未実行");
            }
            if !result_options.is_empty() {
                ui.separator();
                ui.label("表示対象:");
                let cur_label = current_key
                    .and_then(|k| result_options.iter().find(|(o, _)| *o == k))
                    .map(|(_, l)| l.clone())
                    .unwrap_or_else(|| "（選択）".to_string());
                egui::ComboBox::from_id_salt("results_display_selector")
                    .selected_text(cur_label)
                    .show_ui(ui, |ui| {
                        for (opt_key, label) in &result_options {
                            if ui
                                .selectable_label(current_key == Some(*opt_key), label)
                                .clicked()
                            {
                                selected_result = Some(*opt_key);
                            }
                        }
                    });
            }
        });
        if let Some(key) = selected_result {
            view.static_key = Some(key);
            view.static_unavailable = false;
        }
        if self.ui.view.results_view == ResultsView::Spatial {
            if !view.static_unavailable {
                if let Some(key) = view.static_key.or(current_key) {
                    self.static_evidence_ui(ui, key);
                    if let StaticKey::Case(StaticCaseKey::Seismic(dir)) = key {
                        self.wall_share_ui(ui, dir);
                    }
                } else {
                    ui.label("静的結果: 未計算・結果なし。入力不備や計算失敗の理由はログで確認してください。");
                }
            } else {
                ui.label("この領域で指定した静的結果は取得不能です。別のケースで代用しません。");
            }
        }
        ui.separator();
        match self.ui.view.results_view {
            ResultsView::Spatial => crate::viewer::viewer_panel_with_view(view, ui, self),
            ResultsView::TimeHistory => crate::time_history_view::time_history_panel(ui, self),
            ResultsView::Pushover => self.pushover_results_panel(ui),
            ResultsView::LumpedMass => self.lumped_mass_panel(ui),
        }
    }

    fn wall_share_ui(&self, ui: &mut egui::Ui, dir: sepika_app::analysis::SeismicDir) {
        egui::CollapsingHeader::new("耐力壁負担割合（一次設計）")
            .id_salt("static_wall_share")
            .show(ui, |ui| {
                let rows = match crate::summary::seismic_wall_shares(self, dir) {
                    Ok(rows) => rows,
                    Err(reason) => {
                        ui.label(reason);
                        return;
                    }
                };
                egui::ScrollArea::vertical()
                    .max_height(180.0)
                    .show(ui, |ui| {
                        egui::Grid::new("static_wall_share_rows")
                            .striped(true)
                            .show(ui, |ui| {
                                for heading in [
                                    "層",
                                    "Ai 層せん断力 [kN]",
                                    "壁側せん断力 [kN]",
                                    "負担割合 [%]",
                                ] {
                                    ui.strong(heading);
                                }
                                ui.end_row();
                                for row in rows {
                                    ui.label(&row.layer_name);
                                    match &row.result {
                                        Ok(share) => {
                                            ui.label(format!("{:.3}", force_kn(share.total_n)));
                                            ui.label(format!("{:.3}", force_kn(share.wall_n)));
                                            ui.label(format!(
                                                "{:.3}",
                                                sepika_app::units::to_display::percent(share.ratio)
                                            ));
                                        }
                                        Err(reason) => {
                                            ui.label("未算定").on_hover_text(reason);
                                            ui.label("―");
                                            ui.label("―");
                                        }
                                    }
                                    ui.end_row();
                                }
                            });
                    });
            });
    }
    /// 未設定の割当領域がある間、件数と対象 ID を結果画面へ常時表示する。
    /// 未設定は荷重・剛性の過小評価につながるため、結果を見る前に気づけるようにする。
    fn unset_regions_banner(&self, ui: &mut egui::Ui) {
        let (floors, walls) = self.session.state().model.unset_plate_assignment_regions();
        if floors.is_empty() && walls.is_empty() {
            return;
        }
        let label = |ids: &[u32]| {
            ids.iter()
                .map(|id| format!("R{id}"))
                .collect::<Vec<_>>()
                .join(", ")
        };
        let floors_list: Vec<u32> = floors.iter().map(|id| id.0).collect();
        let walls_list: Vec<u32> = walls.iter().map(|id| id.0).collect();
        ui.colored_label(
            crate::theme::WARN_TEXT,
            format!(
                "⚠ 未設定の割当領域: 床板 {} 件 [{}] / 壁版 {} 件 [{}]（荷重・剛性を過小評価し得ます）",
                floors.len(),
                label(&floors_list),
                walls.len(),
                label(&walls_list),
            ),
        );
    }

    /// 増分解析結果（性能曲線・ヒンジ・崩壊機構）の表示。
    pub(crate) fn pushover_results_panel(&mut self, ui: &mut egui::Ui) {
        if self.displayed_pushover().is_none() {
            ui.colored_label(
                crate::theme::UI_MUTED,
                "増分解析結果がありません。解析タブから実行してください。",
            );
            return;
        }

        let has_x = self.pushover_for(SeismicDir::X).is_some();
        let has_y = self.pushover_for(SeismicDir::Y).is_some();
        ui.horizontal(|ui| {
            ui.label("表示方向:");
            if ui
                .add_enabled(
                    has_x,
                    egui::Button::selectable(
                        self.session.state().scoped.pushover_view_dir == SeismicDir::X,
                        "X",
                    ),
                )
                .clicked()
            {
                self.set_pushover_view_dir(SeismicDir::X);
            }
            if ui
                .add_enabled(
                    has_y,
                    egui::Button::selectable(
                        self.session.state().scoped.pushover_view_dir == SeismicDir::Y,
                        "Y",
                    ),
                )
                .clicked()
            {
                self.set_pushover_view_dir(SeismicDir::Y);
            }
        });
        ui.separator();

        let review = self.session.holding_review();
        for line in review.collapse_details {
            ui.label(line);
        }

        let po = self.displayed_pushover().expect("checked above");

        match &review.calculation {
            Ok((res, _)) if !res.stories.is_empty() => {
                let ng = res.stories.iter().filter(|s| !s.ok).count();
                if ng == 0 {
                    ui.colored_label(
                        crate::theme::GOOD_GREEN,
                        format!(
                            "✔ 必要保有水平耐力を満足: 全 {} 層で Qu ≥ Qun（Qun = Ds·Fes·Qud）",
                            res.stories.len()
                        ),
                    );
                } else {
                    ui.colored_label(
                        crate::theme::ERROR_RED,
                        format!(
                            "✘ 必要保有水平耐力が不足: {} / {} 層で Qu < Qun。設計タブ「保有水平耐力」で詳細を確認してください。",
                            ng,
                            res.stories.len()
                        ),
                    );
                }
            }
            Err(reason) => {
                ui.colored_label(crate::theme::UI_MUTED, reason);
            }
            Ok(_) => {}
        }
        if po.termination.is_premature() {
            ui.colored_label(
                crate::theme::SECONDARY_AMBER,
                format!(
                    "⚠ 増分解析を途中で打ち切りました（{}）。性能曲線が途中で\
                     途切れており、最大ベースシアはその時点までの最大値です。",
                    po.termination.describe()
                ),
            );
        }
        if matches!(po.mechanism, sepika_app::analysis::MechanismType::Partial) {
            ui.colored_label(
                crate::theme::SECONDARY_AMBER,
                "⚠ 部分崩壊形（分類条件未達・機構成立未確認）です。確定点の変形・部材性能・\
                 釣合いと崩壊形の成立を別途確認してください。機構分類だけでは Ds・必要保有水平耐力の適用条件を確認できません。",
            );
        }
        ui.separator();

        use sepika_app::design::SteelLimitCriteria;
        if let Some(record) = po
            .steel_limit_checks
            .iter()
            .find(|r| r.check.prevents_design_adoption())
        {
            ui.colored_label(
                crate::theme::SECONDARY_AMBER,
                format!(
                    "step {}以降は設計採用不可。部材ID {}の{}を確認してください。",
                    record.step,
                    record.check.member.0,
                    record.check.kind.label()
                ),
            );
        }
        let width_warnings = crate::summary::width_thickness_warnings(po);
        if let Some(first) = width_warnings.first() {
            ui.colored_label(crate::theme::SECONDARY_AMBER, first);
            if width_warnings.len() > 1 {
                ui.collapsing(
                    format!("幅厚比超過の全{}部材", width_warnings.len()),
                    |ui| {
                        for warning in &width_warnings {
                            ui.label(warning);
                        }
                    },
                );
            }
        }
        if let Some(warning) = crate::summary::first_short_shear_span_warning(po) {
            ui.colored_label(crate::theme::SECONDARY_AMBER, warning);
        }
        if let Some(reason) = &po.steel_design_issue {
            ui.colored_label(crate::theme::SECONDARY_AMBER, reason);
        }
        ui.horizontal(|ui| {
            ui.label(format!(
                "解析経過の最大ベースシア = {:.1} kN",
                force_kn(po.qu)
            ));
            ui.separator();
            let mech = match &po.mechanism {
                sepika_app::analysis::MechanismType::Overall => "全体崩壊形".to_string(),
                sepika_app::analysis::MechanismType::StoryCollapse { layer } => {
                    let name = self
                        .session
                        .state()
                        .model
                        .layers()
                        .get(*layer)
                        .map(|l| l.name.clone())
                        .unwrap_or_else(|| format!("{}", layer + 1));
                    format!("層崩壊形 ({name})")
                }
                sepika_app::analysis::MechanismType::Partial => "部分崩壊形".to_string(),
            };
            ui.label(format!(
                "ヒンジ数による参考分類 {}（機構成立は別途確認）",
                mech
            ));
            ui.separator();
            ui.label(format!("ひび割れ・ヒンジの延べ記録 {} 件", po.hinges.len()));
            ui.separator();
            ui.label(format!("終了理由: {}", po.termination.describe()));
        });
        ui.horizontal(|ui| {
            use sepika_app::analysis::DuctilityMethod;
            let method = match self.session.state().analysis_cfg.ductility_method {
                DuctilityMethod::ReferenceStrain => "基点歪み",
                DuctilityMethod::WeightedAverageJm => "重み付け平均Jm",
                DuctilityMethod::FirstYield => "降伏時",
            };
            let max_mu = po.max_member_ductility();
            ui.label(format!("塑性率方式: {method}"));
            ui.separator();
            ui.label(format!("最大部材塑性率 μmax = {:.2}", max_mu));
        });

        let layers = self.session.state().model.layers();
        let n_stories = layers.len();
        let story_name = |i: usize| -> String {
            layers
                .get(i)
                .map(|l| l.name.clone())
                .unwrap_or_else(|| sepika_app::model::default_story_name(i))
        };
        let story_max_shear_kn: Vec<f64> = (0..n_stories)
            .map(|i| force_kn(po.max_abs_story_shear_n(i)))
            .collect();
        if !story_max_shear_kn.is_empty() {
            let line = story_max_shear_kn
                .iter()
                .enumerate()
                .map(|(i, q)| format!("{} {:.1} kN", story_name(i), q))
                .collect::<Vec<_>>()
                .join(" / ");
            ui.label(format!(
                "解析経過の層別最大せん断力（各層のピーク）: {line}"
            ));
        }

        const STORY_COLORS: [egui::Color32; 8] = [
            crate::theme::DATA_BLUE,
            crate::theme::GOOD_GREEN,
            crate::theme::PARETO_RED,
            crate::theme::BEST_YELLOW,
            crate::theme::HILITE_PURPLE,
            crate::theme::SECONDARY_AMBER,
            crate::theme::BLUE_600,
            crate::theme::GREEN_600,
        ];
        egui_plot::Plot::new("pushover_curve")
            .x_axis_label("層間変位 [mm]")
            .y_axis_label("層せん断力 [kN]")
            .legend(egui_plot::Legend::default())
            .height(ui.available_height() * 0.6)
            .show(ui, |plot_ui| {
                for i in 0..n_stories {
                    let points: Vec<[f64; 2]> = po
                        .absolute_story_curve(i)
                        .map(|[drift_mm, shear_n]| [drift_mm, force_kn(shear_n)])
                        .collect();
                    let color = STORY_COLORS[i % STORY_COLORS.len()];
                    plot_ui.line(
                        egui_plot::Line::new(
                            story_name(i),
                            egui_plot::PlotPoints::from(points.clone()),
                        )
                        .color(color)
                        .width(2.0_f32),
                    );
                    plot_ui.points(
                        egui_plot::Points::new(story_name(i), egui_plot::PlotPoints::from(points))
                            .color(color)
                            .radius(3.0_f32)
                            .shape(egui_plot::MarkerShape::Circle),
                    );
                }
            });

        ui.separator();
        let shear_rows = crate::summary::member_shear_rows(po);
        if !shear_rows.is_empty() {
            ui.collapsing("線材のせん断応答", |ui| {
                for (label, value) in shear_rows {
                    ui.label(format!("{label}: {value}"));
                }
            });
        }
        if let Some(last) = po.capacity_curve.last() {
            let steel_rows = crate::summary::steel_member_limit_rows(po, Some(last.step));
            if !steel_rows.is_empty() {
                ui.collapsing("鋼部材の耐力・塑性回転の照査", |ui| {
                    if let Some(reason) = sepika_app::analysis::design_unavailable_at(po, last.step)
                    {
                        ui.colored_label(crate::theme::SECONDARY_AMBER, reason);
                    }
                    for (label, value) in steel_rows {
                        ui.label(format!("{label} {value}"));
                    }
                });
            }
        }
        ui.collapsing("壁単体の確定step応答", |ui| {
            let holding = self
                .current_latest_holding_run()
                .and_then(|run| self.earlier_other_collapse_for_run(run));
            for (label, value) in
                crate::summary::wall_response_rows(&self.session.state().model, po, holding)
            {
                ui.label(format!("{label}: {value}"));
            }
        });
        ui.strong("ヒンジ発生履歴");
        if self.session.state().model.sections.iter().any(|s| {
            matches!(
                s.shape,
                Some(sepika_app::model::SectionShape::RcBeamRect { .. })
            )
        }) {
            ui.label("RC梁の降伏・終局は略算による目安です。引張主筋の降伏先行は断面応答で別途照合します。");
        }
        egui::ScrollArea::vertical().show(ui, |ui| {
            for h in po.hinges.iter().take(20) {
                let level = match h.level {
                    sepika_app::analysis::HingeLevel::Crack => "ひび割れ",
                    sepika_app::analysis::HingeLevel::Yield => "降伏",
                    sepika_app::analysis::HingeLevel::Ultimate => "終局",
                };
                ui.label(format!(
                    "step {}: 部材 {} pos={:.2} {} (μ={:.2})",
                    h.step, h.elem.0, h.pos, level, h.ductility
                ));
            }
            if po.hinges.len() > 20 {
                ui.label(format!("... 他 {} 件", po.hinges.len() - 20));
            }
        });
    }

    /// 質点系の結果表示（実行は右バー「質点系」パネル）。
    pub(crate) fn lumped_mass_panel(&mut self, ui: &mut egui::Ui) {
        if self
            .session
            .state()
            .scoped
            .results
            .as_ref()
            .is_some_and(|b| b.lumped.is_some())
            && !self.lumped_window_is_current()
        {
            ui.label("質点系の生成条件が変わっています。質点系を再実行してください。");
            return;
        }

        if let Some(failure) = self
            .session
            .state()
            .scoped
            .results
            .as_ref()
            .filter(|r| r.lumped.is_none())
            .and_then(|r| r.lumped_identification_failure.as_ref())
        {
            ui.colored_label(
                crate::theme::SECONDARY_AMBER,
                "等価降伏未同定・近似不成立（非線形モデル未生成）",
            );
            ui.label(&failure.reason);
            ui.label(format!(
                "対象 {:?} / {:?} / {:?}、目標層間変形角 {} rad、割線比 {}",
                failure.model_type,
                failure.dim,
                failure.dir,
                failure.target_drift_angle,
                failure.secant_ratio
            ));
            ui.label("元解析の手動同定区間（現在の編集値とは別）");
            if failure.manual_intervals.is_empty() {
                ui.label("全層・全方向で自動選定");
            }
            for interval in &failure.manual_intervals {
                ui.label(format!(
                    "元の下端階ID {} / {:?}: [{:.3}, {:.3}] mm",
                    interval.story.0,
                    interval.dir,
                    interval.interval_mm[0],
                    interval.interval_mm[1]
                ));
            }
            for (dir, target) in &failure.source_targets {
                ui.label(format!("元増分終了目標 {dir:?}: {target:?}"));
            }
            return;
        }

        let Some(lm_res) = self
            .session
            .state()
            .scoped
            .results
            .as_ref()
            .and_then(|r| r.lumped.as_ref())
        else {
            ui.colored_label(
                crate::theme::UI_MUTED,
                "質点系の結果がありません。右バー「質点系」から実行してください。",
            );
            return;
        };
        let lm = &lm_res.model;
        let modal = &lm_res.modal;
        let spatial = lm.is_spatial();
        let layers = self.session.state().model.layers();

        let total_mass = lm.total_mass_t();
        ui.horizontal(|ui| {
            ui.label(lm.model_type.label());
            ui.separator();
            ui.label(format!("質点数: {}", lm.stories.len()));
            ui.separator();
            ui.label(format!("総質量: {:.1} t", total_mass));
            ui.separator();
            ui.label(lm.dim.label());
            ui.separator();
            ui.label(if lm.nonlinear { "非線形" } else { "線形" });
            if !lm.nonlinear {
                ui.separator();
                ui.label(lm.stiffness_source.label());
            }
        });
        ui.separator();

        if !lm.bending.is_empty() {
            egui::Grid::new("lumped_bending_properties")
                .striped(true)
                .show(ui, |ui| {
                    ui.label("層（下から）");
                    ui.label("EI_x [N·mm²]");
                    ui.label("EI_y [N·mm²]");
                    ui.end_row();
                    for (i, b) in lm.bending.iter().enumerate().rev() {
                        ui.label(format!("{}", i + 1));
                        ui.label(if b.ei_x > 0.0 {
                            format!("{:.6e}", b.ei_x)
                        } else {
                            "対象外".into()
                        });
                        ui.label(if b.ei_y > 0.0 {
                            format!("{:.6e}", b.ei_y)
                        } else {
                            "対象外".into()
                        });
                        ui.end_row();
                    }
                });
        }

        let order: Vec<usize> = (0..lm.stories.len()).rev().collect();
        if spatial {
            crate::table_util::standard_table(
                ui,
                "lumped_mass_stories_3d",
                &[
                    Col::label("階"),
                    Col::num("質量[t]"),
                    Col::num("J[t·mm²]").hover("回転慣性（質量重心まわり）"),
                    Col::num("Kx[kN/mm]"),
                    Col::num("Ky[kN/mm]"),
                    Col::num("KR[N·mm/rad]").hover("剛心まわりのねじり剛性"),
                    Col::wide_num("重心 x,y"),
                    Col::wide_num("剛心 x,y"),
                ],
                order.len(),
                |row| {
                    let i = order[row.index()];
                    let stick = &lm.stories[i];
                    let sp = &lm.spatial[i];
                    let name = layers
                        .get(i)
                        .map(|l| l.name.clone())
                        .unwrap_or_else(|| "-".to_string());
                    row.col(|ui| {
                        crate::table_util::text_cell(ui, &name);
                    });
                    row.col(|ui| {
                        ui.label(format!("{:.2}", stick.mass));
                    });
                    row.col(|ui| {
                        ui.label(format!("{:.3e}", sp.j));
                    });
                    row.col(|ui| {
                        ui.label(format!("{:.1}", stiffness_kn_per_mm(sp.k1_x)));
                    });
                    row.col(|ui| {
                        ui.label(format!("{:.1}", stiffness_kn_per_mm(sp.k1_y)));
                    });
                    row.col(|ui| {
                        ui.label(format!("{:.3e}", sp.kr));
                    });
                    row.col(|ui| {
                        ui.label(format!("{:.0}, {:.0}", sp.mass_xy[0], sp.mass_xy[1]));
                    });
                    row.col(|ui| {
                        ui.label(format!(
                            "{:.0}, {:.0}",
                            sp.rigidity_xy[0], sp.rigidity_xy[1]
                        ));
                    });
                },
            );
        } else {
            crate::table_util::standard_table(
                ui,
                "lumped_mass_stories",
                &[
                    Col::label("階"),
                    Col::num("質量[t]"),
                    Col::num("階高[mm]"),
                    Col::num("K1[kN/mm]"),
                    Col::num("K2[kN/mm]"),
                    Col::num("K3[kN/mm]"),
                    Col::wide_num("第1折点 δ1/Q1"),
                    Col::wide_num("第2折点 δ2/Q2"),
                    Col::wide_num("第3折点 δ3/Q3"),
                ],
                order.len(),
                |row| {
                    let i = order[row.index()];
                    let stick = &lm.stories[i];
                    let name = layers
                        .get(i)
                        .map(|l| l.name.clone())
                        .unwrap_or_else(|| "-".to_string());
                    let sk = &stick.skeleton;
                    row.col(|ui| {
                        crate::table_util::text_cell(ui, &name);
                    });
                    row.col(|ui| {
                        ui.label(format!("{:.2}", stick.mass));
                    });
                    row.col(|ui| {
                        ui.label(format!("{:.0}", stick.height));
                    });
                    row.col(|ui| {
                        ui.label(format!("{:.1}", stiffness_kn_per_mm(sk.k1)));
                    });
                    row.col(|ui| {
                        ui.label(format!("{:.1}", stiffness_kn_per_mm(sk.k2())));
                    });
                    row.col(|ui| {
                        ui.label(format!("{:.1}", stiffness_kn_per_mm(sk.k3())));
                    });
                    row.col(|ui| {
                        ui.label(format!("{:.2} / {:.0}", sk.d1, force_kn(sk.q1)));
                    });
                    row.col(|ui| {
                        ui.label(format!("{:.2} / {:.0}", sk.d2, force_kn(sk.q2)));
                    });
                    row.col(|ui| {
                        ui.label(format!("{:.2} / {:.0}", sk.d3, force_kn(sk.q3)));
                    });
                },
            );
        }

        ui.separator();
        for identification in &lm.identifications {
            let fit = &identification.fit;
            let name = layers
                .iter()
                .find(|l| l.bottom == identification.story)
                .map(|l| l.name.clone())
                .unwrap_or_default();
            ui.label(format!("{name} / {:?}: {} 区間 [{:.3}, {:.3}] mm / 同定上限 {:.3} mm / 面積上限 {:.3} mm / Kp {:.3} kN/mm / 等価降伏 ({:.3} mm, {:.3} kN) / 規格化誤差 {:.5}",identification.dir,if fit.options.manual_interval.is_some(){"手動"}else{"自動"},fit.interval[0],fit.interval[1],fit.options.identification_limit,fit.options.area_limit,stiffness_kn_per_mm(fit.skeleton.k3()),fit.skeleton.d2,force_kn(fit.skeleton.q2),fit.normalized_rmse));
            ui.label(format!(
                "元増分終了目標: 頂部変位 {:?} mm / 全層最大層間変形角 {:?} rad",
                identification.source_target.max_disp, identification.source_target.max_drift_angle
            ));
        }
        let response =
            lm_res
                .response
                .as_ref()
                .or(self.session.state().scoped.stick_response.as_ref());
        ui.label("固有値");
        if modal.period.is_empty() {
            ui.colored_label(crate::theme::UI_MUTED, "モードがありません。");
        } else {
            crate::table_util::standard_table(
                ui,
                "lumped_mass_modal",
                &[
                    Col::label("次数"),
                    Col::num("周期 T[s]"),
                    Col::num("初期減衰比 [%]").hover("時刻歴で指定した1次減衰比と初期固有周期から算定。塑性化後の減衰比は表しません。"),
                    Col::wide_num("モード形状（下層→上層）"),
                ],
                modal.period.len(),
                |row| {
                    let j = row.index();
                    row.col(|ui| {
                        ui.label(format!("{}", j + 1));
                    });
                    row.col(|ui| {
                        ui.label(format!("{:.4}", modal.period[j]));
                    });
                    row.col(|ui| {
                        let ratio = response.and_then(|r| r.initial_modal_damping.get(j));
                        ui.label(ratio.map_or_else(|| "—".to_owned(), |h|format!("{:.4}",100.*h)));
                    });
                    row.col(|ui| {
                        let shape = if spatial && j < modal.shapes_xyz.len() {
                            modal.shapes_xyz[j]
                                .iter()
                                .map(|v| format!("({:.2},{:.2},{:.3})", v[0], v[1], v[2]))
                                .collect::<Vec<_>>()
                                .join(" ")
                        } else {
                            modal.shapes[j]
                                .iter()
                                .map(|v| format!("{v:.2}"))
                                .collect::<Vec<_>>()
                                .join(", ")
                        };
                        crate::table_util::text_cell(ui, &shape);
                    });
                },
            );
            for (axis, modes) in modal.participation.iter().enumerate() {
                if modes.is_empty() {
                    continue;
                }
                ui.push_id(("lumped_participation", axis), |ui| {
                    let dir = ["X", "Y"][axis];
                    ui.label(format!("{dir} 方向入力の刺激係数と有効質量"));
                    crate::table_util::standard_table(
                        ui,
                        "participation",
                        &[
                            Col::label("次数"),
                            Col::num("刺激係数").hover("上表のモード形状の正規化に対応します。"),
                            Col::num("有効質量 [t]"),
                            Col::num("有効質量比 [%]"),
                            Col::num("累積有効質量比 [%]")
                                .hover("全質量を分母とし、表示次数までを累積します。"),
                        ],
                        modes.len(),
                        |row| {
                            let j = row.index();
                            let p = modes[j];
                            row.col(|ui| {
                                ui.label((j + 1).to_string());
                            });
                            for value in [
                                p.factor,
                                p.effective_mass_t,
                                100.0 * p.mass_ratio,
                                100.0 * p.cumulative_mass_ratio,
                            ] {
                                row.col(|ui| {
                                    crate::table_util::text_cell(ui, &format!("{value:.6}"))
                                });
                            }
                        },
                    );
                    ui.collapsing(format!("{dir} 方向入力の水平刺激関数"), |ui| {
                        let id = ui.id().with("mode");
                        let mut j = ui
                            .data(|d| d.get_temp::<usize>(id))
                            .unwrap_or(0)
                            .min(modes.len() - 1);
                        egui::ComboBox::from_id_salt("order").show_index(
                            ui,
                            &mut j,
                            modes.len(),
                            |k| format!("第 {} 次", k + 1),
                        );
                        ui.data_mut(|d| d.insert_temp(id, j));
                        crate::table_util::standard_table(
                            ui,
                            "stimulus",
                            &[Col::label("階"), Col::num("X 成分"), Col::num("Y 成分")],
                            lm.stories.len(),
                            |row| {
                                let i = lm.stories.len() - 1 - row.index();
                                let floor = self
                                    .session
                                    .state()
                                    .model
                                    .stories
                                    .get(i + 1)
                                    .map_or("-", |s| s.name.as_str());
                                row.col(|ui| crate::table_util::text_cell(ui, floor));
                                if let Some(v) = modal.stimulus(axis, j, i) {
                                    for component in v {
                                        row.col(|ui| {
                                            crate::table_util::text_cell(
                                                ui,
                                                &format!("{component:.6}"),
                                            )
                                        });
                                    }
                                }
                            },
                        );
                    });
                });
            }
        }

        ui.separator();
        if let Some(res) = response {
            let names: Vec<String> = (0..res.story_peak_drift.len())
                .map(|i| {
                    layers
                        .get(i)
                        .map(|l| l.name.clone())
                        .unwrap_or_else(|| "-".to_string())
                })
                .collect();
            let (roof_x, roof_y, roof_45, roof_max) = res.roof_dir_peaks();
            let (mu_x, mu_y, mu_45, mu_max) = res.ductility_peaks();
            if res.drift_dir.has_values() {
                ui.label(format!(
                    "頂部最大変位 [mm]  X: {:.2}  Y: {:.2}  45°: {:.2}  最大: {:.2}",
                    roof_x, roof_y, roof_45, roof_max
                ));
                ui.label(format!(
                    "最大等価層塑性率 μ  X: {:.2}  Y: {:.2}  45°: {:.2}  最大: {:.2}",
                    mu_x, mu_y, mu_45, mu_max
                ));
            } else {
                ui.horizontal(|ui| {
                    ui.label(format!("頂部最大変位: {:.2} mm", roof_max));
                    ui.separator();
                    ui.label(format!("最大等価層塑性率 μ: {:.2}", mu_max));
                });
            }
            if res.non_converged_steps > 0 {
                ui.colored_label(
                    crate::theme::SECONDARY_AMBER,
                    format!(
                        "⚠ Newton 反復が {} ステップで収束しませんでした。応答値は参考値です。",
                        res.non_converged_steps
                    ),
                );
            }
            if let Some(message) = res.damping_gap_message() {
                ui.colored_label(crate::theme::SECONDARY_AMBER, message);
            }
            let order: Vec<usize> = (0..res.story_peak_drift.len()).rev().collect();
            let stories = &self.session.state().model.stories;
            let floor_names: Vec<_> = (0..names.len())
                .map(|i| stories.get(i + 1).map_or("-", |s| s.name.as_str()))
                .collect();
            lumped_energy_table(ui, res);
            lumped_response_tables(ui, res, &names, &floor_names);
            if res.drift_dir.has_values() {
                lumped_dir_peak_table(
                    ui,
                    &LumpedDirTable {
                        salt: "stick_th_drift",
                        title: "最大層間変形 [mm]",
                        hover:
                            "剛心位置の層間。45° は 45° と 135° の投影の大きい方。最大は水平合成。",
                        order: &order,
                        names: &names,
                        x: &res.drift_dir.x,
                        y: &res.drift_dir.y,
                        deg45: &res.drift_dir.deg45,
                        maxv: &res.story_peak_drift,
                    },
                    |v| format!("{v:.2}"),
                );
                lumped_dir_peak_table(
                    ui,
                    &LumpedDirTable {
                        salt: "stick_th_shear",
                        title: "最大層せん断 [kN]",
                        hover: "層ばね力。45° は 45° と 135° の投影の大きい方。最大は水平合成。",
                        order: &order,
                        names: &names,
                        x: &res.shear_dir.x,
                        y: &res.shear_dir.y,
                        deg45: &res.shear_dir.deg45,
                        maxv: &res.story_peak_shear,
                    },
                    |v| format!("{:.0}", force_kn(v)),
                );
                lumped_dir_peak_table(
                    ui,
                    &LumpedDirTable {
                        salt: "stick_th_mu",
                        title: if lm.bending.is_empty() {
                            "等価層塑性率（全層間変位）"
                        } else {
                            "等価層塑性率（せん断成分）"
                        },
                        hover:
                            "μX=dX/d2x、μY=dY/d2y、μ45=d45/(√2 min(d2x,d2y))。最大は max(μX, μY)。",
                        order: &order,
                        names: &names,
                        x: &res.ductility_dir.x,
                        y: &res.ductility_dir.y,
                        deg45: &res.ductility_dir.deg45,
                        maxv: &res.story_ductility,
                    },
                    |v| format!("{v:.2}"),
                );
            } else {
                crate::table_util::standard_table(
                    ui,
                    "stick_th_result",
                    &[
                        Col::label("階"),
                        Col::num("最大層間変形[mm]"),
                        Col::num("最大層せん断[kN]"),
                        Col::num("塑性率μ"),
                    ],
                    order.len(),
                    |row| {
                        let i = order[row.index()];
                        row.col(|ui| {
                            crate::table_util::text_cell(ui, &names[i]);
                        });
                        row.col(|ui| {
                            ui.label(format!("{:.2}", res.story_peak_drift[i]));
                        });
                        row.col(|ui| {
                            ui.label(format!("{:.0}", force_kn(res.story_peak_shear[i])));
                        });
                        row.col(|ui| {
                            ui.label(format!("{:.2}", res.story_ductility[i]));
                        });
                    },
                );
            }
            if let (Some(total), Some(maxv)) =
                (&res.total_ductility_dir, &res.story_total_ductility)
            {
                lumped_dir_peak_table(ui,&LumpedDirTable {
                    salt:"stick_th_total_mu",title:"等価層塑性率（全層間変位）・比較用",hover:"各時刻のせん断＋曲げ変位の最大値 / 同じ静的分布の等価骨格降伏変位＋弾性曲げ変位。",order:&order,names:&names,x:&total.x,y:&total.y,deg45:&total.deg45,maxv,
                },|v|format!("{v:.2}"));
            }
            let pts: Vec<[f64; 2]> = res
                .time
                .iter()
                .zip(res.roof_disp.iter())
                .map(|(&t, &d)| [t, d])
                .collect();
            egui_plot::Plot::new("stick_roof_plot")
                .height(160.0)
                .x_axis_label("時間[s]")
                .y_axis_label("頂部変位[mm]")
                .show(ui, |pu| {
                    pu.line(
                        egui_plot::Line::new("roof", egui_plot::PlotPoints::from(pts))
                            .color(crate::theme::DATA_BLUE),
                    );
                });
        } else {
            ui.colored_label(
                crate::theme::UI_MUTED,
                "時刻歴は未実行です。右バー「質点系」から実行できます。",
            );
        }
    }
}

fn lumped_energy_table(ui: &mut egui::Ui, res: &sepika_app::analysis::StickResponse) {
    if res.energy.is_empty() || res.energy.len() != res.time.len() {
        return;
    }
    ui.collapsing("系全体のエネルギー収支 [kJ]", |ui| {
        let ratio = res.energy_residual_ratio().map_or_else(
            || "算定不可（入力仕事ゼロ）".to_owned(),
            |v| format!("{:.6e} %", 100. * v)
        );
        ui.label(format!("最大絶対残差 / 最大絶対入力仕事　{ratio}"));
        ui.label("相対運動に対する累積仕事と各時刻のエネルギー。履歴吸収は復元力仕事から除荷で回収できる分を除いた値です。");
        ui.label("収支には時間離散化の影響を含みます。除荷のゼロ点が定まらない場合は「—」で示します。");
        crate::table_util::standard_table(
            ui,
            "lumped_energy",
            &[
                Col::num("時刻 [s]"),
                Col::num("地震入力"),
                Col::num("運動"),
                Col::num("減衰吸収"),
                Col::num("復元力仕事"),
                Col::num("弾性ひずみ"),
                Col::num("履歴吸収"),
                Col::num("収支残差")
            ],
            res.energy.len(),
            |row| {
                let i = row.index();
                let e = res.energy[i];
                row.col(|ui| crate::table_util::text_cell(ui, &format!("{:.6}", res.time[i])));
                for value in [
                    Some(e.input_n_mm),
                    Some(e.kinetic_n_mm),
                    Some(e.damping_n_mm),
                    Some(e.restoring_n_mm),
                    e.elastic_n_mm,
                    e.hysteretic_n_mm(),
                    Some(e.residual_n_mm())
                ] {
                    row.col(|ui| {
                        let text = value.map_or_else(|| "—".to_owned(), |v| format!("{:.6e}", v / 1e6));
                        crate::table_util::text_cell(ui, &text);
                    });
                }
            }
        );
    });
}

fn lumped_response_tables(
    ui: &mut egui::Ui,
    res: &sepika_app::analysis::StickResponse,
    names: &[String],
    floor_names: &[&str],
) {
    for (axis, rows) in res.directional.iter().enumerate() {
        if rows.is_empty() {
            continue;
        }
        ui.push_id(("stick_response", axis), |ui| {
            let dir = ["X", "Y"][axis];
            ui.separator();
            ui.label(format!("{dir} 方向の最大応答（絶対値）と初回発生時刻 [s]"));
            ui.label("重心の階応答 / 括弧内は発生時刻");
            crate::table_util::standard_table(
                ui,
                "floor_peaks",
                &[
                    Col::label("階"),
                    Col::text("絶対加速度 [mm/s²]"),
                    Col::text("相対速度 [mm/s]"),
                    Col::text("相対変位 [mm]"),
                ],
                rows.len(),
                |row| {
                    let i = rows.len() - 1 - row.index();
                    let r = &rows[i];
                    row.col(|ui| crate::table_util::text_cell(ui, floor_names[i]));
                    for p in [r.absolute_accel_mm_s2, r.velocity_mm_s, r.displacement_mm] {
                        row.col(|ui| {
                            crate::table_util::text_cell(
                                ui,
                                &format!("{:.3} ({:.6})", p.magnitude, p.time_s),
                            );
                        });
                    }
                },
            );
            ui.label("層応答 / 係数と転倒モーメントは層復元力から算定");
            crate::table_util::standard_table(
                ui,
                "story_peaks",
                &[
                    Col::label("層"),
                    Col::text("復元力 [kN]"),
                    Col::text("層せん断力係数")
                        .hover("層復元力を当該層以上の質量相当重量で除した値"),
                    Col::text("慣性力集計 [kN]")
                        .hover("当該層以上の慣性力の和。粘性減衰の寄与を含みます。"),
                    Col::text("層間変位 [mm]"),
                    Col::text("層間変形角 [rad]"),
                    Col::text("転倒モーメント [kN·m]")
                        .hover("同時刻の層復元力×階高の上層からの和。減衰力・回転慣性は除きます。"),
                ],
                rows.len(),
                |row| {
                    let i = rows.len() - 1 - row.index();
                    let r = &rows[i];
                    row.col(|ui| crate::table_util::text_cell(ui, &names[i]));
                    for (p, value, digits) in [
                        (
                            r.restoring_shear_n,
                            force_kn(r.restoring_shear_n.magnitude),
                            3,
                        ),
                        (r.shear_coefficient, r.shear_coefficient.magnitude, 5),
                        (r.inertia_shear_n, force_kn(r.inertia_shear_n.magnitude), 3),
                        (r.drift_mm, r.drift_mm.magnitude, 3),
                        (r.drift_angle_rad, r.drift_angle_rad.magnitude, 6),
                        (
                            r.overturning_n_mm,
                            moment_kn_m(r.overturning_n_mm.magnitude),
                            3,
                        ),
                    ] {
                        row.col(|ui| {
                            crate::table_util::text_cell(
                                ui,
                                &format!("{value:.digits$} ({:.6})", p.time_s),
                            );
                        });
                    }
                },
            );
            lumped_response_plot(ui, res, names, floor_names, axis);
        });
    }
}

fn lumped_response_plot(
    ui: &mut egui::Ui,
    res: &sepika_app::analysis::StickResponse,
    names: &[String],
    floor_names: &[&str],
    axis: usize,
) {
    let dir = ["X", "Y"][axis];
    let rows = &res.directional[axis];
    ui.collapsing(format!("{dir} 方向の階・層応答時刻歴"), |ui| {
        let id = ui.id().with("story_plot_selection");
        let (mut floor, mut channel) = ui
            .data_mut(|d| d.get_temp::<(usize, usize)>(id))
            .unwrap_or((rows.len() - 1, 0));
        floor = floor.min(rows.len() - 1);
        let labels = [
            "絶対加速度 [mm/s²]",
            "相対速度 [mm/s]",
            "相対変位 [mm]",
            "層間変位 [mm]",
            "層復元力 [kN]",
            "慣性力集計 [kN]",
            "転倒モーメント [kN·m]",
        ];
        ui.horizontal_wrapped(|ui| {
            egui::ComboBox::from_id_salt("response").show_index(
                ui,
                &mut channel,
                labels.len(),
                |i| labels[i],
            );
            let name = |i: usize| {
                if channel < 3 {
                    floor_names[i]
                } else {
                    names[i].as_str()
                }
            };
            ui.label(if channel < 3 { "階" } else { "層" });
            egui::ComboBox::from_id_salt("floor")
                .selected_text(name(floor))
                .show_ui(ui, |ui| {
                    for i in (0..rows.len()).rev() {
                        ui.selectable_value(&mut floor, i, name(i));
                    }
                });
        });
        ui.data_mut(|d| d.insert_temp(id, (floor, channel)));
        let pts: Vec<[f64; 2]> = res
            .time
            .iter()
            .zip(&rows[floor].samples)
            .enumerate()
            .map(|(i, (&t, s))| {
                let y = match channel {
                    0 => s.absolute_accel_mm_s2,
                    1 => s.velocity_mm_s,
                    2 => res.floor_disp[i][floor][axis],
                    3 => s.drift_mm,
                    4 => force_kn(s.restoring_shear_n),
                    5 => force_kn(s.inertia_shear_n),
                    _ => moment_kn_m(s.overturning_n_mm),
                };
                [t, y]
            })
            .collect();
        egui_plot::Plot::new(("stick_history", floor, channel))
            .height(180.0)
            .x_axis_label("時間 [s]")
            .y_axis_label(labels[channel])
            .show(ui, |plot| {
                plot.line(
                    egui_plot::Line::new(labels[channel], pts).color(crate::theme::DATA_BLUE),
                );
            });
    });
}

fn lumped_dir_peak_table(
    ui: &mut egui::Ui,
    spec: &LumpedDirTable<'_>,
    fmt: impl Fn(f64) -> String,
) {
    ui.add_space(4.0);
    ui.label(spec.title);
    crate::table_util::standard_table(
        ui,
        spec.salt,
        &[
            Col::label("階"),
            Col::num("X").hover(spec.hover),
            Col::num("Y").hover(spec.hover),
            Col::num("45°").hover(spec.hover),
            Col::num("最大").hover(spec.hover),
        ],
        spec.order.len(),
        |row| {
            let i = spec.order[row.index()];
            let cell = |ui: &mut egui::Ui, v: &[f64]| {
                ui.label(fmt(v.get(i).copied().unwrap_or(0.0)));
            };
            row.col(|ui| {
                crate::table_util::text_cell(
                    ui,
                    spec.names.get(i).map(String::as_str).unwrap_or("-"),
                );
            });
            row.col(|ui| cell(ui, spec.x));
            row.col(|ui| cell(ui, spec.y));
            row.col(|ui| cell(ui, spec.deg45));
            row.col(|ui| cell(ui, spec.maxv));
        },
    );
}

struct LumpedDirTable<'a> {
    salt: &'a str,
    title: &'a str,
    hover: &'a str,
    order: &'a [usize],
    names: &'a [String],
    x: &'a [f64],
    y: &'a [f64],
    deg45: &'a [f64],
    maxv: &'a [f64],
}
