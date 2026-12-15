//! 右ドックの解析パネル群（静的・固有値・増分・時刻歴）。
//!
//! `panels` からの構造分割。アルゴリズム変更は行わない。

use super::*;

impl App {
    /// 解析パネル共通ヘッダ（最終実行・stale 表示）。
    fn analysis_status_header(&self, ui: &mut egui::Ui) {
        if let Some(when) = self.session.core.scoped.staleness.last_run {
            if let Ok(dur) = when.elapsed() {
                ui.label(format!("最終実行: {:.0} 秒前", dur.as_secs_f64()));
            } else {
                ui.label("最終実行: 不明");
            }
        } else {
            ui.label("最終実行: なし");
        }
        if self.session.core.scoped.staleness.results_stale {
            ui.colored_label(
                crate::theme::WARN_TEXT,
                "⚠ モデルが編集されました。結果は再計算が必要です。",
            );
        }
        if self.session.core.scoped.staleness.preparation_stale {
            ui.colored_label(
                crate::theme::WARN_TEXT,
                "⚠ 準備計算が未実行、またはモデル編集により古くなっています\
                 （解析の実行時に自動で最新化されます）。",
            );
        }
    }

    /// 右ドック「静的解析」パネル。
    pub(crate) fn static_panel(&mut self, ui: &mut egui::Ui) {
        if let study::Location::Proposal(s, p) = self.session.studies.active {
            ui.label("検討作成時の条件・全荷重ケース・全組合せで計算します");
            if ui.button("検討の計算").clicked() {
                if let Err(reason) = self.session.start_study_calculation(s, p) {
                    self.report_error(reason);
                }
            }
            return;
        }
        if self.study_read_only() {
            ui.label("計算時入力・結果は読取専用です");
            return;
        }
        crate::theme::panel_heading(ui, "静的解析", "条件・実行結果");
        ui.separator();
        self.analysis_status_header(ui);
        ui.separator();
        let running = self.session.core.scoped.job.is_some();
        self.static_analysis_section(ui, running);
    }

    /// 右ドック「固有値」パネル。
    pub(crate) fn eigen_panel(&mut self, ui: &mut egui::Ui) {
        crate::theme::panel_heading(ui, "固有値", "条件・実行結果");
        ui.separator();
        self.analysis_status_header(ui);
        ui.separator();
        let running = self.session.core.scoped.job.is_some();
        self.eigen_section(ui, running);
    }

    /// 右ドック「増分解析」パネル。
    pub(crate) fn pushover_panel(&mut self, ui: &mut egui::Ui) {
        crate::theme::panel_heading(ui, "増分解析", "条件・実行結果");
        ui.separator();
        self.analysis_status_header(ui);
        ui.separator();
        let running = self.session.core.scoped.job.is_some();
        self.pushover_section(ui, running);
    }

    /// 右ドック「時刻歴応答」パネル。
    pub(crate) fn time_history_panel(&mut self, ui: &mut egui::Ui) {
        crate::theme::panel_heading(ui, "時刻歴応答", "条件・実行結果");
        ui.separator();
        self.analysis_status_header(ui);
        ui.separator();
        let running = self.session.core.scoped.job.is_some();
        self.time_history_section(ui, running);
    }

    /// 静的解析（荷重ケース単体・荷重組合せ）の実行。
    ///
    /// 実行導線は「単体実行」と「一括解析」の 2 つに統一する。求解の最小単位は
    /// 荷重ケース単体で、荷重組合せはその結果の線形和として組み立てるため
    /// （重ね合わせの原理。`Analysis::linear_combination`）、荷重ケースと荷重組合せを
    /// 別の実行導線に分ける理由がない。
    ///
    /// - **単体実行**: 選択した 1 件（荷重ケースまたは荷重組合せ）を解く。
    /// - **一括解析**: 全荷重ケースを解き、全荷重組合せをその線形和で求める。
    ///
    /// 地震力（EX/EY）・風圧力（WX/WY）も準備計算が生成する荷重ケースなので、
    /// ここから同じ導線で実行する（[`App::start_load_case_job`] が方向別の結果キーへ
    /// 振り分ける）。
    fn static_analysis_section(&mut self, ui: &mut egui::Ui, running: bool) {
        let target = self.resolved_analysis_target();
        ui.horizontal_wrapped(|ui| {
            ui.label("対象:");
            let text = target
                .and_then(|t| self.static_target_label(t))
                .unwrap_or_else(|| "（なし）".to_string());
            egui::ComboBox::from_id_salt("analysis_target")
                .selected_text(text)
                .show_ui(ui, |ui| {
                    ui.label(egui::RichText::new("荷重ケース").color(crate::theme::UI_MUTED));
                    for case in &self.session.core.model.load_cases {
                        let id = case.id;
                        let label = format!("[{}] {}", case.id.0, case.name);
                        let t = StaticTarget::Case(id);
                        if ui.selectable_label(target == Some(t), label).clicked() {
                            self.ui.scoped.analysis_target = Some(t);
                            self.ui.scoped.nav.focus_load_case = Some(id);
                        }
                    }
                    if !self.session.core.model.combinations.is_empty() {
                        ui.separator();
                        ui.label(egui::RichText::new("荷重組合せ").color(crate::theme::UI_MUTED));
                    }
                    for (i, combo) in self.session.core.model.combinations.iter().enumerate() {
                        let name = &combo.name;
                        let t = StaticTarget::Combo(i);
                        if ui.selectable_label(target == Some(t), name).clicked() {
                            self.ui.scoped.analysis_target = Some(t);
                        }
                    }
                });
            if ui
                .add_enabled(
                    target.is_some() && !running,
                    egui::Button::new("▶ 単体実行").fill(crate::theme::UI_ACTION),
                )
                .on_hover_text(
                    "選択した荷重ケース／荷重組合せを 1 件だけ解析します\
                             （組合せは参照する荷重ケースを解いてから線形和で求めます）",
                )
                .clicked()
            {
                if let Some(t) = target {
                    self.request_analysis(PendingAnalysis::StaticTarget(t));
                    if self.session.core.scoped.last_error.is_none()
                        && self.session.core.scoped.pending_unset_analysis.is_none()
                    {
                        self.ui.view.active_tab = Tab::Results;
                        self.ui.view.results_view = ResultsView::Spatial;
                    }
                }
            }
        });
        ui.horizontal_wrapped(|ui| {
            if ui
                .add_enabled(
                    !running,
                    egui::Button::new("▶▶ 一括解析").fill(crate::theme::UI_ACTION),
                )
                .on_hover_text(
                    "全ての荷重ケースを解析し、全ての荷重組合せをその結果の線形和で\
                             求めます（並列スレッド数設定を使用）",
                )
                .clicked()
            {
                self.request_analysis(PendingAnalysis::StaticAll);
                if self.session.core.scoped.last_error.is_none()
                    && self.session.core.scoped.pending_unset_analysis.is_none()
                {
                    self.ui.view.active_tab = Tab::Results;
                    self.ui.view.results_view = ResultsView::Spatial;
                }
            }
        });
        if self.session.core.model.load_cases.is_empty() {
            ui.colored_label(
                crate::theme::UI_MUTED,
                "荷重ケースがありません。荷重タブで作成してください。",
            );
        } else {
            ui.colored_label(
                crate::theme::UI_MUTED,
                "EX/EY（地震力）は準備計算が自動生成します。\
                     荷重組合せは荷重ケース単体の解析結果の線形和として求めます。",
            );
        }
    }

    /// 静的解析の実行対象（「対象」ドロップダウンの選択）を解決する。
    ///
    /// 優先順は「選択中の対象（モデル編集で失効していないもの）」→
    /// 「ナビゲータ／荷重表で選択中の荷重ケース」→「荷重ケースの先頭」。
    fn resolved_analysis_target(&self) -> Option<StaticTarget> {
        let valid = |t: StaticTarget| match t {
            StaticTarget::Case(id) => self
                .session
                .core
                .model
                .load_cases
                .iter()
                .any(|c| c.id == id),
            StaticTarget::Combo(i) => i < self.session.core.model.combinations.len(),
        };
        self.ui
            .scoped
            .analysis_target
            .filter(|t| valid(*t))
            .or_else(|| {
                self.ui
                    .scoped
                    .nav
                    .focus_load_case
                    .filter(|id| {
                        self.session
                            .core
                            .model
                            .load_cases
                            .iter()
                            .any(|c| c.id == *id)
                    })
                    .map(StaticTarget::Case)
            })
            .or_else(|| {
                self.session
                    .core
                    .model
                    .load_cases
                    .first()
                    .map(|c| StaticTarget::Case(c.id))
            })
    }

    /// 静的解析の実行対象の表示名（ドロップダウンの選択表示）。対象が失効している
    /// 場合は `None`。
    fn static_target_label(&self, target: StaticTarget) -> Option<String> {
        match target {
            StaticTarget::Case(id) => self
                .session
                .core
                .model
                .load_cases
                .iter()
                .find(|c| c.id == id)
                .map(|c| format!("[{}] {}", c.id.0, c.name)),
            StaticTarget::Combo(i) => self
                .session
                .core
                .model
                .combinations
                .get(i)
                .map(|c| c.name.clone()),
        }
    }

    /// 固有値解析。
    fn eigen_section(&mut self, ui: &mut egui::Ui, running: bool) {
        let mut cfg = self.session.core.analysis_cfg;
        ui.horizontal_wrapped(|ui| {
            ui.label("モード数:");
            let mut n = cfg.n_modes;
            ui.add(egui::DragValue::new(&mut n).range(1..=30));
            cfg.n_modes = n;
            self.commit_analysis_settings(cfg);
            if ui
                .add_enabled(
                    !running,
                    egui::Button::new("▶ 実行").fill(crate::theme::UI_ACTION),
                )
                .clicked()
            {
                self.request_analysis(PendingAnalysis::Eigen(cfg.n_modes));
            }
        });
        ui.colored_label(
            crate::theme::UI_MUTED,
            "質量方式は準備計算の「計算条件」で設定します。",
        );
    }

    fn brittle_selection_ui(
        &mut self,
        ui: &mut egui::Ui,
        dir: SeismicDir,
        sign: sepika_solver::nonlinear::pushover::PushoverSign,
        running: bool,
    ) {
        use sepika_solver::nonlinear::pushover::{brittle_index, PushoverSign};
        let slot = brittle_index(dir, sign);
        let selection = &mut self.session.core.model.stress_cfg.rc_brittle[slot];
        let label = if sign == PushoverSign::Positive {
            "正"
        } else {
            "負"
        };
        let title = format!("RC梁・柱の脆性部材指定（{dir:?}{label}）");
        egui::CollapsingHeader::new(title)
            .id_salt(("brittle", slot))
            .show(ui, |ui| {
                ui.add_enabled_ui(!running, |ui| {
                    let before = selection.clone();
                    Self::edit_brittle_selection(ui, selection, &before.members);
                    if *selection != before {
                        self.session.core.scoped.staleness.mark_edited();
                    }
                });
            });
    }

    fn edit_brittle_selection(
        ui: &mut egui::Ui,
        selection: &mut sepika_core::model::RcBrittleSelection,
        before: &[sepika_core::model::RcBrittleMember],
    ) {
        ui.label("指定部材が終局せん断耐力に初到達した時点で脆性破壊とみなします。");
        ui.label("対象層の番号は最下層を1とします。");
        let mut remove = None;
        for (i, item) in selection.members.iter_mut().enumerate() {
            ui.push_id(i, |ui| {
                ui.horizontal_wrapped(|ui| {
                    ui.label("部材ID");
                    ui.add(egui::DragValue::new(&mut item.elem.0));
                    ui.label("対象層");
                    let mut number = item.layer.saturating_add(1);
                    let field = egui::DragValue::new(&mut number).range(1..=usize::MAX);
                    if ui.add(field).changed() {
                        item.layer = number - 1;
                    }
                    if ui.button("削除").clicked() {
                        remove = Some(i);
                    }
                });
                let input = egui::TextEdit::singleline(&mut item.basis);
                ui.add(input.hint_text("部材の破壊形式・対象層の根拠"));
            });
        }
        if let Some(i) = remove {
            selection.members.remove(i);
        }
        if ui.button("脆性部材を追加").clicked() {
            selection.members.push(sepika_core::model::RcBrittleMember {
                elem: sepika_core::ids::ElemId(0),
                layer: 0,
                basis: String::new(),
            });
        }
        if before != selection.members {
            selection.coverage.clear();
        }
        if !selection.members.is_empty() {
            ui.label("指定範囲の確認根拠");
            ui.label("未指定部材の先行破壊を除外できない場合は空欄にしてください。算定値は参考表示に限ります。");
            ui.text_edit_singleline(&mut selection.coverage);
        }
    }

    /// 増分解析（プッシュオーバー）。
    fn pushover_section(&mut self, ui: &mut egui::Ui, running: bool) {
        use sepika_solver::nonlinear::pushover::PushoverSign;

        let mut cfg = self.session.core.analysis_cfg;
        ui.horizontal_wrapped(|ui| {
            ui.label("方向:");
            ui.selectable_value(&mut cfg.push_dir, SeismicDir::X, "X");
            ui.selectable_value(&mut cfg.push_dir, SeismicDir::Y, "Y");
            ui.selectable_value(&mut cfg.push_sign, PushoverSign::Positive, "正加力");
            ui.selectable_value(&mut cfg.push_sign, PushoverSign::Negative, "負加力");
            ui.label("基準分割数:").on_hover_text(
                "荷重係数 λ=1 までの基準分割数です。収束しない刻みは半減して再試行します。",
            );
            ui.add(egui::DragValue::new(&mut cfg.push_steps).range(1..=100));
        });
        self.brittle_selection_ui(ui, cfg.push_dir, cfg.push_sign, running);
        ui.horizontal_wrapped(|ui| {
            ui.checkbox(&mut cfg.push_use_drift_angle, "目標層間変形角:")
                .on_hover_text("いずれかの層の層間変形角がこの値に達した時点で解析を打ち切ります");
            ui.label("1/");
            ui.add_enabled(
                cfg.push_use_drift_angle,
                egui::DragValue::new(&mut cfg.push_drift_denom)
                    .speed(10.0)
                    .range(50.0..=1000.0),
            );
            ui.separator();
            ui.checkbox(&mut cfg.push_use_max_disp, "目標変位[mm]:")
                .on_hover_text("頂部変位がこの値に達した時点で解析を打ち切ります");
            ui.add_enabled(
                cfg.push_use_max_disp,
                egui::DragValue::new(&mut cfg.push_max_disp)
                    .speed(10.0)
                    .range(1.0..=10000.0),
            );
        });
        if !cfg.push_use_max_disp && !cfg.push_use_drift_angle {
            ui.colored_label(
                crate::theme::UI_MUTED,
                "目標未設定時の荷重係数上限は λ=1 です。",
            );
        }
        ui.horizontal_wrapped(|ui| {
            use sepika_solver::nonlinear::pushover::DuctilityMethod;
            ui.label("塑性率方式:")
                .on_hover_text("ファイバーモデルの塑性率（構造力学）");
            egui::ComboBox::from_id_salt("ductility_method")
                .selected_text(match cfg.ductility_method {
                    DuctilityMethod::ReferenceStrain => "基点歪み",
                    DuctilityMethod::WeightedAverageJm => "重み付け平均Jm",
                    DuctilityMethod::FirstYield => "降伏時",
                })
                .show_ui(ui, |ui| {
                    ui.selectable_value(
                        &mut cfg.ductility_method,
                        DuctilityMethod::ReferenceStrain,
                        "基点歪み（RC:引張0.01/圧縮0.005・鉄骨0.01）",
                    );
                    ui.selectable_value(
                        &mut cfg.ductility_method,
                        DuctilityMethod::WeightedAverageJm,
                        "重み付け平均塑性率 Jm≥1",
                    );
                    ui.selectable_value(
                        &mut cfg.ductility_method,
                        DuctilityMethod::FirstYield,
                        "降伏発生時（塑性率1）",
                    );
                });
        });
        ui.horizontal_wrapped(|ui| {
            ui.checkbox(&mut cfg.push_apply_long_term, "長期荷重を初期載荷")
                .on_hover_text(
                    "長期系荷重ケース（固定・積載等）を水平力増分の前に載荷し、\
                         その応力状態を初期条件とします。長期荷重ケースがない場合は\
                         無視されます。",
                );
        });
        ui.colored_label(
            crate::theme::UI_MUTED,
            "Ai分布に基づき荷重を増やします。荷重が低下する釣合い経路は追跡できません。非収束は耐力ピークの到達を意味しません。",
        );
        self.commit_analysis_settings(cfg);

        ui.horizontal_wrapped(|ui| {
            if ui
                .add_enabled(
                    !running,
                    egui::Button::new("▶ 実行").fill(crate::theme::UI_ACTION),
                )
                .clicked()
            {
                self.request_analysis(PendingAnalysis::Pushover);
            }
            if self
                .session
                .core
                .scoped
                .job
                .as_ref()
                .is_some_and(|j| j.label == "増分解析")
            {
                ui.spinner();
            }
        });
    }

    /// 時刻歴応答解析（線形／非線形）。
    fn time_history_section(&mut self, ui: &mut egui::Ui, running: bool) {
        let mut cfg = self.session.core.analysis_cfg;
        ui.horizontal_wrapped(|ui| {
            ui.label("方向:");
            ui.selectable_value(&mut cfg.th_dir, ThDir::X, "X");
            ui.selectable_value(&mut cfg.th_dir, ThDir::Y, "Y");
            ui.selectable_value(&mut cfg.th_dir, ThDir::Xy, "X+Y")
                .on_hover_text("同一波形を両方向へ同時入力(CSV は2列)");
            ui.separator();
            ui.checkbox(&mut cfg.th_nonlinear, "非線形(復元力特性を考慮)")
                .on_hover_text(
                    "各部材の復元力特性（ひび割れ・降伏等）を考慮し、\
                         各時刻ステップを Newton 反復で解く時刻歴応答解析。",
                );
        });
        if cfg.th_nonlinear {
            ui.horizontal_wrapped(|ui| {
                ui.label("Newton反復: 最大回数");
                ui.add(egui::DragValue::new(&mut cfg.th_max_iter).range(1..=500));
                ui.label("収束許容誤差(相対):");
                ui.add(
                    egui::DragValue::new(&mut cfg.th_tol)
                        .speed(1e-7)
                        .range(1e-9..=1e-2),
                );
            });
        }
        ui.horizontal_wrapped(|ui| {
            ui.label("記録間引き(0=自動):");
            ui.add(egui::DragValue::new(&mut cfg.th_record_every).range(0..=100000))
                .on_hover_text(
                    "3D アニメーション・層応答グラフ・部材履歴用の詳細記録\
                         （ThRecording）を N ステップごとに 1 フレーム記録します。\
                         0 なら記録フレーム数が概ね 1000 になるよう自動決定します\
                         （線形・非線形のどちらの経路でも共通）。\
                         ピーク値（最大変位・最大内力・層せん断力係数の最大値）は\
                         間引かず全ステップで更新するため、この値は精度ではなく\
                         アニメーション・履歴グラフの解像度とメモリ使用量に影響します。",
                );
        });
        ui.horizontal_wrapped(|ui| {
            ui.add_enabled(
                cfg.th_nonlinear,
                egui::Checkbox::new(&mut cfg.th_apply_long_term, "長期荷重を初期状態として考慮"),
            )
            .on_hover_text(
                "長期系荷重ケース（固定・積載等）を時刻歴開始前に静的載荷し、\
                         その応力状態を初期条件とします。長期荷重ケースがない場合は\
                         無視されます。",
            )
            .on_disabled_hover_text(
                "線形時刻歴は重ね合わせ運用のため対象外です\
                         （「非線形」をONにすると使用できます）。",
            );
        });
        ui.horizontal_wrapped(|ui| {
            ui.label("減衰:");
            ui.selectable_value(
                &mut cfg.th_damping_model,
                ThDampingModel::StiffnessProportional,
                "初期剛性比例",
            )
            .on_hover_text("長期載荷前の初期剛性で減衰行列を固定。塑性化による剛性低下を減衰行列に反映しません。");
            ui.selectable_value(
                &mut cfg.th_damping_model,
                ThDampingModel::Rayleigh,
                "Rayleigh",
            );
            ui.selectable_value(
                &mut cfg.th_damping_model,
                ThDampingModel::Modal,
                "モード別",
            )
            .on_hover_text("各モードに減衰比 h を与える（非線形は初期剛性モード）");
            ui.selectable_value(
                &mut cfg.th_damping_model,
                ThDampingModel::TangentAlpha1,
                "接線(α1一定)",
            )
            .on_hover_text("瞬間剛性比例。C=2h/ω1e·Kt を毎ステップ再構成");
            ui.selectable_value(
                &mut cfg.th_damping_model,
                ThDampingModel::TangentH1,
                "接線(h1一定)",
            )
            .on_hover_text("瞬間剛性比例。ω1 を毎ステップ更新し減衰比 h1 を保つ");
            ui.separator();
            ui.label(match cfg.th_damping_model {
                ThDampingModel::StiffnessProportional
                | ThDampingModel::TangentAlpha1
                | ThDampingModel::TangentH1 => "減衰比 h:",
                ThDampingModel::Modal => "減衰比 h(全モード):",
                ThDampingModel::Rayleigh => "h1(1次):",
            });
            ui.add(
                egui::DragValue::new(&mut cfg.th_damping)
                    .speed(0.005)
                    .range(0.0..=0.3),
            );
            if cfg.th_damping_model == ThDampingModel::Rayleigh {
                ui.label("h2(2次):");
                ui.add(
                    egui::DragValue::new(&mut cfg.th_h2)
                        .speed(0.005)
                        .range(0.0..=0.3),
                );
            }
        });
        ui.horizontal_wrapped(|ui| {
            ui.label("サンプル波: dt[s]");
            ui.add(
                egui::DragValue::new(&mut cfg.th_dt)
                    .speed(0.001)
                    .range(0.001..=0.1),
            );
            ui.label("継続[s]");
            ui.add(
                egui::DragValue::new(&mut cfg.th_duration)
                    .speed(0.5)
                    .range(1.0..=120.0),
            );
            ui.label("周期[s]");
            ui.add(
                egui::DragValue::new(&mut cfg.th_period)
                    .speed(0.05)
                    .range(0.05..=5.0),
            );
            ui.label("振幅[mm/s²]");
            ui.add(
                egui::DragValue::new(&mut cfg.th_amp)
                    .speed(50.0)
                    .range(10.0..=10000.0),
            );
        });
        ui.horizontal_wrapped(|ui| {
            ui.checkbox(&mut cfg.phase_diff_enabled, "位相差入力")
                .on_hover_text("見かけ速度で地震動が矩形基礎を通過する位相差からねじれ加振を生成");
            ui.add_enabled_ui(cfg.phase_diff_enabled, |ui| {
                ui.label("Vs[m/s]");
                ui.add(
                    egui::DragValue::new(&mut cfg.phase_diff_vs)
                        .speed(10.0)
                        .range(50.0..=2000.0),
                );
                ui.label("L[m]");
                ui.add(
                    egui::DragValue::new(&mut cfg.phase_diff_length_m)
                        .speed(1.0)
                        .range(1.0..=500.0),
                );
                ui.label("θ[°]");
                ui.add(
                    egui::DragValue::new(&mut cfg.phase_diff_incidence_deg)
                        .speed(1.0)
                        .range(0.0..=90.0),
                );
                ui.selectable_value(&mut cfg.phase_diff_dir_y, false, "X");
                ui.selectable_value(&mut cfg.phase_diff_dir_y, true, "Y");
                let lag = sepika_solver::dynamic::phase_diff::phase_lag_time(
                    cfg.phase_diff_length_m,
                    cfg.phase_diff_incidence_deg,
                    cfg.phase_diff_vs,
                );
                ui.label(format!("位相遅れ {:.4}s", lag));
            });
        });
        self.commit_analysis_settings(cfg);
        ui.horizontal_wrapped(|ui| {
            if ui
                .add_enabled(
                    !running,
                    egui::Button::new("▶ サンプル波で実行").fill(crate::theme::UI_ACTION),
                )
                .on_hover_text("正弦減衰波を生成して時刻歴解析を実行します")
                .clicked()
            {
                match Session::sample_wave(&cfg) {
                    Ok(wave) => match self.time_history_input(wave, "サンプル".into()) {
                        Ok(input) => {
                            self.request_analysis(PendingAnalysis::TimeHistory(Box::new(input)))
                        }
                        Err(error) => self.report_error(error.to_string()),
                    },
                    Err(e) => self.report_error(e.to_string()),
                }
            }
            if ui
                .add_enabled(
                    !running,
                    egui::Button::new("📂 波形CSVを開いて実行…").fill(crate::theme::UI_ACTION),
                )
                .on_hover_text("1 行 1 値(加速度 gal)の CSV/テキスト。dt は上の設定値を使用します")
                .clicked()
            {
                self.run_time_history_from_csv();
            }
            if self
                .session
                .core
                .scoped
                .job
                .as_ref()
                .is_some_and(|j| j.label.starts_with("時刻歴応答"))
            {
                ui.spinner();
            }
        });
        ui.horizontal_wrapped(|ui| {
            ui.label("波形ライブラリ:");
            let lib_dir = sepika_io::wave_library::wave_library_dir();
            let names: Vec<String> = lib_dir
                .as_deref()
                .and_then(|d| sepika_io::wave_library::list_wave_library(d).ok())
                .unwrap_or_default();
            if names.is_empty() {
                ui.colored_label(crate::theme::UI_MUTED, "登録された波形がありません");
            } else {
                let selected_text = self
                    .session
                    .core
                    .scoped
                    .wave_library_selection
                    .clone()
                    .unwrap_or_else(|| "(選択してください)".to_string());
                let mut picked = self.session.core.scoped.wave_library_selection.clone();
                egui::ComboBox::from_id_salt("wave_library_select")
                    .selected_text(selected_text)
                    .show_ui(ui, |ui| {
                        for name in &names {
                            ui.selectable_value(&mut picked, Some(name.clone()), name);
                        }
                    });
                self.session.set_wave_library_selection(picked);
            }
            if ui
                .add_enabled(
                    !running && self.session.core.scoped.wave_library_selection.is_some(),
                    egui::Button::new("▶ 選択した波形で実行").fill(crate::theme::UI_ACTION),
                )
                .on_hover_text("dt は上の設定値を使用します")
                .clicked()
            {
                self.run_time_history_from_library();
            }
        });
        ui.label(
            egui::RichText::new("応答グラフは入力の大きい方向を記録")
                .small()
                .color(crate::theme::UI_MUTED),
        );
    }

    /// 波形 CSV（X/Y: 1 行 1 値、X+Y: 1 行 2 列、いずれも gal 単位）を選択して
    /// 時刻歴解析をジョブ実行する。
    pub(crate) fn run_time_history_from_csv(&mut self) {
        let Some(path) = rfd::FileDialog::new()
            .add_filter("波形 (CSV/テキスト)", &["csv", "txt", "dat"])
            .pick_file()
        else {
            return;
        };
        self.run_time_history_from_csv_path(&path);
    }

    pub(crate) fn run_time_history_from_csv_path(&mut self, path: &std::path::Path) {
        let content = match std::fs::read_to_string(path) {
            Ok(c) => c,
            Err(e) => {
                self.report_error(format!("波形読込エラー: {}", e));
                return;
            }
        };
        let cfg = self.session.core.analysis_cfg;
        let Some(wave) =
            self.update_session(|session| session.ground_motion_or_report(&cfg, &content))
        else {
            return;
        };
        let name = path
            .file_name()
            .unwrap_or_default()
            .to_string_lossy()
            .into_owned();
        let input = match self.time_history_input(wave, name) {
            Ok(input) => input,
            Err(error) => {
                self.report_error(error.to_string());
                return;
            }
        };
        self.request_analysis(PendingAnalysis::TimeHistory(Box::new(input)));
    }

    /// 右ドック「質点系」パネル。
    pub(crate) fn lumped_mass_analysis_panel(&mut self, ui: &mut egui::Ui) {
        let mut cfg = self.session.core.analysis_cfg;
        use sepika_solver::dynamic::lumped_mass::{
            LumpedMassType, LumpedStiffnessSource, StickDim,
        };

        crate::theme::panel_heading(ui, "質点系", "条件・実行結果");
        ui.separator();
        self.analysis_status_header(ui);
        ui.separator();
        let running = self.session.core.scoped.job.is_some();

        ui.horizontal_wrapped(|ui| {
            ui.label("モデル:");
            ui.selectable_value(
                &mut cfg.lumped_mass_type,
                LumpedMassType::EquivalentShear,
                "せん断型",
            );
            ui.selectable_value(
                &mut cfg.lumped_mass_type,
                LumpedMassType::EquivalentBendingShear,
                "曲げせん断型",
            );
        });
        ui.horizontal_wrapped(|ui| {
            ui.label("次元:");
            ui.selectable_value(&mut cfg.lumped_dim, StickDim::Planar, "2次元");
            ui.selectable_value(&mut cfg.lumped_dim, StickDim::Spatial, "3次元");
            ui.separator();
            ui.checkbox(&mut cfg.lumped_nonlinear, "非線形");
        });
        ui.horizontal_wrapped(|ui| {
            ui.label("方向:");
            ui.selectable_value(&mut cfg.lumped_dir, SeismicDir::X, "X");
            ui.selectable_value(&mut cfg.lumped_dir, SeismicDir::Y, "Y");
            ui.separator();
            if cfg.lumped_nonlinear {
                ui.label("増分の初期剛性");
            } else if cfg.lumped_mass_type == LumpedMassType::EquivalentBendingShear {
                ui.label("曲げを差し引いた層 Q/δs");
            } else {
                ui.label("剛性:");
                if cfg.lumped_dim == StickDim::Planar {
                    ui.label(LumpedStiffnessSource::StoryQd.label());
                    return;
                }
                egui::ComboBox::from_id_salt("spatial_lumped_stiffness")
                    .selected_text(cfg.spatial_lumped_stiffness.label())
                    .show_ui(ui, |ui| {
                        ui.selectable_value(
                            &mut cfg.spatial_lumped_stiffness,
                            LumpedStiffnessSource::StoryQd,
                            LumpedStiffnessSource::StoryQd.label(),
                        );
                        ui.selectable_value(
                            &mut cfg.spatial_lumped_stiffness,
                            LumpedStiffnessSource::ColumnKi,
                            LumpedStiffnessSource::ColumnKi.label(),
                        );
                    });
            }
        });
        ui.horizontal_wrapped(|ui| {
            ui.label("モード数:");
            ui.add(egui::DragValue::new(&mut cfg.lumped_n_modes).range(1..=30));
            if cfg.lumped_nonlinear {
                ui.separator();
                ui.label("面積評価 目標層間変形角 [rad]:");
                ui.add(
                    egui::DragValue::new(&mut cfg.lumped_target_drift_angle)
                        .speed(0.0001)
                        .range(0.0001..=0.1),
                );
                ui.label("第1折点 割線比:");
                ui.add(
                    egui::DragValue::new(&mut cfg.lumped_secant_ratio)
                        .speed(0.01)
                        .range(0.3..=0.95),
                );
            }
        });

        let has_ex = self
            .session
            .core
            .scoped
            .results
            .as_ref()
            .and_then(|r| r.seismic(SeismicDir::X))
            .is_some();
        let has_ey = self
            .session
            .core
            .scoped
            .results
            .as_ref()
            .and_then(|r| r.seismic(SeismicDir::Y))
            .is_some();
        let has_px = self
            .session
            .core
            .scoped
            .results
            .as_ref()
            .and_then(|r| r.pushover_x.as_ref())
            .is_some();
        let has_py = self
            .session
            .core
            .scoped
            .results
            .as_ref()
            .and_then(|r| r.pushover_y.as_ref())
            .is_some();
        let spatial = cfg.lumped_dim == StickDim::Spatial;
        let nl = cfg.lumped_nonlinear;
        let bending = cfg.lumped_mass_type == LumpedMassType::EquivalentBendingShear;
        if bending {
            ui.label("弾性曲げを分離し、せん断骨格を自動生成します（基部固定・P–Δなし）。");
            let ready = if spatial {
                has_ex && has_ey
            } else if cfg.lumped_dir == SeismicDir::X {
                has_ex
            } else {
                has_ey
            };
            if !ready {
                ui.colored_label(
                    crate::theme::WARN_TEXT,
                    "曲げせん断型には対象方向の地震静的 EX/EY が必要です。",
                );
            }
        }

        if !nl {
            let need = if spatial {
                "線形の 3 次元質点系には地震静的 EX と EY の両方が必要です。"
            } else if cfg.lumped_dir == SeismicDir::X {
                "線形の 2 次元質点系には地震静的 EX が必要です。"
            } else {
                "線形の 2 次元質点系には地震静的 EY が必要です。"
            };
            let ok = if spatial {
                has_ex && has_ey
            } else if cfg.lumped_dir == SeismicDir::X {
                has_ex
            } else {
                has_ey
            };
            if !ok {
                ui.colored_label(crate::theme::WARN_TEXT, need);
            }
        } else {
            let need = if spatial {
                "非線形の 3 次元質点系には X・Y 両方の増分解析と、ねじり剛性のための EX/EY が必要です。"
            } else if cfg.lumped_dir == SeismicDir::X {
                "非線形の 2 次元質点系には X 方向の増分解析が必要です。"
            } else {
                "非線形の 2 次元質点系には Y 方向の増分解析が必要です。"
            };
            let ok = if spatial {
                has_px && has_py && has_ex && has_ey
            } else if cfg.lumped_dir == SeismicDir::X {
                has_px
            } else {
                has_py
            };
            if !ok {
                ui.colored_label(crate::theme::WARN_TEXT, need);
            }
        }
        if spatial {
            ui.colored_label(
                crate::theme::UI_MUTED,
                "3 次元のねじりばね（KR）は常に線形です。",
            );
        }

        ui.separator();
        ui.label("時刻歴（立体時刻歴とは独立）");
        ui.horizontal_wrapped(|ui| {
            ui.label("減衰比 h:");
            ui.add(
                egui::DragValue::new(&mut cfg.lumped_th_damping)
                    .speed(0.005)
                    .range(0.0..=0.2),
            );
            ui.label("dt[s]");
            ui.add(
                egui::DragValue::new(&mut cfg.lumped_th_dt)
                    .speed(0.001)
                    .range(0.001..=0.1),
            );
            ui.label("継続[s]");
            ui.add(
                egui::DragValue::new(&mut cfg.lumped_th_duration)
                    .speed(0.5)
                    .range(0.1..=60.0),
            );
        });
        ui.horizontal_wrapped(|ui| {
            ui.label("サンプル周期[s]");
            ui.add(
                egui::DragValue::new(&mut cfg.lumped_th_period)
                    .speed(0.05)
                    .range(0.05..=5.0),
            );
            ui.label("振幅[mm/s²]");
            ui.add(
                egui::DragValue::new(&mut cfg.lumped_th_amp)
                    .speed(50.0)
                    .range(1.0..=20000.0),
            );
        });

        self.commit_analysis_settings(cfg);
        if cfg.lumped_nonlinear {
            let mut intervals = self.session.core.model.lumped_skeleton_intervals.clone();
            ui.collapsing("降伏後直線の同定区間（任意の層・方向だけ変更）", |ui| {
                ui.label("未指定は自動選定。変位は層ばねの変形 [mm]。変更後に質点系を再実行してください。");
                for layer in self.session.core.model.layers() {
                    for dir in [sepika_core::model::LumpedVibrationDir::X, sepika_core::model::LumpedVibrationDir::Y] {
                        lumped_fit_interval_editor(ui, &mut intervals, layer.bottom, &layer.name, dir, cfg.lumped_target_drift_angle * layer.height);
                    }
                }
            });
            if intervals != self.session.core.model.lumped_skeleton_intervals
                && self.study_is_main()
            {
                self.apply_model_edit(Box::new(sepika_edit::SetLumpedSkeletonIntervals {
                    intervals,
                }));
            }
        }
        ui.horizontal_wrapped(|ui| {
            if ui
                .add_enabled(
                    !running,
                    egui::Button::new("▶ 固有値を実行").fill(crate::theme::UI_ACTION),
                )
                .clicked()
            {
                self.request_analysis(PendingAnalysis::LumpedMassEigen);
            }
            if ui
                .add_enabled(
                    !running,
                    egui::Button::new("▶ サンプル波で時刻歴").fill(crate::theme::UI_ACTION),
                )
                .clicked()
            {
                self.start_lumped_mass_sample_th_job();
            }
            if self
                .session
                .core
                .scoped
                .job
                .as_ref()
                .is_some_and(|j| j.label.starts_with("質点系"))
            {
                ui.spinner();
            }
        });

        ui.horizontal_wrapped(|ui| {
            ui.label("波形ライブラリ:");
            let lib_dir = sepika_io::wave_library::wave_library_dir();
            let names: Vec<String> = lib_dir
                .as_deref()
                .and_then(|d| sepika_io::wave_library::list_wave_library(d).ok())
                .unwrap_or_default();
            if names.is_empty() {
                ui.colored_label(crate::theme::UI_MUTED, "登録された波形がありません");
            } else {
                let selected_text = self
                    .session
                    .core
                    .scoped
                    .lumped_wave_library_selection
                    .clone()
                    .unwrap_or_else(|| "(選択してください)".to_string());
                let mut picked = self
                    .session
                    .core
                    .scoped
                    .lumped_wave_library_selection
                    .clone();
                egui::ComboBox::from_id_salt("lumped_wave_library_select")
                    .selected_text(selected_text)
                    .show_ui(ui, |ui| {
                        for name in &names {
                            ui.selectable_value(&mut picked, Some(name.clone()), name);
                        }
                    });
                self.session.set_lumped_wave_library_selection(picked);
            }
            if ui
                .add_enabled(
                    !running
                        && self
                            .session
                            .core
                            .scoped
                            .lumped_wave_library_selection
                            .is_some(),
                    egui::Button::new("▶ 選択波形で時刻歴").fill(crate::theme::UI_ACTION),
                )
                .clicked()
            {
                self.start_lumped_mass_library_th_job();
            }
        });
    }
}

pub(crate) fn lumped_fit_interval_editor(
    ui: &mut egui::Ui,
    intervals: &mut Vec<sepika_core::model::LumpedSkeletonInterval>,
    story: sepika_core::ids::StoryId,
    name: &str,
    dir: sepika_core::model::LumpedVibrationDir,
    target_mm: f64,
) {
    ui.push_id((story.0, format!("{dir:?}")), |ui| {
        ui.horizontal(|ui| {
            let position = intervals
                .iter()
                .position(|s| s.story == story && s.dir == dir);
            let mut manual = position.is_some();
            if ui
                .checkbox(&mut manual, format!("{name} / {dir:?} 手動"))
                .changed()
            {
                if manual {
                    intervals.push(sepika_core::model::LumpedSkeletonInterval {
                        story,
                        dir,
                        interval_mm: [target_mm, target_mm * 1.5],
                    });
                } else if let Some(i) = position {
                    intervals.remove(i);
                }
            }
            if let Some(interval) = intervals
                .iter_mut()
                .find(|s| s.story == story && s.dir == dir)
            {
                ui.label("開始 [mm]");
                ui.add(egui::DragValue::new(&mut interval.interval_mm[0]).speed(0.1));
                ui.label("終了 [mm]");
                ui.add(egui::DragValue::new(&mut interval.interval_mm[1]).speed(0.1));
            }
        });
    });
}

#[cfg(test)]
mod lumped_fit_gui_tests {
    use super::*;
    use sepika_core::ids::StoryId;
    use sepika_core::model::{LumpedSkeletonInterval, LumpedVibrationDir};

    fn text_position(shape: &egui::Shape, predicate: &dyn Fn(&str) -> bool) -> Option<egui::Pos2> {
        match shape {
            egui::Shape::Text(t) if predicate(t.galley.text()) => {
                Some(t.visual_bounding_rect().center())
            }
            egui::Shape::Vec(v) => v.iter().find_map(|s| text_position(s, predicate)),
            _ => None,
        }
    }

    #[test]
    fn production_interval_editor_changes_only_selected_story_and_direction_by_events() {
        let ctx = egui::Context::default();
        crate::app::install_japanese_fonts(&ctx);
        let untouched = LumpedSkeletonInterval {
            story: StoryId(1),
            dir: LumpedVibrationDir::Y,
            interval_mm: [1.0, 2.0],
        };
        let mut intervals = vec![untouched];
        let frame = |intervals: &mut Vec<LumpedSkeletonInterval>, events| {
            ctx.run_ui(
                egui::RawInput {
                    events,
                    ..Default::default()
                },
                |ui| {
                    lumped_fit_interval_editor(
                        ui,
                        intervals,
                        StoryId(0),
                        "1F",
                        LumpedVibrationDir::X,
                        10.0,
                    );
                },
            )
        };
        let locate = |out: &egui::FullOutput, predicate: &dyn Fn(&str) -> bool| {
            out.shapes
                .iter()
                .find_map(|s| text_position(&s.shape, predicate))
                .expect("本番UIの入力が描画される")
        };
        frame(&mut intervals, vec![]);
        let out = frame(&mut intervals, vec![]);
        let pos = locate(&out, &|s| s == "1F / X 手動");
        let click = |intervals: &mut Vec<LumpedSkeletonInterval>, pos| {
            for pressed in [true, false] {
                frame(
                    intervals,
                    vec![
                        egui::Event::PointerMoved(pos),
                        egui::Event::PointerButton {
                            pos,
                            button: egui::PointerButton::Primary,
                            pressed,
                            modifiers: Default::default(),
                        },
                    ],
                );
            }
        };
        click(&mut intervals, pos);
        assert_eq!(intervals.len(), 2);
        assert_eq!(intervals[0], untouched);
        let out = frame(&mut intervals, vec![]);
        let value_pos = locate(&out, &|s| s.parse::<f64>().ok() == Some(10.0));
        click(&mut intervals, value_pos);
        click(&mut intervals, value_pos);
        frame(
            &mut intervals,
            vec![
                egui::Event::Key {
                    key: egui::Key::A,
                    physical_key: None,
                    pressed: true,
                    repeat: false,
                    modifiers: egui::Modifiers::CTRL,
                },
                egui::Event::Text("12.5".into()),
                egui::Event::Key {
                    key: egui::Key::Enter,
                    physical_key: None,
                    pressed: true,
                    repeat: false,
                    modifiers: Default::default(),
                },
            ],
        );
        assert_eq!(intervals[1].interval_mm[0], 12.5);
        assert_eq!(intervals[0], untouched);
        let out = frame(&mut intervals, vec![]);
        click(&mut intervals, locate(&out, &|s| s == "1F / X 手動"));
        assert_eq!(intervals, vec![untouched]);
    }
}
