//! 数量積算ビュー（設計タブ「数量積算」）。
//!
//! モデルから [`sepika_design_jp::quantity::try_compute_quantity_takeoff`] で
//! 概算数量（コンクリート体積・型枠面積・鉄筋重量・鉄骨重量・鉄筋継手個所数）
//! を集計し、部位別・階別・明細・鉄骨種類別・鉄筋径別に表示する。
//! CSV エクスポート（[`crate::summary::build_quantity_csv`]）にも対応する。

use crate::table_util::Col;
use sepika_design_jp::quantity::{try_compute_quantity_takeoff, QuantityTotals};

use crate::app::App;

/// 集計単位の切替。
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum QuantityGrouping {
    /// 部位別（柱・大梁・小梁・床・壁・ブレース…）の小計。
    #[default]
    ByCategory,
    /// 階別の小計。
    ByStory,
    ByStructure,
    /// 部材ごとの明細。
    Detail,
    /// 鉄骨の種類別（断面名別）長さ・重量。
    SteelBySection,
    /// 鉄筋の呼び径別長さ・重量。
    RebarByDia,
}

/// 数量積算ビューの状態。
#[derive(Clone, Copy, Debug, Default)]
pub struct QuantityViewState {
    pub grouping: QuantityGrouping,
}

/// 数量積算パネルの描画。
pub fn quantity_panel(ui: &mut egui::Ui, app: &mut App) {
    let mut cfg = app.core.model.quantity_cfg;
    let mut changed = false;
    ui.add_enabled_ui(app.study_is_main(), |ui| {
        ui.horizontal(|ui| {
            ui.label("壁筋仮定径 [mm]");
            changed |= ui
                .add(egui::DragValue::new(&mut cfg.assumed_wall_bar_dia).speed(1.0))
                .changed();
            ui.label("定着係数 [径倍]");
            changed |= ui
                .add(egui::DragValue::new(&mut cfg.anchorage_dia_factor).speed(1.0))
                .changed();
        });
        ui.label("鉄筋の概算に用いるコンクリート体積比 [m³/m³]");
        ui.horizontal_wrapped(|ui| {
            for (label, ratio) in [
                ("主架構小梁の主筋比", &mut cfg.beam_main_ratio),
                ("主架構小梁のスターラップ比", &mut cfg.beam_stirrup_ratio),
                ("床・片持ち床の鉄筋比", &mut cfg.slab_rebar_ratio),
            ] {
                ui.horizontal(|ui| {
                    let label = ui.label(label);
                    let mut candidate = *ratio;
                    ui.add(
                        egui::DragValue::new(&mut candidate)
                            .speed(0.0001)
                            .update_while_editing(false)
                            .custom_formatter(|value, _| value.to_string())
                            .custom_parser(|text| {
                                text.trim()
                                    .parse::<f64>()
                                    .ok()
                                    .filter(|value| value.is_finite())
                            }),
                    )
                    .labelled_by(label.id);
                    if candidate.is_finite() && candidate != *ratio {
                        // 初期値も丸めると、値を入力せずフォーカスを外しただけで既存の設定が変わる。
                        let candidate = candidate.clamp(0.0, 1.0);
                        changed |= candidate != *ratio;
                        *ratio = candidate;
                    }
                });
            }
        });
    });
    if changed {
        app.apply_model_edit(Box::new(sepika_edit::SetQuantityCfg { cfg }));
    }
    let source = app.input_reference();
    ui.label(format!(
        "集計元: {} / 案 {} / 入力世代 {}",
        app.study_display_name(),
        source.proposal,
        source.generation
    ));
    ui.label("集計対象: モデル全体（図の選択・階や通りの絞込みに依存しません）。表示時に算定し、保存結果の履歴とは別です。");

    let takeoff = match try_compute_quantity_takeoff(&app.core.model, &app.core.model.quantity_cfg)
    {
        Ok(takeoff) => takeoff,
        Err(reason) => {
            ui.colored_label(
                crate::theme::ERROR_RED,
                format!("数量積算は未算定です: {reason}"),
            );
            ui.horizontal(|ui| quantity_csv_controls(ui, app));
            return;
        }
    };

    if takeoff.items.is_empty() {
        ui.colored_label(
            crate::theme::UI_MUTED,
            "集計対象の部材がありません。モデルタブで部材（断面・材料の割当）を作成してください。",
        );
        return;
    }

    ui.horizontal(|ui| {
        for (g, label) in [
            (QuantityGrouping::ByCategory, "部位別"),
            (QuantityGrouping::ByStory, "階別"),
            (QuantityGrouping::ByStructure, "構造別"),
            (QuantityGrouping::Detail, "明細"),
            (QuantityGrouping::SteelBySection, "鉄骨種類別"),
            (QuantityGrouping::RebarByDia, "鉄筋径別"),
        ] {
            if ui
                .selectable_label(app.ui.view.quantity_view.grouping == g, label)
                .clicked()
            {
                app.ui.view.quantity_view.grouping = g;
            }
        }
        ui.separator();
        quantity_csv_controls(ui, app);
    });

    let totals = takeoff.totals();
    let steel_volume_m3 = totals.steel_t / sepika_core::units::STEEL_UNIT_WEIGHT_TAKEOFF_T_M3;
    ui.label(format!(
        "鋼材体積 {steel_volume_m3:.6} m³ / 鉄骨数量の対象（S・ブレース）。鉄筋を含みません。"
    ));
    if ui.button("体積・数量の対象と集計時入力を見る").clicked() {
        let reference = app.quantity_evidence_reference();
        if let Err(reason) = app.open_result_evidence(&reference) {
            app.report_notice(reason);
        }
    }
    ui.horizontal(|ui| {
        ui.label(format!("コンクリート {:.1} m³", totals.concrete_m3));
        ui.separator();
        ui.label(format!("型枠 {:.1} m²", totals.formwork_m2));
        ui.separator();
        ui.label(format!(
            "鉄筋 {:.2} t ({})",
            totals.rebar_t,
            totals.rebar_status().label()
        ));
        ui.separator();
        ui.label(format!("鉄骨 {:.2} t", totals.steel_t));
        ui.separator();
        ui.label(format!("鉄筋継手 {:.1} 個所", totals.rebar_joints));
    });
    ui.separator();

    let mut focus: Option<sepika_core::ids::ElemId> = None;
    egui::ScrollArea::vertical().show(ui, |ui| {
        match app.ui.view.quantity_view.grouping {
            QuantityGrouping::ByCategory => {
                let rows = takeoff.totals_by_category();
                totals_table(
                    ui,
                    "部位",
                    rows.into_iter()
                        .map(|(c, t)| (c.label().to_string(), t))
                        .collect(),
                    &totals,
                );
            }
            QuantityGrouping::ByStory => {
                let rows = takeoff.totals_by_story();
                totals_table(ui, "階", rows, &totals);
            }
            QuantityGrouping::ByStructure => {
                totals_table(
                    ui,
                    "構造",
                    takeoff
                        .totals_by_structure()
                        .into_iter()
                        .map(|(k, t)| (k.label().to_string(), t))
                        .collect(),
                    &totals,
                );
            }
            QuantityGrouping::SteelBySection => {
                let rows = takeoff.steel_by_section();
                crate::table_util::standard_table(
                    ui,
                    "quantity_view_tbl_0",
                    &[
                        Col::text("断面"),
                        Col::num("長さ [m]"),
                        Col::num("重量 [t]"),
                    ],
                    rows.len(),
                    |row| {
                        let it = &rows[row.index()];
                        row.col(|ui| {
                            crate::table_util::text_cell(ui, &it.section_name);
                        });
                        row.col(|ui| {
                            ui.label(format!("{:.2}", it.length_m));
                        });
                        row.col(|ui| {
                            ui.label(format!("{:.3}", it.weight_t));
                        });
                    },
                );
            }
            QuantityGrouping::RebarByDia => {
                let rows = takeoff.rebar_by_dia();
                crate::table_util::standard_table(
                    ui,
                    "quantity_view_tbl_1",
                    &[
                        Col::name("呼び径"),
                        Col::num("長さ [m]"),
                        Col::num("重量 [t]"),
                    ],
                    rows.len(),
                    |row| {
                        let (dia, len, w) = rows[row.index()];
                        row.col(|ui| {
                            if dia > 0.0 {
                                ui.label(format!("D{:.0}", dia));
                            } else {
                                ui.label("（鉄筋比概算）");
                            }
                        });
                        row.col(|ui| {
                            if len > 0.0 {
                                ui.label(format!("{:.1}", len));
                            } else {
                                ui.label("-");
                            }
                        });
                        row.col(|ui| {
                            ui.label(format!("{:.3}", w));
                        });
                    },
                );
            }
            QuantityGrouping::Detail => {
                crate::table_util::standard_table(
                    ui,
                    "quantity_detail",
                    &[
                        Col::id(),
                        Col::label("階"),
                        Col::label("部位"),
                        Col::label("構造"),
                        Col::name("符号"),
                        Col::num("ｺﾝｸﾘｰﾄ [m³]"),
                        Col::num("型枠 [m²]"),
                        Col::num("鉄筋 [t]"),
                        Col::num("鉄骨 [t]"),
                        Col::num("継手 [個所]"),
                    ],
                    takeoff.items.len(),
                    |row| {
                        let it = &takeoff.items[row.index()];
                        row.col(|ui| match it.elem {
                            Some(id) => {
                                let is_focus = app.ui.scoped.selection.active_member() == Some(id);
                                if crate::table_util::id_cell(
                                    ui,
                                    is_focus,
                                    id.0,
                                    "クリックで部材を選択",
                                ) {
                                    focus = Some(id);
                                }
                            }
                            None => {
                                ui.label(
                                    it.slab
                                        .map(|s| format!("S{}", s.0))
                                        .or_else(|| it.secondary.map(|s| format!("SM{}", s.0)))
                                        .unwrap_or_else(|| "-".to_string()),
                                );
                            }
                        });
                        row.col(|ui| {
                            crate::table_util::text_cell(ui, &it.story);
                        });
                        row.col(|ui| {
                            ui.label(it.category.label());
                        });
                        row.col(|ui| {
                            ui.label(it.structure.label());
                        });
                        row.col(|ui| {
                            crate::table_util::text_cell(ui, &it.label);
                        });
                        row.col(|ui| {
                            ui.label(format!("{:.3}", it.concrete_m3));
                        });
                        row.col(|ui| {
                            ui.label(format!("{:.2}", it.formwork_m2));
                        });
                        row.col(|ui| {
                            ui.label(format!(
                                "{:.4} ({})",
                                it.rebar_weight_t(),
                                it.rebar_status().label()
                            ))
                            .on_hover_text(
                                it.rebar_issues
                                    .iter()
                                    .map(|i| i.description())
                                    .collect::<Vec<_>>()
                                    .join("\n"),
                            );
                        });
                        row.col(|ui| {
                            ui.label(format!("{:.4}", it.steel_weight_t()));
                        });
                        row.col(|ui| {
                            ui.label(format!("{:.1}", it.rebar_joints));
                        });
                    },
                );
            }
        }

        ui.add_space(8.0);
        ui.label("鉄筋方向別（概算・実配筋未照合）");
        for it in &takeoff.items {
            if it.category != sepika_design_jp::quantity::MemberCategory::Wall
                && it.category != sepika_design_jp::quantity::MemberCategory::MiscWall
            {
                continue;
            }
            let ids = format!(
                "要素 {:?} / 壁版 {:?} / 断面 {:?}",
                it.elem.map(|i| i.0),
                it.wall_plate.map(|i| i.0),
                it.section.map(|i| i.0)
            );
            for r in &it.rebar {
                ui.label(format!(
                    "{ids} / {}: {:.6} m / {:.6} t / 算定済み概算",
                    r.usage.label(),
                    r.total_length_m,
                    r.weight_t
                ));
            }
            for i in &it.rebar_issues {
                ui.colored_label(
                    crate::theme::ERROR_RED,
                    format!("未算定: {}", i.description()),
                );
            }
        }

        egui::CollapsingHeader::new("注記（算定の前提・未対応事項）")
            .default_open(false)
            .show(ui, |ui| {
                for n in &takeoff.notes {
                    ui.label(format!("・{}", n));
                }
            });
    });

    if let Some(id) = focus {
        app.select_member(id);
    }
}

fn quantity_csv_controls(ui: &mut egui::Ui, app: &mut App) {
    if ui.button("💾 CSV エクスポート…").clicked() {
        let csv = crate::summary::build_quantity_csv(&app.core.model);
        if let Some(path) = rfd::FileDialog::new()
            .add_filter("CSV", &["csv"])
            .set_file_name("quantity.csv")
            .save_file()
        {
            if let Err(e) = std::fs::write(&path, &csv) {
                app.report_error(format!("数量 CSV 保存エラー: {}", e));
            }
        }
    }
    if ui.button("📋 クリップボードへコピー").clicked() {
        ui.ctx()
            .copy_text(crate::summary::build_quantity_csv(&app.core.model));
    }
}

/// 小計テーブル（部位別・階別で共用）＋合計行。
fn totals_table(
    ui: &mut egui::Ui,
    key_label: &str,
    rows: Vec<(String, QuantityTotals)>,
    totals: &QuantityTotals,
) {
    let n = rows.len();
    crate::table_util::standard_table(
        ui,
        "quantity_totals",
        &[
            Col::name(key_label),
            Col::num("ｺﾝｸﾘｰﾄ [m³]"),
            Col::num("型枠 [m²]"),
            Col::num("鉄筋 [t]"),
            Col::num("鉄骨 [t]"),
            Col::num("継手 [個所]"),
        ],
        n + 1,
        |row| {
            let i = row.index();
            if i < n {
                let (name, t) = &rows[i];
                row.col(|ui| {
                    crate::table_util::text_cell(ui, name);
                });
                row.col(|ui| {
                    ui.label(format!("{:.2}", t.concrete_m3));
                });
                row.col(|ui| {
                    ui.label(format!("{:.2}", t.formwork_m2));
                });
                row.col(|ui| {
                    ui.label(format!("{:.3} ({})", t.rebar_t, t.rebar_status().label()))
                        .on_hover_text(
                            t.rebar_issues
                                .iter()
                                .map(|i| i.description())
                                .collect::<Vec<_>>()
                                .join("\n"),
                        );
                });
                row.col(|ui| {
                    ui.label(format!("{:.3}", t.steel_t));
                });
                row.col(|ui| {
                    ui.label(format!("{:.1}", t.rebar_joints));
                });
            } else {
                row.col(|ui| {
                    ui.strong("合計");
                });
                row.col(|ui| {
                    ui.strong(format!("{:.2}", totals.concrete_m3));
                });
                row.col(|ui| {
                    ui.strong(format!("{:.2}", totals.formwork_m2));
                });
                row.col(|ui| {
                    ui.strong(format!(
                        "{:.3} ({})",
                        totals.rebar_t,
                        totals.rebar_status().label()
                    ))
                    .on_hover_text(
                        totals
                            .rebar_issues
                            .iter()
                            .map(|i| i.description())
                            .collect::<Vec<_>>()
                            .join("\n"),
                    );
                });
                row.col(|ui| {
                    ui.strong(format!("{:.3}", totals.steel_t));
                });
                row.col(|ui| {
                    ui.strong(format!("{:.1}", totals.rebar_joints));
                });
            }
        },
    );
}
