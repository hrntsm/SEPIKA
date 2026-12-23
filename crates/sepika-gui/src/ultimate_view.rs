//! RC部材の終局検定の結果表示。

use crate::app::{member_kind_label, App};
use crate::table_util::Col;
use sepika_app::design::UltimateDemandMode;
use sepika_app::units::to_display::{force_kn, moment_kn_m};

/// 余裕度セルの色（1.0 未満＝せん断先行で NG を赤系に）。
fn margin_color(margin: f64) -> egui::Color32 {
    crate::theme::band_color(sepika_app::check_view::RatioBand::for_margin(margin))
}

fn bond_margin_cell(margin: f64, partial: bool, enabled: bool) -> (String, egui::Color32) {
    use crate::theme::UI_MUTED;
    if !enabled {
        return ("無効".into(), UI_MUTED);
    }
    if margin.is_nan() {
        return ("未算定".into(), UI_MUTED);
    }
    let value = format_margin(margin);
    if partial {
        let color = if margin < 1.0 {
            margin_color(margin)
        } else {
            UI_MUTED
        };
        (format!("{value}（一部）"), color)
    } else {
        (value, margin_color(margin))
    }
}

fn format_margin(margin: f64) -> String {
    if margin.is_infinite() {
        return "∞".into();
    }
    let rounded = format!("{margin:.2}");
    if margin < 1.0 && rounded == "1.00" {
        "＜1.00".into()
    } else {
        rounded
    }
}

fn bond_length_cell(
    length_ok: Option<bool>,
    cutoff_absent: bool,
    enabled: bool,
) -> (&'static str, egui::Color32) {
    use crate::theme::{ERROR_RED, GOOD_GREEN, UI_MUTED};
    if !enabled {
        return ("無効", UI_MUTED);
    }
    match length_ok {
        Some(true) => ("OK", GOOD_GREEN),
        Some(false) => ("不足", ERROR_RED),
        None if cutoff_absent => ("対象なし", UI_MUTED),
        None => ("未算定", UI_MUTED),
    }
}

fn demand_source_note(app: &App) -> Result<String, String> {
    app.ultimate_demand_by_elem()?;
    if !app.session.state().ultimate_use_pushover {
        return Ok("静的重力参照: N/M/QL は保存長期組合せの応力。両端ヒンジ略算は全体の保有水平耐力判定を完了しません".into());
    }
    let direction = app.session.state().scoped.pushover_view_dir;
    let point = app
        .pushover_for(direction)
        .and_then(|run| run.capacity_evaluation.as_ref())
        .ok_or("確定総応答の採用方向・stepが未指定です")?;
    Ok(format!("確定総応答: {:?}方向・採用step={} のN/M/Q（同一runの初期重力を含む）。倍率1、総QへQLを追加しません", point.direction, point.step))
}

/// 終局検定表を描画する（設計タブ「終局検定」サブビュー）。
pub fn ultimate_table(ui: &mut egui::Ui, app: &mut App) {
    ui.strong("RC梁・柱の終局検定");
    ui.label(
        "終局せん断は適用条件を満たす普通コンクリートの無孔矩形断面が対象です。梁は荒川mean式、柱は修正荒川mean式で算定します。\
         確定総応答による軸終局照査は矩形柱・充実円形柱が対象です。大地震時の付着はRC規準16条の独立照査です。",
    );
    ui.add_space(4.0);
    let mut selection = app.session.state().model.ultimate_gravity_combination;
    egui::ComboBox::from_id_salt("ultimate_gravity_combination")
        .selected_text(
            selection
                .and_then(|i| app.session.state().model.combinations.get(i))
                .map(|c| c.name.as_str())
                .unwrap_or("長期架構用組合せを選択"),
        )
        .show_ui(ui, |ui| {
            ui.selectable_value(&mut selection, None, "未指定（未検定）");
            for (index, combo) in app.session.state().model.combinations.iter().enumerate() {
                ui.selectable_value(&mut selection, Some(index), &combo.name);
            }
        });
    if selection != app.session.state().model.ultimate_gravity_combination {
        app.apply_model_edit(Box::new(sepika_app::edit::SetUltimateGravityCombination {
            index: selection,
        }));
    }
    if let Ok(terms) = app.session.ultimate_gravity_sources() {
        let sources = terms
            .map(|(id, name, factor)| format!("{factor} × {name} (case {})", id.0))
            .collect::<Vec<_>>()
            .join(" + ");
        ui.label(format!("長期架構用: {sources}"));
    }
    let mut ultimate_include_bond = app.session.state().ultimate_include_bond;
    let mut ultimate_upper_factor = app.session.state().ultimate_upper_factor;
    let mut ultimate_biaxial_shear = app.session.state().ultimate_biaxial_shear;
    let mut ultimate_biaxial_bending = app.session.state().ultimate_biaxial_bending;
    let mut ultimate_use_pushover = app.session.state().ultimate_use_pushover;
    ui.horizontal(|ui| {
        ui.label("上限強度倍率:");
        if ui
            .add(
                egui::DragValue::new(&mut ultimate_upper_factor)
                    .speed(0.05)
                    .range(sepika_app::app::App::ULTIMATE_FACTOR_RANGE)
                    .clamp_existing_to_range(false)
                    .fixed_decimals(2),
            )
            .on_hover_text("Qmu = 上限強度倍率·2·Mu/内法 の倍率。")
            .changed()
        {
            app.session.set_ultimate_upper_factor(ultimate_upper_factor);
        }
    });
    ui.horizontal(|ui| {
        ui.checkbox(&mut ultimate_include_bond, "大地震時の付着を照査")
            .on_hover_text("付着長さや補強条件などを通常の解析結果からは決定できません。");
    });
    ui.horizontal(|ui| {
            ui.checkbox(&mut ultimate_biaxial_shear, "柱の弱軸単独せん断も検定")
                .on_hover_text(
                    "増分解析の確定総応答で、柱の弱軸単独のせん断余裕度も算定します。二軸同時作用は未算定です。",
                );
            ui.checkbox(&mut ultimate_biaxial_bending, "柱を2軸曲げで検定")
                .on_hover_text(
                    "RC 柱の曲げ余裕度を 2 軸曲げ 1/((Mmx/Mux)²+(Mmy/Muy)²)^(1/2) として検定します\
                 （採用応力）。需要曲げは応答（増分解析／静的）の値を用います。",
                );
        });
    ui.horizontal(|ui| {
        ui.checkbox(
            &mut ultimate_use_pushover,
            "設計用応力を増分解析応答から反映",
        )
        .on_hover_text(
            "総せん断力・需要曲げ・軸力を、明示した採用stepの\
             確定総応答から直接反映します。不足時は未検定です。",
        );
        app.session.set_ultimate_include_bond(ultimate_include_bond);

        app.session
            .set_ultimate_biaxial_shear(ultimate_biaxial_shear);
        app.session
            .set_ultimate_biaxial_bending(ultimate_biaxial_bending);
        app.session.set_ultimate_use_pushover(ultimate_use_pushover);
        if app.session.state().ultimate_use_pushover {
            let has_po = app.ultimate_demand_by_elem().is_ok();
            if has_po {
                ui.colored_label(crate::theme::GOOD_GREEN, "● 応答反映中");
            } else {
                ui.colored_label(crate::theme::UI_MUTED, "（確定総応答が不足・未検定）");
            }
        }
    });
    ui.separator();
    ui.label(
        demand_source_note(app).unwrap_or_else(|reason| format!("需要由来は未検定: {reason}")),
    );
    ui.label(sepika_app::design::MEMBER_TORSION_CHECK_SCOPE);
    ui.label(if app.session.state().ultimate_use_pushover {
        "終局せん断には、採用ステップの危険断面フェース間の確定内力が必要です。保存応答に記録がなければ増分解析を再実行して採用ステップを指定してください。"
    } else {
        "静的・両端ヒンジ略算では終局せん断は未算定です。算定には増分解析の確定総応答を指定してください。"
    });
    app.rc_beam_hinge_shear_ui(ui);
    let checks = if ui.button("終局検定を実行して診断に記録").clicked() {
        app.session.run_ultimate_review()
    } else {
        app.session.ultimate_review()
    };
    app.rc_bond_inputs(ui);
    match checks {
        Err(issue) => {
            ui.colored_label(
                crate::theme::UI_MUTED,
                format!("未検定（{}）", issue.message),
            );
            if issue.needs_analysis && ui.button("▶ 解析タブへ").clicked() {
                app.ui.view.active_tab = crate::app::Tab::Analysis;
            }
        }
        Ok(checks) => {
            let (unchecked, ng) = sepika_app::design::UltimateCheck::counts(&checks);
            ui.horizontal(|ui| {
                ui.label(format!("対象部材 {} 本", checks.len()));
                if ng > 0 {
                    ui.colored_label(crate::theme::ERROR_RED, format!("NG {} 本", ng));
                }
                if unchecked > 0 {
                    ui.colored_label(crate::theme::UI_MUTED, format!("未検定 {} 本", unchecked))
                        .on_hover_text(
                            "各部材の「未検定」にカーソルを合わせると理由を確認できます。",
                        );
                }
                if ng == 0 && unchecked == 0 {
                    ui.colored_label(
                        crate::theme::GOOD_GREEN,
                        "照査した項目に不適合なし（部材全体の判定ではありません）",
                    );
                }
            });
            ui.add_space(4.0);

            let include_bond = app.session.state().ultimate_include_bond;
            let dir = app.session.state().scoped.pushover_view_dir;
            let sign = app.session.state().analysis_cfg.push_sign;
            let bonds = app.rc_bond_adoptions(dir, sign);
            ui.label(format!(
                "付着による設計採用の制約は {dir:?}軸 {} の結果です。",
                sign.label()
            ));
            let mode = if app.session.state().ultimate_use_pushover {
                UltimateDemandMode::ConfirmedTotal
            } else {
                UltimateDemandMode::StaticHinge
            };
            let shear_symbol = "Qsu";
            let demand_symbol = mode.strong_shear_demand_symbol();
            let (table_id, demand_note) = match mode {
                UltimateDemandMode::StaticHinge => (
                    "ultimate_checks_static_hinge",
                    "静的・両端ヒンジ略算。QL は長期せん断力の最大絶対値です。RC柱の参考需要 Qmu は上限強度倍率·2·Mu/内法で求めます。終局せん断耐力と余裕度の算定には確定総応答が必要です。",
                ),
                UltimateDemandMode::ConfirmedTotal => (
                    "ultimate_checks_confirmed_total",
                    "増分・確定総応答。|Qtotal| は採用stepの総せん断力の絶対値（初期重力込み）。",
                ),
            };
            ui.label(demand_note);
            if mode == UltimateDemandMode::ConfirmedTotal {
                ui.label("せん断余裕度は軸別の Qsu/|Qtotal|。軸表示なしは強軸。");
            }
            if include_bond {
                ui.label("付着余裕度は Kfb/τD。「一部」は算定済みの範囲だけの値です。必要延長はカットオフ筋の別判定です。付着の欄にカーソルを合わせると詳細を確認できます。");
            }
            crate::table_util::standard_table(
                ui,
                table_id,
                &[
                    Col::id_named("部材"),
                    Col::label("種別"),
                    Col::wide_num("Mu[kN·m]（梁は参考）"),
                    Col::wide_num(&format!("{demand_symbol}[kN]")),
                    Col::wide_num(&format!("{shear_symbol}[kN]")),
                    Col::wide_num("せん断余裕度（軸別）"),
                    Col::wide_num("軸余裕度（圧縮 / 引張）"),
                    Col::num("τD[N/mm²]"),
                    Col::num("Kfb[N/mm²]"),
                    Col::wide_num("付着余裕度"),
                    Col::wide_num("必要延長"),
                    Col::label("照査項目の判定"),
                    Col::label("付着による制約"),
                ],
                checks.len(),
                |row| {
                    let i = row.index();
                    let c = &checks[i];
                    row.col(|ui| {
                        ui.label(format!("{}", c.elem.0)).on_hover_text(&c.detail);
                    });
                    row.col(|ui| {
                        ui.label(member_kind_label(c.kind));
                    });
                    let format_capacity = |value: f64| {
                        if value.is_nan() {
                            "-".into()
                        } else {
                            format!("{value:.1}")
                        }
                    };
                    row.col(|ui| {
                        let value = format_capacity(moment_kn_m(c.mu));
                        if c.kind == sepika_app::design::MemberKind::Girder {
                            let value = if c.mu.is_finite() {
                                format!("{value}（参考）")
                            } else {
                                value
                            };
                            ui.label(value).on_hover_text(&c.detail);
                        } else {
                            ui.label(value);
                        }
                    });
                    for (strong, weak) in [
                        (c.qmu, c.weak_shear_n.map(|(demand, _)| demand)),
                        (c.qsu, c.weak_shear_n.map(|(_, capacity)| capacity)),
                    ] {
                        row.col(|ui| {
                            let strong = format_capacity(force_kn(strong));
                            let value = if let Some(weak) = weak {
                                format!("強 {strong} / 弱 {}", format_capacity(force_kn(weak)))
                            } else {
                                strong
                            };
                            ui.label(value).on_hover_text(&c.detail);
                        });
                    }
                    row.col(|ui| {
                        if c.shear_margin.is_nan() {
                            if c.weak_shear_margin.is_none() {
                                ui.label("-");
                            }
                        } else {
                            let m = c.shear_margin;
                            let value = if c.weak_shear_margin.is_some() {
                                format!("強 {m:.2}")
                            } else {
                                format!("{m:.2}")
                            };
                            ui.colored_label(margin_color(m), value)
                                .on_hover_text(&c.detail);
                        }
                        if let Some(m) = c.weak_shear_margin {
                            ui.colored_label(margin_color(m), format!("弱 {m:.2}"))
                                .on_hover_text(&c.detail);
                        }
                    });
                    row.col(|ui| match &c.axial_check {
                        Some(Ok(axial)) => {
                            let [compression, tension] = axial.margins().map(format_margin);
                            let color = if axial.is_ok() {
                                crate::theme::GOOD_GREEN
                            } else {
                                crate::theme::ERROR_RED
                            };
                            ui.colored_label(color, format!("{compression} / {tension}"))
                                .on_hover_text(&c.detail);
                        }
                        Some(Err(reason)) => {
                            ui.colored_label(crate::theme::UI_MUTED, "未算定")
                                .on_hover_text(reason);
                        }
                        None => {
                            ui.label("–");
                        }
                    });
                    for value in [
                        c.bond_stress.map(|stress| stress.demand_mpa),
                        c.bond_stress.map(|stress| stress.capacity_mpa),
                    ] {
                        row.col(|ui| {
                            if include_bond {
                                let label = value
                                    .map_or_else(|| "未算定".into(), |value| format!("{value:.3}"));
                                ui.label(label).on_hover_text(&c.detail);
                            } else {
                                ui.label("無効");
                            }
                        });
                    }
                    row.col(|ui| {
                        let (label, color) = bond_margin_cell(
                            c.bond_margin,
                            c.bond_unchecked_reason.is_some(),
                            include_bond,
                        );
                        let response = ui.colored_label(color, label);
                        if include_bond {
                            response.on_hover_text(&c.detail);
                        }
                    });
                    row.col(|ui| {
                        let (label, color) = bond_length_cell(
                            c.bond_development_length_ok,
                            c.bond_cutoff_absent,
                            include_bond,
                        );
                        let response = ui.colored_label(color, label);
                        if include_bond {
                            response.on_hover_text(&c.detail);
                        }
                    });
                    row.col(|ui| {
                        if let Some(reason) = &c.unchecked_reason {
                            ui.colored_label(crate::theme::UI_MUTED, "未検定")
                                .on_hover_text(reason);
                        } else if c.ok {
                            ui.colored_label(crate::theme::GOOD_GREEN, "照査項目 OK")
                                .on_hover_text(&c.detail);
                        } else {
                            ui.colored_label(crate::theme::ERROR_RED, "NG")
                                .on_hover_text(&c.detail);
                        }
                    });
                    row.col(|ui| crate::app::confirmations::rc_bond::table_cell(&bonds, ui, c));
                },
            );

            ui.add_space(4.0);
            ui.colored_label(
                crate::theme::UI_MUTED,
                "Qsuは終局せん断耐力。τDは大地震時の付着応力度、Kfbはその許容値。\
                     余裕度が 1.0 未満（赤）の場合、採用した需要に対して NG。",
            );
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sepika_core::ids::LoadCaseId;
    use sepika_core::model::{LoadCase, LoadCaseKind, LoadCombination};
    use sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose;
    use sepika_solver::statics::analysis::SeismicDir;

    #[test]
    fn source_note_follows_nonfinal_confirmed_adoption_without_legacy_display_response() {
        let mut model = crate::sample::portal_frame();
        model.panel_zone = sepika_core::model::PanelZoneMode::None;
        model.load_cases.push(LoadCase {
            origin: Default::default(),
            id: LoadCaseId(2),
            name: "明示P0".into(),
            kind: LoadCaseKind::Live,
            nodal: vec![],
            member: vec![],
        });
        model.combinations = vec![LoadCombination {
            id: sepika_core::ids::LoadCombinationId(0),
            display_only: false,
            name: "保存架構用".into(),
            terms: vec![(LoadCaseId(0), 1.0), (LoadCaseId(2), 1.0)],
        }];
        model.ultimate_gravity_combination = Some(0);
        let mut app = App::default();
        app.load_model(model);
        app.session.core.analysis_cfg.threads = 1;
        app.generate_stories_action();
        app.run_seismic(SeismicDir::X);
        app.session.core.analysis_cfg.push_steps = 3;
        app.run_pushover();
        assert!(
            app.session.core.scoped.last_error.is_none(),
            "{:?}",
            app.session.core.scoped.last_error
        );
        app.session.core.ultimate_use_pushover = true;
        app.session.core.ultimate_upper_factor = 1.0;
        let bundle = app.session.core.scoped.results.as_mut().unwrap();
        let run = bundle.pushover_x.as_mut().unwrap();
        let history = run.confirmed_history.as_ref().unwrap();
        assert!(history.len() >= 3);
        let step = history[1].step;
        assert_ne!(step, history.last().unwrap().step);
        run.capacity_evaluation = Some(
            run.evaluation_point(
                EvaluationPurpose::HoldingCapacity,
                SeismicDir::X,
                step,
                "表示説明回帰の非最終採用点".into(),
            )
            .unwrap(),
        );
        let adopted = demand_source_note(&app).unwrap();
        assert!(adopted.contains("X方向"), "{adopted}");
        assert!(adopted.contains(&format!("step={step}")), "{adopted}");
        assert!(adopted.contains("確定総応答"), "{adopted}");
        assert!(!adopted.contains("終局応答"), "{adopted}");
        let bundle = app.session.core.scoped.results.as_mut().unwrap();
        let run = bundle.pushover_x.as_mut().unwrap();
        run.member_response.clear();
        assert_eq!(demand_source_note(&app).unwrap(), adopted);
        println!("ultimate source note: {adopted}");
    }
}
