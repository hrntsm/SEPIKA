use crate::app::App;

use sepika_core::units::to_display::{
    area_load_kn_per_m2, force_kn, moment_kn_m, moment_kn_m_per_m,
};
use sepika_design_jp::{
    RcColumnDuctilityAdvisory, RcColumnDuctilityApplicability, RcColumnDuctilityComparison,
};

pub(crate) fn rc_column_ductility_summary(advisory: &RcColumnDuctilityAdvisory) -> String {
    use RcColumnDuctilityApplicability::*;
    use RcColumnDuctilityComparison::*;

    let mut text = match advisory.applicability {
        Undetermined => "適用判別不能・設計者の確認が必要。標準値との参考比較。".to_owned(),
        Applicable => "対象。標準推奨値との比較。".to_owned(),
        NotApplicable => return "非対象（設計者の明示指定）。".into(),
        ExperimentalException => return "実験根拠による例外。個別上限と適否は別途確認。".into(),
    };
    if let Some((xi, stress, limit, exceeds)) = advisory.maximum_compression() {
        let comparison = if exceeds {
            "標準値超過"
        } else {
            "標準値以下"
        };
        text.push_str(&format!(
            " 確認できた検定位置の最大 {stress:.3} N/mm²（位置 {xi:.6}）／Fc/3 = {limit:.3} N/mm²。表示丸め前の比較は{comparison}。"
        ));
    } else if advisory.positions.iter().any(|(_, r)| *r == NoCompression) {
        text.push_str(" 確認できた軸力はゼロまたは引張。");
    }
    let unavailable = advisory
        .positions
        .iter()
        .filter(|(_, r)| *r == Unavailable)
        .count();
    if unavailable > 0 {
        text.push_str(&format!(" 比較できない位置 {unavailable} 箇所。"));
    }
    text
}

fn rc_column_ductility_section(
    ui: &mut egui::Ui,
    bundle: &crate::app::ResultsBundle,
) -> Option<sepika_core::ids::ElemId> {
    let advisories = &bundle.rc_column_ductility_advisories;
    if advisories.is_empty() {
        return None;
    }
    let exceeds = advisories
        .iter()
        .filter(|advisory| advisory.exceeds_standard())
        .count();
    let unavailable = advisories
        .iter()
        .filter(|row| {
            row.positions
                .iter()
                .any(|(_, result)| *result == RcColumnDuctilityComparison::Unavailable)
        })
        .count();
    let mut focus = None;
    ui.collapsing(
        format!(
            "RC柱の短期圧縮靱性推奨（{} 本、標準値の数値超過 {exceeds} 本、比較できない位置あり {unavailable} 本）",
            advisories.len(),
        ),
        |ui| {
            ui.label("適用は設計者が確認してください。比較には有効な短期荷重組合せが必要です。許容応力度の検定比・合否には含みません。");
            egui::ScrollArea::vertical()
                .id_salt("rc_column_ductility")
                .max_height(200.0)
                .show(ui, |ui| {
                    for advisory in advisories {
                        ui.horizontal(|ui| {
                            if ui.button(format!("#{}", advisory.elem.0)).clicked() {
                                focus = Some(advisory.elem);
                            }
                            ui.add(egui::Label::new(rc_column_ductility_summary(advisory)).wrap());
                        });
                    }
                });
        },
    );
    focus
}

fn story_metrics_section(ui: &mut egui::Ui, app: &mut App) {
    let mut cfg = app.session.core.analysis_cfg;
    use crate::table_util::Col;
    ui.add_space(12.0);
    ui.strong("層指標（二次設計: 層間変形角・剛性率・偏心率）");
    ui.horizontal(|ui| {
        use sepika_solver::statics::analysis::SeismicDir;
        ui.label("加力方向:").on_hover_text(
            "層指標と必要保有水平耐力の判定を評価する方向。\
             剛心の精算には対応する向きの EX／EY の解析結果を用いる",
        );
        ui.selectable_value(&mut cfg.seismic_dir, SeismicDir::X, "X");
        ui.selectable_value(&mut cfg.seismic_dir, SeismicDir::Y, "Y");
    });
    app.commit_analysis_settings(cfg);
    for reason in app.session.core.model.story_level_diagnostics() {
        ui.colored_label(
            crate::theme::ERROR_TEXT,
            format!("層間変形角 算定不能: {reason}"),
        );
    }
    if app.session.core.model.stories.is_empty() {
        ui.colored_label(
            crate::theme::UI_MUTED,
            "階が未定義です。右側の「① 準備計算」で「準備計算 実行」を選んでください。",
        );
    } else {
        let metrics = crate::summary::seismic_story_metrics(app);
        ui.label(format!(
            "層間変形角の対象ケース: 地震静的 {:?}",
            cfg.seismic_dir
        ));
        crate::table_util::standard_table(
            ui,
            "design_story_metrics",
            &[
                Col::label("階"),
                Col::num("FL間高さ[mm]"),
                Col::label("状態・理由"),
                Col::label("支配部材・端 / 上端位置[mm]"),
                Col::num("層間変位[mm]"),
                Col::num("層間変形角"),
                Col::label("1/200との比較"),
                Col::num("剛性率Rs(≥0.6)"),
                Col::num("偏心率Re(≤0.15)"),
                Col::num("偏心率Re（参考）"),
                Col::num("Fes"),
            ],
            metrics.len(),
            |row| {
                let m = &metrics[row.index()];
                row.col(|ui| {
                    crate::table_util::text_cell(ui, &m.name);
                });
                row.col(|ui| {
                    ui.label(format!("{:.3}", m.height));
                });
                let [state, id, pos, delta, angle, comparison] = crate::summary::drift_cells(m);
                row.col(|ui| {
                    ui.label(&state).on_hover_text(&state);
                });
                row.col(|ui| {
                    ui.label(format!("{id} {pos}"));
                });
                row.col(|ui| {
                    ui.label(delta);
                });
                row.col(|ui| {
                    ui.label(angle);
                });
                row.col(|ui| {
                    ui.label(comparison);
                });
                row.col(|ui| {
                    let txt = crate::summary::story_design_metric_text(m, &m.rs);
                    if !m.above_ground {
                        ui.label(txt);
                    } else if m.rs_ok == Some(true) {
                        ui.colored_label(crate::theme::GOOD_TEXT, txt);
                    } else {
                        ui.colored_label(
                            crate::theme::ERROR_TEXT,
                            format!("{} {}", txt, crate::summary::metric_verdict_text(m.rs_ok)),
                        )
                        .on_hover_text(&txt);
                    }
                });
                row.col(|ui| {
                    let txt = crate::summary::story_design_metric_text(m, &m.re);
                    if !m.above_ground {
                        ui.label(txt);
                    } else if m.re_ok == Some(true) {
                        ui.colored_label(crate::theme::GOOD_TEXT, txt);
                    } else {
                        ui.colored_label(
                            crate::theme::ERROR_TEXT,
                            format!("{} {}", txt, crate::summary::metric_verdict_text(m.re_ok)),
                        )
                        .on_hover_text(&txt);
                    }
                });
                row.col(|ui| {
                    let text = crate::summary::reference_eccentricity_text(m.re_reference);
                    if !text.is_empty() {
                        ui.label(text).on_hover_text("直交外力ゼロでの参考値");
                    }
                });
                row.col(|ui| {
                    let text = crate::summary::story_design_metric_text(m, &m.fes());
                    ui.label(&text).on_hover_text(text);
                });
            },
        );
        for metric in metrics.iter().filter(|metric| metric.above_ground) {
            if let Err(reason) = &metric.fes() {
                ui.colored_label(
                    crate::theme::ERROR_TEXT,
                    format!(
                        "{}の必要保有水平耐力・合否は算定不能: {reason}",
                        metric.name
                    ),
                );
            }
        }
    }
}

/// 柱の積載荷重低減（令85条2項）の参考表示。
/// `Model.load_cfg.live_load_reduction == true` のときのみ表示する。
/// 支持床数・低減率の集計は `sepika_job::preparation_result::column_live_load_factors` による。
/// **検定の長期軸力への実適用は残課題**（表示のみ。荷重計算条件のツールチップにも明記）。
fn live_load_reduction_section(ui: &mut egui::Ui, app: &App) {
    if !app
        .session
        .core
        .model
        .load_cfg
        .as_ref()
        .is_some_and(|c| c.live_load_reduction)
    {
        return;
    }
    egui::CollapsingHeader::new("柱の積載荷重低減（令85条2項・参考表示）")
        .id_salt("live_load_reduction_section")
        .default_open(true)
        .show(ui, |ui| {
            ui.colored_label(
                crate::theme::UI_MUTED,
                "支える床の数に応じた低減率の集計値です。断面検定の長期軸力への実適用は未対応（残課題）。",
            );
            let factors = sepika_job::preparation_result::column_live_load_factors(&app.session.core.model);
            if factors.is_empty() {
                ui.label("柱要素（鉛直材）がありません。準備計算で階が生成され所属階が設定されると床数を集計できます。");
                return;
            }
            for (elem, floors, factor) in factors {
                ui.label(format!(
                    "柱#{}: 支持床数 {} → 低減率 {:.2}",
                    elem.0, floors, factor
                ));
            }
        });
    ui.add_space(6.0);
}

fn combination_summary(ui: &mut egui::Ui, app: &mut App) {
    use crate::app::CheckStatus;
    let Some(bundle) = app
        .session
        .core
        .scoped
        .results
        .as_ref()
        .filter(|b| b.check_all_combinations)
    else {
        return;
    };
    let (all, maxima) = sepika_design_jp::design_batch::batch_summary(&bundle.design_rows);
    let mut select = None;
    let mut evidence = None;
    ui.strong(format!(
        "全組合せの断面検定　対象 {} 組合せ　{}",
        all.included,
        all.overall.verdict()
    ));
    if let Some(g) = all.overall.governing {
        ui.label(format!(
            "算定済み最大 {:.4}　{}　{}　{}",
            g.component.ratio,
            g.target.label(),
            g.component.kind.label(),
            bundle.check_name(g.index)
        ));
    }
    ui.collapsing("組合せ別の結果・検定詳細の選択", |ui| {
        for (i, row) in bundle.design_rows.iter().enumerate() {
            match &row.status {
                CheckStatus::DisplayOnly => {
                    ui.label(format!(
                        "{}　表示専用",
                        crate::app::combination_label(
                            &app.session.core.model,
                            &app.session.core.model.combinations[i]
                        )
                    ));
                }
                CheckStatus::Failed(reason) => {
                    ui.colored_label(
                        crate::theme::WARN_TEXT,
                        format!(
                            "{}　未検定　{reason}",
                            crate::app::combination_label(
                                &app.session.core.model,
                                &app.session.core.model.combinations[i]
                            )
                        ),
                    );
                }
                CheckStatus::Checked(_) => {
                    let max = maxima[i];
                    let ratio = max.governing.map_or_else(String::new, |g| {
                        format!("算定済み最大 {:.4}", g.component.ratio)
                    });
                    if ui
                        .selectable_label(
                            bundle.detail_index == Some(i),
                            format!(
                                "{}　{ratio}　{}",
                                crate::app::combination_label(
                                    &app.session.core.model,
                                    &app.session.core.model.combinations[i]
                                ),
                                max.verdict()
                            ),
                        )
                        .clicked()
                    {
                        select = Some(i);
                    }
                }
            }
        }
    });
    ui.collapsing(
        "部材・位置別の最大検定比と支配組合せ",
        |ui| {
            let labels = crate::app::CheckPositionLabels::new(&app.session.core.model);
            for (target, max) in &all.targets {
                let value = max
                    .governing
                    .map(|g| {
                        format!(
                            "{:.4}　{}　{}",
                            g.component.ratio,
                            g.component.kind.label(),
                            bundle.check_name(g.index)
                        )
                    })
                    .unwrap_or_default();
                let title = format!("{}　{value}　{}", target.label(), max.verdict());
                let crate::app::design_batch::CheckTarget::Member(id) = *target else {
                    if ui.link(title).clicked() {
                        select = max.governing.and_then(|g| g.index);
                    }
                    continue;
                };
                ui.collapsing(title, |ui| {
                    let mut comparisons =
                        sepika_design_jp::design_batch::compare_positions(&bundle.design_rows, id);
                    for (&bits, pos) in all.positions.get(&id).into_iter().flatten() {
                        let xi = f64::from_bits(bits);
                        ui.strong(format!("{}　{}", labels.detail(id, xi), pos.verdict()));
                        let Some(comparison) = comparisons.remove(&bits) else {
                            continue;
                        };
                        for (index, reason) in comparison.missing {
                            let label = reason.map_or_else(
                                || "未評価成分あり".to_string(),
                                |r| format!("未検定　{r}"),
                            );
                            let name = index
                                .and_then(|i| app.session.core.model.combinations.get(i))
                                .map(|combo| {
                                    crate::app::combination_label(&app.session.core.model, combo)
                                })
                                .unwrap_or_default();
                            ui.label(format!("{name}　{label}"));
                        }
                        for (kind, entry) in comparison.components {
                            let Some(g) = entry.maximum.governing else {
                                continue;
                            };
                            let (index, component, items) = (g.index, g.component, entry.items);
                            ui.horizontal(|ui| {
                                if ui
                                    .link(format!(
                                        "{}　{:.4}　{}",
                                        if entry.maximum.incomplete {
                                            format!("{}（算定済み最大・未検定あり）", kind.label())
                                        } else {
                                            kind.label().to_owned()
                                        },
                                        component.ratio,
                                        bundle.check_name(index)
                                    ))
                                    .on_hover_text(&component.detail)
                                    .clicked()
                                {
                                    select = index;
                                    evidence = Some((id, xi));
                                }
                                ui.push_id((bits, kind), |ui| {
                                    ui.collapsing("比較", |ui| {
                                        for (index, c) in items {
                                            if ui
                                                .link(format!(
                                                    "{}　{:.4}",
                                                    bundle.check_name(index),
                                                    c.ratio
                                                ))
                                                .on_hover_text(&c.detail)
                                                .clicked()
                                            {
                                                select = index;
                                                evidence = Some((id, xi));
                                            }
                                        }
                                    })
                                });
                            });
                        }
                    }
                });
            }
        },
    );
    ui.label(format!(
        "以下の検定詳細　{}",
        bundle.check_name(bundle.detail_index)
    ));
    if let Some(i) = select {
        app.update_session(|s| s.select_check_detail(i));
    }
    if let Some((elem, xi)) = evidence {
        app.open_member_check_evidence(elem, xi);
    }
}

pub fn design_table(ui: &mut egui::Ui, app: &mut App) {
    use crate::table_util::Col;

    live_load_reduction_section(ui, app);
    let state = app.require_design_input();
    let valid = state.is_ok();
    if valid {
        combination_summary(ui, app);
    }
    let current = app.session.core.scoped.results.as_ref().filter(|_| valid);
    if let Some(results) = current {
        wall_checks_ui(ui, &results.wall_checks);
    }

    ui.strong("部材検定（許容応力度）").on_hover_text(
        "主筋・せん断補強筋の割当は「モデル」の「断面」で、材料区分と強度は「材料」で修正し、再検定してください。",
    );
    if let Some(scope) = current.and_then(|results| {
        results
            .member_checks
            .iter()
            .flat_map(|member| &member.positions)
            .find_map(|position| position.seismic_scope.as_ref().map(|s| s.overview()))
    }) {
        ui.add(egui::Label::new(scope).wrap());
    }
    let mut rechecked = false;
    app.result_origin_ui(ui, crate::app::references::ResultInputKey::Design, state);
    ui.collapsing("保持された検定結果の位置・根拠（履歴を含む）", |ui| {
        let recorded_model = app.calculation_snapshot(&crate::app::references::ResultInputKey::Design).ok().map(|(_, model)| model);
        let positions = app.member_check_positions(None);
        if positions.is_empty() { ui.label("主架構検定: 未検定・結果なし。計算失敗・入力不備の理由はログで確認してください。"); }
        for (elem, position) in positions {
            let section = recorded_model.as_ref().and_then(|model| model.element(elem).and_then(|member| member.section).and_then(|id| model.section(id))).map_or("取得不能", |section| section.name.as_str());
            if ui.button(format!("部材 #{} / ξ={position:.3} / 計算時断面 {section} / 検定比・支配条件・既存詳細", elem.0)).clicked() {
                app.open_member_check_evidence(elem, position);
            }
        }
    });
    if ui
        .add_enabled(
            app.session.core.scoped.job.is_none(),
            egui::Button::new("検定を再実行"),
        )
        .clicked()
    {
        app.run_design_check();
        rechecked = true;
    }
    if ui
        .add_enabled(
            app.session.core.scoped.job.is_none()
                && !app.session.core.model.combinations.is_empty(),
            egui::Button::new("全組合せを再検定"),
        )
        .clicked()
    {
        app.update_session(|s| s.run_all_design_checks());
        rechecked = true;
    }
    ui.horizontal(|ui| {
        let mut cfg = app.session.core.analysis_cfg;
        let mut changed = false;
        changed |= ui
            .checkbox(&mut cfg.rc_damage_control, "RC短期せん断: 損傷制御")
            .on_hover_text(
                "ON: 損傷制御（長期＋水平、割増しなし）。OFF: 安全確保（地震時はQD方式を使用）",
            )
            .changed();
        ui.label("QD:");
        for (m, label) in [
            (sepika_design_jp::QdMethod::Min, "min(QD1,QD2)"),
            (sepika_design_jp::QdMethod::Qd1, "QD1"),
            (sepika_design_jp::QdMethod::Qd2, "QD2"),
        ] {
            if ui
                .selectable_label(cfg.qd_method == m, label)
                .on_hover_text(
                    "地震時短期の設計用せん断力の決定方法。RC梁・柱の損傷制御には適用しません。\
                     QD1は降伏曲げに基づき、QD2はQL+n・QEで算定します。",
                )
                .clicked()
            {
                cfg.qd_method = m;
                changed = true;
            }
        }
        if changed {
            app.commit_analysis_settings(cfg);
            app.run_design_check();
            rechecked = true;
        }
    });
    ui.horizontal(|ui| {
        use sepika_design_jp::SteelCompressionMethod;
        let mut cfg = app.session.core.analysis_cfg;
        ui.label("鋼材の許容圧縮応力度");
        egui::ComboBox::from_id_salt("steel_compression_method")
            .selected_text(cfg.steel_compression_method.label())
            .show_ui(ui, |ui| {
                for method in [
                    SteelCompressionMethod::Aij,
                    SteelCompressionMethod::Notice1024,
                ] {
                    ui.selectable_value(&mut cfg.steel_compression_method, method, method.label());
                }
            });
        if cfg.steel_compression_method != app.session.core.analysis_cfg.steel_compression_method {
            app.commit_analysis_settings(cfg);
            app.run_design_check();
            rechecked = true;
        }
    });
    let mut cfg = app.session.core.analysis_cfg;
    if ui
        .add_enabled(
            app.session.core.scoped.job.is_none(),
            egui::Checkbox::new(&mut cfg.steel_route_two, "S造ルート2の応力割増し"),
        )
        .on_hover_text("適用ルートを設計者が確認し、地震荷重組合せを選択してください")
        .changed()
    {
        app.commit_analysis_settings(cfg);
        app.run_design_check();
        rechecked = true;
    }
    ui.horizontal(|ui| {
        use sepika_design_jp::wall_check::WallSafetyRoute;
        let mut cfg = app.session.core.analysis_cfg;
        let mut changed = false;
        ui.label("RC壁の短期安全性");
        egui::ComboBox::from_id_salt("rc_wall_safety_route")
            .selected_text(
                cfg.rc_wall_safety
                    .route
                    .map_or("適用ルート未指定", WallSafetyRoute::label),
            )
            .show_ui(ui, |ui| {
                for route in [
                    None,
                    Some(WallSafetyRoute::Route1),
                    Some(WallSafetyRoute::Route2),
                    Some(WallSafetyRoute::Route3),
                ] {
                    if ui
                        .selectable_value(
                            &mut cfg.rc_wall_safety.route,
                            route,
                            route.map_or("未指定", WallSafetyRoute::label),
                        )
                        .changed()
                    {
                        cfg.rc_wall_safety.factor = None;
                        changed = true;
                    }
                }
            });
        if let Some(minimum) = cfg
            .rc_wall_safety
            .route
            .and_then(WallSafetyRoute::minimum_factor)
        {
            let mut factor = cfg.rc_wall_safety.factor.unwrap_or(minimum);
            ui.label("地震せん断力割増係数 n");
            if ui
                .add(
                    egui::DragValue::new(&mut factor)
                        .range(minimum..=f64::MAX)
                        .speed(0.05),
                )
                .changed()
            {
                cfg.rc_wall_safety.factor = Some(factor);
                changed = true;
            }
        }
        if changed {
            app.commit_analysis_settings(cfg);
            app.run_design_check();
            rechecked = true;
        }
    });
    let current = if rechecked {
        app.current_design_results()
    } else {
        app.session.core.scoped.results.as_ref().filter(|_| valid)
    };
    if current.is_none() || app.session.core.scoped.result_contract_notice.is_some() {
        ui.colored_label(
            crate::theme::WARN_TEXT,
            app.session
                .core
                .scoped
                .result_contract_notice
                .as_deref()
                .unwrap_or("⚠ 要再計算です。解析または検定を再実行してください。"),
        );
    }
    ui.label(sepika_design_jp::MEMBER_TORSION_CHECK_SCOPE);

    struct CheckRow<'a> {
        elem: sepika_core::ids::ElemId,
        pos: f64,
        ratio: Option<f64>,
        complete: bool,
        ok: Option<bool>,
        basis: String,
        /// 全検定式に共通の数値根拠（根拠セルのホバー表示用）。
        detail: String,
        components: Vec<&'a sepika_design_jp::CheckComponent>,
    }
    let checks: Vec<CheckRow> = current
        .map(|r| {
            r.member_checks
                .iter()
                .flat_map(|m| {
                    let slenderness_reason = m
                        .positions
                        .iter()
                        .find_map(|p| p.outcome.rc_column_slenderness_reason());
                    m.positions.iter().map(move |p| match &p.outcome {
                        sepika_design_jp::CheckOutcome::Checked(cr) => {
                            let evaluation = sepika_design_jp::evaluate_check(cr);
                            let complete = evaluation.complete && slenderness_reason.is_none();
                            let ratio = if complete {
                                evaluation.valid_max
                            } else {
                                evaluation.known_ng
                            };
                            CheckRow {
                                elem: m.elem,
                                pos: p.xi,
                                ratio,
                                complete,
                                ok: ratio.and_then(sepika_design_jp::ratio_verdict),
                                basis: if let Some(reason) = slenderness_reason {
                                    reason.into()
                                } else if complete {
                                    cr.basis.clone()
                                } else {
                                    crate::app::INVALID_CHECK_COMPONENTS.into()
                                },
                                detail: scoped_detail(p.seismic_scope.as_ref(), &cr.detail),
                                components: if ratio.is_some() || slenderness_reason.is_some() {
                                    cr.valid_components().collect()
                                } else {
                                    Vec::new()
                                },
                            }
                        }
                        sepika_design_jp::CheckOutcome::Skipped { reason } => CheckRow {
                            elem: m.elem,
                            pos: p.xi,
                            ratio: None,
                            complete: false,
                            ok: None,
                            basis: scoped_detail(p.seismic_scope.as_ref(), reason),
                            detail: String::new(),
                            components: Vec::new(),
                        },
                    })
                })
                .collect()
        })
        .unwrap_or_default();
    let model = &app.session.core.model;
    let section_of: Vec<Option<(sepika_core::ids::SectionId, String)>> = checks
        .iter()
        .map(|row| {
            model
                .element(row.elem)
                .and_then(|e| e.section)
                .and_then(|sid| model.section(sid).map(|s| (sid, s.name.clone())))
        })
        .collect();

    if checks.is_empty() {
        ui.colored_label(
            crate::theme::UI_MUTED,
            "検定結果がありません。現行応力がある場合は「検定を再実行」、応力が利用不可の場合は解析タブから静的解析を実行してください（部材に断面と材料の割当が必要です）。",
        );
    } else {
        if let Some(results) = current {
            let terms = results
                .design_load_terms(model, results.detail_index)
                .iter()
                .map(|&(id, factor)| {
                    let name = model
                        .load_case(id)
                        .map_or("参照欠落", |case| case.name.as_str());
                    format!("{factor:+} × {name} (ID {})", id.0)
                })
                .collect::<Vec<_>>();
            if !terms.is_empty() {
                ui.label(format!("検定荷重項  {}", terms.join("  ")));
            }
        }
        let ng_count = checks.iter().filter(|row| row.ok == Some(false)).count();
        let checked_count = checks.iter().filter(|row| row.complete).count();
        let skipped_count = checks.len() - checked_count;
        ui.label(format!(
            "検定済み {} 件、検定不能 {} 件、NG {} 件（部材IDクリックで 3D ビューにハイライト）",
            checked_count, skipped_count, ng_count
        ));
    }

    let advisory_focus = current.and_then(|r| rc_column_ductility_section(ui, r));

    let labels = crate::app::CheckPositionLabels::new(model);
    let n = checks.len();
    let mut focus = advisory_focus;
    let mut evidence = None;
    crate::table_util::standard_table(
        ui,
        "design_member_checks",
        &[
            Col::id_named("部材"),
            Col::name("検定位置"),
            Col::wide_num("検定比・表示状態"),
            Col::label("判定"),
            Col::text("根拠"),
            Col::text("内訳"),
            Col::name("断面"),
        ],
        n,
        |row| {
            let i = row.index();
            let r = &checks[i];
            let is_focus = app.ui.scoped.selection.active_member() == Some(r.elem);
            row.col(|ui| {
                if crate::table_util::id_cell(
                    ui,
                    is_focus,
                    r.elem.0,
                    "クリックで部材を選択（結果タブの3Dビューで確認できます）",
                ) {
                    focus = Some(r.elem);
                }
            });
            row.col(|ui| {
                ui.label(labels.detail(r.elem, r.pos));
            });
            row.col(|ui| match r.ratio {
                Some(ratio) => {
                    if ui
                        .button(
                            egui::RichText::new(format!("{ratio:.4}"))
                                .color(crate::theme::status_color(ratio)),
                        )
                        .on_hover_text("検定位置・支配条件・既存詳細・計算時入力を開く")
                        .clicked()
                    {
                        evidence = Some((r.elem, r.pos));
                    }
                }
                None => {
                    ui.label("-");
                }
            });
            row.col(|ui| match r.ok {
                Some(true) => {
                    ui.label("OK");
                }
                Some(false) => {
                    ui.colored_label(crate::theme::ERROR_TEXT, "NG");
                }
                None => {
                    ui.colored_label(crate::theme::UI_MUTED, "検定不能");
                }
            });
            row.col(|ui| {
                if let Some(note) = r.components.iter().find_map(|c| c.steel_column_assumed_c()) {
                    ui.label(note)
                        .on_hover_text(format!("{}\n{}", r.basis, r.detail));
                } else if r.detail.is_empty() {
                    crate::table_util::text_cell(ui, &r.basis);
                } else {
                    ui.label(&r.basis).on_hover_text(&r.detail);
                }
            });
            row.col(|ui| {
                if r.components.is_empty() {
                    ui.label("-");
                } else {
                    ui.horizontal(|ui| {
                        for (idx, c) in r.components.iter().enumerate() {
                            if idx > 0 {
                                ui.label("／");
                            }
                            let (color, state) = crate::theme::ratio_status(c.ratio);
                            ui.colored_label(
                                color,
                                format!("{} {:.2} {state}", c.kind.label(), c.ratio),
                            )
                            .on_hover_text(&c.detail);
                            if let Some(warning) = c.rc_beam_qd1_slab_warning() {
                                ui.colored_label(crate::theme::WARN_TEXT, "床板筋未確認")
                                    .on_hover_text(warning);
                            }
                        }
                    });
                }
            });
            row.col(|ui| match &section_of[i] {
                Some((_sid, name)) => {
                    if ui
                        .button(name)
                        .on_hover_text("計算時の断面と材料を確認し、現在入力の編集先を選びます")
                        .clicked()
                    {
                        evidence = Some((r.elem, r.pos));
                    }
                }
                None => {
                    ui.label("取得不能");
                }
            });
        },
    );
    struct JointCheckRow {
        node: sepika_core::ids::NodeId,
        label: String,
        ratio: Option<f64>,
        complete: bool,
        reference: bool,
        recommendation: bool,
        ok: Option<bool>,
        basis: String,
        /// 根拠セルのホバー表示用。共通の根拠と検定成分すべての詳細。
        detail: String,
    }
    let joint_checks: Vec<JointCheckRow> = current
        .map(|r| {
            r.joint_checks
                .iter()
                .map(|j| match &j.outcome {
                    sepika_design_jp::CheckOutcome::Checked(cr) => {
                        let complete = sepika_design_jp::evaluate_check(cr).complete;
                        let reference = complete && j.is_reference();
                        let ratio = sepika_design_jp::checked_ratio(cr);
                        let mut detail = scoped_detail(j.seismic_scope.as_ref(), &cr.detail);
                        for component in &cr.components {
                            if component.detail.is_empty() {
                                continue;
                            }
                            if !detail.is_empty() {
                                detail.push('\n');
                            }
                            detail.push_str(&component.detail);
                        }
                        JointCheckRow {
                            node: j.node,
                            label: j.label.clone(),
                            ratio,
                            complete,
                            reference,
                            recommendation: false,
                            ok: ratio
                                .filter(|_| !reference)
                                .and_then(sepika_design_jp::ratio_verdict),
                            basis: if complete {
                                cr.basis.clone()
                            } else {
                                crate::app::INVALID_CHECK_COMPONENTS.into()
                            },
                            detail,
                        }
                    }
                    sepika_design_jp::CheckOutcome::Skipped { reason } => JointCheckRow {
                        node: j.node,
                        label: j.label.clone(),
                        ratio: None,
                        complete: false,
                        reference: false,
                        recommendation: j.is_hoop_recommendation(),
                        ok: None,
                        basis: scoped_detail(j.seismic_scope.as_ref(), reason),
                        detail: String::new(),
                    },
                })
                .collect()
        })
        .unwrap_or_default();
    if let Some(results) = current {
        floor_design_section(ui, app, results);
    }
    if let Some((elem, position)) = evidence {
        app.open_member_check_evidence(elem, position);
    }
    if let Some(id) = focus {
        app.select_member(id);
    }

    if !joint_checks.is_empty() {
        ui.add_space(12.0);
        ui.strong("接合部・耐震壁の検定").on_hover_text(
            "RC接合部のDs算定時の保証設計は「保有水平耐力（ルート3）」で確認してください。",
        );
        let ng = joint_checks.iter().filter(|j| j.ok == Some(false)).count();
        let checked = joint_checks
            .iter()
            .filter(|j| j.complete && !j.reference && !j.recommendation)
            .count();
        let references = joint_checks.iter().filter(|j| j.reference).count();
        let recommendations = joint_checks.iter().filter(|j| j.recommendation).count();
        let unchecked = joint_checks.len() - checked - references - recommendations;
        ui.label(format!(
            "検定済み {checked} 面・項目、検定不能 {unchecked} 面・項目、NG {ng} 件"
        ));
        if references != 0 {
            ui.label(format!("参考 {references} 面・項目"));
        }
        if recommendations != 0 {
            ui.label(format!("算定値 {recommendations} 面・項目"));
        }
        crate::table_util::standard_table(
            ui,
            "joint_checks",
            &[
                Col::id_named("節点"),
                Col::name("種別"),
                Col::wide_num("検定比・表示状態"),
                Col::label("判定"),
                Col::text("根拠"),
            ],
            joint_checks.len(),
            |row| {
                let j = &joint_checks[row.index()];
                row.col(|ui| {
                    crate::table_util::id_label(ui, j.node.0);
                });
                row.col(|ui| {
                    crate::table_util::text_cell(ui, &j.label);
                });
                row.col(|ui| match j.ratio {
                    Some(ratio) if j.reference => {
                        ui.label(format!("{ratio:.4}"));
                    }
                    Some(ratio) => {
                        let (color, state) = crate::theme::ratio_status(ratio);
                        ui.colored_label(color, format!("{ratio:.4} {state}"));
                    }
                    None => {
                        ui.label("-");
                    }
                });
                row.col(|ui| {
                    match (j.recommendation, j.reference, j.ok) {
                        (true, _, _) => ui.colored_label(crate::theme::UI_MUTED, "算定値"),
                        (_, true, _) => ui.colored_label(crate::theme::UI_MUTED, "参考"),
                        (_, _, Some(true)) => ui.label("OK"),
                        (_, _, Some(false)) => ui.colored_label(crate::theme::ERROR_TEXT, "NG"),
                        (_, _, None) => ui.colored_label(crate::theme::UI_MUTED, "検定不能"),
                    };
                });
                row.col(|ui| {
                    if j.detail.is_empty() {
                        crate::table_util::text_cell(ui, &j.basis);
                    } else {
                        ui.label(&j.basis).on_hover_text(&j.detail);
                    }
                });
            },
        );
    }

    if !app.session.core.model.damper_attrs.is_empty() {
        ui.add_space(12.0);
        ui.strong("制振ダンパーの非線形特性");
        for a in &app.session.core.model.damper_attrs {
            let p = a.props;
            match p.kind {
                sepika_core::model::DamperKind::Maxwell => {
                    let tau = if p.kd > 0.0 { p.c0 / p.kd } else { 0.0 };
                    ui.label(format!(
                        "部材{}: マクスウェル Kd={:.0} C0={:.0} α={:.2} ／ 緩和時間 τ={:.3}s（時刻歴で作用）",
                        a.elem.0, p.kd, p.c0, p.alpha, tau
                    ));
                }
                sepika_core::model::DamperKind::HystereticBilinear => {
                    let dy = if p.kd > 0.0 { p.qy / p.kd } else { 0.0 };
                    ui.label(format!(
                        "部材{}: 履歴型ﾊﾞｲﾘﾆｱ k1={:.0} Qy={:.0} k2/k1={:.3} ／ 降伏変位 δy={:.2}mm（静的・動的で作用）",
                        a.elem.0, p.kd, p.qy, p.k2_ratio, dy
                    ));
                }
            }
        }
    }

    ui.add_space(12.0);
    egui::CollapsingHeader::new("非線形解析の材端履歴則(増分)")
        .default_open(false)
        .show(ui, |ui| incremental_end_hysteresis_section(ui, app));

    story_metrics_section(ui, app);

    ui.add_space(12.0);
    ui.strong("保有水平耐力（ルート3）");
    ui.horizontal(|ui| {
        use sepika_design_jp::secondary::holding_capacity::FrameType;
        ui.label("架構種別:");
        ui.selectable_value(
            &mut app.session.core.design_frame,
            FrameType::RcFrame,
            "RCラーメン",
        );
        ui.selectable_value(
            &mut app.session.core.design_frame,
            FrameType::RcWall,
            "RC壁式",
        );
        ui.selectable_value(
            &mut app.session.core.design_frame,
            FrameType::SteelFrame,
            "Sラーメン",
        );
        ui.selectable_value(
            &mut app.session.core.design_frame,
            FrameType::SteelBrace,
            "Sブレース",
        );
    });
    holding_rank_mode_input(ui, app);
    ui.horizontal(|ui| {
        use sepika_design_jp::secondary::holding_capacity::MemberRank;
        ui.label(if app.session.core.design_rank_auto {
            "部材ランク（手動判定時）:"
        } else {
            "部材ランク:"
        });
        for rank in [
            MemberRank::FA,
            MemberRank::FB,
            MemberRank::FC,
            MemberRank::FD,
        ] {
            ui.selectable_value(
                &mut app.session.core.design_rank,
                rank,
                crate::app::member_rank_label(rank),
            );
        }
    });
    ui.horizontal(|ui| {
        ui.checkbox(&mut app.session.core.wall_structure, "壁式構造")
            .on_hover_text(
                "耐力壁の種別（WA〜WD）判定に壁式構造の列を用います。告示「耐力壁の種別」表は\
                 壁式構造で限界値が厳しく（τu/Fc: WA 0.1・WB 0.125・WC 0.15）、\
                 壁式構造以外（WA 0.20・WB 0.25）とは別の列になります。",
            );
    });

    holding_evaluation_inputs(ui, app);
    let review = app.session.holding_review();
    if let Some(run) = app.current_rc_wall_report_run() {
        let rows = match app.earlier_other_collapse_for_run(run) {
            Ok(earlier) => {
                crate::summary::rc_wall_shear_failure_rows(&app.session.core.model, run, earlier)
            }
            Err(reason) => vec![("別途照査した崩壊の照合は保留".into(), reason)],
        };
        if !rows.is_empty() {
            ui.collapsing(
                "RC梁・柱・耐力壁のせん断破壊時の層応答",
                |ui| {
                    for (label, value) in rows {
                        ui.label(format!("{label}　{value}"));
                    }
                },
            );
        }
    }
    for line in &review.collapse_details {
        ui.label(line);
    }
    match review.calculation {
        Err(msg) => {
            ui.colored_label(crate::theme::UI_MUTED, &msg);
            if review.needs_analysis && ui.button("▶ 解析タブへ").clicked() {
                app.ui.view.active_tab = crate::app::Tab::Analysis;
            }
        }
        Ok((result, story_ranks)) => {
            if let Some(source) = &review.source {
                let direction = format!("{:?}", source.direction);
                ui.label(format!(
                    "採用方向: {}、Ds部材応答の採用ステップ: {}、保有耐力比較・変形の採用ステップ: {}",
                    direction,
                    source.ds_point.step,
                    source.capacity_point.step
                ));
            }

            if let Some(source) = &review.source {
                ui.collapsing("目的別採用点・力収支", |ui| {
                    for (label, point, conditions, forces) in [("Ds判定", &source.ds_point, &source.ds_conditions, &source.ds_forces), ("保有耐力比較", &source.capacity_point, &source.capacity_conditions, &source.capacity_forces)] {
                        ui.label(format!("{label}: run {} step {} {:?} / {}", point.run_id, point.step, point.direction, point.selection_reason));
                        ui.label(format!("入力世代 {} / {}", crate::summary::input_generation_hash(&point.input_generation), crate::summary::pushover_conditions_text(conditions)));
                        for f in forces { ui.label(format!("層{} Qu={} 壁={} 筋かい={} 柱梁={} 外力={} 基準={} 上側支持抵抗={} 残差={} 許容差={} [N] βu={}", f.layer+1, f.qu_n, f.wall_n, f.brace_n, f.frame_n, f.external_n, f.reference_n, f.support_n, f.residual_n, f.tolerance_n, f.beta_u)); }
                    }
                    ui.label(format!("Ds終了理由: {:?} / 比較終了理由: {:?}", source.termination, source.capacity_termination));
                    ui.hyperlink_to("βu定義の背景資料（住指発96・歴史通知）", "https://www.mlit.go.jp/notice/noticedata/sgml/099/81000085/81000085.html");
                });
            }
            crate::table_util::standard_table(
                ui,
                "design_holding_capacity",
                &[
                    Col::label("階"),
                    Col::num("Qu[kN]"),
                    Col::num("Qud[kN]"),
                    Col::num("Ds"),
                    Col::num("Fes"),
                    Col::num("Qun[kN]"),
                    Col::label("判定"),
                    Col::label("採用ランク"),
                ],
                result.stories.len(),
                |row| {
                    let i = row.index();
                    let s = &result.stories[i];
                    let name = app
                        .session
                        .core
                        .model
                        .layers()
                        .into_iter()
                        .find(|layer| layer.top == s.story)
                        .map(|l| l.name.clone())
                        .unwrap_or_else(|| format!("{}", s.story.0));
                    row.col(|ui| {
                        crate::table_util::text_cell(ui, &name);
                    });
                    row.col(|ui| {
                        let step = review
                            .source
                            .as_ref()
                            .and_then(|source| source.qu_steps.get(i).copied().flatten());
                        ui.label(format!("{:.1}", force_kn(s.qu)))
                            .on_hover_text(step.map_or_else(
                                || "採用ステップなし".into(),
                                |step| format!("Qu の採用ステップ: {step}"),
                            ));
                    });
                    row.col(|ui| {
                        ui.label(format!("{:.1}", force_kn(s.qud)));
                    });
                    row.col(|ui| {
                        ui.label(format!("{:.2}", s.ds));
                    });
                    row.col(|ui| {
                        ui.label(format!("{:.2}", s.fes));
                    });
                    row.col(|ui| {
                        ui.label(format!("{:.1}", force_kn(s.qun)));
                    });
                    row.col(|ui| {
                        if s.ok {
                            ui.colored_label(crate::theme::GOOD_TEXT, "OK");
                        } else {
                            ui.colored_label(crate::theme::ERROR_TEXT, "NG");
                        }
                    });
                    row.col(|ui| {
                        ui.label(
                            story_ranks
                                .get(i)
                                .copied()
                                .map(crate::app::member_rank_label)
                                .unwrap_or("-"),
                        );
                    });
                },
            );
            if let Some(source) = &review.source {
                use sepika_solver::nonlinear::pushover::MechanismType;
                let (mech, warn) = match &source.ds_mechanism {
                    MechanismType::Overall => ("全体崩壊形".to_string(), false),
                    MechanismType::StoryCollapse { layer } => {
                        let name = app
                            .session
                            .core
                            .model
                            .layers()
                            .get(*layer)
                            .map(|l| l.name.clone())
                            .unwrap_or_else(|| format!("{}", layer + 1));
                        (format!("層崩壊形 ({name})"), false)
                    }
                    MechanismType::Partial => (
                        "部分崩壊形（分類条件未達・機構成立未確認）".to_string(),
                        true,
                    ),
                };
                ui.colored_label(
                    if warn {
                        crate::theme::SECONDARY_AMBER
                    } else {
                        crate::theme::UI_MUTED
                    },
                    format!(
                        "解析上の崩壊機構: {}（適用条件は別途確認{}）",
                        mech,
                        if warn {
                            "。機構分類だけでは Ds・Qun の適用条件を確認できません"
                        } else {
                            ""
                        }
                    ),
                );
            }
            if !review.wall_details.is_empty() {
                ui.label("RC耐力壁: τu/Fc = |Q_Ds| / (t × l_cc × Fc)、s = min(内法長さ, 内法高さ)。側柱は Ac ≥ st/2、最小径 ≥ √(st/3) かつ ≥ 2t を両側で満たすと適格です。");
                ui.hyperlink_to(
                    "採用根拠: 2015年版の公開引用（報告書 本文44頁）",
                    "https://www.kenchiku-bosai.or.jp/files/2025/04/r5houkoku20250417.pdf#page=46",
                );
            }
            for detail in &review.wall_details {
                ui.label(detail);
            }
            if let Some(source) = review
                .source
                .as_ref()
                .filter(|src| src.ds_forces.iter().any(|f| f.beta_u > 0.0))
            {
                let list = source
                    .ds_forces
                    .iter()
                    .map(|f| format!("{:.2}", f.beta_u))
                    .collect::<Vec<_>>()
                    .join(", ");
                ui.colored_label(
                    crate::theme::UI_MUTED,
                    format!(
                        "βu（耐力壁・筋かいの水平耐力比、地上の下階→上階）: {}",
                        list
                    ),
                );
            }
            let note = if app.session.core.design_rank_auto {
                "Qu は保有耐力比較用に選んだ同じ確定点の層切断面力。\
                 Ds の候補は部材種別の数値条件から算定。RC柱は採用点の部材内力と、別途照査を含む破壊防止の確認を用います。"
            } else {
                "Qu は保有耐力比較用の確定点の層切断面力。Ds の候補は明示ランク\
                 （部材ランク自動判定OFF）。"
            };
            ui.colored_label(crate::theme::UI_MUTED, note);
        }
    }

    if !review.column_details.is_empty() {
        ui.collapsing("RC柱の部材種別・保証設計", |ui| {
            for detail in &review.column_details {
                ui.label(detail);
            }
        });
    }

    app.holding_rc_joint_ds_ui(ui);
}

fn incremental_end_hysteresis_section(ui: &mut egui::Ui, app: &App) {
    use sepika_core::model::{AnalysisKind, STEEL_NM_END_SPRING_LABEL};
    use sepika_element::factory::{resolve_member_hysteresis, FrameAnalysisMethod};
    use std::collections::BTreeMap;

    ui.label("増分解析で採用する材端集中ばねを集計します。");
    let prepared = match app.prepared_frame_analysis() {
        Ok(prepared) => prepared,
        Err(reason) => {
            ui.label(reason);
            return;
        }
    };
    let kind = AnalysisKind::Incremental;
    let model = &app.session.core.model;
    let mut counts: BTreeMap<&'static str, u32> = BTreeMap::new();
    let mut overrides = Vec::new();
    for e in &model.elements {
        if !matches!(
            prepared.decision(e.id, Some(kind)),
            Some(Ok(decision)) if decision.method == FrameAnalysisMethod::ConcentratedSpring
        ) {
            continue;
        }
        if model.uses_steel_nm_end_springs(e) {
            *counts.entry(STEEL_NM_END_SPRING_LABEL).or_default() += 1;
            continue;
        }
        let eff = resolve_member_hysteresis(e, model, kind);
        *counts.entry(eff.label()).or_default() += 1;
        if let Some(r) = model.member_hysteresis(e.id) {
            let mut line = format!("部材{}: {}", e.id.0, r.label());
            if let Some(r_th) = model.member_hysteresis_th_raw(e.id) {
                line.push_str(&format!("(時刻歴: {})", r_th.label()));
            }
            overrides.push(line);
        }
    }
    if counts.is_empty() {
        ui.label("増分解析で材端集中ばねの採用を確認できた部材はありません。");
    }
    for (label, cnt) in counts {
        ui.label(format!("{label}: {cnt} 部材"));
    }
    if !overrides.is_empty() {
        ui.label(format!("個別指定: {}", overrides.join(", ")));
    }
}

/// 床の中での小梁・スラブ設計の表示（`ResultsBundle.beam_checks`/`slab_checks`）。
/// 小梁は曲げ・ウェブせん断・たわみ・端部せん断伝達を検定し、スラブは一方向版として設計曲げ
/// モーメント・必要鉄筋量を表示する（いずれも全体 FEM から独立）。
fn floor_design_section(ui: &mut egui::Ui, app: &App, r: &crate::app::ResultsBundle) {
    use crate::table_util::Col;
    if r.beam_checks.is_empty() && r.slab_checks.is_empty() {
        return;
    }

    ui.add_space(12.0);
    ui.strong("小梁・床の長期略算／鋼製間柱の独立検定");
    ui.colored_label(
        crate::theme::UI_MUTED,
        "小梁の曲げ・ウェブせん断と間柱の断面力は、両端と中央で検定します。小梁はたわみと高力ボルト端部せん断伝達も検定します\
         （反力は大梁へ CMQ として伝達）。スラブは一方向版として設計曲げと必要鉄筋量を算定します。\
         鋼小梁の E・長期 ft は断面材料に基づき、材料・板厚・強度不足時は停止します。鉄筋は SD295（長期 ft=195）です。",
    );

    ui.label(
        "小梁・床は選択中の雪・風・地震・任意組合せについて未検定です。間柱は明示した検定用組合せの結果です。",
    );

    if !r.beam_checks.is_empty() {
        ui.label("小梁（単純梁・片持ち梁）:");
        crate::table_util::standard_table(
            ui,
            "beam_design_table",
            &[
                Col::id_named("スラブ"),
                Col::id_named("二次部材"),
                Col::num("スパン[mm]"),
                Col::num("M[kN·m]"),
                Col::num("Q[kN]"),
                Col::wide_num("δ[mm]"),
                Col::wide_num("検定比・表示状態"),
                Col::label("判定"),
            ],
            r.beam_checks.len(),
            |row| {
                let (sid, ji, jr) = &r.beam_checks[row.index()];
                let forces_unavailable = jr
                    .post
                    .as_ref()
                    .is_some_and(|post| post.combinations.iter().all(|c| c.positions.is_empty()));
                row.col(|ui| {
                    ui.label(match sid {
                        Some(id) => format!("#{}", id.0),
                        None => "—".into(),
                    });
                });
                row.col(|ui| {
                    let label = match ji {
                        sepika_design_jp::floor::BeamCheckTarget::SecondaryBeam { member } => {
                            secondary_label(app.session.core.model.beams(), *member)
                        }
                        sepika_design_jp::floor::BeamCheckTarget::SecondaryPost { member } => {
                            format!(
                                "（間柱）{}",
                                secondary_label(app.session.core.model.posts(), *member)
                            )
                        }
                    };
                    ui.label(label);
                });
                row.col(|ui| {
                    ui.label(format!("{:.0}", jr.span));
                });
                row.col(|ui| {
                    if forces_unavailable {
                        ui.label("未算定");
                    } else {
                        ui.label(format!("{:.2}", moment_kn_m(jr.m_max)));
                    }
                });
                row.col(|ui| {
                    if forces_unavailable {
                        ui.label("未算定");
                    } else {
                        ui.label(format!("{:.2}", force_kn(jr.q_max)));
                    }
                });
                row.col(|ui| {
                    if let Some(post) = &jr.post {
                        if post.combinations.iter().all(|c| {
                            c.displacement
                                .as_ref()
                                .and_then(|d| d.resultant_mm)
                                .is_none()
                        }) {
                            ui.label("未算定");
                            return;
                        }
                        let ratio = jr.deflection_span_ratio;
                        let inverse = ratio.recip();
                        let relative = if inverse.is_finite() {
                            format!("1/{inverse:.0}")
                        } else if jr.deflection == 0.0 {
                            "0".into()
                        } else if ratio > 0.0 {
                            format!("{ratio:.3e}")
                        } else {
                            "未算定".into()
                        };
                        ui.label(format!("{:.2} (δ/L={relative})", jr.deflection));
                        return;
                    }
                    ui.label(format!("{:.2} (δ/L=1/{:.0})", jr.deflection, {
                        if jr.deflection_span_ratio > 0.0 {
                            1.0 / jr.deflection_span_ratio
                        } else {
                            f64::INFINITY
                        }
                    }));
                });
                row.col(|ui| {
                    if jr.unchecked {
                        ui.label("— 未検定");
                    } else {
                        let (color, state) = crate::theme::ratio_status(jr.ratio);
                        ui.colored_label(color, format!("{:.2} {state}", jr.ratio));
                    }
                });
                row.col(|ui| {
                    if jr.unchecked {
                        ui.label("未");
                    } else if jr.ok {
                        ui.colored_label(crate::theme::GOOD_TEXT, "OK");
                    } else {
                        ui.colored_label(crate::theme::ERROR_TEXT, "NG");
                    }
                });
            },
        );
    }

    for (_, target, row) in &r.beam_checks {
        let sepika_design_jp::floor::BeamCheckTarget::SecondaryBeam { member } = target else {
            continue;
        };
        let name = secondary_label(app.session.core.model.beams(), *member);
        let Some(bolts) = &row.bolts else {
            ui.label(format!(
                "{name} 接合部せん断: 未検定（部材力・適用対象を確認できません）"
            ));
            continue;
        };
        ui.strong(format!(
            "{name} / 断面符号 {} / 曲げ比 {:.4}・たわみ比 {:.4}",
            bolts.symbol, row.bending_ratio, row.deflection_ratio
        ));
        if let Some((shear, verdict)) = row.web_shear_check() {
            let state = match verdict {
                Some(true) => "OK",
                Some(false) => "NG",
                None => "参考",
            };
            ui.label(format!("小梁本体のウェブせん断 {state}　{}", shear.detail));
        }
        if let Some(reason) = &row.web_shear_issue {
            ui.label(format!("ウェブせん断は未検定（{reason}）"));
        }
        if let Some(i) = &bolts.input {
            ui.label(format!(
                "{} M{}・{}面摩擦・各支持端{}本 / 摩擦面条件{}・引張なし/偏心付加力不要{}",
                i.bolt.label(),
                i.diameter_mm,
                i.friction_surfaces,
                i.count,
                if i.surface_treatment_confirmed {
                    "確認済み"
                } else {
                    "未確認"
                },
                if i.concentric_shear_only_confirmed {
                    "確認済み"
                } else {
                    "未確認"
                }
            ));
        }
        for end in 0..2 {
            if !bolts.supported[end] {
                ui.label(format!(
                    "{}端: 自由端（接合なし）",
                    if end == 0 { "始" } else { "終" }
                ));
                continue;
            }
            let force = |v: Option<f64>| {
                v.map(|v| format!("{:.3}", v / 1000.0))
                    .unwrap_or_else(|| "—".into())
            };
            let ratio = bolts.ratios[end]
                .map(|v| {
                    format!(
                        "{v:.4} {}",
                        match bolts.end_verdict(end) {
                            Some(true) => "せん断伝達OK",
                            Some(false) => "せん断伝達NG",
                            None => "参考・未検定",
                        }
                    )
                })
                .unwrap_or_else(|| "未検定".into());
            ui.label(format!(
                "{}端 Q={:.3} kN / qa={} kN/本 / Qa={} kN / RQ={ratio}",
                if end == 0 { "始" } else { "終" },
                bolts.q_n[end] / 1000.0,
                force(bolts.qa_per_bolt_n),
                force(bolts.qa_n)
            ));
        }
        for reason in &bolts.reasons {
            ui.label(format!("接合部せん断 未検定: {reason}"));
        }
        ui.label("3項目の総合判定は接合部全体の安全性を示しません。");
    }

    for (_, target, row) in &r.beam_checks {
        let Some(post) = &row.post else {
            continue;
        };
        let sepika_design_jp::floor::BeamCheckTarget::SecondaryPost { member } = target else {
            continue;
        };
        let sm = app.session.core.model.posts().find(|sm| sm.id == *member);
        let name = sm.map(|sm| sm.name.as_str()).unwrap_or("間柱");
        let section = sm
            .and_then(|sm| sm.section)
            .and_then(|id| app.session.core.model.section(id))
            .map(|s| s.display_name())
            .unwrap_or_else(|| "断面未設定".into());
        egui::CollapsingHeader::new(format!("間柱 {} SM{} / {} / {}",name,member.0,section,match post.support {sepika_core::model::BeamSupport::Pinned=>"両端ピン",sepika_core::model::BeamSupport::FixedStart=>"始端固定・終端自由",sepika_core::model::BeamSupport::FixedEnd=>"始端自由・終端固定"})).id_salt(("post_result",member.0)).show(ui,|ui|{
            ui.label("局部横荷重は独立検定専用です。主架構へ自動転送しません。以下の端部反力を別途扱ってください。");
            for reason in &post.reasons{ui.colored_label(crate::theme::UI_MUTED,format!("未検定: {reason}"));}
            for (ci,c)in post.combinations.iter().enumerate(){
                ui.strong(format!("{} / {}",c.name,if c.short_term{"短期"}else{"長期"}));
                for reason in &c.reasons{ui.colored_label(crate::theme::UI_MUTED,format!("未検定: {reason}"));}
                if let Some(gravity) = c.gravity_reactions {
                    ui.label(format!(
                        "鉛直端部反力 始 {:.3} / 終 {:.3} kN",
                        gravity[0] / 1000.0,
                        gravity[1] / 1000.0,
                    ));
                }
                if c.lateral_reactions.is_some() || c.support_moments.is_some() {
                    for (index, end) in ["始端", "終端"].into_iter().enumerate() {
                        let reaction = c.lateral_reactions.map(|r| {
                            format!("横反力 X {:.3} / Y {:.3} kN", r[index][0] / 1000.0, r[index][1] / 1000.0)
                        }).unwrap_or_else(|| "横反力 未算定".into());
                        let moment = c.support_moments.map(|m| {
                            format!("固定端曲げ（強/弱）{:.3}/{:.3} kN·m", m[index][0] / 1e6, m[index][1] / 1e6)
                        }).unwrap_or_else(|| "固定端曲げ 未算定".into());
                        ui.label(format!("{end}: {reaction}、{moment}"));
                    }
                }
                if let Some(displacement) = &c.displacement {
                    let display_mm = |delta: Option<f64>| match delta {
                        Some(mm) if mm >= 1e6 => format!("{mm:.4e} mm"),
                        Some(mm) => format!("{mm:.4} mm"),
                        None => "未算定".into(),
                    };
                    let relative = displacement.resultant_mm.map(|mm| mm / row.span)
                        .filter(|relative| relative.is_finite())
                        .map(|relative| format!("{relative:.6}"))
                        .unwrap_or_else(|| "未算定".into());
                    let ratio = c.deflection_ratio
                        .map(|r| format!("{r:.4} {}", verdict_label(sepika_design_jp::ratio_verdict(r))))
                        .unwrap_or_else(|| {
                            if c.deflection_limit_exceeded_without_ratio {
                                "NG（限界超過、比は未算定）".into()
                            } else {
                                "未検定".into()
                            }
                        });
                    ui.label(format!(
                        "変位 強軸方向 {} / 弱軸方向 {} / 同位置合成最大 {}、δ/L={relative}、たわみ検定比 {ratio}",
                        display_mm(displacement.axes_mm[0]),
                        display_mm(displacement.axes_mm[1]),
                        display_mm(displacement.resultant_mm),
                    ));
                }
                if c.positions.is_empty() {
                    continue;
                }
                crate::table_util::standard_table(ui,&format!("post_positions_{}_{}",member.0,ci),&[Col::wide_num("位置[mm]"),Col::num("N[kN] 引張+"),Col::num("Mz[kN·m]"),Col::num("My[kN·m]"),Col::num("Qy[kN]"),Col::num("Qz[kN]"),Col::wide_num("項目別比・判定・許容値")],c.positions.len(),|row|{
                    let p=&c.positions[row.index()];
                    let side = if c.positions.get(row.index() + 1).is_some_and(|next| next.forces.pos == p.forces.pos) {
                        " 始端側"
                    } else if row.index().checked_sub(1).is_some_and(|prev| c.positions[prev].forces.pos == p.forces.pos) {
                        " 終端側"
                    } else {
                        ""
                    };
                    row.col(|ui| { ui.label(format!("{:.4}{side}", p.position)); });
                    for v in [p.forces.n/1000.0,p.forces.mz/1e6,p.forces.my/1e6,p.forces.qy/1000.0,p.forces.qz/1000.0]{row.col(|ui|{ui.label(format!("{v:.4}"));});}
                    row.col(|ui|{match &p.check{
                        sepika_design_jp::CheckOutcome::Skipped{reason}=>{ui.label(format!("未検定: {reason}"));}
                        sepika_design_jp::CheckOutcome::Checked(r)=>{let summary=r.components.iter().map(|component|format!("{} {:.4} {}",component.kind.label(),component.ratio,verdict_label(sepika_design_jp::ratio_verdict(component.ratio)))).collect::<Vec<_>>().join(" / ");
                            let details=r.components.iter().map(|component|component.detail.as_str()).collect::<Vec<_>>().join("\n");
                            ui.label(summary).on_hover_text(format!("{}\n{}",r.basis,details));}
                    }});
                });
            }
            let ratio = post.evaluated_ratio()
                .map_or_else(|| "評価済み項目なし".into(), |value| format!("評価済み最大比 {value:.4}"));
            ui.label(format!("総合: {}（{}）", verdict_label(post.verdict()), ratio));
        });
    }

    if !r.slab_checks.is_empty() {
        ui.add_space(6.0);
        ui.label("スラブ（一方向版）:");
        crate::table_util::standard_table(
            ui,
            "slab_design_table",
            &[
                Col::id_named("スラブ"),
                Col::num("スパン[mm]"),
                Col::num("w[kN/m²]"),
                Col::num("M[kN·m/m]"),
                Col::num("t[mm]"),
                Col::num("必要As[mm²/m]"),
            ],
            r.slab_checks.len(),
            |row| {
                let (sid, sr) = &r.slab_checks[row.index()];
                row.col(|ui| {
                    ui.label(format!("#{}", sid.0));
                });
                row.col(|ui| {
                    ui.label(format!("{:.0}", sr.span));
                });
                row.col(|ui| {
                    ui.label(format!("{:.2}", area_load_kn_per_m2(sr.w)));
                });
                row.col(|ui| {
                    ui.label(format!("{:.2}", moment_kn_m_per_m(sr.moment)));
                });
                row.col(|ui| {
                    ui.label(format!("{:.0}", sr.thickness));
                });
                row.col(|ui| {
                    ui.label(format!("{:.0}", sr.as_req_per_m));
                });
            },
        );
    }
}

/// 二次部材の表示名（名前が空なら安定 ID から作る）。
fn secondary_label<'a>(
    members: impl Iterator<Item = &'a sepika_core::model::SecondaryMember>,
    id: sepika_core::ids::SecondaryMemberId,
) -> String {
    members
        .filter(|sm| sm.id == id)
        .find_map(|sm| (!sm.name.is_empty()).then(|| sm.name.clone()))
        .unwrap_or_else(|| format!("SM{}", id.0))
}

pub(crate) fn holding_evaluation_inputs(ui: &mut egui::Ui, app: &mut crate::app::App) {
    use sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose;
    use sepika_solver::nonlinear::pushover::PushoverSign;
    app.holding_other_collapse_ui(ui);
    app.holding_rc_column_confirmations_ui(ui);
    let dir = app.session.core.scoped.pushover_view_dir;
    let sign = app.session.core.analysis_cfg.push_sign;
    let model = &app.session.core.model;
    let Some(bundle) = &mut app.session.core.scoped.results else {
        return;
    };
    let mut adopt = None;
    for input in bundle.holding_evaluations.iter().filter(|e| {
        e.point.direction == dir
            && e.run
                .wall_run
                .as_ref()
                .map_or(PushoverSign::Positive, |id| id.sign)
                == sign
    }) {
        if let Some(reason) = sepika_job::holding::points::rc_wall_shear_limit_reason(&input.run) {
            ui.label(format!(
                "保存参照 {:?} {sign:?}: run {} step {} / {reason}",
                input.point.purpose, input.point.run_id, input.point.step
            ));
            continue;
        }
        ui.label(format!(
            "保存採用 {:?} {sign:?}: run {} step {} / {}",
            input.point.purpose, input.point.run_id, input.point.step, input.point.selection_reason
        ));
        ui.label(format!(
            "入力世代 {} / 解析条件 {:?}",
            crate::summary::input_generation_hash(&input.point.input_generation),
            input.conditions
        ));
    }
    let po = match dir {
        sepika_solver::statics::analysis::SeismicDir::X => &mut bundle.pushover_x,
        sepika_solver::statics::analysis::SeismicDir::Y => &mut bundle.pushover_y,
    };
    let Some(po) = po else {
        return;
    };
    if po
        .wall_run
        .as_ref()
        .map_or(PushoverSign::Positive, |id| id.sign)
        != sign
    {
        ui.label("選択した加力符号の増分解析結果がありません。");
        return;
    }
    if let Some(reason) = sepika_job::holding::points::rc_wall_shear_limit_reason(po) {
        ui.colored_label(crate::theme::SECONDARY_AMBER, reason);
        return;
    }
    if let Some(reason) = &po.steel_design_issue {
        ui.colored_label(crate::theme::SECONDARY_AMBER, reason);
        return;
    }
    if let Some(reason) = po
        .capacity_curve
        .last()
        .and_then(|last| po.member_design_unavailable_at(last.step))
    {
        ui.colored_label(crate::theme::SECONDARY_AMBER, reason);
    }
    let wall_failure_step = po.rc_wall_shear_break().and_then(|_| {
        let evaluation_model = sepika_job::holding::points::holding_analysis_model(model);
        po.validated_rc_wall_shear_break(&evaluation_model)
            .ok()
            .flatten()
            .map(|failure| failure.step)
    });
    let target_step = po.target_qu_step(model);
    if po.has_brittle_break() {
        ui.label("指定RC梁・柱の初到達に対するDsは、Ds判定用の解析を保持し、同時点または先行する崩壊形を別途確認してください。");
    } else if let Some(step) = wall_failure_step {
        ui.label(format!("目的別に評価点を指定してください。RC耐力壁のせん断破壊を確認したrunでは、破壊時点 step {step} を使います。"));
    } else if matches!(target_step, Ok(None)) {
        ui.label(
            "目的別に確定stepと選定理由を指定してください。終了理由だけでは崩壊を確認できません。",
        );
    } else {
        ui.label("Ds判定用の確定stepと選定理由を指定してください。保有耐力比較には許容変形量内の最後の水平加力点を使います。");
    }
    for (purpose, label) in [
        (EvaluationPurpose::Ds, "Ds判定"),
        (EvaluationPurpose::HoldingCapacity, "保有耐力比較"),
    ] {
        if purpose == EvaluationPurpose::HoldingCapacity {
            match &target_step {
                Err(reason) => {
                    ui.colored_label(crate::theme::SECONDARY_AMBER, reason);
                    continue;
                }
                Ok(Some(step)) => {
                    if let Some(point) = po.capacity_evaluation.as_ref().filter(|p| p.step == *step)
                    {
                        ui.label(format!("{label} step {step}  {}", point.selection_reason));
                        if ui
                            .button(format!("{label}にこのrun・stepを採用して保持"))
                            .clicked()
                        {
                            adopt = Some(purpose);
                        }
                    } else {
                        ui.colored_label(crate::theme::SECONDARY_AMBER, format!("Qu未算定。評価点step {step}の部材照査と解析結果を確認してください。"));
                    }
                    continue;
                }
                Ok(None) => {}
            }
        }
        let slot = if purpose == EvaluationPurpose::Ds {
            &mut po.ds_evaluation
        } else {
            &mut po.capacity_evaluation
        };
        if let Some(point) = slot {
            ui.horizontal(|ui| {
                ui.label(label);
                ui.add(
                    egui::DragValue::new(&mut point.step)
                        .range(0..=po.steps.len().saturating_sub(1) as u32),
                );
                ui.text_edit_singleline(&mut point.selection_reason);
                ui.label(format!("run {} / {:?}", point.run_id, point.direction));
            });
            if ui
                .button(format!("{label}にこのrun・stepを採用して保持"))
                .clicked()
            {
                adopt = Some(purpose);
            }
            if purpose == EvaluationPurpose::Ds && app.session.core.design_rank_auto {
                ui.collapsing(
                    "部材群の耐力入力 [N]（負担力とは別）",
                    |ui| {
                        let rank_member_ids = sepika_app::app::App::holding_rank_member_ids(model);
                        if let Some(record) = po
                            .confirmed_history
                            .as_ref()
                            .and_then(|h| h.iter().find(|r| r.step == point.step))
                        {
                            let elements: std::collections::BTreeSet<_> = record
                                .members
                                .iter()
                                .map(|r| r.elem)
                                .chain(record.cuts.iter().flat_map(|c| &c.forces).map(|f| f.elem))
                                .filter(|elem| rank_member_ids.contains(elem))
                                .collect();
                            for elem in elements {
                                if !point.member_capacities_n.iter().any(|(e, _)| *e == elem) {
                                    point.member_capacities_n.push((elem, 0.0));
                                }
                            }
                        }
                        for (elem, capacity) in point
                            .member_capacities_n
                            .iter_mut()
                            .filter(|(elem, _)| rank_member_ids.contains(elem))
                        {
                            ui.horizontal(|ui| {
                                ui.label(format!("部材 {}", elem.0));
                                ui.add(egui::DragValue::new(capacity));
                            });
                        }
                    },
                );
            }
        } else if ui.button(format!("{label}の評価点を指定")).clicked() {
            let step = wall_failure_step
                .unwrap_or_else(|| po.capacity_curve.first().map_or(0, |p| p.step));
            if let Ok(point) = po.evaluation_point(purpose, dir, step, "利用者指定step".into())
            {
                if purpose == EvaluationPurpose::Ds {
                    po.ds_evaluation = Some(point);
                } else {
                    po.capacity_evaluation = Some(point);
                }
            }
        }
    }
    if let Some(purpose) = adopt {
        if let Err(reason) = app.session.adopt_holding_evaluation(purpose) {
            app.session.core.scoped.last_error = Some(reason);
        }
    }
}

pub(crate) fn wall_checks_ui(
    ui: &mut egui::Ui,
    checks: &[sepika_design_jp::wall_check::WallCheck],
) {
    let summary = crate::app::displayed_wall_summary(checks);
    let displayed = crate::app::displayed_wall_checks(checks);
    let checks = displayed.as_ref();
    if checks.is_empty() {
        return;
    }
    ui.strong("耐震壁検定");
    ui.label(format!(
        "壁 {} 枚 / 検定 {} 件：合格 {}・NG {}・未検定 {} / 対象外 {} 件 / 最大検定比 {}",
        summary.n_walls,
        summary.n_checks,
        summary.n_ok,
        summary.n_ng,
        summary.n_skipped,
        summary.n_outside,
        summary
            .max_ratio
            .map(|r| format!("{r:.4}"))
            .unwrap_or_else(|| "-".into())
    ));
    ui.label("NGと未検定は同じ検定行に併存する場合があります。");
    for (kind, s) in sepika_design_jp::wall_check::WallCheckSummary::by_kind(checks) {
        ui.label(format!(
            "{}：合格 {}・NG {}・未検定 {}・対象外 {}",
            kind.label(),
            s.n_ok,
            s.n_ng,
            s.n_skipped,
            s.n_outside
        ));
    }
    for check in checks {
        if let Some(scope) = &check.seismic_scope {
            ui.label(scope.description());
        }
        let (status, ratio, reason) = match &check.outcome {
            sepika_design_jp::CheckOutcome::Checked(cr) => (
                if cr.ok() { "OK" } else { "NG" },
                format!("{:.4}", cr.ratio()),
                cr.basis.as_str(),
            ),
            sepika_design_jp::CheckOutcome::Skipped { reason } => (
                if check.seismic_target {
                    "未検定"
                } else {
                    "対象外"
                },
                "-".into(),
                reason.as_str(),
            ),
        };
        ui.label(format!(
            "{} / {} / 検定比 {} / {} / {}",
            check.label(),
            status,
            ratio,
            check.skip_kind.map(|kind| kind.label()).unwrap_or(""),
            reason
        ));
        if let sepika_design_jp::CheckOutcome::Checked(result) = &check.outcome {
            if !result.detail.is_empty() {
                ui.label(&result.detail);
            }
            for component in &result.components {
                ui.label(&component.detail);
            }
        }
        if let Some(skeleton) = &check.reference_skeleton {
            egui::CollapsingHeader::new(format!("{} / Q–δ・Q–γ参考骨格", check.label()))
                .default_open(true)
                .show(ui, |ui| {
                    ui.label(format!(
                        "Qc用Aw={:.1} mm² / 第2区間剛性={:.3} N/mm（実解析要素へは接続しません）",
                        skeleton.aw_qc_mm2, skeleton.second_stiffness_n_per_mm
                    ));
                    for (name, x_label, points) in [
                        ("Q–δ", "純せん断変位 δ [mm]", &skeleton.displacement_points),
                        ("Q–γ", "純せん断角 γ [rad]", &skeleton.angle_points),
                    ] {
                        egui_plot::Plot::new((check.label(), name))
                            .height(180.0)
                            .x_axis_label(x_label)
                            .y_axis_label("せん断力 Q [kN]")
                            .show(ui, |plot| {
                                plot.line(egui_plot::Line::new(
                                    name,
                                    egui_plot::PlotPoints::from(
                                        points
                                            .iter()
                                            .map(|(x, q)| [*x, q / 1000.0])
                                            .collect::<Vec<_>>(),
                                    ),
                                ))
                            });
                    }
                });
        }
    }
}

pub(crate) fn holding_rank_mode_input(ui: &mut egui::Ui, app: &mut App) {
    ui.horizontal(|ui| {
        ui.checkbox(
            &mut app.session.core.design_rank_auto,
            "自動判定（鋼=幅厚比・RC矩形=Qsu/Qmu）",
        )
        .on_hover_text(
            "鋼は幅厚比、RC はせん断余裕度等から候補ランクを計算します。RC梁・柱の自動判定には、両端のフェース距離と正の内法長さが必要です。破壊形式・非ヒンジ柱・接合部・柱脚の条件不足は手動ランクでも補えず、Ds・必要耐力・合否を保留します。",
        );
    });
}

fn verdict_label(verdict: Option<bool>) -> &'static str {
    match verdict {
        Some(true) => "OK",
        Some(false) => "NG",
        None => "未検定",
    }
}

fn scoped_detail(
    scope: Option<&sepika_design_jp::steel_route_two::SeismicScope>,
    detail: &str,
) -> String {
    use sepika_design_jp::steel_route_two::SeismicScope;
    match scope {
        Some(SeismicScope::Unavailable) | None => detail.to_owned(),
        Some(scope) => format!("{}\n{detail}", scope.description()),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn incremental_end_hysteresis_summary_only_includes_adopted_springs() {
        use sepika_core::ids::{ElemId, NodeId};
        use sepika_core::model::{AnalysisKind, ElementData, ForceRegime, HysteresisModel, Node};
        use sepika_element::factory::FrameAnalysisMethod;
        use sepika_job::prepare::PreparedFrameIssue;

        let mut model = crate::app::rc_wall_side_column_tests::fixture::input_model();
        model.elements[0].force_regime = ForceRegime::ConcentratedSpring;
        model.elements[2].force_regime = ForceRegime::ConcentratedSpring;
        model.nodes.push(Node {
            id: NodeId(4),
            coord: [8000.0, 0.0, 3000.0],
            ..model.nodes[3].clone()
        });
        model.stories[1].node_ids.push(NodeId(4));
        let girder = ElemId(4);
        model.elements.push(ElementData {
            id: girder,
            nodes: [NodeId(3), NodeId(4)].into_iter().collect(),
            force_regime: ForceRegime::ConcentratedSpring,
            ..model.elements[2].clone()
        });
        for id in 0..5 {
            model.set_member_hysteresis(ElemId(id), HysteresisModel::Standard);
        }
        model.set_member_hysteresis_th(girder, Some(HysteresisModel::OriginOriented));

        let render = |app: &App| {
            egui::Context::default()
                .run_ui(
                    egui::RawInput {
                        screen_rect: Some(egui::Rect::from_min_size(
                            egui::Pos2::ZERO,
                            egui::vec2(1200.0, 400.0),
                        )),
                        ..Default::default()
                    },
                    |ui| incremental_end_hysteresis_section(ui, app),
                )
                .shapes
                .into_iter()
                .filter_map(|shape| match shape.shape {
                    egui::Shape::Text(text) => Some(text.galley.text().to_owned()),
                    _ => None,
                })
                .skip(1)
                .collect::<Vec<_>>()
        };
        let mut app = App::default();
        assert!(app.load_model(model));
        app.run_preparation();
        let prepared = app.prepared_frame_analysis().unwrap();
        let method = |id| {
            prepared
                .decision(ElemId(id), Some(AnalysisKind::Incremental))
                .unwrap()
                .as_ref()
                .map(|decision| decision.method)
        };
        assert!(matches!(
            method(0),
            Err(PreparedFrameIssue::Inapplicable(_))
        ));
        assert_eq!(method(1).unwrap(), FrameAnalysisMethod::Fiber);
        assert_eq!(method(2).unwrap(), FrameAnalysisMethod::Elastic);
        assert_eq!(
            render(&app),
            [
                "標準型: 1 部材",
                "個別指定: 部材4: 標準型(時刻歴: 原点指向型)"
            ]
        );

        assert!(
            app.apply_model_edit(Box::new(sepika_edit::SetMemberForceRegime {
                elem: girder,
                method: ForceRegime::Fiber,
            }))
        );
        assert_eq!(render(&app), ["現在の入力で準備計算を実行してください。"]);
        app.run_preparation();
        assert_eq!(
            render(&app),
            ["増分解析で材端集中ばねの採用を確認できた部材はありません。"]
        );
    }

    #[test]
    fn metrics_810_gui_csv_reject_edited_model_results() {
        use sepika_solver::statics::analysis::SeismicDir;
        let mut app = App::default();
        app.load_model(crate::sample::portal_frame());
        app.generate_stories_action();
        app.run_seismic(SeismicDir::X);
        app.run_seismic(SeismicDir::Y);
        app.session.core.analysis_cfg.seismic_dir = SeismicDir::X;
        let before = crate::summary::seismic_story_metrics(&app).remove(0);
        assert_eq!(
            (before.rs.clone(), before.re.clone(), before.fes()),
            (Ok(1.0), Ok(0.0), Ok(1.0))
        );
        app.session.core.model.nodes[2].coord[0] += 10.0;
        let ctx = egui::Context::default();
        let output = ctx.run_ui(
            egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_size(
                    egui::Pos2::ZERO,
                    egui::vec2(8000.0, 2000.0),
                )),
                ..Default::default()
            },
            |ui| story_metrics_section(ui, &mut app),
        );
        let text = output
            .shapes
            .iter()
            .filter_map(|shape| match &shape.shape {
                egui::Shape::Text(text) => Some(text.galley.text()),
                _ => None,
            })
            .collect::<Vec<_>>()
            .join("\n");
        let csv = crate::summary::build_report_csv(&app);
        for metric in ["Rs", "Re"] {
            let reason = format!("{metric} 算定不能");
            assert!(csv.contains(&reason), "CSV: {csv}\nGUI: {text}");
            assert!(text.contains(&reason), "GUI: {text}");
        }
        assert!(text.contains("地震静的 Xの生成入力"));
        assert!(text.contains("地震静的 Yの生成入力"));
    }

    #[test]
    fn drift_490_egui_and_csv_show_the_same_values_and_unavailable_states() {
        use sepika_solver::statics::analysis::SeismicDir;
        fn collect_text(shape: &egui::epaint::Shape, out: &mut String) {
            match shape {
                egui::epaint::Shape::Text(text) => {
                    out.push_str(text.galley.text());
                    out.push('\n');
                }
                egui::epaint::Shape::Vec(parts) => {
                    for part in parts {
                        collect_text(part, out);
                    }
                }
                _ => {}
            }
        }
        fn render(app: &mut App) -> String {
            let ctx = egui::Context::default();
            let result = ctx.run_ui(
                egui::RawInput {
                    screen_rect: Some(egui::Rect::from_min_size(
                        egui::Pos2::ZERO,
                        egui::vec2(4000.0, 1400.0),
                    )),
                    ..Default::default()
                },
                |ui| story_metrics_section(ui, app),
            );
            let mut text = String::new();
            for shape in result.shapes {
                collect_text(&shape.shape, &mut text);
            }
            text
        }
        let mut app = App::default();
        app.load_model(crate::sample::portal_frame());
        app.generate_stories_action();
        app.run_seismic(SeismicDir::X);
        assert!(app.session.core.scoped.last_error.is_none());
        app.session.core.analysis_cfg.seismic_dir = SeismicDir::X;
        let response = &mut app
            .session
            .core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .statics_mut()[0]
            .1;
        response.disp[2][0] = 18.0;
        response.disp[3][0] = 10.0;
        let expected = crate::summary::drift_cells(&crate::summary::seismic_story_metrics(&app)[0]);
        let text = render(&mut app);
        for cell in expected {
            assert!(text.contains(&cell), "{cell}: {text}");
        }
        assert!(text.contains("1/200との比較"));
        assert!(text.contains("地震静的 X"));
        assert!(text.contains("3500"));
        app.session.core.analysis_cfg.seismic_dir = SeismicDir::Y;
        let text = render(&mut app);
        assert!(text.contains("未計算: 地震静的 Y"));
        assert!(text.contains("比較なし"));
        assert!(crate::summary::build_report_csv(&app).contains("未計算: 地震静的 Y"));
        app.session.core.model.stories[1].elevation = Some(0.0);
        let text = render(&mut app);
        assert!(text.contains("層間変形角 算定不能"));
        assert!(crate::summary::build_report_csv(&app).contains("層間変形角 算定不能"));

        let mut model = crate::sample::portal_frame();
        model.panel_zone = sepika_core::model::PanelZoneMode::None;
        model.elements[0].local_axis.ref_vector = [1.0, 1.0, 0.0];
        let mut coupled = App::default();
        assert!(coupled.load_model(model));
        coupled.generate_stories_action();
        coupled.run_seismic(SeismicDir::X);
        coupled.run_seismic(SeismicDir::Y);
        let metric = crate::summary::seismic_story_metrics(&coupled).remove(0);
        let reference = metric.re_reference.expect("方向間連成層の参考値");
        assert!(metric.re.is_err() && metric.fes().is_err());
        let text = render(&mut coupled);
        assert!(text.contains("偏心率Re（参考）"));
        assert!(text.contains(&format!("{reference:.3}")));
        assert!(text.contains("必要保有水平耐力・合否は算定不能"));
    }
}
