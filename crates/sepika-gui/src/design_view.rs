use crate::app::App;
use sepika_app::check_view::{self, CheckCounts, RatioView};

use sepika_app::design::{
    RcColumnDuctilityAdvisory, RcColumnDuctilityApplicability, RcColumnDuctilityComparison,
};
use sepika_app::units::to_display::{
    area_load_kn_per_m2, force_kn, moment_kn_m, moment_kn_m_per_m,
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
    let unavailable = advisory.unavailable_count();
    if unavailable > 0 {
        text.push_str(&format!(" 比較できない位置 {unavailable} 箇所。"));
    }
    text
}

fn rc_column_ductility_section(
    ui: &mut egui::Ui,
    bundle: &crate::app::ResultsBundle,
) -> Option<sepika_app::ids::ElemId> {
    let advisories = &bundle.rc_column_ductility_advisories;
    if advisories.is_empty() {
        return None;
    }
    let (exceeds, unavailable) = RcColumnDuctilityAdvisory::counts(advisories);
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
    let mut cfg = app.session.state().analysis_cfg;
    use crate::table_util::Col;
    ui.add_space(12.0);
    ui.strong("層指標（二次設計: 層間変形角・剛性率・偏心率）");
    ui.horizontal(|ui| {
        use sepika_app::analysis::SeismicDir;
        ui.label("加力方向:").on_hover_text(
            "層指標と必要保有水平耐力の判定を評価する方向。\
             剛心の精算には対応する向きの EX／EY の解析結果を用いる",
        );
        ui.selectable_value(&mut cfg.seismic_dir, SeismicDir::X, "X");
        ui.selectable_value(&mut cfg.seismic_dir, SeismicDir::Y, "Y");
    });
    app.commit_analysis_settings(cfg);
    for reason in app.session.state().model.story_level_diagnostics() {
        ui.colored_label(
            crate::theme::ERROR_TEXT,
            format!("層間変形角 算定不能: {reason}"),
        );
    }
    if app.session.state().model.stories.is_empty() {
        ui.colored_label(
            crate::theme::UI_MUTED,
            "階が未定義です。右側の「① 準備計算」で「準備計算 実行」を選んでください。",
        );
    } else {
        let metrics = crate::summary::seismic_story_metrics(app);
        if let Some(warning) = crate::summary::eccentricity_warning(
            metrics
                .iter()
                .map(|m| (m.name.as_str(), m.rigidity_cases.as_ref())),
        ) {
            ui.colored_label(crate::theme::WARN_TEXT, warning);
        }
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
        let rows: Vec<_> = metrics
            .iter()
            .flat_map(|m| {
                crate::summary::irregularity_rows(m, cfg.seismic_dir)
                    .into_iter()
                    .map(|row| (&m.name, row))
            })
            .collect();
        if !rows.is_empty() {
            ui.collapsing("剛心と別途加算する雑壁の比較", |ui| {
                crate::table_util::standard_table(
                    ui,
                    "story_rigidity_cases",
                    &[
                        Col::label("階"),
                        Col::label("別途加算"),
                        Col::num("重心X[mm]"),
                        Col::num("重心Y[mm]"),
                        Col::num("剛心X[mm]"),
                        Col::num("剛心Y[mm]"),
                        Col::num("水平剛性[kN/mm]"),
                        Col::num("弾力半径[mm]"),
                        Col::num("Re"),
                        Col::num("Rs"),
                    ],
                    rows.len(),
                    |row| {
                        let (name, values) = &rows[row.index()];
                        row.col(|ui| {
                            ui.label(name.as_str());
                        });
                        for v in values {
                            row.col(|ui| {
                                ui.label(v);
                            });
                        }
                    },
                );
            });
        }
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
/// 支持床数・低減率の集計は `App::column_live_load_factors` による。
/// **検定の長期軸力への実適用は残課題**（表示のみ。荷重計算条件のツールチップにも明記）。
fn live_load_reduction_section(ui: &mut egui::Ui, app: &App) {
    if !app
        .session
        .state()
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
            let factors = app.session.column_live_load_factors();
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
        .state()
        .scoped
        .results
        .as_ref()
        .filter(|b| b.check_all_combinations)
    else {
        return;
    };
    let mut maxima = Vec::with_capacity(bundle.design_rows.len());
    let (included, overall) =
        sepika_app::app::design_batch::Envelope::batch_overview(&bundle.design_rows, |max| {
            maxima.push(max)
        });
    let mut select = None;
    let mut evidence = None;
    ui.strong(format!(
        "全組合せの断面検定　対象 {included} 組合せ　{}",
        overall.verdict()
    ));
    if let Some(g) = overall.governing {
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
                            &app.session.state().model,
                            &app.session.state().model.combinations[i]
                        )
                    ));
                }
                CheckStatus::Failed(reason) => {
                    ui.colored_label(
                        crate::theme::WARN_TEXT,
                        format!(
                            "{}　未検定　{reason}",
                            crate::app::combination_label(
                                &app.session.state().model,
                                &app.session.state().model.combinations[i]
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
                                    &app.session.state().model,
                                    &app.session.state().model.combinations[i]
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
            let all = bundle.envelope(
                crate::app::CheckScope::All,
                sepika_app::design::CheckRatioFilter::Max,
            );
            let labels = crate::app::CheckPositionLabels::new(&app.session.state().model);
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
                        sepika_app::app::design_batch::compare_positions(&bundle.design_rows, id);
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
                                .and_then(|i| app.session.state().model.combinations.get(i))
                                .map(|combo| {
                                    crate::app::combination_label(&app.session.state().model, combo)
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
    design_table_with_input(ui, app, app.require_design_input());
}

pub(crate) fn design_table_with_input(ui: &mut egui::Ui, app: &mut App, state: Result<(), String>) {
    use crate::table_util::Col;

    live_load_reduction_section(ui, app);
    let valid = state.is_ok();
    if valid {
        combination_summary(ui, app);
    }
    let current = app
        .session
        .state()
        .scoped
        .results
        .as_ref()
        .filter(|_| valid);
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
        let recorded_labels = recorded_model.as_ref().map(crate::app::CheckPositionLabels::new);
        let positions = app.member_check_positions(None);
        if positions.is_empty() { ui.label("主架構検定: 未検定・結果なし。計算失敗・入力不備の理由はログで確認してください。"); }
        for (elem, position) in positions {
            let section = recorded_labels.as_ref().and_then(|labels| labels.section_at(elem, position)).map_or_else(|| "取得不能".to_string(), |section| format!("{} (S{})", section.display_name(), section.id.0));
            if ui.button(format!("部材 #{} / ξ={position:.3} / 計算時断面 {section} / 検定比・支配条件・既存詳細", elem.0)).clicked() {
                app.open_member_check_evidence(elem, position);
            }
        }
    });
    if ui
        .add_enabled(
            app.session.state().scoped.job.is_none(),
            egui::Button::new("検定を再実行"),
        )
        .clicked()
    {
        app.run_design_check();
        rechecked = true;
    }
    if ui
        .add_enabled(
            app.session.state().scoped.job.is_none()
                && !app.session.state().model.combinations.is_empty(),
            egui::Button::new("全組合せを再検定"),
        )
        .clicked()
    {
        app.update_session(|s| s.run_all_design_checks());
        rechecked = true;
    }
    ui.horizontal(|ui| {
        let mut cfg = app.session.state().analysis_cfg;
        let mut changed = false;
        changed |= ui
            .checkbox(&mut cfg.rc_damage_control, "RC短期せん断: 損傷制御")
            .on_hover_text(
                "ON: 損傷制御（長期＋水平、割増しなし）。OFF: 安全確保（地震時はQD方式を使用）",
            )
            .changed();
        ui.label("QD:");
        for (m, label) in [
            (sepika_app::design::QdMethod::Min, "min(QD1,QD2)"),
            (sepika_app::design::QdMethod::Qd1, "QD1"),
            (sepika_app::design::QdMethod::Qd2, "QD2"),
        ] {
            if ui
                .selectable_label(cfg.qd_method == m, label)
                .on_hover_text(
                    "地震時短期の設計用せん断力の決定方法。RC梁・柱の損傷制御には適用しません。\
                     QD1は降伏曲げに基づき、QD2はQL+n・QE、第19条の袖壁付き方向はn・QEで算定します。",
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
    if !app.session.state().analysis_cfg.rc_damage_control
        && app.session.state().analysis_cfg.qd_method != sepika_app::design::QdMethod::Qd1
    {
        let mut cfg = app.session.state().analysis_cfg;
        let mut changed = false;
        ui.horizontal_wrapped(|ui| {
            ui.label("RC柱・梁のQD2割増");
            for (axis, setting) in ["X","Y"].into_iter().zip(&mut cfg.rc_shear_amplification) {
                ui.push_id(axis, |ui| {
                    ui.label(axis);
                    egui::ComboBox::from_id_salt("rc_shear")
                        .selected_text(if setting.route_two {"ルート2-1・2-2"} else {"RC規準式(15.9)"})
                        .show_ui(ui, |ui| {
                            for (route,label) in [(false,"RC規準式(15.9)"),(true,"ルート2-1・2-2")] {
                                if ui.selectable_value(&mut setting.route_two,route,label).changed() {
                                    setting.factor = setting.factor.map(|n| n.max(setting.minimum()));
                                    changed = true;
                                }
                            }
                        });
                    let mut n = setting.factor.unwrap_or_else(||setting.minimum());
                    if ui.add(egui::DragValue::new(&mut n).range(setting.minimum()..=f64::INFINITY).speed(0.01).prefix("n="))
                        .on_hover_text("安全性確保のQL＋n・QEに適用します。ルート2-1・2-2では対象柱の階高／開口部高さも下限に含めます。計算ルートの成立判定は行いません。")
                        .changed() {
                        setting.factor=Some(n);
                        changed=true;
                    }
                });
            }
        });
        if changed {
            app.commit_analysis_settings(cfg);
            app.run_design_check();
            rechecked = true;
        }
    }
    ui.horizontal_wrapped(|ui| {
        let mut cfg = app.session.state().analysis_cfg;
        let wall_changed = ui
            .checkbox(
                &mut cfg.rc_attached_shear,
                "一体の袖壁・腰壁・垂れ壁を許容せん断力に算入（第19条）",
            )
            .on_hover_text(
                "未選択は第15条で本体を照査。曲げは一体の壁を含めます。\\
                 壁付きのQD1は床筋を含まず、設計用せん断力が小さくなる場合があります。",
            )
            .changed();
        let before_column=cfg.rc_column_checks;
        ui.label("RC柱の最低地震力（告示594号）");
        ui.selectable_value(&mut cfg.rc_column_checks.proportional,false,"柱中央反曲点・軸力維持");
        ui.selectable_value(&mut cfg.rc_column_checks.proportional,true,"地震時N・M・Qを同率割増")
            .on_hover_text("圧縮軸力が増えると曲げ検定比が小さくなる場合があります。通常の検定も残します。");
        ui.checkbox(&mut cfg.rc_column_checks.uniaxial_sum,"矩形柱の単軸曲げ比の和を参考表示")
            .on_hover_text("本体二面配筋の比較値。袖壁と二軸曲げを含む実断面の判定は維持します。");
        let method = &mut cfg.rc_beam_checks;
        let before = *method;
        ui.label("RC梁の一次検定");
        let standard = "曲げ付着＋通し筋の平均付着";
        let average = "平均付着（打切り筋を含む）";
        egui::ComboBox::from_id_salt("rc_beam_bond")
            .selected_text(if method.average_only { average } else { standard })
            .show_ui(ui, |ui| {
                ui.selectable_value(&mut method.average_only, false, standard);
                ui.selectable_value(&mut method.average_only, true, average);
            });
        ui.checkbox(&mut method.centroid_bending, "照合用・矩形梁の重心置換")
            .on_hover_text("圧縮筋を引張筋と同じ縁距離に集約し、n倍します。実配筋より許容曲げが大きくなる場合があります。");
        ui.checkbox(&mut method.three_point_shear, "照合用・せん断の3点略算")
            .on_hover_text("両端・中央の曲げと両端のせん断力から正負共通のαを求めます。途中の極値や割増の影響で許容値を過大評価する場合があります。");
        if wall_changed || before != *method || before_column != cfg.rc_column_checks {
            app.commit_analysis_settings(cfg);
            app.run_design_check();
            rechecked = true;
        }
    });
    ui.horizontal(|ui| {
        use sepika_app::design::SteelCompressionMethod;
        let mut cfg = app.session.state().analysis_cfg;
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
        if cfg.steel_compression_method != app.session.state().analysis_cfg.steel_compression_method
        {
            app.commit_analysis_settings(cfg);
            app.run_design_check();
            rechecked = true;
        }
    });
    let mut cfg = app.session.state().analysis_cfg;
    if ui
        .add_enabled(
            app.session.state().scoped.job.is_none(),
            egui::Checkbox::new(&mut cfg.steel_route_two, "S造ルート2の応力割増し"),
        )
        .on_hover_text("適用ルートを設計者が確認し、地震荷重組合せを選択してください")
        .changed()
    {
        app.commit_analysis_settings(cfg);
        app.run_design_check();
        rechecked = true;
    }
    ui.add_enabled_ui(app.session.state().scoped.job.is_none(), |ui| {
        use sepika_app::design::{ColumnBeamRoute, ColumnBeamSettings};
        let mut cfg = app.session.state().analysis_cfg;
        let before = cfg.column_beam;
        ui.horizontal_wrapped(|ui| {
            ui.label("冷間成形角形鋼管の柱梁耐力比");
            for (axis, route) in ["X","Y"].into_iter().zip(&mut cfg.column_beam.routes) {
                ui.label(axis);
                egui::ComboBox::from_id_salt(("column_beam_route",axis))
                    .selected_text(route.label())
                    .show_ui(ui, |ui| {
                        for option in [ColumnBeamRoute::Unspecified, ColumnBeamRoute::Route2, ColumnBeamRoute::Route3] {
                            ui.selectable_value(route, option, option.label());
                        }
                    });
            }
            ui.label("地震時軸力倍率");
            ui.add(egui::DragValue::new(&mut cfg.column_beam.seismic_factor).speed(0.05).min_decimals(1))
                .on_hover_text("長期軸力＋倍率×符号付き地震時軸力。正の有限値を指定してください。倍率は設計条件に応じて確認してください。");
            if ui.small_button("既定値に戻す").on_hover_text("地震時軸力倍率だけを戻す").clicked(){
                cfg.column_beam.seismic_factor = ColumnBeamSettings::default().seismic_factor;
            }
        });
        if before != cfg.column_beam && app.commit_analysis_settings(cfg) {
            app.run_design_check();
            rechecked = true;
        }
    });
    ui.horizontal(|ui| {
        use sepika_app::design::WallSafetyRoute;
        let mut cfg = app.session.state().analysis_cfg;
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
        app.session
            .state()
            .scoped
            .results
            .as_ref()
            .filter(|_| valid)
    };
    if current.is_none() || app.session.state().scoped.result_contract_notice.is_some() {
        ui.colored_label(
            crate::theme::WARN_TEXT,
            app.session
                .state()
                .scoped
                .result_contract_notice
                .as_deref()
                .unwrap_or("⚠ 要再計算です。解析または検定を再実行してください。"),
        );
    }
    ui.label(sepika_app::design::MEMBER_TORSION_CHECK_SCOPE);

    let (checks, member_counts) = current
        .map(|r| check_view::member_rows(&r.member_checks))
        .unwrap_or_default();
    let model = &app.session.state().model;
    let labels = crate::app::CheckPositionLabels::new(model);
    let section_of: Vec<Option<(sepika_app::ids::SectionId, String)>> = checks
        .iter()
        .map(|row| {
            labels
                .section_at(row.elem, row.pos)
                .map(|s| (s.id, s.display_name()))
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
        let CheckCounts {
            checked: checked_count,
            unchecked: skipped_count,
            ng: ng_count,
            ..
        } = member_counts;
        ui.label(format!(
            "検定済み {} 件、検定不能 {} 件、NG {} 件（部材IDクリックで 3D ビューにハイライト）",
            checked_count, skipped_count, ng_count
        ));
    }

    if let Some(bundle) = current.filter(|r| !r.rc_section_references.is_empty()) {
        ui.collapsing("一部未算定のRC断面の参考検定比",|ui|{
            ui.label("算定できた項目だけを示します。未算定の理由と、確定した不適合は下の検定結果で確認してください。");
            for (elem,xi,result) in &bundle.rc_section_references {
                ui.horizontal_wrapped(|ui|{
                    ui.label(format!("部材 ID {}　全長比 {:.4}",elem.0,xi));
                    for c in &result.components {
                        ui.label(format!("{} {:.4}",c.kind.label(),c.ratio)).on_hover_text(&c.detail);
                    }
                });
            }
        });
    }
    let advisory_focus = current.and_then(|r| rc_column_ductility_section(ui, r));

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
            row.col(|ui| match r.assessment.ratio() {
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
            row.col(|ui| match r.assessment.verdict() {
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
    let (joint_checks, joint_counts) = current
        .map(|r| check_view::joint_rows(&r.joint_checks))
        .unwrap_or_default();
    if let Some(results) = current {
        if !results.column_beam_ratios.is_empty() {
            ui.add_space(12.0);
            ui.strong("冷間成形角形鋼管の柱梁耐力比・階別検定");
            ui.label("ルート3のBCP・BCRの階計を検定します。節点は参考比較、ルート未指定は未検定です。階計の下限未満は柱耐力低減による再検討が必要です。");
            let [floor, node, axis, scope, columns, denominator, ratio, limit, route, utilization, status, detail] =
                check_view::COLUMN_BEAM_HEADINGS;
            crate::table_util::standard_table(
                ui,
                "column_beam_ratios",
                &[
                    Col::label(floor),
                    Col::label(node),
                    Col::label(axis),
                    Col::name(scope),
                    Col::wide_num(columns),
                    Col::wide_num(denominator),
                    Col::num(ratio),
                    Col::num(limit),
                    Col::name(route),
                    Col::num(utilization),
                    Col::label(status),
                    Col::text(detail),
                ],
                results.column_beam_ratios.len(),
                |row| {
                    for cell in
                        check_view::column_beam_cells(&results.column_beam_ratios[row.index()])
                    {
                        row.col(|ui| crate::table_util::text_cell(ui, &cell));
                    }
                },
            );
        }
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
        let CheckCounts {
            checked,
            unchecked,
            ng,
            references,
            recommendations,
        } = joint_counts;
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
                row.col(|ui| match j.assessment.ratio() {
                    Some(ratio) if j.assessment.reference() => {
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
                    match j.assessment.verdict() {
                        None if j.assessment.recommendation() => {
                            ui.colored_label(crate::theme::UI_MUTED, "算定値")
                        }
                        None if j.assessment.reference() => {
                            ui.colored_label(crate::theme::UI_MUTED, "参考")
                        }
                        Some(true) => ui.label("OK"),
                        Some(false) => ui.colored_label(crate::theme::ERROR_TEXT, "NG"),
                        None => ui.colored_label(crate::theme::UI_MUTED, "検定不能"),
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

    if !app.session.state().model.damper_attrs.is_empty() {
        ui.add_space(12.0);
        ui.strong("制振ダンパーの非線形特性");
        for a in &app.session.state().model.damper_attrs {
            let p = a.props;
            use sepika_app::analysis::DamperCharacteristic;
            match DamperCharacteristic::from_props(&p) {
                DamperCharacteristic::Maxwell { relaxation_s: tau } => {
                    ui.label(format!(
                        "部材{}: マクスウェル Kd={:.0} C0={:.0} α={:.2} ／ 緩和時間 τ={:.3}s（時刻歴で作用）",
                        a.elem.0, p.kd, p.c0, p.alpha, tau
                    ));
                }
                DamperCharacteristic::HystereticBilinear { yield_mm: dy } => {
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
    let mut design_frame = app.session.state().design_frame;
    ui.horizontal(|ui| {
        use sepika_app::design::FrameType;
        ui.label("架構種別:");
        ui.selectable_value(&mut design_frame, FrameType::RcFrame, "RCラーメン");
        ui.selectable_value(&mut design_frame, FrameType::RcWall, "RC壁式");
        ui.selectable_value(&mut design_frame, FrameType::SteelFrame, "Sラーメン");
        ui.selectable_value(&mut design_frame, FrameType::SteelBrace, "Sブレース");
    });
    app.session.set_design_frame(design_frame);
    holding_rank_mode_input(ui, app);
    let mut design_rank = app.session.state().design_rank;
    ui.horizontal(|ui| {
        use sepika_app::design::MemberRank;
        ui.label(if app.session.state().design_rank_auto {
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
            ui.selectable_value(&mut design_rank, rank, crate::app::member_rank_label(rank));
        }
    });
    app.session.set_design_rank(design_rank);
    let mut wall_structure = app.session.state().wall_structure;
    ui.horizontal(|ui| {
        ui.checkbox(&mut wall_structure, "壁式構造").on_hover_text(
            "耐力壁の種別（WA〜WD）判定に壁式構造の列を用います。告示「耐力壁の種別」表は\
                 壁式構造で限界値が厳しく（τu/Fc: WA 0.1・WB 0.125・WC 0.15）、\
                 壁式構造以外（WA 0.20・WB 0.25）とは別の列になります。",
        );
    });
    app.session.set_wall_structure(wall_structure);

    holding_evaluation_inputs(ui, app);
    let review = if ui.button("保有水平耐力を判定して診断に記録").clicked() {
        app.session.run_holding_review()
    } else {
        app.session.holding_review()
    };
    if let Some(run) = app.current_rc_wall_report_run() {
        let rows = match app.earlier_other_collapse_for_run(run) {
            Ok(earlier) => {
                crate::summary::rc_wall_shear_failure_rows(&app.session.state().model, run, earlier)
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
                        .state()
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
                use sepika_app::analysis::MechanismType;
                let (mech, warn) = match &source.ds_mechanism {
                    MechanismType::Overall => ("全体崩壊形".to_string(), false),
                    MechanismType::StoryCollapse { layer } => {
                        let name = app
                            .session
                            .state()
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
                        "ヒンジ数による参考分類: {}（機構成立・適用条件は別途確認{}）",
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
            let note = if app.session.state().design_rank_auto {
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
    ui.label("増分解析で採用する材端集中ばねを集計します。");
    let prepared = match app.prepared_frame_analysis() {
        Ok(prepared) => prepared,
        Err(reason) => {
            ui.label(reason);
            return;
        }
    };
    let summary = prepared.incremental_end_springs(&app.session.state().model);
    if summary.counts.is_empty() {
        ui.label("増分解析で材端集中ばねの採用を確認できた部材はありません。");
    }
    for (label, cnt) in summary.counts {
        ui.label(format!("{label}: {cnt} 部材"));
    }
    let mut overrides = Vec::new();
    for (id, rule, history) in summary.overrides {
        let mut line = format!("部材{}: {}", id.0, rule.label());
        if let Some(history) = history {
            line.push_str(&format!("(時刻歴: {})", history.label()));
        }
        overrides.push(line);
    }
    if !overrides.is_empty() {
        ui.label(format!("個別指定: {}", overrides.join(", ")));
    }
}

fn bolt_group_result(ui: &mut egui::Ui, bolts: &sepika_app::design::BeamBoltResult) {
    let i = &bolts.input;
    ui.label(format!(
        "{} M{}・{}面摩擦・各支持端{}本 / 設計条件　{}・偏心付加力は非考慮",
        i.bolt.label(),
        i.diameter_mm,
        i.friction_surfaces,
        i.count,
        i.friction_surface_label(),
    ));
    for end in 0..2 {
        if !bolts.supported[end] {
            ui.label(format!(
                "{}端: 接合なし",
                if end == 0 { "始" } else { "終" }
            ));
            continue;
        }
        let force = |v: Option<f64>| {
            v.map(|v| format!("{:.3}", force_kn(v)))
                .unwrap_or_else(|| "—".into())
        };
        let ratio = RatioView::bolt_end(bolts, end)
            .map(|ratio| {
                let v = ratio.value();
                format!(
                    "{v:.4} {}",
                    match ratio.verdict() {
                        Some(true) => "せん断伝達OK",
                        Some(false) => "せん断伝達NG",
                        None => "参考・未検定",
                    }
                )
            })
            .unwrap_or_else(|| "未検定".into());
        ui.label(format!(
            "{}端 Q={:.3} kN / N={:.3} kN / 面内合力={} kN / qa={} kN/本 / Qa={} kN / RQ={ratio}",
            if end == 0 { "始" } else { "終" },
            force_kn(bolts.q_n[end]),
            force_kn(bolts.axial_n[end]),
            force(bolts.resultant_n(end)),
            force(bolts.qa_per_bolt_n),
            force(bolts.qa_n)
        ));
    }
    for reason in &bolts.reasons {
        ui.label(format!("接合部せん断 未検定: {reason}"));
    }
}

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
        "小梁・床は選択中の雪・風・地震・任意組合せについて未検定です。間柱は指定した組合せで検定し、接合部は高力ボルトを指定した場合に限り面内せん断を検定します。",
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
                let summary = check_view::BeamSummary::from(jr);
                let forces_unavailable = !summary.forces_available;
                row.col(|ui| {
                    ui.label(match sid {
                        Some(id) => format!("#{}", id.0),
                        None => "—".into(),
                    });
                });
                row.col(|ui| {
                    let label = match ji {
                        sepika_app::design::BeamCheckTarget::SecondaryBeam { member } => {
                            secondary_label(app.session.state().model.beams(), *member)
                        }
                        sepika_app::design::BeamCheckTarget::SecondaryPost { member } => {
                            format!(
                                "（間柱）{}",
                                secondary_label(app.session.state().model.posts(), *member)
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
                    let Some(inverse) = summary.deflection_denominator else {
                        ui.label("未算定");
                        return;
                    };
                    let ratio = jr.deflection_span_ratio;
                    let relative = if inverse.is_finite() || jr.post.is_none() {
                        format!("1/{inverse:.0}")
                    } else if jr.deflection == 0.0 {
                        "0".into()
                    } else if ratio > 0.0 {
                        format!("{ratio:.3e}")
                    } else {
                        "未算定".into()
                    };
                    ui.label(format!("{:.2} (δ/L={relative})", jr.deflection));
                });
                row.col(|ui| {
                    if let Some(ratio) = summary.overall {
                        let (color, state) = crate::theme::ratio_status(ratio.value());
                        ui.colored_label(color, format!("{:.2} {state}", ratio.value()));
                    } else {
                        ui.label("— 未検定");
                    }
                });
                row.col(|ui| match summary.overall.and_then(RatioView::verdict) {
                    None => {
                        ui.label("未");
                    }
                    Some(true) => {
                        ui.colored_label(crate::theme::GOOD_TEXT, "OK");
                    }
                    Some(false) => {
                        ui.colored_label(crate::theme::ERROR_TEXT, "NG");
                    }
                });
            },
        );
    }

    for (_, target, row) in &r.beam_checks {
        let sepika_app::design::BeamCheckTarget::SecondaryBeam { member } = target else {
            continue;
        };
        let name = secondary_label(app.session.state().model.beams(), *member);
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
        if let Some((detail, shear)) = check_view::web_shear(row) {
            let state = match shear.verdict() {
                Some(true) => "OK",
                Some(false) => "NG",
                None => "参考",
            };
            ui.label(format!("小梁本体のウェブせん断 {state}　{detail}"));
        }
        if let Some(reason) = &row.web_shear_issue {
            ui.label(format!("ウェブせん断は未検定（{reason}）"));
        }
        bolt_group_result(ui, bolts);
        ui.label("4項目の総合判定は接合部全体の安全性を示しません。");
    }

    for (_, target, row) in &r.beam_checks {
        let Some(post) = &row.post else {
            continue;
        };
        let sepika_app::design::BeamCheckTarget::SecondaryPost { member } = target else {
            continue;
        };
        let sm = app
            .session
            .state()
            .model
            .posts()
            .find(|sm| sm.id == *member);
        let name = sm.map(|sm| sm.name.as_str()).unwrap_or("間柱");
        let section = sm
            .and_then(|sm| sm.section)
            .and_then(|id| app.session.state().model.section(id))
            .map(|s| s.display_name())
            .unwrap_or_else(|| "断面未設定".into());
        egui::CollapsingHeader::new(format!("間柱 {} SM{} / {} / {}",name,member.0,section,match post.support {sepika_app::model::BeamSupport::Pinned=>"両端ピン",sepika_app::model::BeamSupport::FixedStart=>"始端固定・終端自由",sepika_app::model::BeamSupport::FixedEnd=>"始端自由・終端固定"})).id_salt(("post_result",member.0)).show(ui,|ui|{
            ui.label("局部横荷重は独立検定専用です。主架構へ自動転送しません。以下の端部反力を別途扱ってください。");
            if !post.check_bolts { ui.label("間柱端部の接合部未検定（未指定・母材とたわみのみ判定）"); }
            for reason in &post.reasons{ui.colored_label(crate::theme::UI_MUTED,format!("未検定: {reason}"));}
            for (ci,c)in post.combinations.iter().enumerate(){
                ui.strong(format!("{} / {}",c.name,if c.short_term{"短期"}else{"長期"}));
                for reason in &c.reasons{ui.colored_label(crate::theme::UI_MUTED,format!("未検定: {reason}"));}
                if let Some(bolts) = &c.bolts {
                    ui.label("強軸方向の接合面　Nは鉛直反力から求めた軸力（引張正）、Qは強軸方向の横反力。弱軸方向の伝達は別途照査。");
                    bolt_group_result(ui, bolts);
                } else if post.check_bolts {
                    ui.label("間柱端部の接合部未検定（反力未算定）");
                }
                if let Some(gravity) = c.gravity_reactions {
                    ui.label(format!(
                        "鉛直端部反力 始 {:.3} / 終 {:.3} kN",
                        force_kn(gravity[0]),
                        force_kn(gravity[1]),
                    ));
                }
                if c.lateral_reactions.is_some() || c.support_moments.is_some() {
                    for (index, end) in ["始端", "終端"].into_iter().enumerate() {
                        let reaction = c.lateral_reactions.map(|r| {
                            format!("横反力 X {:.3} / Y {:.3} kN", force_kn(r[index][0]), force_kn(r[index][1]))
                        }).unwrap_or_else(|| "横反力 未算定".into());
                        let moment = c.support_moments.map(|m| {
                            format!("固定端曲げ（強/弱）{:.3}/{:.3} kN·m", moment_kn_m(m[index][0]), moment_kn_m(m[index][1]))
                        }).unwrap_or_else(|| "固定端曲げ 未算定".into());
                        ui.label(format!("{end}: {reaction}、{moment}"));
                    }
                }
                if let Some(displacement) = check_view::PostDeflection::from_combination(c,row.span) {
                    let display_mm = |delta: Option<f64>| match delta {
                        Some(mm) if mm >= 1e6 => format!("{mm:.4e} mm"),
                        Some(mm) => format!("{mm:.4} mm"),
                        None => "未算定".into(),
                    };
                    let relative = displacement.relative
                        .map(|relative| format!("{relative:.6}"))
                        .unwrap_or_else(|| "未算定".into());
                    let ratio = displacement.ratio
                        .map(|r| format!("{:.4} {}",r.value(), verdict_label(r.verdict())))
                        .unwrap_or_else(|| {
                            if displacement.exceeded_without_ratio {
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
                let count = c.positions.len() + c.lateral_sections.len();
                if count == 0 {
                    continue;
                }
                if !c.lateral_sections.is_empty() {
                    ui.label("軸力が未算定の断面では、軸力と曲げの組合せ検定比は未算定です。その断面の横曲げ・横せん断力は組合せ別にのみ表示します。");
                }
                crate::table_util::standard_table(ui,&format!("post_positions_{}_{}",member.0,ci),&[Col::wide_num("位置[mm]"),Col::num("N[kN] 引張+"),Col::num("Mz[kN·m]"),Col::num("My[kN·m]"),Col::num("Qy[kN]"),Col::num("Qz[kN]"),Col::wide_num("項目別比・判定・許容値")],count,|row|{
                    let i = row.index();
                    let position = |i: usize| c.positions.get(i).map(|p| p.position)
                        .unwrap_or_else(|| c.lateral_sections[i - c.positions.len()].position_mm);
                    let position_mm = position(i);
                    let side = if i + 1 < count && position(i + 1) == position_mm {
                        " 始端側"
                    } else if i > 0 && position(i - 1) == position_mm {
                        " 終端側"
                    } else {
                        ""
                    };
                    row.col(|ui| { ui.label(format!("{position_mm:.4}{side}")); });
                    let values = if let Some(p) = c.positions.get(i) {
                        let f = &p.forces;
                        [force_kn(f.n), moment_kn_m(f.mz), moment_kn_m(f.my), force_kn(f.qy), force_kn(f.qz)].map(Some)
                    } else {
                        let f = &c.lateral_sections[i - c.positions.len()];
                        [None, f.mz_n_mm.map(moment_kn_m), f.my_n_mm.map(moment_kn_m), f.qy_n.map(force_kn), f.qz_n.map(force_kn)]
                    };
                    for v in values {
                        row.col(|ui| { ui.label(v.map_or_else(|| "未算定".into(), |v| format!("{v:.4}"))); });
                    }
                    let Some(p) = c.positions.get(i) else {
                        row.col(|ui| { ui.label("未検定（軸力未算定）"); });
                        return;
                    };
                    row.col(|ui|{match &p.check{
                        sepika_app::design::CheckOutcome::Skipped{reason}=>{ui.label(format!("未検定: {reason}"));}
                        sepika_app::design::CheckOutcome::Checked(r)=>{let summary=r.components.iter().map(|component|{
                            let ratio = RatioView::component(component);
                            format!("{} {:.4} {}",component.kind.label(),ratio.value(),verdict_label(ratio.verdict()))
                        }).collect::<Vec<_>>().join(" / ");
                            let details=r.components.iter().map(|component|component.detail.as_str()).collect::<Vec<_>>().join("\n");
                            ui.label(summary).on_hover_text(format!("{}\n{}",r.basis,details));}
                    }});
                });
            }
            let summary = RatioView::post(post);
            let ratio = summary.map_or_else(|| "評価済み項目なし".into(), |r| format!("評価済み最大比 {:.4}", r.value()));
            ui.label(format!("総合: {}（{}）", verdict_label(summary.and_then(RatioView::verdict)), ratio));
        });
    }

    if !r.slab_checks.is_empty() {
        ui.add_space(6.0);
        ui.label("床配筋　周辺固定・長期曲げの略算");
        for (id, s) in &r.slab_checks {
            let f = match &s.flexure {
                Err(reason) => {
                    ui.label(format!("床板 #{}　未検定　{reason}", id.0));
                    continue;
                }
                Ok(f) => f,
            };
            let [x, y] = f.spans_mm;
            let (k, max) = f.governing();
            let names = sepika_app::model::FixedSlabReinforcement::POSITIONS;
            ui.collapsing(format!("床板 #{}　{} X {x:.1} / Y {y:.1} mm　短手 {}　最大 {} {:.4} {}",id.0,f.span_basis.label(),f.short_axis_label(),names[k],max.ratio,verdict_label(Some(max.ok))), |ui| {
                for (name,v) in names.into_iter().zip(&f.checks) {
                    ui.label(format!("{name}　{}　M {:.3} kN·m/m　d {:.1} mm　必要 {:.1} / 指定 {:.1} mm²/m　比 {:.4} {}",v.bars,moment_kn_m_per_m(v.moment_nmm_per_mm),v.depth_mm,v.required_mm2_per_m,v.provided_mm2_per_m,v.ratio,verdict_label(Some(v.ok))));
                }
            });
        }
        ui.label("参考　床板（一方向版）");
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
                    if sr.basis.as_ref().is_some_and(|b| b.reinforcement_available) {
                        ui.label(format!("{:.0}", sr.as_req_per_m));
                    } else {
                        ui.label("未算定");
                    }
                });
            },
        );
    }
}

/// 二次部材の表示名（名前が空なら安定 ID から作る）。
fn secondary_label<'a>(
    members: impl Iterator<Item = &'a sepika_app::model::SecondaryMember>,
    id: sepika_app::ids::SecondaryMemberId,
) -> String {
    members
        .filter(|sm| sm.id == id)
        .find_map(|sm| (!sm.name.is_empty()).then(|| sm.name.clone()))
        .unwrap_or_else(|| format!("SM{}", id.0))
}

fn steel_condition(ui: &mut egui::Ui, label: &str, value: &mut Option<bool>, yes: &str, no: &str) {
    ui.horizontal_wrapped(|ui| {
        ui.label(label);
        ui.selectable_value(value, None, "未確認");
        ui.selectable_value(value, Some(true), yes);
        ui.selectable_value(value, Some(false), no);
    });
}

fn steel_ds_inputs(ui: &mut egui::Ui, app: &mut crate::app::App) {
    app.session.edit_steel_ds_checks(|layer, scope, check| {
        let title = format!("層{}　S造の柱梁群の確認（保存したDs判定用評価点）",layer + 1);
        ui.collapsing(title, |ui| {
            let clear = check.mechanism_clear;
            steel_condition(ui, "崩壊形", &mut check.mechanism_clear, "明確", "不明確");
            if clear != check.mechanism_clear {
                check.hinges.clear();
                check.non_hinge_reviewed = false;
                check.collapse_without_fd = None;
            }
            if let Some(clear) = check.mechanism_clear {
                if clear {
                    ui.label("崩壊時にヒンジを生じる材端を指定してください。接合する他階の柱梁を含みます。");
                } else {
                    ui.label("全接合部材を対象とします。非ヒンジが明らかな柱だけを指定してください。");
                }
                for (&id, &kind) in &scope.members {
                    let column = kind == sepika_app::design::MemberKind::Column;
                    if !clear && !column {
                        continue;
                    }
                    let old = check.hinges.get(&id).copied();
                    let mut ends = old;
                    ui.horizontal_wrapped(|ui| {
                        ui.label(format!("{} ID {}", if column { "柱" } else { "梁" }, id.0));
                        ui.selectable_value(&mut ends, None, if clear { "未確認" } else { "置換なし" });
                        ui.selectable_value(&mut ends, Some([false, false]), "ヒンジなし");
                        if clear {
                            ui.selectable_value(&mut ends, Some([true, false]), "i端");
                            ui.selectable_value(&mut ends, Some([false, true]), "j端");
                            ui.selectable_value(&mut ends, Some([true, true]), "両端");
                        }
                    });
                    if old != ends {
                        check.non_hinge_reviewed = false;
                        check.collapse_without_fd = None;
                        if let Some(ends) = ends {
                            check.hinges.insert(id, ends);
                        } else {
                            check.hinges.remove(&id);
                        }
                    }
                }
                if !clear {
                    ui.checkbox(&mut check.non_hinge_reviewed, "非ヒンジ柱の指定を確認済み（該当なしを含む）");
                }
            }
            if scope.braced {
                steel_condition(ui, "筋かい端部接合部", &mut check.brace_connections, "適合", "不適合");
            }
            steel_condition(ui, "柱・梁の接合部", &mut check.frame_connections, "適合", "不適合");
            steel_condition(ui, "梁の横補剛と急激な耐力低下の防止", &mut check.lateral_bracing, "適合", "不適合");
            steel_condition(
                ui, "FD柱・梁を除いたときの局部崩壊（該当時）",
                &mut check.collapse_without_fd, "発生", "発生なし",
            );
            ui.label("確認根拠（崩壊形、接合・補剛の照査、FD除去時の検討など）");
            ui.text_edit_multiline(&mut check.basis);
            ui.collapsing("非崩壊S造階のDsの成立範囲（自動判定）", |ui| {
                let b = &mut check.bounds;
                ui.label("非崩壊S造階では未指定の柱脚・接合・横補剛・柱耐力低減・脆性破壊等の条件を仮定し、警告付きでDsを採用します。柱脚の割当がある階は柱脚とRC側の確認が必要です。確認した条件には根拠を記入してください。");
                ui.checkbox(&mut b.base, "柱脚の強度・靱性を確認しDs割増し不要");
                ui.checkbox(&mut b.transfer, "RC側への伝達・定着と接合部の安全性を確認");
                ui.checkbox(&mut b.cold_formed, "冷間成形角形鋼管の柱耐力低減を検討済み（必要な低減を反映）");
                ui.checkbox(&mut b.resistance, "脆性破壊・耐力低下を含めて耐力の成立範囲を確認");
                if scope.braced {
                    ui.label("別途検証した限界値 [N]。0は指定なし。初回崩壊時の層せん断力やQuをそのまま転記しないでください。");
                    ui.checkbox(&mut b.no_reversal, "筋かいの引張・圧縮の向きが維持されることを確認");
                    for (label, value) in [
                        ("層耐力下限", &mut b.story_min_n),
                        ("層耐力上限", &mut b.story_max_n),
                        ("筋かい水平耐力下限", &mut b.brace_min_n),
                    ] {
                        ui.horizontal(|ui| {
                            ui.label(label);
                            ui.add(egui::DragValue::new(value).suffix(" N"));
                        });
                    }
                }
                ui.label("確認根拠（対象外の理由、耐力の上下限と維持条件）");
                ui.text_edit_multiline(&mut b.basis);
            });
        });
    });
}

pub(crate) fn holding_evaluation_inputs(ui: &mut egui::Ui, app: &mut crate::app::App) {
    use sepika_app::analysis::EvaluationPurpose;
    use sepika_app::app::HoldingInputs;
    app.holding_other_collapse_ui(ui);
    app.holding_rc_column_confirmations_ui(ui);
    let sign = app.session.state().analysis_cfg.push_sign;
    let design_rank_auto = app.session.state().design_rank_auto;
    let mut adopt = None;
    for (point, conditions, restriction) in app.session.saved_holding_points() {
        if let Some(reason) = restriction {
            ui.label(format!(
                "保存参照 {:?} {sign:?}: run {} step {} / {reason}",
                point.purpose, point.run_id, point.step
            ));
            continue;
        }
        ui.label(format!(
            "保存採用 {:?} {sign:?}: run {} step {} / {}",
            point.purpose, point.run_id, point.step, point.selection_reason
        ));
        ui.label(format!(
            "入力世代 {} / 解析条件 {:?}",
            crate::summary::input_generation_hash(&point.input_generation),
            conditions
        ));
    }
    steel_ds_inputs(ui, app);
    let draft = match app.session.holding_inputs() {
        None => return,
        Some(HoldingInputs::OtherSign) => {
            ui.label("選択した加力符号の増分解析結果がありません。");
            return;
        }
        Some(HoldingInputs::Unavailable(reason)) => {
            ui.colored_label(crate::theme::SECONDARY_AMBER, reason);
            return;
        }
        Some(HoldingInputs::Available(draft)) => draft,
    };
    if let Some(reason) = draft.member_design_warning() {
        ui.colored_label(crate::theme::SECONDARY_AMBER, reason);
    }
    if draft.has_brittle_break() {
        ui.label("指定RC梁・柱の初到達に対するDsは、Ds判定用の解析を保持し、同時点または先行する崩壊形を別途確認してください。");
    } else if let Some(step) = draft.wall_failure_step() {
        ui.label(format!("目的別に評価点を指定してください。RC耐力壁のせん断破壊を確認したrunでは、破壊時点 step {step} を使います。"));
    } else if matches!(draft.target_step(), Ok(None)) {
        ui.label(
            "目的別に確定stepと選定理由を指定してください。終了理由だけでは崩壊を確認できません。",
        );
    } else {
        ui.label("Ds判定用の確定stepと選定理由を指定してください。保有耐力比較には許容変形量内の最後の水平加力点を使います。");
    }
    let mut start = None;
    let mut selections = Vec::new();
    let mut capacities = Vec::new();
    for (purpose, label) in [
        (EvaluationPurpose::Ds, "Ds判定"),
        (EvaluationPurpose::HoldingCapacity, "保有耐力比較"),
    ] {
        if purpose == EvaluationPurpose::HoldingCapacity {
            match draft.target_step() {
                Err(reason) => {
                    ui.colored_label(crate::theme::SECONDARY_AMBER, reason);
                    continue;
                }
                Ok(Some(step)) => {
                    if let Some(reason) = draft.target_reason() {
                        ui.label(format!("{label} step {step}  {reason}"));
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
        let last_step = draft.last_step();
        if let Some((run_id, direction, old_step, old_reason)) = draft.selection(purpose) {
            let mut step = old_step;
            let mut reason = old_reason.to_owned();
            ui.horizontal(|ui| {
                ui.label(label);
                ui.add(
                    egui::DragValue::new(&mut step)
                        .range(0..=last_step)
                        .clamp_existing_to_range(false),
                );
                ui.text_edit_singleline(&mut reason);
                ui.label(format!("run {run_id} / {direction:?}"));
            });
            if step != old_step || reason != old_reason {
                selections.push((purpose, step, reason));
            }
            if ui
                .button(format!("{label}にこのrun・stepを採用して保持"))
                .clicked()
            {
                adopt = Some(purpose);
            }
            if purpose == EvaluationPurpose::Ds && design_rank_auto {
                ui.collapsing(
                    "部材群の耐力入力 [N]（負担力とは別）",
                    |ui| {
                        for (elem, mut capacity) in draft.ds_capacities_n() {
                            ui.horizontal(|ui| {
                                ui.label(format!("部材 {}", elem.0));
                                if ui.add(egui::DragValue::new(&mut capacity)).changed() {
                                    capacities.push((elem, capacity));
                                }
                            });
                        }
                    },
                );
            }
        } else if ui.button(format!("{label}の評価点を指定")).clicked() {
            start = Some(purpose);
        }
    }
    if let Some(purpose) = start {
        app.session.start_holding_point(purpose);
    }
    for (purpose, step, reason) in selections {
        app.session.set_holding_point(purpose, step, reason);
    }
    for (elem, value) in capacities {
        app.session.set_holding_ds_capacity_n(elem, value);
    }
    if let Some(purpose) = adopt {
        if let Err(reason) = app.session.adopt_holding_evaluation(purpose) {
            app.session.set_last_error(reason);
        }
    }
}

pub(crate) fn wall_checks_ui(ui: &mut egui::Ui, checks: &[sepika_app::design::WallCheck]) {
    if checks.is_empty() {
        return;
    }
    let summary = sepika_app::design::WallCheckSummary::from_checks(checks);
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
    for (kind, s) in sepika_app::design::WallCheckSummary::by_kind(checks) {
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
        let assessment = check_view::AssessmentView::wall(check);
        let status = match assessment {
            None => "対象外",
            Some(a) if a.known_ng() => "NG（未評価あり）",
            Some(a) => verdict_label(a.verdict()),
        };
        let ratio = assessment
            .and_then(|a| a.ratio())
            .map_or_else(|| "-".into(), |r| format!("{r:.4}"));
        let reason = match &check.outcome {
            sepika_app::design::CheckOutcome::Checked(cr) => cr.basis.as_str(),
            sepika_app::design::CheckOutcome::Skipped { reason } => reason.as_str(),
        };
        ui.label(format!(
            "{} / {} / 検定比 {} / {} / {}",
            check.label(),
            status,
            ratio,
            check.skip_kind.map(|kind| kind.label()).unwrap_or(""),
            reason
        ));
        if let sepika_app::design::CheckOutcome::Checked(result) = &check.outcome {
            if assessment.is_some_and(|a| a.known_ng() || a.ratio().is_none()) {
                ui.label(crate::app::INVALID_CHECK_COMPONENTS);
            }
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
                                            .map(|(x, q)| [*x, force_kn(*q)])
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
    let mut design_rank_auto = app.session.state().design_rank_auto;
    ui.horizontal(|ui| {
        ui.checkbox(
            &mut design_rank_auto,
            "自動判定（鋼=幅厚比・RC矩形=Qsu/Qmu）",
        )
        .on_hover_text(
            "鋼は幅厚比、RC はせん断余裕度等から候補ランクを計算します。RC梁・柱の自動判定には、両端のフェース距離と正の内法長さが必要です。破壊形式・非ヒンジ柱・接合部・柱脚の条件不足は手動ランクでも補えず、Ds・必要耐力・合否を保留します。",
        );
    });
    app.session.set_design_rank_auto(design_rank_auto);
}

fn verdict_label(verdict: Option<bool>) -> &'static str {
    match verdict {
        Some(true) => "OK",
        Some(false) => "NG",
        None => "未検定",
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
        assert_eq!(method(0).unwrap(), FrameAnalysisMethod::ConcentratedSpring);
        assert_eq!(method(1).unwrap(), FrameAnalysisMethod::Fiber);
        assert_eq!(method(2).unwrap(), FrameAnalysisMethod::Elastic);
        assert_eq!(
            render(&app),
            [
                "RC柱 主筋初降伏（軸力・二軸曲げ連成）: 1 部材",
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
            ["RC柱 主筋初降伏（軸力・二軸曲げ連成）: 1 部材"]
        );
        assert!(
            app.apply_model_edit(Box::new(sepika_edit::SetMemberForceRegime {
                elem: ElemId(0),
                method: ForceRegime::Fiber,
            }))
        );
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
        assert_eq!(metric.re, Ok(0.));
        assert_eq!(metric.fes(), Ok(1.));
        let text = render(&mut coupled);
        assert!(text.contains("Warn　偏心率 Re"));
        assert!(text.contains("方向別断面剛性"));
    }
}
