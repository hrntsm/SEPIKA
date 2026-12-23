//! 準備計算ビュー（下ドック「準備計算」タブ）。
//!
//! [`PreparationResult`] を表として表示し、解析前に階の分布・剛域・
//! Ai 分布・荷重集計を確認できるようにする。CSV エクスポート
//! （[`crate::summary::build_preparation_csv`]）にも対応する。

use crate::table_util::Col;

use sepika_app::units::to_display::{
    area_cm2, force_kn, inertia_cm4, length_m, moment_kn_m, volume_m3,
};

use crate::app::{
    ai_mode_label, load_case_kind_label, member_kind_label, member_rank_label, soil_class_label,
    steel_member_use_label, story_level_kind_label, story_structure_label, zone_source_label, App,
    RIGID_ZONE_RATIO_WARN,
};
use sepika_app::analysis::PreparationResult;

/// 準備計算ビュー内の表示切替。
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum PrepView {
    /// 建物概要と階の分布。
    #[default]
    Stories,
    /// 地震力（Ai 分布）。
    Seismic,
    /// 剛域。
    RigidZone,
    /// ねじり解放（i 端ねじれピン）の対象外部材。
    Torsion,
    /// 仕口パネル（柱梁接合部パネル）。
    PanelZone,
    /// 断面性能（断面諸量）。
    Sections,
    /// 鋼断面の幅厚比・部材ランク。
    WidthThickness,
    ColumnShape,
    /// 部材単位の剛性割増し。
    MemberStiffness,
    /// 荷重ケースの集計。
    Loads,
}

/// 準備計算ビューの状態。
#[derive(Clone, Copy, Debug, Default)]
pub struct PrepViewState {
    pub view: PrepView,
}

/// 準備計算パネルの描画（下ドック）。
pub fn preparation_panel(ui: &mut egui::Ui, app: &mut App) {
    ui.horizontal(|ui| {
        if ui
            .button("▶ 準備計算 実行")
            .on_hover_text(
                "剛域の算定・床荷重/自重/積載の集計・地震力(Ai分布)の算定・\
                 モデル整合性チェックをまとめて実行します（階が未定義なら自動生成します）",
            )
            .clicked()
        {
            app.run_preparation();
        }
        if app.session.state().scoped.staleness.preparation_stale {
            ui.colored_label(
                crate::theme::WARN_TEXT,
                "⚠ モデルが編集されました。準備計算は再実行が必要です。",
            );
        } else if let Some(elapsed) = app
            .session
            .state()
            .scoped
            .preparation
            .as_ref()
            .and_then(|p| p.computed_at.elapsed().ok())
        {
            ui.colored_label(
                crate::theme::UI_MUTED,
                format!("最終実行: {:.0} 秒前", elapsed.as_secs_f64()),
            );
        }
        ui.with_layout(egui::Layout::right_to_left(egui::Align::Center), |ui| {
            if app.session.state().scoped.preparation.is_some()
                && ui.button("📋 CSV をコピー").clicked()
            {
                ui.ctx()
                    .copy_text(crate::summary::build_preparation_csv(app));
            }
        });
    });
    ui.separator();

    let Some(prep) = app.session.state().scoped.preparation.as_ref() else {
        ui.colored_label(
            crate::theme::UI_MUTED,
            "準備計算が未実行です。「▶ 準備計算 実行」を押すと、\
             階の分布・剛域・Ai 分布・荷重集計を確認できます。",
        );
        return;
    };

    if !prep.is_ready() {
        ui.colored_label(
            crate::theme::ERROR_RED,
            format!(
                "⛔ 整合性チェック: エラー {} 件・警告 {} 件（下ドック「診断」タブで内容を確認できます）",
                prep.diag_errors, prep.diag_warnings
            ),
        );
    } else if prep.diag_warnings > 0 {
        ui.colored_label(
            crate::theme::WARN_TEXT,
            format!("⚠ 整合性チェック: 警告 {} 件", prep.diag_warnings),
        );
    } else {
        ui.colored_label(crate::theme::GOOD_GREEN, "✅ 整合性チェック: 問題なし");
    }

    if prep.has_unset_regions() {
        let list = |ids: &[u32]| {
            ids.iter()
                .map(|id| format!("R{id}"))
                .collect::<Vec<_>>()
                .join(", ")
        };
        let floors: Vec<u32> = prep.unset_floor_regions.iter().map(|id| id.0).collect();
        let walls: Vec<u32> = prep.unset_wall_regions.iter().map(|id| id.0).collect();
        ui.colored_label(
            crate::theme::WARN_TEXT,
            format!(
                "⚠ 未設定の割当領域: 床板 {} 件 [{}] / 壁版 {} 件 [{}]（荷重・剛性を過小評価し得ます）",
                prep.unset_floor_regions.len(),
                list(&floors),
                prep.unset_wall_regions.len(),
                list(&walls),
            ),
        );
    }

    let view = &mut app.ui.view.prep_view.view;
    ui.horizontal_wrapped(|ui| {
        for (v, label) in [
            (PrepView::Stories, "階の分布"),
            (PrepView::Seismic, "地震力 (Ai 分布)"),
            (PrepView::RigidZone, "剛域"),
            (PrepView::Torsion, "ねじり解放"),
            (PrepView::PanelZone, "仕口パネル"),
            (PrepView::Sections, "断面性能"),
            (PrepView::WidthThickness, "幅厚比"),
            (PrepView::ColumnShape, "RC柱の形状条件"),
            (PrepView::MemberStiffness, "部材剛性"),
            (PrepView::Loads, "荷重集計"),
        ] {
            if ui.selectable_label(*view == v, label).clicked() {
                *view = v;
            }
        }
    });
    ui.separator();

    let view = app.ui.view.prep_view.view;
    egui::ScrollArea::vertical()
        .id_salt("prep_view")
        .auto_shrink([false, false])
        .show(ui, |ui| match view {
            PrepView::Stories => stories_section(ui, prep),
            PrepView::Seismic => seismic_section(ui, prep),
            PrepView::RigidZone => rigid_zone_section(ui, prep),
            PrepView::Torsion => torsion_section(ui, prep),
            PrepView::PanelZone => panel_zone_section(ui, prep),
            PrepView::Sections => sections_section(ui, prep),
            PrepView::WidthThickness => width_thickness_section(ui, prep),
            PrepView::ColumnShape => column_shape_section(ui, prep),
            PrepView::MemberStiffness => member_stiffness_section(ui, prep),
            PrepView::Loads => loads_section(ui, prep),
        });
}

fn column_shape_section(ui: &mut egui::Ui, prep: &PreparationResult) {
    use sepika_app::summary::{column_shape_cells, COLUMN_SHAPE_HEADERS};
    if prep.rc_column_shapes.is_empty() {
        ui.label("対象となるRC柱がありません。");
        return;
    }
    ui.label(format!(
        "{}　長さ mm　局所 y・z は変位方向。袖壁の−・＋は取付側です。",
        prep.rc_column_rank_method.label()
    ));
    ui.label("形状条件は内法比だけの評価です。配筋、応力度比、増分解析によるFD判定を含みません。");
    ui.label(format!("袖壁付き柱の平均せん断応力度は{}。参考Asは実断面の弾性せん断変形から求め、部材種別の採用には使いません。", prep.rc_wing_shear_method.label()));
    let cols = std::array::from_fn::<_, { COLUMN_SHAPE_HEADERS.len() }, _>(|i| {
        let title = COLUMN_SHAPE_HEADERS[i];
        match i {
            0 => Col::id_named(title),
            1 | 2 | 11 => Col::label(title),
            12 => Col::text(title),
            _ => Col::num(title),
        }
    });
    crate::table_util::standard_table(
        ui,
        "prep_rc_column_shape",
        &cols,
        prep.rc_column_shapes.len(),
        |row| {
            for value in column_shape_cells(&prep.rc_column_shapes[row.index()]) {
                row.col(|ui| {
                    crate::table_util::text_cell(ui, &value);
                });
            }
        },
    );
}

/// 建物概要と階の分布。
fn stories_section(ui: &mut egui::Ui, prep: &PreparationResult) {
    let s = &prep.summary;
    egui::Grid::new("prep_summary")
        .num_columns(4)
        .spacing([16.0, 2.0])
        .show(ui, |ui| {
            ui.label("節点／部材");
            ui.label(format!("{} / {}", s.n_nodes, s.n_elements));
            ui.label("支点");
            ui.label(format!("{}", s.n_supports));
            ui.end_row();
            ui.label("階数／剛床数");
            ui.label(format!("{} / {}", s.n_stories, s.n_diaphragms));
            ui.label("地盤面 GL [mm]");
            ui.label(format!("{:.0}", s.ground_elevation));
            ui.end_row();
            ui.label("建物高さ h [m]");
            ui.label(format!("{:.2}", length_m(s.height_mm)));
            ui.label("鉄骨造高さ比 α");
            ui.label(format!("{:.3}", s.steel_height_ratio));
            ui.end_row();
            ui.label("地震用重量 ΣW [kN]");
            ui.label(format!("{:.1}", force_kn(s.total_seismic_weight)));
            ui.label("質量モデル");
            ui.label(match s.mass_method {
                sepika_app::model::MassMethod::CorrectedLumped => "補正質点",
                sepika_app::model::MassMethod::LumpedOnly => "質点のみ",
            });
            ui.end_row();
        });
    ui.add_space(6.0);

    if prep.stories.is_empty() {
        ui.colored_label(
            crate::theme::UI_MUTED,
            "階が定義されていません（地震力・増分解析には階の定義が必要です）",
        );
        return;
    }

    let rows: Vec<_> = prep.stories.iter().rev().collect();
    crate::table_util::standard_table(
        ui,
        "prep_stories",
        &[
            Col::label("階"),
            Col::num("床レベル [mm]"),
            Col::num("階高 [mm]"),
            Col::num("節点数"),
            Col::num("剛床数"),
            Col::num("地震用重量 Wi [kN]"),
            Col::num("累積 ΣWj [kN]"),
            Col::label("構造"),
            Col::label("種別"),
        ],
        rows.len(),
        |row| {
            let r = rows[row.index()];
            row.col(|ui| {
                crate::table_util::text_cell(ui, &r.name);
            });
            row.col(|ui| {
                ui.label(format!("{:.0}", r.elevation));
            });
            row.col(|ui| {
                ui.label(format!("{:.0}", r.height));
            });
            row.col(|ui| {
                ui.label(format!("{}", r.n_nodes));
            });
            row.col(|ui| {
                if r.n_diaphragms == 0 {
                    ui.colored_label(crate::theme::BEST_YELLOW, "0");
                } else {
                    ui.label(format!("{}", r.n_diaphragms));
                }
            });
            row.col(|ui| {
                if r.weight <= 0.0 {
                    ui.colored_label(crate::theme::BEST_YELLOW, "0.0");
                } else {
                    ui.label(format!("{:.1}", force_kn(r.weight)))
                        .on_hover_text(
                            [
                                r.calculated_weight
                                    .map(|weight| {
                                        format!(
                                            "自動算定: {:.3} kN / 採用: {:.3} kN",
                                            force_kn(weight),
                                            force_kn(r.weight)
                                        )
                                    })
                                    .unwrap_or_else(|| {
                                        "自動算定重量は未算定または陳腐化しています".into()
                                    }),
                                r.wall_weights
                                    .iter()
                                    .map(|w| {
                                        format!(
                                            "壁版 {}: 階帯 {:.3} kN / 物理総量 {:.3} kN",
                                            w.plate.0,
                                            force_kn(w.band.design_n),
                                            force_kn(w.total.physical_n)
                                        )
                                    })
                                    .collect::<Vec<_>>()
                                    .join("\n"),
                            ]
                            .join("\n"),
                        );
                }
            });
            row.col(|ui| {
                ui.label(format!("{:.1}", force_kn(r.cumulative_weight)));
            });
            row.col(|ui| {
                ui.label(story_structure_label(r.structure));
            });
            row.col(|ui| {
                ui.label(story_level_kind_label(r.level_kind));
            });
        },
    );
}

/// 地震力（Ai 分布）。
fn seismic_section(ui: &mut egui::Ui, prep: &PreparationResult) {
    let Some(sm) = prep.seismic.as_ref() else {
        ui.colored_label(
            crate::theme::WARN_TEXT,
            prep.seismic_note
                .clone()
                .unwrap_or_else(|| "地震力(Ai分布)を算定できませんでした".to_string()),
        );
        return;
    };

    egui::Grid::new("prep_seismic_cfg")
        .num_columns(4)
        .spacing([16.0, 2.0])
        .show(ui, |ui| {
            ui.label("設計用固有周期 T [s]");
            ui.label(format!("{:.3}", sm.t));
            ui.label("T の算定法");
            ui.label(ai_mode_label(sm.t_mode));
            ui.end_row();
            ui.label("地盤種別 / Tc [s]");
            ui.label(format!("{} / {:.1}", soil_class_label(sm.soil), sm.tc));
            ui.label("振動特性係数 Rt");
            ui.label(format!("{:.3}", sm.rt));
            ui.end_row();
            ui.label("地域係数 Z");
            ui.label(format!("{:.2}", sm.z));
            ui.label("標準せん断力係数 C0");
            ui.label(format!("{:.2}", sm.c0));
            ui.end_row();
            ui.label("基部せん断力 Q1 [kN]");
            ui.label(format!("{:.1}", force_kn(sm.base_shear)));
            ui.label("ベースシア係数 Q1/ΣW");
            ui.label(
                prep.base_shear_coefficient()
                    .map(|coefficient| format!("{coefficient:.4}"))
                    .unwrap_or_else(|| "—".into()),
            );
            ui.end_row();
        });
    ui.colored_label(crate::theme::UI_MUTED, "Zの地方区分・地盤種別の実態条件は利用者による確認が必要です。地域自動判定・Rt/Ai特例・突出部局部検討は未対応です。");
    if sm.clamped_negative_pi {
        ui.colored_label(
            crate::theme::ERROR_RED,
            "⚠ 層の水平外力 Pi に負値が現れ 0 へクランプしました。\
             階の地震用重量 Wi の並び（上階ほど軽くなっているか）を確認してください。",
        );
    }
    ui.add_space(6.0);

    let rows: Vec<_> = sm.rows.iter().rev().collect();
    crate::table_util::standard_table(
        ui,
        "prep_seismic",
        &[
            Col::label("階"),
            Col::num("Wi [kN]"),
            Col::num("ΣWj [kN]"),
            Col::num("αi"),
            Col::num("Ai"),
            Col::num("Ci"),
            Col::num("Qi [kN]"),
            Col::num("Pi [kN]"),
            Col::label("種別"),
        ],
        rows.len(),
        |row| {
            let r = rows[row.index()];
            let normal = matches!(r.level_kind, sepika_app::model::StoryLevelKind::Normal);
            row.col(|ui| {
                crate::table_util::text_cell(ui, &r.name);
            });
            row.col(|ui| {
                ui.label(format!("{:.1}", force_kn(r.weight)));
            });
            row.col(|ui| {
                ui.label(format!("{:.1}", force_kn(r.cumulative_weight)));
            });
            row.col(|ui| {
                ui.label(if normal {
                    format!("{:.3}", r.alpha)
                } else {
                    "—".to_string()
                });
            });
            row.col(|ui| {
                ui.label(if normal {
                    format!("{:.3}", r.ai)
                } else {
                    "—".to_string()
                });
            });
            row.col(|ui| {
                ui.label(format!("{:.4}", r.ci));
            });
            row.col(|ui| {
                ui.label(format!("{:.1}", force_kn(r.qi)));
            });
            row.col(|ui| {
                ui.label(format!("{:.1}", force_kn(r.pi)));
            });
            row.col(|ui| {
                ui.label(story_level_kind_label(r.level_kind));
            });
        },
    );
    ui.add_space(4.0);
    ui.colored_label(
        crate::theme::UI_MUTED,
        "Ci は一般階が層せん断力係数、PH 階は震度 k、地下階は水平震度 K を表します。\
         αi・Ai は一般階のみ算定します（令88条・昭55建告1793号）。",
    );
}

/// ねじり解放（i 端ねじれピン）の対象外部材。
///
/// 既定では線材（梁・柱）の i 端ねじれを解放し、部材全長で Mx=0 とする。
/// ただし解放すると材軸まわりの回転を拘束するものがない節点が生じる部材は、
/// 剛性行列が特異になるため自動的に対象外とし、ねじり剛性 GJ/L を保持する。
/// この表は「想定と違ってねじり剛性が残っている部材」を見つけるためのもので、
/// ねじり剛性をもともと持たない部材（断面の J≤0・材料の G≤0）は含めない。
fn torsion_section(ui: &mut egui::Ui, prep: &PreparationResult) {
    if !prep.torsion_release_enabled {
        ui.colored_label(
            crate::theme::UI_MUTED,
            "「部材 i 端のねじりをピン（梁・柱）」が OFF のため、全部材でねじり剛性 GJ/L を             保持しています（準備計算パネルの「部材のモデル化」で切り替えます）。",
        );
        return;
    }
    ui.label(format!(
        "ねじり解放の対象外部材: {} 本",
        prep.torsion_skipped.len()
    ));
    ui.colored_label(
        crate::theme::UI_MUTED,
        "既定では線材（梁・柱）の i 端ねじれをピンとし、部材全長で Mx=0 とします。         ただし、ねじりを解放すると材軸まわりの回転を拘束するものがなくなる節点を持つ部材は、         剛性行列が特異になるため自動的に対象外とし、ねじり剛性 GJ/L を保持します。         材軸まわりの回転は「非平行な線材の曲げ」「線材以外の要素（壁・ばね類）」         「支点拘束」「支点ばねの回転成分」のいずれかで拘束されている必要があります。         仕口パネルは接合部のせん断変形角にのみ剛性を与え、節点の回転自由度には         寄与しないため、この判定には含めません。",
    );
    ui.add_space(6.0);

    if prep.torsion_skipped.is_empty() {
        ui.colored_label(
            crate::theme::GOOD_GREEN,
            "✅ 対象外の部材はありません（ねじり剛性を持つ全ての線材で i 端ねじれを解放しています）",
        );
        return;
    }

    let rows = &prep.torsion_skipped;
    crate::table_util::standard_table(
        ui,
        "prep_torsion",
        &[
            Col::id_named("部材"),
            Col::label("種別"),
            Col::num("節点"),
            Col::text("理由"),
        ],
        rows.len(),
        |row| {
            let r = &rows[row.index()];
            row.col(|ui| {
                ui.label(format!("#{}", r.elem.0));
            });

            row.col(|ui| {
                ui.label(member_kind_label(r.kind));
            });
            row.col(|ui| {
                ui.label(format!("{}", r.node.0));
            });
            row.col(|ui| {
                crate::table_util::text_cell(
                    ui,
                    "この節点の材軸まわり回転を拘束する部材・支点がない",
                );
            });
        },
    );
}

/// 仕口パネル（柱梁接合部パネル）。
///
/// S 造の柱梁接合節点に生成したパネルの寸法とせん断剛性を一覧する。
/// 柱の強軸・弱軸の順に、生成された仕口パネルの諸元を表示する。
fn panel_zone_section(ui: &mut egui::Ui, prep: &PreparationResult) {
    if !prep.panel_modeling_enabled {
        ui.colored_label(
            crate::theme::UI_MUTED,
            "「仕口パネルをモデル化（柱梁接合部）」が OFF のため、接合部を剛節点として\
             扱っています（準備計算パネルの「部材のモデル化」で切り替えます）。\
             柱梁接合部の断面算定は、この設定によらず常に行います。",
        );
        return;
    }
    ui.label(format!("仕口パネル: {} 箇所", prep.panels.len()));
    ui.colored_label(
        crate::theme::UI_MUTED,
        "柱の強軸・弱軸に対応する2方向の諸元を表示します。\
         円形鋼管のせん断剛性は G・db・A/2（A は仕口パネルの全断面積）、\
         H 形鋼と角形鋼管は G・Ve です。\
         H 形柱の弱軸側はフランジ2枚の純せん断モデルで、曲げによる耐力低下を\
         含めず、耐力を過大評価する可能性があります。\
         RC の接合部は仕口パネルの対象外です。",
    );
    ui.add_space(6.0);

    if prep.panels.is_empty() {
        ui.colored_label(
            crate::theme::UI_MUTED,
            "生成されたパネルはありません（対象となる S 造の柱梁接合部がない、または\
             柱・梁の断面が未割当です）。",
        );
        return;
    }

    let rows = &prep.panels;
    crate::table_util::standard_table(
        ui,
        "prep_panels",
        &[
            Col::id_named("節点"),
            Col::label("方向"),
            Col::num("dc [mm]"),
            Col::num("db [mm]"),
            Col::num("tp [mm]"),
            Col::num("Ve [mm³]"),
            Col::num("K [kN·m/rad]"),
        ],
        rows.len() * 2,
        |row| {
            let r = &rows[row.index() / 2];
            let direction = row.index() % 2;
            row.col(|ui| {
                ui.label(format!("{}", r.node.0));
            });
            row.col(|ui| {
                ui.label(["柱強軸", "柱弱軸"][direction]);
            });
            row.col(|ui| {
                ui.label(format!("{:.1}", r.dc[direction]));
            });
            row.col(|ui| {
                ui.label(format!("{:.1}", r.db[direction]));
            });
            row.col(|ui| {
                ui.label(format!("{:.1}", r.tp[direction]));
            });
            row.col(|ui| {
                ui.label(format!("{:.3e}", r.ve[direction]));
            });
            row.col(|ui| {
                ui.label(format!("{:.3e}", moment_kn_m(r.k_panel[direction])));
            });
        },
    );
}

/// 剛域。
fn rigid_zone_section(ui: &mut egui::Ui, prep: &PreparationResult) {
    ui.horizontal_wrapped(|ui| {
        ui.label(format!(
            "剛域・危険断面位置を持つ部材: {} / 梁要素 {}",
            prep.rigid_zone_member_count(),
            prep.rigid_zone_candidates
        ));
        ui.separator();
        ui.colored_label(
            crate::theme::UI_MUTED,
            "3D の形状はモデル化ビュー（結果タブ「モデル化」）でも確認できます",
        );
    });
    ui.colored_label(
        crate::theme::UI_MUTED,
        "剛域長 λ は剛性計算に、フェース距離は断面算定の危険断面位置に用います\
         （S 造の仕口では λ = 0 でもフェース距離は付きます）。",
    );
    ui.add_space(6.0);

    if prep.rigid_zones.is_empty() {
        ui.colored_label(
            crate::theme::UI_MUTED,
            "剛域・危険断面位置を持つ部材がありません（節点に直交部材が\
             接続していない場合、剛域長 λ もフェース距離も 0 になります）",
        );
        return;
    }

    let rows = &prep.rigid_zones;
    crate::table_util::standard_table(
        ui,
        "prep_rigid_zones",
        &[
            Col::id_named("部材"),
            Col::label("局所変位方向"),
            Col::label("種別"),
            Col::wide_num("節点 i–j"),
            Col::num("材長 L [mm]"),
            Col::wide_num("λi [mm]"),
            Col::wide_num("λj [mm]"),
            Col::wide_num("パネル i/j [mm]"),
            Col::num("可とう長 L' [mm]"),
            Col::wide_num("フェース i/j [mm]"),
            Col::num("剛域比"),
        ],
        rows.len(),
        |row| {
            let r = &rows[row.index()];
            row.col(|ui| {
                ui.label(format!("#{}", r.elem.0));
            });
            row.col(|ui| {
                ui.label(r.direction.to_string());
            });
            row.col(|ui| {
                ui.label(member_kind_label(r.kind));
            });
            row.col(|ui| {
                ui.label(format!("{}–{}", r.node_i.0, r.node_j.0));
            });
            row.col(|ui| {
                ui.label(format!("{:.1}", r.length));
            });
            row.col(|ui| {
                ui.label(format!(
                    "{:.1} ({})",
                    r.zone_i,
                    zone_source_label(r.source_i)
                ));
            });
            row.col(|ui| {
                ui.label(format!(
                    "{:.1} ({})",
                    r.zone_j,
                    zone_source_label(r.source_j)
                ));
            });
            row.col(|ui| {
                ui.label(format!("{:.1} / {:.1}", r.panel_offset_i, r.panel_offset_j));
            });
            row.col(|ui| {
                if r.clear_length <= 0.0 {
                    ui.colored_label(crate::theme::ERROR_RED, format!("{:.1}", r.clear_length));
                } else {
                    ui.label(format!("{:.1}", r.clear_length));
                }
            });
            row.col(|ui| {
                ui.label(format!("{:.1} / {:.1}", r.face_i, r.face_j));
            });
            row.col(|ui| {
                if r.ratio > RIGID_ZONE_RATIO_WARN {
                    ui.colored_label(crate::theme::BEST_YELLOW, format!("{:.3}", r.ratio));
                } else {
                    ui.label(format!("{:.3}", r.ratio));
                }
            });
        },
    );
}

/// 断面性能（断面諸量）。
fn sections_section(ui: &mut egui::Ui, prep: &PreparationResult) {
    if prep.sections.is_empty() {
        ui.colored_label(crate::theme::UI_MUTED, "断面が定義されていません");
        return;
    }
    let rows = &prep.sections;
    crate::table_util::standard_table(
        ui,
        "prep_sections",
        &[
            Col::id(),
            Col::name("符号"),
            Col::label("階"),
            Col::text("形状"),
            Col::num("部材数"),
            Col::wide_num("D×B [mm]"),
            Col::num("A [cm²]"),
            Col::num("Iy [cm⁴]"),
            Col::num("Iz [cm⁴]"),
            Col::num("J [cm⁴]"),
            Col::wide_num("Asy/Asz [cm²]"),
            Col::wide_num("iy/iz [mm]"),
            Col::text("材料 (E [N/mm²])"),
        ],
        rows.len(),
        |row| {
            let r = &rows[row.index()];
            row.col(|ui| {
                ui.label(format!("{}", r.section.0));
            });
            row.col(|ui| {
                crate::table_util::text_cell(ui, &r.name);
            });
            row.col(|ui| match r.floor.as_deref() {
                Some(f) => crate::table_util::text_cell(ui, f),
                None => crate::table_util::muted_cell(ui, "—", "階が設定されていません"),
            });
            row.col(|ui| match r.shape_label.as_deref() {
                Some(l) => crate::table_util::text_cell(ui, l),
                None => crate::table_util::muted_cell(
                    ui,
                    "数値直入力",
                    "形状定義がありません（断面性能の数値直入力）",
                ),
            });
            row.col(|ui| {
                if r.n_elements == 0 {
                    ui.colored_label(crate::theme::UI_MUTED, "0");
                } else {
                    ui.label(format!("{}", r.n_elements));
                }
            });
            row.col(|ui| {
                ui.label(format!("{:.0} × {:.0}", r.depth, r.width));
            });
            row.col(|ui| {
                ui.label(
                    r.area
                        .map(|v| crate::table_util::fmt_section_prop(area_cm2(v)))
                        .unwrap_or_else(|| "未算定".into()),
                )
                .on_hover_text(r.unavailable_reason.as_deref().unwrap_or(""));
            });
            row.col(|ui| {
                ui.label(
                    r.iy.map(|v| crate::table_util::fmt_section_prop(inertia_cm4(v)))
                        .unwrap_or_else(|| "未算定".into()),
                );
            });
            row.col(|ui| {
                ui.label(
                    r.iz.map(|v| crate::table_util::fmt_section_prop(inertia_cm4(v)))
                        .unwrap_or_else(|| "未算定".into()),
                );
            });
            row.col(|ui| {
                ui.label(
                    r.j.map(|v| crate::table_util::fmt_section_prop(inertia_cm4(v)))
                        .unwrap_or_else(|| "未算定".into()),
                )
                .on_hover_text(r.unavailable_reason.as_deref().unwrap_or(""));
            });
            row.col(|ui| {
                ui.label(format!(
                    "{} / {}",
                    crate::table_util::fmt_section_prop(area_cm2(r.as_y)),
                    crate::table_util::fmt_section_prop(area_cm2(r.as_z))
                ));
            });
            row.col(|ui| {
                ui.label(format!(
                    "{} / {}",
                    r.ry.map(|v| format!("{v:.1}"))
                        .unwrap_or_else(|| "未算定".into()),
                    r.rz.map(|v| format!("{v:.1}"))
                        .unwrap_or_else(|| "未算定".into())
                ));
            });
            row.col(|ui| match (&r.material, r.young) {
                (Some(m), Some(e)) => {
                    crate::table_util::text_cell(ui, &format!("{} ({:.0})", m, e))
                }
                (Some(m), None) => crate::table_util::text_cell(ui, m),
                _ => crate::table_util::muted_cell(ui, "未割当", "材料が割り当てられていません"),
            });
        },
    );
    ui.add_space(4.0);
    ui.colored_label(
        crate::theme::UI_MUTED,
        "A・I・J・As は弾性解析に用いる断面諸量です。断面二次半径 i = √(I/A) は\
         座屈長さ比・細長比の確認用に併記しています。",
    );
}

/// 鋼断面の幅厚比・部材ランク。
fn width_thickness_section(ui: &mut egui::Ui, prep: &PreparationResult) {
    if prep.width_thickness.is_empty() {
        ui.colored_label(
            crate::theme::UI_MUTED,
            "対象となる鋼部材がありません（形状定義を持つ断面が割り当てられた\
             鋼材の部材が対象です）",
        );
        return;
    }
    let rows = &prep.width_thickness;
    crate::table_util::standard_table(
        ui,
        "prep_width_thickness",
        &[
            Col::text("断面"),
            Col::label("用途"),
            Col::name("材料"),
            Col::num("部材数"),
            Col::num("最大幅厚比・径厚比"),
            Col::label("ランク"),
        ],
        rows.len(),
        |row| {
            let r = &rows[row.index()];
            row.col(|ui| {
                crate::table_util::text_cell(ui, &r.section_name);
            });
            row.col(|ui| {
                ui.label(steel_member_use_label(r.member_use));
            });
            row.col(|ui| {
                crate::table_util::text_cell(ui, &r.material);
            });
            row.col(|ui| {
                ui.label(format!("{}", r.n_elements));
            });
            row.col(|ui| {
                match r.max_ratio {
                    Some(v) => ui.label(format!("{:.1}", v)),
                    None => ui.colored_label(crate::theme::UI_MUTED, "—"),
                };
            });
            row.col(|ui| {
                use sepika_app::design::MemberRank;
                match r.rank {
                    Some(rank @ MemberRank::FD) => {
                        ui.colored_label(crate::theme::ERROR_RED, member_rank_label(rank))
                    }
                    Some(rank @ MemberRank::FC) => {
                        ui.colored_label(crate::theme::BEST_YELLOW, member_rank_label(rank))
                    }
                    Some(rank) => ui.label(member_rank_label(rank)),
                    None => ui
                        .colored_label(crate::theme::UI_MUTED, "判定不可")
                        .on_hover_text(
                            r.reason
                                .as_deref()
                                .unwrap_or("対象外または断面寸法が不正です"),
                        ),
                };
            });
        },
    );
    ui.add_space(4.0);
    ui.colored_label(
        crate::theme::UI_MUTED,
        "断面・用途（柱／梁）・鋼種が同じ部材は 1 行にまとめています。ランクは\
         Ds 算定用の幅厚比種別です。円形鋼管柱には径厚比を用います。\
         判定不可の理由はカーソルを重ねて確認できます。筋かいは有効細長比で種別（BA〜BC）を\
         定めるため本表の対象外です。",
    );
}

/// 部材単位の剛性割増し。
fn member_stiffness_section(ui: &mut egui::Ui, prep: &PreparationResult) {
    ui.label(format!(
        "RC矩形柱・梁 ／ 雑壁の曲げ {} ／ せん断 {}",
        prep.rc_frame_stiffness.bending.label(),
        prep.rc_frame_stiffness.shear.label()
    ));
    ui.label(format!(
        "RC柱の軸剛性 ／ {}　完全スリット付き雑壁 ／ {}",
        prep.rc_frame_stiffness.column_area_label(),
        prep.rc_frame_stiffness.slit.label()
    ));
    if !prep.wall_shear_areas_mm2.is_empty() {
        ui.label(format!(
            "耐震壁の面内有効せん断断面積 ／ {}",
            prep.wall_shear_area_method.label()
        ));
        crate::table_util::standard_table(
            ui,
            "prep_wall_shear_area",
            &[Col::id_named("壁要素"), Col::num("開口低減後 As [cm²]")],
            prep.wall_shear_areas_mm2.len(),
            |row| {
                let (elem, area_mm2) = prep.wall_shear_areas_mm2[row.index()];
                row.col(|ui| {
                    ui.label(format!("#{}", elem.0));
                });
                row.col(|ui| {
                    ui.label(format!("{:.2}", area_cm2(area_mm2)));
                });
            },
        );
        ui.separator();
    }
    ui.label(format!(
        "部材剛性の表示対象 {} / 梁要素 {}",
        prep.member_stiffness.len(),
        prep.member_stiffness_candidates
    ));
    ui.add_space(6.0);

    if prep.member_stiffness.is_empty() {
        ui.colored_label(crate::theme::UI_MUTED, "表示対象の梁要素がありません");
        return;
    }

    let rows = &prep.member_stiffness;
    crate::table_util::standard_table(
        ui,
        "prep_member_stiffness",
        &[
            Col::id_named("部材"),
            Col::label("種別"),
            Col::text("断面"),
            Col::name("材料"),
            Col::num("スラブ単独"),
            Col::num("壁上下梁の軸倍率"),
            Col::text("曲げ軸"),
            Col::num("元 I [cm⁴]"),
            Col::num("実効 I [cm⁴]"),
            Col::num("総増大率"),
            Col::num("y変位 I [cm⁴]"),
            Col::num("z変位 I [cm⁴]"),
            Col::num("y変位 As [cm²]"),
            Col::num("z変位 As [cm²]"),
        ],
        rows.len(),
        |row| {
            let r = &rows[row.index()];
            row.col(|ui| {
                ui.label(format!("#{}", r.elem.0));
            });

            row.col(|ui| {
                ui.label(member_kind_label(r.kind));
            });
            row.col(|ui| {
                ui.label(&r.section_name);
            });
            row.col(|ui| {
                crate::table_util::text_cell(ui, &r.material);
            });
            row.col(|ui| {
                label_factor(ui, r.slab_factor);
            });
            row.col(|ui| {
                label_factor(ui, r.wall_girder_axial_factor);
            });
            row.col(|ui| {
                let axis = r.inertia_label();
                if r.wall_composite {
                    ui.label(format!("{axis}（一体断面）"));
                } else {
                    ui.label(axis);
                }
            });
            row.col(|ui| {
                ui.label(format!("{:.0}", inertia_cm4(r.section_inertia)));
            });
            row.col(|ui| {
                ui.label(
                    r.effective_inertia
                        .map(|v| format!("{:.0}", inertia_cm4(v)))
                        .unwrap_or_else(|| "未算定".into()),
                );
            });
            row.col(|ui| {
                if let Some(ratio) = r.inertia_ratio() {
                    ui.label(format!("{ratio:.2} 倍"));
                } else {
                    ui.colored_label(crate::theme::UI_MUTED, "—");
                }
            });
            for (values, scale) in [(r.flexural_inertia_mm4, 1e-4), (r.shear_areas_mm2, 1e-2)] {
                for k in 0..2 {
                    row.col(|ui| {
                        ui.label(
                            values.map_or_else(|| "—".into(), |v| format!("{:.2}", v[k] * scale)),
                        );
                    });
                }
            }
        },
    );
    ui.add_space(4.0);
    ui.colored_label(
        crate::theme::UI_MUTED,
        "「スラブ単独」は 矩形RC大梁のスラブ取付き指定による強軸曲げの倍率です。\
         「実効 I」は表示した曲げ軸について解析に用いる値です。\
         壁上下梁の一体断面では、壁面内の曲げ軸を表示します。y・z変位は部材の局所方向です。",
    );
}

/// 増大率のセル。1.0（割増しなし）は淡色、大きい倍率は強調する。
fn label_factor(ui: &mut egui::Ui, factor: f64) {
    if factor <= 1.0 {
        ui.colored_label(crate::theme::UI_MUTED, "1.00");
    } else if factor >= 10.0 {
        ui.colored_label(crate::theme::BEST_YELLOW, format!("{:.0} 倍", factor));
    } else {
        ui.label(format!("{:.3}", factor));
    }
}

/// 荷重ケースの集計。
fn loads_section(ui: &mut egui::Ui, prep: &PreparationResult) {
    if !prep.beam_upstands.is_empty() {
        ui.label("床板下面までの梁嵩上げ（床板・材料・左右・作用区間別）");
        crate::table_util::standard_table(
            ui,
            "prep_beam_upstands",
            &[
                Col::num("梁"),
                Col::num("床板ID"),
                Col::num("材料ID"),
                Col::num("側"),
                Col::num("始端 [mm]"),
                Col::num("終端 [mm]"),
                Col::num("体積 [m³]"),
                Col::num("設計重量 [kN]"),
                Col::num("物理質量 [t]"),
            ],
            prep.beam_upstands.len(),
            |row| {
                let s = &prep.beam_upstands[row.index()];
                let beam = match s.beam {
                    sepika_app::model::SupportMemberId::Primary(id) => format!("大梁 {}", id.0),
                    sepika_app::model::SupportMemberId::Secondary(id) => format!("小梁 {}", id.0),
                };
                for value in [
                    beam,
                    s.slab.0.to_string(),
                    s.material.0.to_string(),
                    if s.side == 0 { "左" } else { "右" }.to_string(),
                    format!("{:.1}", s.interval_mm[0]),
                    format!("{:.1}", s.interval_mm[1]),
                    format!("{:.6}", volume_m3(s.volume_mm3)),
                    format!("{:.4}", force_kn(s.design_weight_n)),
                    format!("{:.6}", s.physical_mass_t),
                ] {
                    row.col(|ui| {
                        ui.label(value);
                    });
                }
            },
        );
        ui.add_space(4.0);
    }
    if !prep.girder_self_weights.is_empty() {
        ui.label("矩形RC大梁の自重内訳（仕上げ・付加重量を除く）");
        crate::table_util::standard_table(
            ui,
            "prep_girder_self_weights",
            &[
                Col::num("部材ID"),
                Col::num("梁本体 [kN]"),
                Col::num("床板重複控除 [kN]"),
                Col::num("嵩上げ加算 [kN]"),
                Col::num("合計 [kN]"),
            ],
            prep.girder_self_weights.len(),
            |row| {
                let w = &prep.girder_self_weights[row.index()];
                row.col(|ui| {
                    ui.label(w.element.0.to_string());
                });
                for n in prep.girder_weights_n(w) {
                    row.col(|ui| {
                        ui.label(format!("{:.2}", force_kn(n)));
                    });
                }
            },
        );
        ui.add_space(4.0);
    }
    if prep.load_cases.is_empty() {
        ui.colored_label(crate::theme::UI_MUTED, "荷重ケースがありません");
        return;
    }
    let rows = &prep.load_cases;
    crate::table_util::standard_table(
        ui,
        "prep_load_cases",
        &[
            Col::name("荷重ケース"),
            Col::label("種別"),
            Col::num("節点荷重数"),
            Col::num("部材荷重数"),
            Col::num("ΣFx [kN]"),
            Col::num("ΣFy [kN]"),
            Col::num("ΣFz [kN]"),
        ],
        rows.len(),
        |row| {
            let r = &rows[row.index()];
            let empty = r.n_nodal == 0 && r.n_member == 0;
            row.col(|ui| {
                crate::table_util::text_cell(ui, &r.name);
            });
            row.col(|ui| {
                ui.label(load_case_kind_label(r.kind));
            });
            row.col(|ui| {
                ui.label(format!("{}", r.n_nodal));
            });
            row.col(|ui| {
                ui.label(format!("{}", r.n_member));
            });
            for force in &r.sum_force {
                row.col(|ui| {
                    let text = format!("{:.1}", force_kn(*force));
                    if empty {
                        ui.colored_label(crate::theme::UI_MUTED, text);
                    } else {
                        ui.label(text);
                    }
                });
            }
        },
    );
    ui.add_space(4.0);
    ui.colored_label(
        crate::theme::UI_MUTED,
        "ΣF は節点荷重と部材荷重（分布荷重は合力）を全体座標系で積算した外力の総和です。\
         鉛直下向きが負のため、重力系のケースでは ΣFz が負値になります。",
    );
}
