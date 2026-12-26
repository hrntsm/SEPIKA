//! 右ドック ①準備計算。

use super::*;
use crate::table_util::Col;
use sepika_app::units::{to_display, to_internal};

fn additional_wall_fields(
    ui: &mut egui::Ui,
    model: &sepika_app::model::Model,
    w: &mut sepika_app::model::AdditionalWall,
) {
    for (label, coords) in [("始点", &mut w.start_mm), ("終点", &mut w.end_mm)] {
        ui.horizontal_wrapped(|ui| {
            ui.label(label);
            for (axis, x) in ["X", "Y"].into_iter().zip(coords) {
                ui.add(egui::DragValue::new(x).prefix(axis).suffix(" mm"));
            }
        });
    }
    ui.add(
        egui::DragValue::new(&mut w.thickness_mm)
            .prefix("厚さ ")
            .suffix(" mm"),
    );
    wall_stiffness_fields(ui, model, &mut w.stiffness);
}

fn wall_stiffness_fields(
    ui: &mut egui::Ui,
    model: &sepika_app::model::Model,
    basis: &mut sepika_app::model::WallStiffnessBasis,
) {
    use sepika_app::model::{FrameSectionUse, WallStiffnessBasis};
    let mut direct = matches!(basis, WallStiffnessBasis::UnitArea { .. });
    if ui
        .checkbox(&mut direct, "単位断面積当たりの剛性を直接指定")
        .changed()
    {
        *basis = if direct {
            WallStiffnessBasis::UnitArea { n_per_mm3: 0. }
        } else {
            WallStiffnessBasis::Column {
                element: sepika_app::ids::ElemId(u32::MAX),
                factor: 1.,
            }
        };
    }
    match basis {
        WallStiffnessBasis::UnitArea { n_per_mm3 } => {
            ui.add(
                egui::DragValue::new(n_per_mm3)
                    .speed(0.001)
                    .suffix(" N/mm³"),
            );
        }
        WallStiffnessBasis::Column { element, factor } => {
            let title = if element.0 == u32::MAX {
                "基準柱を選択".into()
            } else {
                format!("基準柱 {}", element.0)
            };
            egui::ComboBox::from_id_salt("column")
                .selected_text(title)
                .show_ui(ui, |ui| {
                    for e in &model.elements {
                        if model
                            .element_section(e)
                            .is_some_and(|s| s.frame_use == Some(FrameSectionUse::Column))
                        {
                            if let Some(n) = e.nodes.first().and_then(|id| model.node(*id)) {
                                let [x, y, z] = n.coord;
                                ui.selectable_value(
                                    element,
                                    e.id,
                                    format!("柱 {}  ({x}, {y}, {z})", e.id.0),
                                );
                            }
                        }
                    }
                });
            ui.add(
                egui::DragValue::new(factor)
                    .speed(0.05)
                    .prefix("倍率 n ")
                    .range(1.0..=f64::MAX),
            );
        }
    }
    ui.separator();
}

fn standard_floor_load_to_display(value_n_per_mm2: f64) -> f64 {
    to_display::area_load_kn_per_m2(value_n_per_mm2)
}

fn standard_floor_load_to_internal(value_kn_per_m2: f64) -> f64 {
    to_internal::area_load_kn_per_m2(value_kn_per_m2)
}

fn story_level_field(ui: &mut egui::Ui, id: egui::Id, value: &mut Option<f64>) -> bool {
    let mut text = ui
        .data(|d| d.get_temp::<String>(id))
        .unwrap_or_else(|| value.map(|v| v.to_string()).unwrap_or_default());
    let response = ui.add(
        egui::TextEdit::singleline(&mut text)
            .id(id)
            .hint_text("未設定")
            .desired_width(ui.available_width()),
    );
    if response.has_focus() {
        ui.data_mut(|d| d.insert_temp(id, text.clone()));
    }
    if response.lost_focus() {
        ui.data_mut(|d| d.remove::<String>(id));
        let parsed = if text.trim().is_empty() {
            Some(None)
        } else {
            text.trim().parse::<f64>().ok().map(Some)
        };
        if let Some(parsed) = parsed {
            if *value != parsed {
                *value = parsed;
                return true;
            }
        }
    }
    false
}

fn story_table_columns() -> [Col<'static>; 12] {
    [
        Col::label("階名"),
        Col::num("FL [mm]"),
        Col::num("ΔSL [mm]"),
        Col::num("SL [mm]"),
        Col::num("FL間 [mm]"),
        Col::num("SL間 [mm]"),
        Col::num("節点数"),
        Col::label("構造"),
        Col::wide_num("標準床 [kN/m²]").hover("DL / 床 / 小梁 / 大梁 / 地震の順"),
        Col::wide_num("W [kN]").hover(
            "地震用重量。編集すると確定値として固定され、\
             準備計算で再生成しても上書きされません（undo 可）",
        ),
        Col::wide_num("種別"),
        Col::actions_n(2),
    ]
}

impl App {
    /// 右ドック「① 準備計算」パネル：解析条件の入力・階の定義と、準備計算の実行。
    ///
    /// 一貫計算の手順（① 解析入力を確定 → ② 解く）のうち ① を担う。実行すると
    /// 階の定義・剛域・荷重ケース（DL/LL/EX/EY/WX/WY）が確定する。② は
    /// [`App::static_panel`] ほか各解析パネル。
    pub(crate) fn preparation_panel(&mut self, ui: &mut egui::Ui) {
        crate::theme::panel_heading(ui, "① 準備計算", "条件・実行結果");
        for diagnostic in self.session.state().model.story_level_diagnostics() {
            ui.colored_label(crate::theme::WARN_TEXT, diagnostic);
        }
        ui.separator();

        let running = self.session.state().scoped.job.is_some();
        self.preparation_section(ui, running);
    }
    /// 準備計算（① 解析前の前処理）のセクション一式。
    ///
    /// 実行ボタン・結果ステータスに続けて、準備計算が使う入力
    /// （地震力の算定諸元・計算条件）と、その成果である
    /// 階の定義を並べる。地震力の諸元をここへ置くのは、これが
    /// EX/EY の荷重ケースを決める準備計算の入力だからである。
    fn preparation_section(&mut self, ui: &mut egui::Ui, running: bool) {
        ui.horizontal_wrapped(|ui| {
            if ui
                .add_enabled(
                    !running,
                    egui::Button::new("🛠 準備計算 実行").fill(crate::theme::UI_ACTION),
                )
                .on_hover_text(
                    "解析前の前処理（階の定義・剛域の算定・床荷重/自重/積載の集計・\
                     地震力(Ai分布)の算定・荷重ケース DL/LL/EX/EY の生成・\
                     モデル整合性チェック）を実行し、結果を下ドック「準備計算」タブに表示します",
                )
                .clicked()
            {
                self.run_preparation();
                self.ui.view.bottom_dock_open = true;
                self.ui.view.bottom_tab = BottomTab::Preparation;
            }
            if ui
                .button("📋 結果を表示")
                .on_hover_text("下ドックの「準備計算」タブを開きます")
                .clicked()
            {
                self.ui.view.bottom_dock_open = true;
                self.ui.view.bottom_tab = BottomTab::Preparation;
            }
        });
        match self.session.state().scoped.preparation.as_ref() {
            _ if self.session.state().scoped.staleness.preparation_stale => ui.colored_label(
                crate::theme::WARN_TEXT,
                "⚠ 準備計算が未実行、またはモデル編集により古くなっています。",
            ),
            Some(p) if !p.is_ready() => ui.colored_label(
                crate::theme::ERROR_RED,
                format!(
                    "⛔ 準備計算: 整合性チェックにエラー {} 件（解析前に解消してください）",
                    p.diag_errors
                ),
            ),
            Some(p) => ui.colored_label(
                crate::theme::GOOD_GREEN,
                format!(
                    "✅ 準備計算 済（階 {} ・剛域 {} 部材・警告 {} 件）",
                    p.stories.len(),
                    p.rigid_zone_member_count(),
                    p.diag_warnings
                ),
            ),
            None => ui.colored_label(crate::theme::UI_MUTED, "準備計算: 未実行"),
        };
        ui.add_space(6.0);

        self.seismic_condition_section(ui);
        ui.add_space(6.0);
        self.member_modeling_section(ui);
        ui.add_space(6.0);
        egui::CollapsingHeader::new("偏心率・剛性率").show(ui, |ui| {
            self.irregularity_fields(ui);
        });
        self.calc_condition_section(ui);
        ui.add_space(6.0);
        self.stories_section(ui);
    }

    fn irregularity_fields(&mut self, ui: &mut egui::Ui) {
        let model = &self.session.state().model;
        let mut settings = model.stress_cfg.irregularity.clone();
        ui.checkbox(
            &mut settings.ordinary_eccentricity,
            "偏心率に通常解析を使用",
        );
        use sepika_app::model::GravityCenter;
        ui.label("偏心率の重心位置");
        egui::ComboBox::from_id_salt("gravity_center")
            .selected_text(settings.gravity_center.label())
            .show_ui(ui, |ui| {
                for value in [
                    GravityCenter::AiResultant,
                    GravityCenter::Columns,
                    GravityCenter::ColumnsAndWalls,
                ] {
                    ui.selectable_value(&mut settings.gravity_center, value, value.label());
                }
            });
        if settings.gravity_center != GravityCenter::AiResultant {
            ui.label("標準DL＋架構用LLの圧縮力で評価します。");
        }
        ui.checkbox(
            &mut settings.mean_column_drift,
            "剛性率に通常解析の柱平均層間変形角を使用",
        );
        ui.checkbox(
            &mut settings.use_added_only,
            "雑壁考慮のみ採用（オフは無視と比較し不利側）",
        );
        ui.label("変更により必要耐力が低下する場合があります。");
        ui.label("変更後は準備計算とEX・EYを再実行してください。");
        ui.separator();
        use sepika_app::model::{AdditionalWall, WallStiffnessBasis};
        let layers = model.layers();
        ui.collapsing("開口間の方立て壁（自動認識）", |ui| {
            ui.label("上下梁に連続する区間を層ごとに一括加算します。重量は壁版に含まれます。");
            let piers = sepika_app::design::opening_piers(model);
            if piers.is_empty() {
                ui.label("対象区間なし");
            }
            for layer in &layers {
                let mut enabled = settings.opening_piers.contains_key(&layer.top);
                let count = piers.iter().filter(|p| p.story == layer.top).count();
                if count == 0 && !enabled {
                    continue;
                }
                ui.push_id(("opening_piers", layer.top.0), |ui| {
                    if ui
                        .checkbox(&mut enabled, format!("{}の{}区間を加算", layer.name, count))
                        .changed()
                    {
                        if enabled {
                            settings.opening_piers.insert(
                                layer.top,
                                WallStiffnessBasis::Column {
                                    element: sepika_app::ids::ElemId(u32::MAX),
                                    factor: 1.,
                                },
                            );
                        } else {
                            settings.opening_piers.remove(&layer.top);
                        }
                    }
                    for p in piers.iter().filter(|p| p.story == layer.top) {
                        let [x, y] = p.start_mm;
                        let [u, v] = p.end_mm;
                        ui.label(format!(
                            "壁版 {}  ({x}, {y}) → ({u}, {v})  厚さ {} mm",
                            p.plate.0, p.thickness_mm
                        ));
                    }
                    if let Some(basis) = settings.opening_piers.get_mut(&layer.top) {
                        wall_stiffness_fields(ui, model, basis);
                    }
                });
            }
        });
        ui.label("手入力の雑壁区間（層指標専用）");
        ui.label("重量は別途確認してください。自動加算と重なる区間や、既に剛性を算入した区間を除いてください。");
        let mut remove = None;
        for (i, w) in settings.walls.iter_mut().enumerate() {
            ui.push_id(("additional_wall", i), |ui| {
                ui.horizontal_wrapped(|ui| {
                    ui.strong(format!("雑壁 {}", i + 1));
                    let layer = layers
                        .iter()
                        .find(|l| l.top == w.story)
                        .map_or("層未指定", |l| l.name.as_str());
                    egui::ComboBox::from_id_salt("layer")
                        .selected_text(layer)
                        .show_ui(ui, |ui| {
                            for l in &layers {
                                ui.selectable_value(&mut w.story, l.top, &l.name);
                            }
                        });
                    if ui.button("削除").clicked() {
                        remove = Some(i);
                    }
                });
                additional_wall_fields(ui, model, w);
            });
        }
        if let Some(index) = remove {
            settings.walls.remove(index);
        }
        if let Some(layer) = layers.first() {
            if ui.button("＋ 雑壁区間を追加").clicked() {
                settings.walls.push(AdditionalWall {
                    story: layer.top,
                    start_mm: [0.; 2],
                    end_mm: [0.; 2],
                    thickness_mm: 0.,
                    stiffness: WallStiffnessBasis::Column {
                        element: sepika_app::ids::ElemId(u32::MAX),
                        factor: 1.,
                    },
                });
            }
        }
        if settings != model.stress_cfg.irregularity {
            self.apply_model_edit(Box::new(sepika_app::edit::SetIrregularity(settings)));
        }
    }

    /// 部材のモデル化（建物一律）。解析条件ではなく「部材をどう解くか」の設定で、
    /// 変更した時点でモデルへ反映される（準備計算の実行を待たない）。剛性が変わる
    /// ため、変更すると結果は陳腐化する（`staleness.mark_edited`）。
    fn member_modeling_section(&mut self, ui: &mut egui::Ui) {
        egui::CollapsingHeader::new("部材のモデル化")
            .default_open(false)
            .id_salt("as_member_modeling")
            .show(ui, |ui| {
                use sepika_app::model::GirderTorsionMode;
                let mut release =
                    self.session.state().model.girder_torsion == GirderTorsionMode::ReleaseIEnd;
                let resp = ui
                    .checkbox(&mut release, "部材 i 端のねじりをピン（梁・柱）")
                    .on_hover_text(
                        "日本の一貫計算の通例に合わせ、線材（梁要素。柱を含む）の i 端の\
                     ねじれ回転をピンとしてモデル化します。ねじりは材長方向に一定のため、\
                     解放した部材は全長で Mx=0 になります。\
                     ただし、ねじりを解放すると材軸まわりの回転が拘束されなくなる節点を\
                     持つ部材（一直線に並ぶ部材だけが集まる中間節点・片持ち先端など）は、\
                     剛性行列が特異になるため自動的に対象外とし、ねじり剛性を保持します。\
                     対象外になった部材は準備計算の結果タブで確認できます。",
                    );
                if resp.changed() {
                    let mode = if release {
                        GirderTorsionMode::ReleaseIEnd
                    } else {
                        GirderTorsionMode::Keep
                    };
                    self.apply_model_edit(Box::new(sepika_app::edit::SetGirderTorsion { mode }));
                }
                ui.colored_label(
                    crate::theme::UI_MUTED,
                    "OFF にすると全部材でねじり剛性 GJ/L を保持します。",
                );

                ui.add_space(6.0);
                use sepika_app::model::{MiscWallBending, RcFrameShearArea, WallShearAreaMethod};
                let current = self.session.state().model.stress_cfg.rc_frame_stiffness;
                let mut settings = current;
                ui.label("RC矩形柱・梁の雑壁による曲げ剛性増大");
                egui::ComboBox::from_id_salt("misc_wall_bending")
                    .selected_text(settings.bending.label())
                    .show_ui(ui, |ui| {
                        for value in [MiscWallBending::Composite, MiscWallBending::OriginalDepth] {
                            ui.selectable_value(&mut settings.bending, value, value.label());
                        }
                    });
                ui.label("RC矩形柱・梁のせん断有効断面積");
                egui::ComboBox::from_id_salt("rc_frame_shear")
                    .selected_text(settings.shear.label())
                    .show_ui(ui, |ui| {
                        for value in [RcFrameShearArea::StrainEnergy, RcFrameShearArea::BareRectangle] {
                            ui.selectable_value(&mut settings.shear, value, value.label());
                        }
                    });
                ui.checkbox(&mut settings.exclude_wings_from_column_area, "RC柱の軸剛性から袖壁を除く")
                    .on_hover_text("柱の軸力が小さくなる場合があります。曲げ・せん断と梁の軸剛性には影響しません。");
                use sepika_app::model::SlitStiffness;
                ui.label("完全スリット付き雑壁の面内剛性");
                egui::ComboBox::from_id_salt("slit_stiffness")
                    .selected_text(settings.slit.label())
                    .show_ui(ui, |ui| {
                        for value in [SlitStiffness::Jsca, SlitStiffness::WeightOnly] {
                            ui.selectable_value(&mut settings.slit, value, value.label());
                        }
                    });
                ui.label(match settings.slit {
                    SlitStiffness::Jsca => "袖壁や式の適用外は部材表で倍率を指定してください。JSCA式が剛性を過大評価する場合があります。",
                    SlitStiffness::WeightOnly => "部材別の入力も無効です。地震時に負担応力が小さくなる場合があります。",
                });
                if settings != current {
                    self.apply_model_edit(Box::new(sepika_app::edit::SetRcFrameStiffness { settings }));
                }
                if settings != Default::default() {
                    ui.colored_label(crate::theme::UI_MUTED, "略算では部材の負担応力が小さくなる場合があります。");
                }
                ui.add_space(6.0);
                use sepika_app::model::RcColumnRankMethod;
                let current = self.session.state().model.stress_cfg.rc_column_rank_method;
                let mut method=current;
                ui.label("RC柱の部材種別に用いる内法高さ・せい");
                egui::ComboBox::from_id_salt("rc_column_rank_method").selected_text(method.label()).show_ui(ui, |ui| {
                    for value in [RcColumnRankMethod::ColumnSide,RcColumnRankMethod::OpeningEnvelope] {
                        ui.selectable_value(&mut method,value,value.label());
                    }
                });
                if method!=current {
                    self.apply_model_edit(Box::new(sepika_app::edit::SetRcColumnRankMethod(method)));
                }
                match method {
                    RcColumnRankMethod::ColumnSide=>ui.label("柱に近い開口を使い、左右の袖壁を別々に圧縮側として厳しい側を採用します。"),
                    RcColumnRankMethod::OpeningEnvelope=>ui.colored_label(crate::theme::WARN_TEXT,"照合用。包絡開口と柱本体のせいでは短柱の影響を過小評価する場合があります。"),
                };
                ui.add_space(6.0);
                use sepika_app::model::RcWingShearMethod;
                let current = self.session.state().model.stress_cfg.rc_wing_shear_method;
                let mut method = current;
                ui.label("袖壁付き柱の部材種別に用いる平均せん断応力度");
                egui::ComboBox::from_id_salt("rc_wing_shear_method")
                    .selected_text(method.label())
                    .show_ui(ui, |ui| {
                        for value in [RcWingShearMethod::GrossArea, RcWingShearMethod::Amplified] {
                            ui.selectable_value(&mut method, value, value.label());
                        }
                    });
                if method != current {
                    self.apply_model_edit(Box::new(sepika_app::edit::SetRcWingShearMethod(method)));
                }
                ui.label("ΣAは柱本体と構面内の対象袖壁の合計断面積です。内法高さ・せいの設定とは独立です。");
                ui.add_space(6.0);
                use sepika_app::model::RcColumnShearMethod;
                let current = self.session.state().model.stress_cfg.rc_column_shear_method;
                let mut method = current;
                ui.label("矩形RC柱の終局せん断耐力・せん断破壊防止");
                egui::ComboBox::from_id_salt("rc_column_shear_method")
                    .selected_text(method.label())
                    .show_ui(ui, |ui| {
                        for value in [RcColumnShearMethod::Evaluation, RcColumnShearMethod::PrimaryYield] {
                            ui.selectable_value(&mut method, value, value.label());
                        }
                    });
                if method != current {
                    self.apply_model_edit(Box::new(sepika_app::edit::SetRcColumnShearMethod(method)));
                }
                ui.add_space(6.0);
                use sepika_app::model::{BoxShearArea, SteelShearCombination};
                let current = self.session.state().model.stress_cfg.steel_shear_combination;
                let mut method = current;
                ui.label("鋼柱・鋼梁と接合部パネルの二方向せん断");
                for value in [SteelShearCombination::Vector, SteelShearCombination::AbsoluteSum] {
                    ui.radio_value(&mut method, value, value.label());
                }
                ui.small("対称H形鋼・角形鋼管・一般断面の柱と梁、正方形等厚の接合部パネルに適用します。ベクトル和では局部のせん断応力度を過小評価する場合があります。");
                if method != current {
                    self.apply_model_edit(Box::new(sepika_app::edit::SetSteelShearCombination(method)));
                }
                ui.add_space(6.0);
                let current = self.session.state().model.stress_cfg.box_shear_area;
                let mut method=current;
                ui.label("角形鋼管の許容せん断用断面");
                ui.radio_value(&mut method, BoxShearArea::Straight,"隅角を除く直線部2面");
                ui.radio_value(&mut method, BoxShearArea::Clear,"内法2面（隅角を含む場合に検定比が低下）");
                if method!=current{
                    self.apply_model_edit(Box::new(sepika_app::edit::SetBoxShearArea(method)));
                }
                ui.add_space(6.0);
                let current = self.session.state().model.stress_cfg.wall_shear_area_method;
                let mut method = current;
                ui.label("耐震壁の面内有効せん断断面積");
                egui::ComboBox::from_id_salt("wall_shear_area_method")
                    .selected_text(method.label())
                    .show_ui(ui, |ui| {
                        for value in [WallShearAreaMethod::StrainEnergy, WallShearAreaMethod::RectangularPlate] {
                            ui.selectable_value(&mut method, value, value.label());
                        }
                    });
                if method != current {
                    self.apply_model_edit(Box::new(sepika_app::edit::SetWallShearAreaMethod { method }));
                }
                ui.colored_label(crate::theme::UI_MUTED, match method {
                    WallShearAreaMethod::StrainEnergy => "既定。壁板と側柱の重なりを除いた断面で計算します。",
                    WallShearAreaMethod::RectangularPlate => "壁厚 × 壁長 ÷ 1.2 に開口低減率を乗じます。壁の負担せん断力が小さくなる場合があります。",
                });
                ui.add_space(6.0);
                use sepika_app::model::PanelZoneMode;
                let mut panel = self.session.state().model.panel_zone.is_enabled();
                let resp = ui
                    .checkbox(&mut panel, "仕口パネルをモデル化（柱梁接合部）")
                    .on_hover_text(
                        "S 造の柱梁接合部に仕口パネルを設け、接合部の\
                     せん断変形を解析へ反映します。パネルを設けた節点はせん断変形角\
                     γX・γY の 2 自由度を追加で持ち、取り付く部材はパネル寸法分だけ\
                     離れた位置（柱フェース・梁フェース）で接合します。\
                     RC の接合部は仕口パネルの対象外です。\
                     生成されたパネルは準備計算の結果タブで確認できます。",
                    );
                if resp.changed() {
                    let mode = if panel {
                        PanelZoneMode::Model
                    } else {
                        PanelZoneMode::None
                    };
                    self.apply_model_edit(Box::new(sepika_app::edit::SetPanelZoneMode { mode }));
                }
                ui.colored_label(
                    crate::theme::UI_MUTED,
                    "OFF にすると接合部を剛節点として扱います（パネルのせん断変形を\
                     考慮しません）。柱梁接合部の断面算定は、この設定によらず常に行います。",
                );

                ui.add_space(6.0);
                let mut enabled = self.session.state().model.stress_cfg.consider_rigid_zones;
                let changed = ui.checkbox(&mut enabled, "剛域を考慮する").changed();
                ui.label(
                    "剛域長を剛性と荷重応答に反映します。OFFでも仕口パネルの偏心は保持します。",
                );
                let mut consider = self
                    .session
                    .state()
                    .model
                    .stress_cfg
                    .rigid_zone_consider_walls;
                let resp = ui
                    .checkbox(&mut consider, "剛域の算定で壁を考慮する")
                    .on_hover_text(
                        "剛域長 λ = 節点から部材フェースまでの距離 − 部材せい/4 の\
                     「部材フェース」「部材せい」に、取り付く壁を含めた寸法を用います\
                     （柱には袖壁、梁には腰壁・垂壁）。両側に取り付く壁の長さが異なる\
                     場合は長い方を基準にします。対象は現場打ちコンクリート壁で厚さ\
                     100mm 以上のもので、耐震壁・雑壁を問いません。",
                    );
                let mut full_span_girder_loads = self.session.state().model.stress_cfg.full_span_girder_loads;
                let load_changed = ui.checkbox(&mut full_span_girder_loads, "大梁の荷重項を節点間全長で算定する")
                    .on_hover_text("弾性解析とCMQ図で大梁の荷重換算だけ剛域を除きます。剛性の剛域は保持します。RC大梁端の設計曲げは鉛直時を節点、地震時を柱面で採用します。")
                    .changed();
                if changed || resp.changed() || load_changed {
                    self.apply_model_edit(Box::new(sepika_app::edit::SetRigidZones {
                        enabled,
                        consider_walls: consider,
                        full_span_girder_loads,
                    }));
                }
                ui.colored_label(
                    crate::theme::UI_MUTED,
                    "OFF にすると部材の原断面だけで剛域を算定します。\
                     RC 接合部は方向別に算定します。鉄骨柱脚は RC 基礎梁上端までを剛域とします。",
                );
                ui.collapsing("部材別の剛域長", |ui| {
                    use sepika_app::model::{ElementKind, ZoneSource};
                    ui.label("局所 y・z は変位方向です。自動値は準備計算で更新します。");
                    let mut edit = None;
                    let model = &self.session.state().model;
                    let members: Vec<_> = model
                        .elements
                        .iter()
                        .filter(|e| e.kind == ElementKind::Beam)
                        .collect();
                    egui::ScrollArea::vertical().max_height(260.).show_rows(
                        ui,
                        ui.spacing().interact_size.y * 2. + ui.spacing().item_spacing.y,
                        members.len(),
                        |ui, range| {
                            for index in range {
                                let member = members[index];
                                let mut zone = member.rigid_zone;
                                let mut z = zone.local_z_lengths_mm();
                                let mut changed = false;
                                for (end, (source, y)) in [
                                    (&mut zone.source_i, &mut zone.length_i),
                                    (&mut zone.source_j, &mut zone.length_j),
                                ]
                                .into_iter()
                                .enumerate()
                                {
                                    ui.push_id((member.id.0, end), |ui| {
                                        ui.horizontal(|ui| {
                                            ui.label(format!(
                                                "#{} {}",
                                                member.id.0,
                                                ["i", "j"][end]
                                            ));
                                            let mut manual = *source == ZoneSource::Manual;
                                            if ui
                                                .checkbox(
                                                    &mut manual,
                                                    if *source == ZoneSource::RequiresManual {
                                                        "要手動"
                                                    } else {
                                                        "手動"
                                                    },
                                                )
                                                .changed()
                                            {
                                                *source = if manual {
                                                    ZoneSource::Manual
                                                } else {
                                                    ZoneSource::Auto
                                                };
                                                changed = true;
                                            }
                                            for (axis, v) in [("y ", y), ("z ", &mut z[end])] {
                                                changed |= ui
                                                    .add_enabled(
                                                        manual,
                                                        egui::DragValue::new(v)
                                                            .prefix(axis)
                                                            .suffix(" mm")
                                                            .range(0.0..=f64::MAX),
                                                    )
                                                    .changed();
                                            }
                                        })
                                    });
                                }
                                if changed {
                                    zone.local_z_mm = Some(z);
                                    edit = Some(sepika_app::edit::SetMemberRigidZone {
                                        elem: member.id,
                                        zone,
                                    });
                                }
                            }
                        },
                    );
                    if let Some(edit) = edit {
                        self.apply_model_edit(Box::new(edit));
                    }
                });
            });
    }

    /// 地震力（Ai 分布）の算定諸元。準備計算が EX/EY 荷重ケースを組み立てる入力。
    fn seismic_condition_section(&mut self, ui: &mut egui::Ui) {
        let mut cfg = self.session.state().analysis_cfg;
        egui::CollapsingHeader::new("地震力の条件 (Ai 分布)")
            .default_open(true)
            .id_salt("as_seismic_cfg")
            .show(ui, |ui| {
                ui.colored_label(
                    crate::theme::UI_MUTED,
                    "準備計算で水平力を算定し、荷重ケース EX・EY へ反映します。",
                );
                ui.horizontal_wrapped(|ui| {
                    ui.label("T算定:");
                    ui.selectable_value(
                        &mut cfg.ai_mode,
                        AiMode::SemiPrecise,
                        "固有値（地震力未対応）",
                    )
                    .on_hover_text("参考周期。告示1793号第2ただし書の適用証拠・採用Rt下限の検証は未対応のため、標準EX/EYは生成しません");
                    ui.selectable_value(
                        &mut cfg.ai_mode,
                        AiMode::Approx,
                        "略算",
                    )
                    .on_hover_text("T = h(0.02 + 0.01α) の略算式");
                });
                ui.horizontal_wrapped(|ui| {
                    ui.label("Z:");
                    ui.add(
                        egui::DragValue::new(&mut cfg.z)
                            .speed(0.05)
                            .range(0.7..=1.0),
                    )
                    .on_hover_text(
                        "地震地域係数 Z（昭55建告1793号 第1の表）。建設地の値を入力します。地域の根拠は利用者が確認してください",
                    );
                    ui.label("地盤:");
                    use sepika_app::analysis::SoilClass;
                    for (label, soil) in [
                        ("第一種", SoilClass::I),
                        ("第二種", SoilClass::II),
                        ("第三種", SoilClass::III),
                    ] {
                        ui.selectable_value(&mut cfg.soil, soil, label);
                    }
                    ui.label("C0:");
                    ui.add(
                        egui::DragValue::new(&mut cfg.c0)
                            .speed(0.05)
                            .range(0.05..=1.0),
                    );
                });
            });
        self.commit_analysis_settings(cfg);
    }

    /// 計算条件（質量方式・並列スレッド数）。いずれも準備計算の実行時に
    /// モデルへ反映される、または解析全体に共通で効く設定。
    fn calc_condition_section(&mut self, ui: &mut egui::Ui) {
        let mut cfg = self.session.state().analysis_cfg;
        egui::CollapsingHeader::new("計算条件")
            .default_open(false)
            .id_salt("as_calc_cfg")
            .show(ui, |ui| {
                use sepika_app::model::RcWallShearMethod;
                let previous = self.session.state().model.stress_cfg.rc_wall_shear_method;
                let mut method = previous;
                ui.horizontal_wrapped(|ui| {
                    ui.label("RC壁の終局せん断耐力:");
                    egui::ComboBox::from_id_salt("rc_wall_shear_method")
                        .selected_text(method.label())
                        .show_ui(ui, |ui| {
                            for value in [
                                RcWallShearMethod::ArakawaMin,
                                RcWallShearMethod::ArakawaMean,
                            ] {
                                ui.selectable_value(&mut method, value, value.label());
                            }
                        });
                });
                self.session.set_rc_wall_shear_method(method);

                ui.horizontal_wrapped(|ui| {
                    use sepika_app::model::MassMethod;
                    ui.label("質量方式:");
                    egui::ComboBox::from_id_salt("mass_method")
                        .selected_text(match cfg.mass_method {
                            MassMethod::CorrectedLumped => "補正質点（既定）",
                            MassMethod::LumpedOnly => "質点のみ",
                        })
                        .show_ui(ui, |ui| {
                            ui.selectable_value(
                                &mut cfg.mass_method,
                                MassMethod::CorrectedLumped,
                                "補正質点（既定）",
                            );
                            ui.selectable_value(
                                &mut cfg.mass_method,
                                MassMethod::LumpedOnly,
                                "質点のみ",
                            );
                        })
                        .response
                        .on_hover_text(
                            "準備計算の実行時にモデルへ反映される。\
                             固有値・時刻歴・精算周期の質量に共通で効く。",
                        );
                });
                ui.horizontal_wrapped(|ui| {
                    ui.label("並列スレッド数:");
                    ui.add(egui::DragValue::new(&mut cfg.threads).range(0..=256));
                });
                ui.colored_label(
                    crate::theme::UI_MUTED,
                    "0=自動(全コア) / 1=単一スレッド(結果の完全再現) / n=固定",
                );
            });
        self.commit_analysis_settings(cfg);
    }

    /// 階名・FL・ΔSL を明示して階を追加する（所属節点・重量は
    /// 準備計算が埋める）。既定の階レベルは最上階の 1 つ上を階高 3500mm で見込む。
    fn story_add_row(&mut self, ui: &mut egui::Ui) {
        ui.horizontal(|ui| {
            ui.label("階名:");
            ui.add(
                egui::TextEdit::singleline(&mut self.ui.scoped.new_story_draft.0)
                    .desired_width(60.0)
                    .hint_text("3F"),
            );
            ui.label("FL [mm]:");
            ui.add(
                egui::DragValue::new(&mut self.ui.scoped.new_story_draft.1)
                    .speed(50.0)
                    .range(-1.0e6..=1.0e6),
            );
            ui.label("ΔSL [mm]:");
            ui.add(egui::DragValue::new(&mut self.ui.scoped.new_story_draft.2).speed(10.0));
            let name = self.ui.scoped.new_story_draft.0.trim().to_string();
            let can_add = !name.is_empty();
            if ui
                .add_enabled(can_add, egui::Button::new("➕ 階を追加"))
                .on_hover_text(
                    "階名・FL・ΔSL を定義します。所属節点・剛床・地震用重量は\
                     次の準備計算で算定されます。",
                )
                .on_disabled_hover_text("階名を入力してください")
                .clicked()
            {
                let elevation = self.ui.scoped.new_story_draft.1;
                if self.apply_model_edit(Box::new(sepika_app::edit::AddStory {
                    name,
                    elevation: Some(elevation),
                    sl_offset_mm: Some(self.ui.scoped.new_story_draft.2),
                })) {
                    self.ui.scoped.new_story_draft.0.clear();
                    self.ui.scoped.new_story_draft.1 = elevation + 3500.0;
                }
            }
        });
        ui.separator();
    }

    /// 階の定義。**階名・階レベル・階種別・地震用重量の手入力は利用者が決める**
    /// データで、ここで編集する。節点数・主要構造種別は準備計算が埋める
    /// 派生値のため表示のみとする。
    ///
    /// 表の行は上階→下階の順に並べる（伏図・階の分布タブと同じ向き）。
    /// 各セルで確定した編集は適用待ちキューへ積まれ、描画ループを抜けてから
    /// 1 フレーム 1 コマンドずつ適用される（階の追加・削除・レベル変更は
    /// `StoryId` の繰り上げ・並べ替えを伴うため、モデルを書き換えたあと
    /// 残りの行が古い ID を指さないようにする）。
    fn stories_section(&mut self, ui: &mut egui::Ui) {
        egui::CollapsingHeader::new("階の定義")
            .default_open(false)
            .id_salt("as_stories_table")
            .show(ui, |ui| {
                self.story_add_row(ui);
                if self.session.state().model.stories.is_empty() {
                    ui.colored_label(
                        crate::theme::UI_MUTED,
                        "未定義です。上の「階を追加」で上下階の FL・ΔSL を入力してください。",
                    );
                    return;
                }
                ui.colored_label(
                    crate::theme::UI_MUTED,
                    "階名・FL・ΔSL・重量・種別は利用者が決めます。節点数・構造種別は\
                     準備計算が算定します（構造種別は柱・梁の断面から判定）。",
                );

                use sepika_app::model::StoryLevelKind;

                #[allow(clippy::type_complexity)]
                let story_rows: Vec<(
                    sepika_app::ids::StoryId,
                    String,
                    Option<f64>,
                    usize,
                    Option<f64>,
                    Option<f64>,
                    sepika_app::model::StoryStructure,
                    StoryLevelKind,
                )> = self.session
                    .state().model
                    .stories
                    .iter()
                    .rev()
                    .map(|s| {
                        (
                            s.id,
                            s.name.clone(),
                            s.elevation,
                            s.node_ids.len(),
                            s.seismic_weight,
                            s.weight_override,
                            s.structure,
                            s.level_kind,
                        )
                    })
                    .collect();

                let mut pending_delete: Option<sepika_app::ids::StoryId> = None;
                let mut pending_copy: Option<sepika_app::ids::StoryId> = None;
                let mut pending_level_kind: Option<(sepika_app::ids::StoryId, StoryLevelKind)> =
                    None;
                let mut pending_weight: Option<(sepika_app::ids::StoryId, Option<f64>)> = None;
                let mut pending_name_elev: Option<(
                    sepika_app::ids::StoryId,
                    String,
                    Option<f64>,
                    Option<f64>,
                )> = None;

                crate::table_util::standard_table(
                    ui,
                    "prep_story_def",
                    &story_table_columns(),
                    story_rows.len(),
                    |row| {
                        let (
                            story,
                            name,
                            elevation,
                            n_nodes,
                            weight,
                            weight_override,
                            structure,
                            level_kind,
                        ) = &story_rows[row.index()];
                        let story = *story;
                        let current = &self.session.state().model.stories[story.index()];
                        let is_base = story.index() == 0;

                        row.col(|ui| {
                            let cell_id = egui::Id::new(("story_name", story.0));
                            let mut buf = ui
                                .data(|d| d.get_temp::<String>(cell_id))
                                .unwrap_or_else(|| name.clone());
                            let resp = ui.add(
                                egui::TextEdit::singleline(&mut buf)
                                    .desired_width(ui.available_width()),
                            );
                            if resp.has_focus() {
                                ui.data_mut(|d| d.insert_temp(cell_id, buf));
                            } else if resp.lost_focus() {
                                let trimmed = buf.trim().to_string();
                                if !trimmed.is_empty() && trimmed != *name {
                                    pending_name_elev = Some((story, trimmed, *elevation, current.sl_offset_mm));
                                }
                                ui.data_mut(|d| d.remove::<String>(cell_id));
                            }
                        });
                        row.col(|ui| {
                            let mut value = *elevation;
                            if story_level_field(ui, egui::Id::new(("story_fl", story.0)), &mut value) {
                                pending_name_elev = Some((story, name.clone(), value, current.sl_offset_mm));
                            }
                        });
                        row.col(|ui| {
                            let mut value = current.sl_offset_mm;
                            if story_level_field(ui, egui::Id::new(("story_delta_sl", story.0)), &mut value) {
                                pending_name_elev = Some((story, name.clone(), current.elevation, value));
                            }
                        });
                        row.col(|ui| { ui.label(current.sl_mm().map(|v| format!("{v:.0}")).unwrap_or_else(|| "未設定".into())); });
                        let heights_mm = story.index().checked_sub(1)
                            .and_then(|i| self.session.state().model.stories.get(i))
                            .map_or([None; 2], |lower| current.heights_from_mm(lower));
                        for height in heights_mm {
                            row.col(|ui| {
                                ui.label(height.map(|v| format!("{v:.0}")).unwrap_or_else(|| "—".into()));
                            });
                        }
                        row.col(|ui| {
                            ui.label(format!("{n_nodes}"));
                        });
                        row.col(|ui| {
                            ui.label(crate::app::story_structure_label(*structure));
                        });
                        row.col(|ui| {
                            let load = self.session.state().model.stories[story.index()].standard_floor_load;
                            let mut values = load
                                .map(|v| [v.dead, v.floor, v.beam, v.frame, v.seismic])
                                .unwrap_or([0.0; 5]);
                            let mut changed = false;
                            ui.horizontal(|ui| {
                                for value in &mut values {
                                    let mut display = standard_floor_load_to_display(*value);
                                    let response = ui.add(
                                        egui::DragValue::new(&mut display)
                                            .speed(0.1)
                                            .range(0.0..=1.0e5),
                                    );
                                    if response.changed() {
                                        *value = standard_floor_load_to_internal(display);
                                        changed = true;
                                    }
                                }
                            });
                            if changed {
                                self.ui.scoped.pending_story_cmds.push_back(Box::new(
                                    sepika_app::edit::SetStandardFloorLoad {
                                        story,
                                        load: Some(sepika_app::model::StandardFloorLoad {
                                            dead: values[0],
                                            floor: values[1],
                                            beam: values[2],
                                            frame: values[3],
                                            seismic: values[4],
                                        }),
                                    },
                                ));
                            }
                        });
                        row.col(|ui| {
                            let cell_id = egui::Id::new(("story_weight", story.0));
                            let mut w = ui
                                .data(|d| d.get_temp::<f64>(cell_id))
                                .unwrap_or(to_display::force_kn(weight.unwrap_or(0.0)));
                            ui.horizontal_wrapped(|ui| {
                                let resp = ui
                                    .add(
                                        egui::DragValue::new(&mut w)
                                            .speed(1.0)
                                            .range(0.0..=1.0e9),
                                    )
                                    .on_hover_text(
                                        "重量。手動で確定値を固定できます。解除ボタンで自動へ戻します",
                                    );
                                if resp.has_focus() || resp.dragged() {
                                    ui.data_mut(|d| d.insert_temp(cell_id, w));
                                } else if resp.drag_stopped() || resp.lost_focus() {
                                    let new_weight = to_internal::force_kn(w);
                                    if (new_weight - weight.unwrap_or(0.0)).abs() > 1e-6 {
                                        pending_weight = Some((story, Some(new_weight)));
                                    }
                                    ui.data_mut(|d| d.remove::<f64>(cell_id));
                                }
                                if weight_override.is_some() {
                                    if ui
                                        .small_button("解除")
                                        .on_hover_text(
                                            "確定値を解除し、準備計算が自動で進めるように戻します",
                                        )
                                        .clicked()
                                    {
                                        pending_weight = Some((story, None));
                                    }
                                } else {
                                    ui.colored_label(crate::theme::UI_MUTED, "自動");
                                }
                            });
                        });
                        row.col(|ui| {
                            if is_base {
                                ui.colored_label(crate::theme::UI_MUTED, "—").on_hover_text(
                                    "階種別は層の属性で、層の上端の階が持ちます。\
                                     基部の階はどの層の上端でもないため設定しません",
                                );
                                return;
                            }
                            let mut new_level_kind: Option<StoryLevelKind> = None;
                            let label = match level_kind {
                                StoryLevelKind::Normal => "一般".to_string(),
                                StoryLevelKind::Penthouse { k } => format!("PH(k={k:.2})"),
                                StoryLevelKind::Basement { depth_mm } => format!(
                                    "地下(H={:.1}m)",
                                    to_display::length_m(*depth_mm)
                                ),
                            };
                            egui::ComboBox::from_id_salt(("story_level_kind", story.0))
                                .selected_text(label)
                                .width(ui.available_width())
                                .show_ui(ui, |ui| {
                                    if ui
                                        .selectable_label(
                                            matches!(level_kind, StoryLevelKind::Normal),
                                            "一般",
                                        )
                                        .clicked()
                                    {
                                        new_level_kind = Some(StoryLevelKind::Normal);
                                    }
                                    if ui
                                        .selectable_label(
                                            matches!(level_kind, StoryLevelKind::Penthouse { .. }),
                                            "PH（塔屋）",
                                        )
                                        .clicked()
                                    {
                                        let k = if let StoryLevelKind::Penthouse { k } = level_kind
                                        {
                                            *k
                                        } else {
                                            0.5
                                        };
                                        new_level_kind = Some(StoryLevelKind::Penthouse { k });
                                    }
                                    if ui
                                        .selectable_label(
                                            matches!(level_kind, StoryLevelKind::Basement { .. }),
                                            "地下",
                                        )
                                        .clicked()
                                    {
                                        let depth_mm =
                                            if let StoryLevelKind::Basement { depth_mm } =
                                                level_kind
                                            {
                                                *depth_mm
                                            } else {
                                                3000.0
                                            };
                                        new_level_kind =
                                            Some(StoryLevelKind::Basement { depth_mm });
                                    }
                                });
                            if let StoryLevelKind::Penthouse { k } = level_kind {
                                let cell_id = egui::Id::new(("story_ph_k", story.0));
                                let mut kv = ui
                                    .data(|d| d.get_temp::<f64>(cell_id))
                                    .unwrap_or(*k);
                                let resp = ui.add(
                                    egui::DragValue::new(&mut kv)
                                        .speed(0.05)
                                        .range(0.0..=2.0)
                                        .prefix("k="),
                                );
                                if resp.has_focus() || resp.dragged() {
                                    ui.data_mut(|d| d.insert_temp(cell_id, kv));
                                } else if resp.drag_stopped() || resp.lost_focus() {
                                    if (kv - *k).abs() > 1e-9 {
                                        new_level_kind =
                                            Some(StoryLevelKind::Penthouse { k: kv });
                                    }
                                    ui.data_mut(|d| d.remove::<f64>(cell_id));
                                }
                            }
                            if let StoryLevelKind::Basement { depth_mm } = level_kind {
                                let cell_id = egui::Id::new(("story_bs_d", story.0));
                                let mut dv_m = ui
                                    .data(|d| d.get_temp::<f64>(cell_id))
                                    .unwrap_or(to_display::length_m(*depth_mm));
                                let resp = ui.add(
                                    egui::DragValue::new(&mut dv_m)
                                        .speed(0.1)
                                        .range(0.0..=100.0)
                                        .suffix("m"),
                                );
                                if resp.has_focus() || resp.dragged() {
                                    ui.data_mut(|d| d.insert_temp(cell_id, dv_m));
                                } else if resp.drag_stopped() || resp.lost_focus() {
                                    if (dv_m - to_display::length_m(*depth_mm)).abs() > 1e-9 {
                                        new_level_kind = Some(StoryLevelKind::Basement {
                                            depth_mm: to_internal::length_m(dv_m),
                                        });
                                    }
                                    ui.data_mut(|d| d.remove::<f64>(cell_id));
                                }
                            }
                            if let Some(level_kind_new) = new_level_kind {
                                pending_level_kind = Some((story, level_kind_new));
                            }
                        });
                        row.col(|ui| {
                            if ui
                                .small_button("⧉")
                                .on_hover_text(
                                    "この階の断面・荷重・床・二次部材を、ほかの階へ\
                                     複製します（同じ平面位置の相手へ配ります）",
                                )
                                .clicked()
                            {
                                pending_copy = Some(story);
                            }
                            if is_base {
                                ui.add_enabled(false, egui::Button::new("🗑").small())
                                    .on_disabled_hover_text(
                                        "基部の階は削除できません（最下層の下端がなくなるため）",
                                    );
                            } else if crate::table_util::delete_cell(
                                ui,
                                "この階を削除します。所属節点は所属階を失い、次の階生成で\
                                 直下階の区間へ吸収されます（undo 可）",
                                None,
                            ) {
                                pending_delete = Some(story);
                            }
                        });
                    },
                );
                if let Some((story, level_kind)) = pending_level_kind {
                    self.ui.scoped.pending_story_cmds.push_back(Box::new(
                        sepika_app::edit::SetStoryLevelKind { story, level_kind },
                    ));
                }
                if let Some((story, weight)) = pending_weight {
                    self.ui.scoped.pending_story_cmds
                        .push_back(Box::new(sepika_app::edit::SetStoryWeight { story, weight }));
                }
                if let Some((story, name, elevation, sl_offset_mm)) = pending_name_elev {
                    self.ui.scoped.pending_story_cmds.push_back(Box::new(sepika_app::edit::SetStoryLevel {
                        story,
                        name,
                        elevation,
                        sl_offset_mm,
                    }));
                }
                if let Some(story) = pending_delete {
                    self.ui.scoped.pending_story_cmds
                        .push_back(Box::new(sepika_app::edit::DeleteStory { story }));
                }
                if let Some(story) = pending_copy {
                    crate::story_copy_view::open(self, story);
                }
            });
    }
}

#[cfg(test)]
mod tests {
    use super::{
        standard_floor_load_to_display, standard_floor_load_to_internal, story_table_columns,
    };

    #[test]
    fn 階一覧の列定義は行セルの生成順に対応する() {
        let columns = story_table_columns();
        let headers: Vec<_> = columns.iter().map(|column| column.header()).collect();
        assert_eq!(
            headers,
            [
                "階名",
                "FL [mm]",
                "ΔSL [mm]",
                "SL [mm]",
                "FL間 [mm]",
                "SL間 [mm]",
                "節点数",
                "構造",
                "標準床 [kN/m²]",
                "W [kN]",
                "種別",
                "",
            ]
        );
    }

    #[test]
    fn 標準床荷重の表示入力変換は面荷重の単位に従う() {
        let display = standard_floor_load_to_display(0.005);
        assert_eq!(display, 5.0);
        assert_eq!(standard_floor_load_to_internal(display), 0.005);
    }
}

#[cfg(test)]
mod wall_method_tests {
    use super::*;
    use sepika_core::model::RcWallShearMethod::{ArakawaMean, ArakawaMin};

    fn text_center(shape: &egui::Shape, text: &str) -> Option<egui::Pos2> {
        match shape {
            egui::Shape::Text(value) if value.galley.text() == text => {
                Some(value.visual_bounding_rect().center())
            }
            egui::Shape::Vec(values) => values.iter().find_map(|s| text_center(s, text)),
            _ => None,
        }
    }

    #[test]
    fn 地震条件のgui確定は旧世代を再使用せず同フレームの計算開始より前に反映する() {
        let mut app = App::default();
        app.load_model(crate::sample::portal_frame());
        let context = egui::Context::default();
        crate::app::install_japanese_fonts(&context);
        let frame = |app: &mut App, events, start| {
            context.run_ui(
                egui::RawInput {
                    events,
                    ..Default::default()
                },
                |ui| {
                    app.seismic_condition_section(ui);
                    if start {
                        app.session.start_eigen_job(1);
                    }
                },
            )
        };
        frame(&mut app, vec![], false);
        let initial = frame(&mut app, vec![], false);
        let reference = app
            .target_reference(crate::app::references::ReferenceTarget::Node(NodeId(0)))
            .unwrap();
        let original = app.input_reference();
        let position = |output: &egui::FullOutput, text| {
            output
                .shapes
                .iter()
                .find_map(|shape| text_center(&shape.shape, text))
                .expect("設定ラベルが描画される")
        };
        let click = |app: &mut App, pos, start| {
            for pressed in [true, false] {
                frame(
                    app,
                    vec![
                        egui::Event::PointerMoved(pos),
                        egui::Event::PointerButton {
                            pos,
                            button: egui::PointerButton::Primary,
                            pressed,
                            modifiers: Default::default(),
                        },
                    ],
                    start && !pressed,
                );
            }
        };
        click(
            &mut app,
            position(&initial, "固有値（地震力未対応）"),
            false,
        );
        let changed = app.input_reference();
        assert!(changed.generation > original.generation);
        let edited = frame(&mut app, vec![], false);
        click(&mut app, position(&edited, "略算"), false);
        assert_eq!(app.session.core.analysis_cfg.ai_mode, AiMode::Approx);
        assert!(app.input_reference().generation > changed.generation);
        assert!(app.resolve_target_reference(&reference).is_err());
        let reverted = frame(&mut app, vec![], false);
        click(
            &mut app,
            position(&reverted, "固有値（地震力未対応）"),
            true,
        );
        let started = app
            .session
            .core
            .scoped
            .job
            .as_ref()
            .expect("同フレームに計算が開始する")
            .reference_source
            .clone();
        assert_eq!(started, app.input_reference());
        assert!(started.generation > changed.generation);
        crate::app::tests::wait_for_job(&mut app);
    }

    #[test]
    fn calculation_condition_combobox_selects_both_methods_and_undo_restores_default() {
        let mut app = App::default();
        let context = egui::Context::default();
        crate::app::install_japanese_fonts(&context);
        let frame = |app: &mut App, events| {
            context.run_ui(
                egui::RawInput {
                    events,
                    ..Default::default()
                },
                |ui| app.calc_condition_section(ui),
            )
        };
        let click = |app: &mut App, pos| {
            for pressed in [true, false] {
                frame(
                    app,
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
        let position = |output: &egui::FullOutput, text| {
            output
                .shapes
                .iter()
                .find_map(|s| text_center(&s.shape, text))
                .unwrap_or_else(|| panic!("描画なし: {text}"))
        };
        frame(&mut app, vec![]);
        let closed = frame(&mut app, vec![]);
        click(&mut app, position(&closed, "計算条件"));
        frame(&mut app, vec![]);
        let open = frame(&mut app, vec![]);
        click(&mut app, position(&open, "荒川mean"));
        frame(&mut app, vec![]);
        let combo = frame(&mut app, vec![]);
        position(&combo, "荒川mean");
        click(&mut app, position(&combo, "荒川min"));
        assert_eq!(
            app.session.core.model.stress_cfg.rc_wall_shear_method,
            ArakawaMin
        );
        assert!(app.session.core.scoped.staleness.results_stale);
        app.undo_action();
        assert_eq!(
            app.session.core.model.stress_cfg.rc_wall_shear_method,
            ArakawaMean
        );
        app.redo_action();
        assert_eq!(
            app.session.core.model.stress_cfg.rc_wall_shear_method,
            ArakawaMin
        );
        frame(&mut app, vec![]);
        let selected = frame(&mut app, vec![]);
        click(&mut app, position(&selected, "荒川min"));
        frame(&mut app, vec![]);
        let combo = frame(&mut app, vec![]);
        click(&mut app, position(&combo, "荒川mean"));
        assert_eq!(
            app.session.core.model.stress_cfg.rc_wall_shear_method,
            ArakawaMean
        );
    }
}
