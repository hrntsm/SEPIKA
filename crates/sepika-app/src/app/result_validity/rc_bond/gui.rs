use super::beam::{BeamInput, BeamSection, Layer, Plane};
use super::*;
use sepika_design_jp::ultimate::UltimateCheck;
use sepika_design_jp::ultimate::{RcUltimateBeamThroughBondCheck, RcUltimateBondPlacement};

impl App {
    pub(crate) fn rc_bond_inputs(&mut self, ui: &mut egui::Ui) {
        ui.collapsing("RC梁・柱の付着照査と設計採用", |ui| {
            ui.label("矩形RC梁の全数通し筋は「梁の通し筋の段別付着照査」で計算できます。別途照査・省略の記録は採用保留にだけ反映し、計算値や他の検定結果を変更しません。");
            let Some((first, _)) = self.bond_members().next() else {
                ui.label("対象となるRC梁・柱がありません");
                return;
            };
            let key = ui.id().with("rc_bond_selection");
            let (mut id, mut dir, mut sign) = ui.data(|data| data.get_temp(key))
                .unwrap_or((first, self.core.scoped.pushover_view_dir, self.core.analysis_cfg.push_sign));
            let selected = self.bond_members().find(|(elem, _)| *elem == id);
            ui.horizontal_wrapped(|ui| {
                egui::ComboBox::from_id_salt(key)
                    .selected_text(selected.map_or_else(|| "部材を選択".into(), |(_,name)| format!("部材 ID {} {name}", id.0)))
                    .show_ui(ui, |ui| {
                        for (elem, name) in self.bond_members() {
                            ui.selectable_value(&mut id, elem, format!("部材 ID {} {name}", elem.0));
                        }
                    });
                ui.selectable_value(&mut dir, SeismicDir::X, "X軸");
                ui.selectable_value(&mut dir, SeismicDir::Y, "Y軸");
                for side in [PushoverSign::Positive, PushoverSign::Negative] {
                    ui.selectable_value(&mut sign, side, side.label());
                }
            });
            ui.data_mut(|data| data.insert_temp(key,(id,dir,sign)));
            if !self.bond_members().any(|(member, _)| member == id) {
                return;
            }
            if let [Ok(top),Ok(bottom)] = [true,false].map(|top| BeamSection::read(&self.core.model,id,top)) {
                if let ([(nt,_)],[(nb,_)])=(top.rows.as_slice(),bottom.rows.as_slice()) {
                    ui.collapsing("非降伏梁の主筋別付着照査",|ui| {
                        egui::ScrollArea::vertical().id_salt("elastic_bond").max_height((ui.available_height()*0.7).clamp(280.,720.)).show(ui,|ui|{
                            self.elastic_editor(ui,id,dir,sign,[*nt,*nb]);
                        });
                    });
                }
            }
            let checks = self.rc_bond_adoptions(dir, sign);
            ui.label(checks.description(id));
            let locked = matches!(checks.for_member(id), RcBondAdoption::Failed(_)) || !self.study_is_main();
            let draft = key.with(checks.digest(id, &Evidence::default()));
            let model = &self.core.model;
            if matches!(model.element(id).and_then(|e| model.element_section(e)).and_then(|s| s.shape.as_ref()), Some(SectionShape::RcBeamRect { .. })) {
                let beam_key = draft.with("beam");
                let mut save = None;
                egui::CollapsingHeader::new("梁の通し筋の段別付着照査")
                    .id_salt(key.with("beam"))
                    .show(ui, |ui| {
                        egui::ScrollArea::vertical().id_salt("beam_bond").max_height((ui.available_height()*0.7).clamp(280.,720.)).show(ui, |ui| {
                            save = checks.beam_editor(ui, id, beam_key, locked);
                        });
                    });
                if let Some(input) = save {
                    match self.save_beam_bond(id, dir, sign, input) {
                        Ok(()) => {
                            ui.data_mut(|data| data.remove::<BeamInput>(beam_key));
                            ui.ctx().request_discard("梁の段別照査を反映");
                        }
                        Err(reason) => {ui.colored_label(crate::theme::ERROR_RED, reason);}
                    }
                    return;
                }
            }
            if locked {return;}
            ui.strong("別途照査・省略の記録");
            let mut input = ui.data(|data| data.get_temp::<Evidence>(draft))
                .or_else(|| checks.current(id).cloned())
                .unwrap_or_default();
            ui.horizontal_wrapped(|ui| {
                for finding in [Finding::Passed, Finding::Failed, Finding::Omitted] {
                    ui.radio_value(&mut input.finding, Some(finding), finding.label());
                }
            });
            ui.label("照査結果または省略理由");
            ui.add(egui::TextEdit::singleline(&mut input.reason).hint_text("検討範囲と判断根拠"));
            ui.label("参照資料（図書名・版・該当箇所）");
            ui.add(egui::TextEdit::singleline(&mut input.reference).hint_text("照査表や配筋図の出典"));
            if input.finding == Some(Finding::Failed) {
                ui.label("確定した不適合は同じ条件で上書きできません。");
            }
            if ui.add_enabled(input.complete(), egui::Button::new("この条件で記録")).clicked() {
                if let Some(record) = checks.record(id, input) {
                    self.save_bond_record(id, dir, sign, record);
                    ui.data_mut(|data| data.remove::<Evidence>(draft));
                }
            } else {
                ui.data_mut(|data| data.insert_temp(draft,input));
            }
        });
    }
}

impl RcBondAdoptions<'_> {
    pub(crate) fn table_cell(&self, ui: &mut egui::Ui, check: &UltimateCheck) {
        use RcBondAdoption::*;
        let direct = check.bond_adoption();
        let other = self.for_member(check.elem);
        let (label, color) = match (&direct, &other) {
            (Failed(_), _) | (_, Failed(_)) => ("FD・Qu保留", crate::theme::ERROR_RED),
            (Confirmed, _) | (_, Confirmed) => ("制約なし", crate::theme::GOOD_GREEN),
            _ => ("種別・Qu保留", crate::theme::SECONDARY_AMBER),
        };
        let detail = match direct {
            Failed(reason) => {
                format!("付着不適合・設計上FD、破壊時点未確認のためQu採用保留（{reason}）")
            }
            Confirmed if !matches!(other, Failed(_)) => "付着照査に適合".into(),
            _ => self.description(check.elem),
        };
        ui.colored_label(color, label).on_hover_text(detail);
    }
}

impl RcBondAdoptions<'_> {
    fn beam_editor(
        &self,
        ui: &mut egui::Ui,
        id: ElemId,
        key: egui::Id,
        locked: bool,
    ) -> Option<BeamInput> {
        let saved = self.beam_input(id);
        let enabled = self.app.core.ultimate_include_bond;
        if !enabled {
            ui.label("入力を記録するには「大地震時の付着を照査」を有効にしてください。");
        }
        if (locked || !enabled) && saved.is_none() {
            return None;
        }
        let mut input = saved.cloned().unwrap_or_default();
        if !locked && enabled {
            input = ui.data(|d| d.get_temp(key)).unwrap_or(input);
        }
        let model = &self.app.core.model;
        ui.label(format!(
            "部材 ID {}　{:?}軸 {}　水平な矩形梁・強軸曲げ（スラブ付きは上下各一段、梁本体のみ）",
            id.0,
            self.dir,
            self.sign.label()
        ));
        if self.dir != self.app.core.scoped.pushover_view_dir
            || self.sign != self.app.core.analysis_cfg.push_sign
        {
            ui.label("終局検定表とは別の加力方向を表示しています。");
        }
        ui.push_id(key, |ui| {
            ui.add_enabled_ui(!locked && enabled, |ui| {
                ui.checkbox(&mut input.through, "上下の全主筋が内法全長で通し筋と確認");
                ui.horizontal_wrapped(|ui| {
                    ui.label("曲げ降伏");
                    ui.radio_value(&mut input.both_ends, Some(true), "両端降伏");
                    ui.radio_value(&mut input.both_ends, Some(false), "一端降伏・他端弾性");
                });
                ui.horizontal_wrapped(|ui| {
                    ui.label("最大曲げの検定断面");
                    let previous = input.top;
                    ui.radio_value(&mut input.top, Some(true), "上端引張（負曲げ）");
                    ui.radio_value(&mut input.top, Some(false), "下端引張（正曲げ）");
                    if previous != input.top {
                        input.layers = Default::default();
                        input.representative = false;
                        input.mz_kn_m = 0.;
                    }
                });
                ui.horizontal_wrapped(|ui| {
                    number(ui, "i端内法面から", &mut input.distance_mm, " mm");
                    number(ui, "符号付き曲げ", &mut input.mz_kn_m, " kN·m");
                    number(ui, "設計用降伏応力度", &mut input.fy_mpa, " N/mm²");
                });
                if let Some(top) = input.top {
                    match BeamSection::read(model, id, top) {
                        Err(reason) => { ui.label(reason); }
                        Ok(section) => {
                            ui.label(format!("内法 {:.3} mm　有効せい {:.3} mm　主筋 D{}", section.span_mm, section.depth_mm, section.diameter_mm));
                            for (i, &(count, center)) in section.rows.iter().enumerate() {
                                ui.push_id(i, |ui| {
                                    ui.separator();
                                    let name = if i == 0 {"外側"} else {"内側"};
                                    ui.strong(format!("{}段目（{name}）　{count}本　引張縁から中心まで {center:.3} mm",i+1));
                                    edit_plane(ui, &mut input.layers[i]);
                                });
                            }
                        }
                    }
                }
                ui.separator();
                ui.checkbox(&mut input.representative, "指定断面・引張側でこの方向の必要な付着照査をすべて代表できる");
                ui.add(egui::TextEdit::singleline(&mut input.basis).hint_text("配筋図・応力・降伏条件の確認根拠").desired_width(380.));
            });
        });
        let dirty = Some(&input) != saved;
        ui.strong(if dirty {
            "試算（未記録）"
        } else {
            "記録済みの段別照査"
        });
        let can_save = match input.check(model, id) {
            Err(reason) => {
                ui.label(format!("未算定　{reason}"));
                false
            }
            Ok(check) => {
                show_layers(ui, &check);
                check.controlling_layer().is_some() && !input.basis.trim().is_empty()
            }
        };
        if locked || !enabled {
            return None;
        }
        if self.current(id).is_some() {
            ui.label("段別照査を記録すると、この方向の別途適合・省略記録を置き換えます。");
        }
        let mut save = false;
        let mut reset = false;
        ui.horizontal_wrapped(|ui| {
            save = ui
                .add_enabled(dirty && can_save, egui::Button::new("段別照査を記録"))
                .clicked();
            reset = ui
                .add_enabled(dirty, egui::Button::new("編集を取り消す"))
                .clicked();
        });
        if save {
            return Some(input);
        }
        ui.data_mut(|d| {
            if reset || !dirty {
                d.remove::<BeamInput>(key);
            } else {
                d.insert_temp(key, input);
            }
        });
        None
    }
}

fn number(ui: &mut egui::Ui, label: &str, value: &mut f64, unit: &str) {
    ui.label(label);
    ui.add(
        egui::DragValue::new(value)
            .speed(0.1)
            .max_decimals(6)
            .suffix(unit),
    );
}

fn edit_plane(ui: &mut egui::Ui, layer: &mut Layer) {
    ui.horizontal_wrapped(|ui| {
        ui.label("最不利な割裂面");
        ui.radio_value(&mut layer.plane, Plane::Unconfirmed, "未確認");
        ui.radio_value(&mut layer.plane, Plane::Unreinforced, "確認済・横補強なし");
        ui.radio_value(&mut layer.plane, Plane::Reinforced, "確認済・横補強あり");
    });
    if layer.plane == Plane::Unconfirmed {
        return;
    }
    ui.horizontal_wrapped(|ui| {
        number(ui, "あき", &mut layer.clear_mm, " mm");
        number(ui, "最小かぶり", &mut layer.cover_mm, " mm");
        ui.label("面上の主筋");
        ui.add(egui::DragValue::new(&mut layer.count).suffix(" 本"));
    });
    if layer.clear_mm <= 0. || layer.cover_mm <= 0. || layer.count == 0 {
        ui.label("あき・最小かぶり・面上の本数を正の値で入力してください。");
    }
    if layer.plane == Plane::Reinforced {
        ui.horizontal_wrapped(|ui| {
            number(
                ui,
                "面を横切る横補強筋の全断面積",
                &mut layer.area_mm2,
                " mm²",
            );
            number(ui, "間隔", &mut layer.spacing_mm, " mm");
        });
    }
}

fn show_layers(ui: &mut egui::Ui, check: &RcUltimateBeamThroughBondCheck) {
    use crate::theme::{ERROR_RED, GOOD_GREEN, SECONDARY_AMBER};
    for (i, layer) in check.layers.iter().enumerate() {
        let placement = match layer.placement {
            RcUltimateBondPlacement::TopCast => "打込み時の上端筋",
            RcUltimateBondPlacement::Other => "その他の鉄筋",
            RcUltimateBondPlacement::Unverified => "打込み区分未確認",
        };
        let title = format!("{}段目（{placement}）", i + 1);
        match layer.stress {
            Ok(s) => {
                let (color, status) = if s.margin() < 1. {
                    (ERROR_RED, "NG")
                } else {
                    (GOOD_GREEN, "OK")
                };
                ui.colored_label(
                    color,
                    format!(
                        "{title} {status}　τD {:.3} / Kfb {:.3} N/mm²　余裕度 {:.6}",
                        s.demand_mpa,
                        s.capacity_mpa,
                        s.margin()
                    ),
                );
            }
            Err(reason) => {
                ui.colored_label(SECONDARY_AMBER, format!("{title} 未算定　{reason}"));
            }
        }
    }
    if let Some((n, _)) = check.controlling_layer() {
        ui.label(format!("算定済みの最小余裕度は{n}段目"));
    }
    match check.bond_adoption() {
        RcBondAdoption::Confirmed => {
            ui.colored_label(GOOD_GREEN, "付着照査に適合");
        }
        RcBondAdoption::Pending(reason) => {
            ui.colored_label(SECONDARY_AMBER, format!("採用保留　{reason}"));
        }
        RcBondAdoption::Failed(_) => {
            ui.colored_label(
                ERROR_RED,
                "付着不適合・設計上FD、Qu採用保留。記録後は同じ条件で上書きできません。",
            );
        }
    }
}

use super::elastic::{ElasticInput, ElasticRecord};
use sepika_design_jp::ultimate::{RcBeamBondLayout, RcUltimateBondMomentDistribution};

impl App {
    fn elastic_editor(
        &mut self,
        ui: &mut egui::Ui,
        id: ElemId,
        dir: SeismicDir,
        sign: PushoverSign,
        counts: [u32; 2],
    ) {
        let checks = self.rc_bond_adoptions(dir, sign);
        if !self.study_is_main() || !self.core.ultimate_include_bond {
            ui.label("本案で大地震時の付着照査を有効にしてください。");
            return;
        }
        if matches!(checks.for_member(id), RcBondAdoption::Failed(_)) {
            ui.label("この方向の付着不適合は上書きできません。");
            return;
        }
        let key = ui.id().with(checks.digest(id, &"elastic"));
        let mut input = ui
            .data(|d| d.get_temp::<ElasticInput>(key))
            .or_else(|| checks.elastic_record(id).map(|r| r.input.clone()))
            .unwrap_or_else(|| ElasticInput {
                factor: 1.5,
                ..Default::default()
            });
        ui.label(format!(
            "部材 ID {}　{dir:?}軸 {}　保存長期と選択軸の地震荷重を別々に線形解析します。",
            id.0,
            sign.label()
        ));
        ui.label("一段配筋の梁本体で軸力と強軸曲げを考慮します。スラブの寄与、指定3点以外の最大曲げ、除荷時のひび割れ状態によっては付着応力度を過小評価します。");
        ui.checkbox(&mut input.nonyielding, "この加力方向で曲げ非降伏を確認済み");
        ui.horizontal_wrapped(|ui| {
            number(ui, "設計用降伏応力度", &mut input.yield_mpa, " N/mm²");
            number(ui, "水平割増 n（1.5以上）", &mut input.factor, "");
        });
        ui.horizontal_wrapped(|ui| {
            ui.label("地震時曲げ分布");
            ui.radio_value(
                &mut input.distribution,
                Some(RcUltimateBondMomentDistribution::NearAntisymmetric),
                "逆対称に近い",
            );
            ui.radio_value(
                &mut input.distribution,
                Some(RcUltimateBondMomentDistribution::NearPinnedEnd),
                "一端ピンに近い",
            );
        });
        ui.label("引張となる列ごとに配筋と一段全体の最不利な割裂面を確認してください。主筋番号は断面の左から順に1始まりです。");
        for (k, label) in ["i端フェース", "材中央", "j端フェース"].iter().enumerate() {
            for (side, count) in counts.into_iter().enumerate() {
                let layout = &mut input.layouts[k][side];
                let layer = &mut input.layers[k][side];
                ui.push_id((id.0, k, side), |ui| {
                    ui.strong(format!(
                        "{label}　{}端筋 {count}本",
                        if side == 0 { "上" } else { "下" }
                    ));
                    ui.horizontal_wrapped(|ui| {
                        ui.radio_value(layout, RcBeamBondLayout::Unconfirmed, "未確認");
                        ui.radio_value(layout, RcBeamBondLayout::Through, "全数通し筋");
                        if ui
                            .radio(
                                matches!(layout, RcBeamBondLayout::Mixed { .. }),
                                "カットオフ筋併用",
                            )
                            .clicked()
                            && !matches!(layout, RcBeamBondLayout::Mixed { .. })
                        {
                            *layout = RcBeamBondLayout::Mixed {
                                cutoff: vec![],
                                toward_j: k != 2,
                                unnecessary_mm: 0.,
                                development_mm: 0.,
                                common_plane: false,
                                lengths_confirmed: false,
                            };
                        }
                    });
                    if let RcBeamBondLayout::Mixed {
                        cutoff,
                        toward_j,
                        unnecessary_mm,
                        development_mm,
                        common_plane,
                        lengths_confirmed,
                    } = layout
                    {
                        ui.horizontal_wrapped(|ui| {
                            ui.label("カットオフ筋を選択（残りは通し筋）");
                            for n in 1..=count {
                                let mut selected = cutoff.contains(&n);
                                if ui.checkbox(&mut selected, n.to_string()).changed() {
                                    if selected {
                                        cutoff.push(n);
                                        cutoff.sort_unstable();
                                    } else {
                                        cutoff.retain(|&m| m != n);
                                    }
                                }
                            }
                        });
                        ui.horizontal_wrapped(|ui| {
                            ui.label("検定断面から");
                            ui.radio_value(toward_j, false, "i端へ");
                            ui.radio_value(toward_j, true, "j端へ");
                            number(ui, "不要断面まで l′", unnecessary_mm, " mm");
                            number(ui, "打切りまでの実長", development_mm, " mm");
                        });
                        ui.checkbox(lengths_confirmed, "主筋番号・計測方向・両距離を確認済み");
                        ui.checkbox(common_plane, "両組が同じ割裂面・補強に対応");
                    }
                    if *layout != RcBeamBondLayout::Unconfirmed {
                        edit_plane(ui, layer);
                    }
                });
            }
        }
        ui.checkbox(
            &mut input.representative,
            "指定3点で必要な照査を代表できることを確認済み",
        );
        ui.add(
            egui::TextEdit::singleline(&mut input.basis)
                .hint_text("非降伏・配筋図・荷重条件の確認根拠"),
        );
        let preview_key = key.with("preview");
        let mut preview = ui.data(|d| d.get_temp::<Result<ElasticRecord, String>>(preview_key));
        if preview
            .as_ref()
            .is_some_and(|res| res.as_ref().is_ok_and(|r| r.input != input))
        {
            preview = None;
        }
        if ui.button("長期・水平を再解析して試算").clicked() {
            preview = Some(self.preview_elastic_bond(id, dir, sign, input.clone()));
        }
        match &preview {
            Some(Ok(record)) => {
                for line in &record.details {
                    ui.label(line);
                }
                let (color,label)=match record.summary.bond_adoption(){
                    RcBondAdoption::Confirmed=>(crate::theme::GOOD_GREEN,"全対象組が適合".into()),
                    RcBondAdoption::Pending(reason)=>(crate::theme::SECONDARY_AMBER,format!("採用保留　{reason}")),
                    RcBondAdoption::Failed(reason)=>(crate::theme::ERROR_RED,format!("不適合・設計上FD・Qu保留　{reason}。記録後は同じ条件で上書きできません。")),
                };
                ui.colored_label(color, label);
                if ui.button("この方向の主筋別照査を記録").clicked() {
                    match self.save_elastic_bond(id, dir, sign, record.clone()) {
                        Ok(()) => {
                            ui.data_mut(|d| {
                                d.remove::<ElasticInput>(key);
                                d.remove::<Result<ElasticRecord, String>>(preview_key);
                            });
                            ui.ctx().request_discard("主筋別照査を反映");
                            return;
                        }
                        Err(reason) => {
                            ui.colored_label(crate::theme::ERROR_RED, reason);
                        }
                    }
                }
            }
            Some(Err(reason)) => {
                ui.colored_label(crate::theme::ERROR_RED, reason);
            }
            None => {}
        }
        let key = ui
            .id()
            .with(self.rc_bond_adoptions(dir, sign).digest(id, &"elastic"));
        ui.data_mut(|d| {
            d.insert_temp(key, input);
            if let Some(result) = preview {
                d.insert_temp(key.with("preview"), result);
            } else {
                d.remove::<Result<ElasticRecord, String>>(key.with("preview"));
            }
        });
    }
}
