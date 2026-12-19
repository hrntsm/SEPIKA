use super::*;
use sepika_app::analysis::PushoverSign;
use sepika_app::app::rc_bond::*;
use sepika_app::design::RcBondAdoption;
use sepika_app::design::UltimateCheck;
use sepika_app::design::{RcUltimateBeamThroughBondCheck, RcUltimateBondPlacement};
use sepika_app::model::SectionShape;

impl App {
    pub(crate) fn rc_bond_inputs(&mut self, ui: &mut egui::Ui) {
        ui.collapsing("RC梁・柱の付着照査と設計採用", |ui| {
            ui.label("曲げ降伏する矩形RC梁は全数通し筋と二段目の打切りを段別に照査できます。別途照査・省略の記録は採用保留にだけ反映し、計算値や他の検定結果を変更しません。");
            let Some((first, _)) = self.bond_members().next() else {
                ui.label("対象となるRC梁・柱がありません");
                return;
            };
            let key = ui.id().with("rc_bond_selection");
            let (mut id, mut dir, mut sign) = ui.data(|data| data.get_temp(key))
                .unwrap_or((first, self.session.state().scoped.pushover_view_dir, self.session.state().analysis_cfg.push_sign));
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
            if let Ok(sections) = BeamSection::stations(&self.session.state().model,id) {
                if sections.iter().flatten().all(|s|s.rows.len()==1) {
                    ui.collapsing("非降伏梁の主筋別付着照査",|ui| {
                        egui::ScrollArea::vertical().id_salt("elastic_bond").max_height((ui.available_height()*0.7).clamp(280.,720.)).show(ui,|ui|{
                            self.elastic_editor(ui,id,dir,sign,&sections);
                        });
                    });
                }
            }
            let checks = self.rc_bond_adoptions(dir, sign);
            ui.label(checks.description(id));
            let locked = matches!(checks.for_member(id), RcBondAdoption::Failed(_));
            let draft = key.with(checks.digest(id, &Evidence::default()));
            let model = &self.session.state().model;
            if matches!(model.element(id).and_then(|e| model.element_section(e)).and_then(|s| s.shape.as_ref()), Some(SectionShape::RcBeamRect { .. })) {
                let beam_key = draft.with("beam");
                let mut save = None;
                egui::CollapsingHeader::new("曲げ降伏梁の段別付着照査")
                    .id_salt(key.with("beam"))
                    .show(ui, |ui| {
                        egui::ScrollArea::vertical().id_salt("beam_bond").max_height((ui.available_height()*0.7).clamp(280.,720.)).show(ui, |ui| {
                            save = beam_editor(&checks,ui, id, beam_key, locked);
                        });
                    });
                if let Some(input) = save {
                    match self.session.save_beam_bond(id, dir, sign, input) {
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
                if let Err(reason) = self.session.save_bond_evidence(id, dir, sign, input) {
                    ui.colored_label(crate::theme::ERROR_RED, reason);
                } else {
                    ui.data_mut(|data| data.remove::<Evidence>(draft));
                }
            } else {
                ui.data_mut(|data| data.insert_temp(draft,input));
            }
        });
    }
}

pub(crate) fn table_cell(checks: &RcBondAdoptions<'_>, ui: &mut egui::Ui, check: &UltimateCheck) {
    use RcBondAdoption::*;
    let direct = check.bond_adoption();
    let other = checks.for_member(check.elem);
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
        _ => checks.description(check.elem),
    };
    ui.colored_label(color, label).on_hover_text(detail);
}

fn beam_editor(
    checks: &RcBondAdoptions<'_>,
    ui: &mut egui::Ui,
    id: ElemId,
    key: egui::Id,
    locked: bool,
) -> Option<BeamInput> {
    let saved = checks.beam_input(id);
    let enabled = checks.app().state().ultimate_include_bond;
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
    let model = &checks.app().state().model;
    ui.label(format!(
        "部材 ID {}　{:?}軸 {}　水平な矩形梁・強軸曲げ（スラブの効果を含めず梁本体で照査）",
        id.0,
        checks.dir(),
        checks.sign().label()
    ));
    if checks.dir() != checks.app().state().scoped.pushover_view_dir
        || checks.sign() != checks.app().state().analysis_cfg.push_sign
    {
        ui.label("終局検定表とは別の加力方向を表示しています。");
    }
    ui.push_id(key, |ui| {
            ui.add_enabled_ui(!locked && enabled, |ui| {
                let previous = (input.both_ends,input.distance_mm,input.mz_kn_m,input.fy_mpa);
                ui.horizontal_wrapped(|ui| {
                    if ui.radio(input.through,"上下の全主筋が内法全長で通し筋と確認").clicked() && !input.through {
                        input.through = true;
                        input.cutoff = None;
                        input.layers[1] = Default::default();
                        input.representative = false;
                    }
                    if ui.radio(input.cutoff.is_some(),"二段目にカットオフ筋あり").clicked() && input.cutoff.is_none() {
                        input.through=false;
                        input.cutoff=Some(Default::default());
                        input.layers[1] = Default::default();
                        input.representative=false;
                    }
                });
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
                        if let Some(layout) = &mut input.cutoff { *layout = Default::default(); }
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
                    match BeamSection::read(model, id, top,input.distance_mm) {
                        Err(reason) => { ui.label(reason); }
                        Ok(section) => {
                            ui.label(format!("内法 {:.3} mm　有効せい {:.3} mm　主筋 D{}", section.span_mm, section.depth_mm, section.diameter_mm));
                            if let Some(layout) = &mut input.cutoff {
                                show_central_cutoff(ui, &section);
                                if let [_,(count,_)] = section.rows.as_slice() {
                                    let changed = previous != (input.both_ends,input.distance_mm,input.mz_kn_m,input.fy_mpa);
                                    if edit_cutoff(ui, layout, *count as usize, changed,&section) {
                                        input.representative = false;
                                    }
                                } else {
                                    ui.label("引張側に二段配筋を指定してください。");
                                }
                            }
                            for (i, &(count, center)) in section.rows.iter().enumerate() {
                                ui.push_id(i, |ui| {
                                    ui.separator();
                                    let name = if i == 0 {"外側"} else {"内側"};
                                    ui.strong(format!("{}段目（{name}）　{count}本　引張縁から中心まで {center:.3} mm",i+1));
                                    let old = input.layers[i];
                                    edit_plane(ui, &mut input.layers[i]);
                                    if i == 1 && old != input.layers[i] {
                                        if let Some(layout) = &mut input.cutoff {
                                            layout.common_plane_confirmed = false;
                                        }
                                    }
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
            (check.controlling_layer().is_some() || check.cutoff.is_some())
                && !input.basis.trim().is_empty()
        }
    };
    if locked || !enabled {
        return None;
    }
    if checks.current(id).is_some() {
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

fn number(ui: &mut egui::Ui, label: &str, value: &mut f64, unit: &str) {
    ui.label(label);
    ui.add(
        egui::DragValue::new(value)
            .speed(0.1)
            .max_decimals(6)
            .suffix(unit),
    );
}

fn show_central_cutoff(ui: &mut egui::Ui, section: &BeamSection) {
    if let [Some(i), Some(j)] = section.cutoff_mm {
        ui.label(format!("中央下端筋は両側を照査します。部材設定・標準図の実長は i端側 {i:.1} mm、j端側 {j:.1} mm です。"));
    }
}

fn edit_cutoff(
    ui: &mut egui::Ui,
    layout: &mut sepika_app::design::RcSecondLayerCutoff,
    count: usize,
    mut changed: bool,
    section: &BeamSection,
) -> bool {
    let cutoff_mm = section.cutoff_mm;
    use sepika_app::design::RcSecondLayerBar::{Cutoff, MemberCutoff, Through, Unconfirmed};
    ui.strong("二段目の配筋詳細（左から順に指定）");
    ui.label("実長は検定断面から鉄筋端（標準フックは折曲げ開始点）までです。");
    let previous = layout.toward_j;
    ui.horizontal_wrapped(|ui| {
        ui.label("打切り方向");
        ui.radio_value(&mut layout.toward_j, Some(false), "i端側");
        ui.radio_value(&mut layout.toward_j, Some(true), "j端側");
    });
    changed |= previous != layout.toward_j;
    layout.bars.resize(count, Unconfirmed);
    for (i, bar) in layout.bars.iter_mut().enumerate() {
        let previous = *bar;
        ui.push_id(i, |ui| {
            ui.horizontal_wrapped(|ui| {
                ui.label(format!("{}番", i + 1));
                ui.radio_value(bar, Unconfirmed, "未確認");
                ui.radio_value(bar, Through, "通し筋");
                if let Some(length_mm) = layout
                    .toward_j
                    .and_then(|to_j| cutoff_mm[usize::from(to_j)])
                {
                    ui.radio_value(
                        bar,
                        MemberCutoff,
                        format!("部材設定・標準図で打切り {length_mm:.1} mm"),
                    );
                }
                if ui
                    .radio(matches!(bar, Cutoff { .. }), "打切り筋（実長指定）")
                    .clicked()
                    && !matches!(bar, Cutoff { .. })
                {
                    *bar = Cutoff { length_mm: 0. };
                }
                if let Cutoff { length_mm } = bar {
                    number(ui, "実長", length_mm, " mm");
                }
            })
        });
        changed |= previous != *bar;
    }
    if changed {
        layout.single_stage_confirmed = false;
        layout.common_plane_confirmed = false;
        for p in layout.intersections.iter_mut().flatten() {
            p.same_conditions = false;
        }
    }
    ui.checkbox(
        &mut layout.single_stage_confirmed,
        "一段目は全数通し、二段目の打切りは1段階と確認",
    );
    if layout.bars.contains(&Through) {
        ui.checkbox(
            &mut layout.common_plane_confirmed,
            "二段目の通し筋・打切り筋に共通の最不利面を確認",
        );
    }
    for (side, point_input) in layout.intersections.iter_mut().enumerate() {
        if !section.central_bottom && layout.toward_j != Some(side == 1) {
            continue;
        }
        ui.push_id(("intersection", side), |ui| {
            if section.central_bottom {
                ui.label(if side == 0 { "i端側" } else { "j端側" });
            }
            let mut use_distribution = point_input.is_some();
            if ui
                .checkbox(
                    &mut use_distribution,
                    "面積比式に加えて曲げ分布からも ℓ′ を確認",
                )
                .changed()
            {
                *point_input = use_distribution.then(Default::default);
                changed = true;
            }
            if let Some(point) = point_input {
                let old = point.clone();
                ui.horizontal_wrapped(|ui| {
                    number(
                        ui,
                        "通し筋だけの許容曲げ（絶対値）",
                        &mut point.allowable_kn_m,
                        " kN·m",
                    );
                    number(
                        ui,
                        "交点のi端内法面からの位置",
                        &mut point.position_mm,
                        " mm",
                    );
                    number(ui, "交点の符号付き曲げ", &mut point.moment_kn_m, " kN·m");
                });
                ui.add(
                    egui::TextEdit::singleline(&mut point.reference)
                        .hint_text("曲げ分布の参照資料・該当箇所"),
                );
                if old != *point {
                    point.same_conditions = false;
                    changed = true;
                }
                ui.checkbox(
                    &mut point.same_conditions,
                    "同じ検定断面・主筋・降伏条件の交点と確認",
                );
            }
        });
    }
    changed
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
    if let Some(cutoff) = &check.cutoff {
        ui.label(cutoff.detail());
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

use sepika_app::design::{RcBeamBondLayout, RcUltimateBondMomentDistribution};

impl App {
    fn elastic_editor(
        &mut self,
        ui: &mut egui::Ui,
        id: ElemId,
        dir: SeismicDir,
        sign: PushoverSign,
        sections: &[[BeamSection; 2]; 3],
    ) {
        let checks = self.rc_bond_adoptions(dir, sign);
        if !self.session.state().ultimate_include_bond {
            ui.label("大地震時の付着照査を有効にしてください。");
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
        let center = if sections[0][0].clear_midpoint {
            "内法中央"
        } else {
            "材中央"
        };
        for (k, label) in ["i端フェース", center, "j端フェース"].iter().enumerate() {
            for (side, section) in sections[k].iter().enumerate() {
                let count = section.rows[0].0;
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
                                toward_j: match section.cutoff_mm {
                                    [Some(i), Some(j)] => j <= i,
                                    _ => k != 2,
                                },
                                unnecessary_mm: [None; 2],
                                development_mm: None,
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
                        show_central_cutoff(ui, section);
                        let previous =
                            (cutoff.clone(), *toward_j, *unnecessary_mm, *development_mm);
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
                            for (side, distance) in unnecessary_mm.iter_mut().enumerate() {
                                if !section.central_bottom && *toward_j != (side == 1) {
                                    continue;
                                }
                                ui.push_id(side, |ui| {
                                    if section.central_bottom {
                                        ui.label(if side == 0 { "i端側" } else { "j端側" });
                                    }
                                    let mut explicit = distance.is_some();
                                    if ui.checkbox(&mut explicit, "不要断面を指定").changed()
                                    {
                                        *distance = explicit.then_some(0.);
                                    }
                                    if let Some(mm) = distance {
                                        number(ui, "不要断面まで l′", mm, " mm");
                                    } else {
                                        ui.label("不要断面は面積比式");
                                    }
                                });
                            }
                            let standard = section.cutoff_mm[usize::from(*toward_j)];
                            let mut explicit = development_mm.is_some();
                            if ui.checkbox(&mut explicit, "実長を指定").changed() {
                                *development_mm = explicit.then_some(standard.unwrap_or_default());
                            }
                            if let Some(mm) = development_mm {
                                number(ui, "打切りまでの実長", mm, " mm");
                            } else if let Some(mm) = standard {
                                ui.label(format!("部材設定・標準図で打切り {mm:.1} mm"));
                            } else {
                                ui.label("実長を指定してください");
                            }
                        });
                        if previous != (cutoff.clone(), *toward_j, *unnecessary_mm, *development_mm)
                        {
                            *lengths_confirmed = false;
                            input.representative = false;
                        }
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
            preview = Some(
                self.session
                    .preview_elastic_bond(id, dir, sign, input.clone()),
            );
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
                    match self
                        .session
                        .save_elastic_bond(id, dir, sign, record.clone())
                    {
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
