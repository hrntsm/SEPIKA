use super::*;
use sepika_design_jp::ultimate::UltimateCheck;

impl App {
    pub(crate) fn rc_bond_inputs(&mut self, ui: &mut egui::Ui) {
        ui.collapsing("RC梁・柱の付着照査と設計採用", |ui| {
            ui.label("各方向で応力度とカットオフ筋の必要延長を確認します。別途照査・省略の記録は付着による採用保留にだけ反映し、計算値や他の検定結果を変更しません。");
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
            let checks = self.rc_bond_adoptions(dir, sign);
            ui.label(checks.description(id));
            if matches!(checks.for_member(id), RcBondAdoption::Failed(_)) || !self.study_is_main() {
                return;
            }
            let draft = key.with(checks.digest(id, &Evidence::default()));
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
