use super::{
    diagnostics::{DiagnosticSection, DiagnosticStamp, Stage},
    DiagSeverity, DiagTarget, Session,
};
use std::fmt::Write;

#[derive(Default)]
pub(super) struct Cache {
    stamp: Option<DiagnosticStamp>,
    saved: bool,
    filter: String,
    stage: Option<Stage>,
    level: Option<DiagSeverity>,
    sections: Vec<DiagnosticSection>,
    pub(super) counts: (usize, usize),
}

impl Cache {
    pub(super) fn refresh(&mut self, app: &Session) {
        let stamp = app.diagnostic_stamp();
        if self.stamp.as_ref() == Some(&stamp) {
            return;
        }
        self.sections = app.diagnostic_report();
        self.stamp = Some(stamp);
        self.counts = (0, 0);
        for row in self.sections.iter().flat_map(|s| &s.rows) {
            match row.diagnostic.severity {
                DiagSeverity::Error => self.counts.0 += 1,
                DiagSeverity::Warning => self.counts.1 += 1,
                DiagSeverity::Info => {}
            }
        }
    }

    pub(super) fn show(
        &mut self,
        ui: &mut egui::Ui,
        saved: &[DiagnosticSection],
    ) -> Option<DiagTarget> {
        if saved.is_empty() {
            self.saved = false;
        }
        ui.horizontal_wrapped(|ui| {
            if !saved.is_empty() {
                ui.selectable_value(&mut self.saved, false, "現在");
                ui.selectable_value(&mut self.saved, true, "保存時の記録");
            }
            egui::ComboBox::from_id_salt("diagnostic_stage")
                .selected_text(self.stage.map_or("全工程", Stage::label))
                .show_ui(ui, |ui| {
                    ui.selectable_value(&mut self.stage, None, "全工程");
                    let list = if self.saved { saved } else { &self.sections };
                    let mut last = None;
                    for s in list {
                        if last != Some(s.stage) {
                            ui.selectable_value(&mut self.stage, Some(s.stage), s.stage.label());
                            last = Some(s.stage);
                        }
                    }
                });
            ui.selectable_value(&mut self.level, None, "すべて");
            for (level, label) in [
                (DiagSeverity::Error, "ERROR"),
                (DiagSeverity::Warning, "WARN"),
                (DiagSeverity::Info, "INFO"),
            ] {
                ui.selectable_value(&mut self.level, Some(level), label);
            }
            ui.add(
                egui::TextEdit::singleline(&mut self.filter)
                    .desired_width(176.)
                    .hint_text("コード・対象・区分・本文"),
            );
            if ui.button("絞り込み解除").clicked() {
                self.filter.clear();
                self.level = None;
                self.stage = None;
            }
        });
        if self.saved {
            ui.label(
                "保存時点の記録です。現在の入力との一致や採用可否は「現在」で確認してください。",
            );
        }
        let list = if self.saved { saved } else { &self.sections };
        let query = self.filter.trim().to_lowercase();
        let mut selected = None;
        egui::ScrollArea::vertical()
            .id_salt("bottom_diag")
            .auto_shrink([false, false])
            .show(ui, |ui| {
                let mut visible = false;
                for section in list {
                    if self.stage.is_some_and(|stage| stage != section.stage) {
                        continue;
                    }
                    let matches = |row: &&sepika_app::app::diagnostics::DiagnosticGroup| {
                        let d = &row.diagnostic;
                        self.level.is_none_or(|level| level == d.severity)
                            && (query.is_empty()
                                || [
                                    d.code.as_str(),
                                    row.category(),
                                    d.message.as_str(),
                                    d.position.as_deref().unwrap_or(""),
                                    section.label.as_str(),
                                    row.target_label().as_str(),
                                ]
                                .iter()
                                .any(|s| s.to_lowercase().contains(&query)))
                    };
                    let rows = section.rows.iter().filter(matches);
                    let count = rows.clone().count();
                    if count == 0 && (!query.is_empty() || self.level.is_some()) {
                        continue;
                    }
                    visible = true;
                    ui.strong(format!(
                        "{} {}　{}　{}件",
                        section.stage.label(),
                        section.label,
                        section.status.label(),
                        count
                    ));
                    for row in rows {
                        let d = &row.diagnostic;
                        let (color, level) = match d.severity {
                            DiagSeverity::Error => (crate::theme::ERROR_RED, "ERROR"),
                            DiagSeverity::Warning => (crate::theme::WARN_TEXT, "WARN"),
                            DiagSeverity::Info => (crate::theme::UI_TEXT, "INFO"),
                        };
                        let mut line = format!("{level} {} 【{}】 ", d.code, row.category());
                        if section.stage != Stage::Input {
                            match d.target {
                                Some(DiagTarget::Member(id)) => {
                                    write!(line, "部材 #{} ", id.0).unwrap()
                                }
                                Some(DiagTarget::Node(id)) => {
                                    write!(line, "節点 #{} ", id.0).unwrap()
                                }
                                None => {}
                            }
                        }
                        if let Some(position) = &d.position {
                            write!(line, "{position} ").unwrap();
                        }
                        line.push_str(&d.message);
                        if row.occurrences > 1 {
                            write!(line, "　発生{}回", row.occurrences).unwrap();
                        }
                        if !row.steps.is_empty() {
                            write!(line, "　ステップ {}", row.step_list()).unwrap();
                            if let (Some(peak), Some(step)) = (row.peak_ratio, d.step) {
                                write!(line, "　最大比 {peak:.3}（ステップ {step}）").unwrap();
                            }
                        }
                        let text = egui::RichText::new(line).color(color);
                        if let Some(target) = d.target.filter(|_| !self.saved) {
                            if ui
                                .selectable_label(false, text)
                                .on_hover_text("クリックで 3D 選択")
                                .clicked()
                            {
                                selected = Some(target);
                            }
                        } else {
                            ui.label(text);
                        }
                    }
                }
                if !visible {
                    ui.label("条件に一致する診断はありません。");
                }
            });
        selected
    }
}
