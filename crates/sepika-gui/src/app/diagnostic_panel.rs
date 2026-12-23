use super::{
    diagnostics::{DiagnosticSection, DiagnosticStamp, Stage},
    DiagSeverity, DiagTarget, Session,
};
use std::fmt::Write;

#[derive(Default)]
pub(super) struct Cache {
    stamp: Option<DiagnosticStamp>,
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

    pub(super) fn show(&self, ui: &mut egui::Ui) -> Option<DiagTarget> {
        let mut selected = None;
        egui::ScrollArea::vertical()
            .id_salt("bottom_diag")
            .auto_shrink([false, false])
            .show(ui, |ui| {
                for section in &self.sections {
                    ui.strong(format!(
                        "{} {}　{}　{}件",
                        section.stage.label(),
                        section.label,
                        section.status.label(),
                        section.rows.len()
                    ));
                    for row in &section.rows {
                        let d = &row.diagnostic;
                        let (color, level) = match d.severity {
                            DiagSeverity::Error => (crate::theme::ERROR_RED, "ERROR"),
                            DiagSeverity::Warning => (crate::theme::WARN_TEXT, "WARN"),
                            DiagSeverity::Info => (crate::theme::UI_TEXT, "INFO"),
                        };
                        let mut line = format!("{level} {} ", d.code);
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
                        if let (Some(first), Some(last)) = (row.first_step, row.last_step) {
                            write!(line, "　ステップ {first}").unwrap();
                            if first != last {
                                write!(line, "～{last}").unwrap();
                            }
                            if let (Some(peak), Some(step)) = (row.peak_ratio, d.step) {
                                write!(line, "　最大比 {peak:.3}（ステップ {step}）").unwrap();
                            }
                        }
                        let text = egui::RichText::new(line).color(color);
                        if let Some(target) = d.target {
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
            });
        selected
    }
}
