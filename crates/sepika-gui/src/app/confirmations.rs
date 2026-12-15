use super::*;
use result_validity::point_label;
use sepika_design_jp::joint_wiring::RC_JOINT_MIN_ALPHA;
impl App {
    pub(crate) fn holding_rc_joint_ds_ui(&mut self, ui: &mut egui::Ui) {
        use sepika_core::section_shape::SectionShape;
        if !self
            .session
            .core
            .model
            .sections
            .iter()
            .any(|s| matches!(s.shape, Some(SectionShape::RcBeamRect { .. })))
        {
            return;
        }
        ui.collapsing("RC柱梁接合部の保証設計（Ds算定時）", |ui| {
            ui.label("梁降伏型の十字形を対象とします。全主筋が通ると仮定しており、接合部内で止まる筋があると定着不足を見落とすおそれがあります。");
            ui.label("帯筋は表示した間隔上限に従って配置してください。");
            let indices = self.joint_ds_inputs();
            if indices.is_empty() {
                ui.label("増分解析のDs判定用評価点を採用してください。");
            }
            for i in indices {
                ui.push_id(i, |ui| {
                    let input = &self.session.core.scoped.results.as_ref().unwrap().holding_evaluations[i];
                    let mut alpha = input.rc_joint_alpha;
                    ui.label(point_label(input));
                    let changed = ui.horizontal(|ui| {
                        ui.label("応力割増し係数 α");
                        ui.add(egui::DragValue::new(&mut alpha)
                            .speed(0.01).range(RC_JOINT_MIN_ALPHA..=f64::MAX)).changed()
                    }).inner;
                    if changed { if let Err(reason) = self.session.set_joint_ds_alpha(i, alpha) { ui.label(reason); } }
                    let input = &self.session.core.scoped.results.as_ref().unwrap().holding_evaluations[i];
                    match self.joint_ds_rows(input) {
                        Ok(lines) => for line in lines { ui.label(line); },
                        Err(reason) => { ui.label(format!("未算定：{reason}")); }
                    }
                });
            }
        });
    }
}

mod other_collapse;
mod rc_beam;
pub(crate) mod rc_bond;
mod rc_column;
