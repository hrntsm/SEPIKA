//! 右ドック インスペクタ。

use super::*;
use crate::app::references::{position_evidence, CheckEvidence};
use crate::table_util::fmt_section_prop;
use sepika_app::units::to_display::{area_cm2, inertia_cm4};

pub(crate) fn section_member_ids(
    model: &sepika_app::model::Model,
    sec_id: SectionId,
) -> Vec<ElemId> {
    model
        .elements
        .iter()
        .filter(|e| crate::tables::members::assigned_sections(model, e).any(|id| id == sec_id))
        .map(|e| e.id)
        .collect()
}

impl App {
    /// 右ペイン：選択要素のインスペクタ。
    pub(crate) fn inspector_panel(&mut self, ui: &mut egui::Ui) {
        self.reference_panel(ui);
        let mut duplicate_member = None;
        let mut highlight_section_members: Option<Vec<ElemId>> = None;
        let display_model = if self.ui.scoped.selection.active_member().is_some()
            || self.ui.scoped.nav.focus_section.is_some()
        {
            crate::viewer::wall_expanded_view_model(&self.session.state().model)
        } else {
            std::borrow::Cow::Borrowed(&self.session.state().model)
        };
        ui.scope(|ui| {
            crate::theme::panel_heading(ui, "インスペクタ", "属性・結果を参照");

            if let Some(id) = self.ui.scoped.nav.focus_vibration_case {
                if let Some(case) = self
                    .session
                    .state()
                    .model
                    .vibration_cases
                    .iter()
                    .find(|c| c.id == id)
                {
                    ui.strong("表示中の立体振動ケース");
                    crate::theme::name_label(ui, &format!("名称: {}", case.name));
                    crate::theme::name_label(ui, &format!("波形: {}", case.wave_name));
                    ui.label(format!(
                        "方向: {}",
                        match case.dir {
                            sepika_app::model::VibrationThDir::X => "X",
                            sepika_app::model::VibrationThDir::Y => "Y",
                            sepika_app::model::VibrationThDir::Xy => "X+Y",
                        }
                    ));
                    ui.label(format!(
                        "解析: {}",
                        if case.nonlinear {
                            "非線形"
                        } else {
                            "線形"
                        }
                    ));
                    ui.separator();
                }
            } else if let Some(id) = self.ui.scoped.nav.focus_lumped_vibration_case {
                if let Some(case) = self
                    .session
                    .state()
                    .model
                    .lumped_vibration_cases
                    .iter()
                    .find(|c| c.id == id)
                {
                    ui.strong("表示中の質点系振動ケース");
                    crate::theme::name_label(ui, &format!("名称: {}", case.name));
                    crate::theme::name_label(ui, &format!("波形: {}", case.wave_name));
                    ui.label(format!(
                        "方向: {}",
                        match case.dir {
                            sepika_app::model::LumpedVibrationDir::X => "X",
                            sepika_app::model::LumpedVibrationDir::Y => "Y",
                        }
                    ));
                    ui.label(format!(
                        "解析: {}・{}",
                        if case.nonlinear {
                            "非線形"
                        } else {
                            "線形"
                        },
                        match case.dim {
                            sepika_app::model::LumpedVibrationDim::Planar => "2次元",
                            sepika_app::model::LumpedVibrationDim::Spatial => "3次元",
                        }
                    ));
                    ui.separator();
                }
            }

            let count = self
                .ui
                .scoped
                .selection
                .members()
                .len()
                .max(self.ui.scoped.selection.nodes().len())
                .max(usize::from(
                    self.ui.scoped.selection.active_secondary_member().is_some(),
                ));
            if count > 0 {
                ui.label(format!("幾何選択: {count} 件"));
            }
            if count > 1
                && self.ui.scoped.selection.active_member().is_none()
                && self.ui.scoped.selection.active_node().is_none()
            {
                ui.label("複数選択中（個別の注目対象なし）");
            }
            if let Some(id) = self.ui.scoped.selection.active_secondary_member() {
                if let Some(member) = self.session.state().model.secondary_member(id) {
                    ui.strong(format!(
                        "{} ID: {}",
                        if member.kind == sepika_app::model::SecondaryMemberKind::Post {
                            "間柱"
                        } else {
                            "小梁"
                        },
                        id.0
                    ));
                    crate::theme::name_label(ui, &format!("符号: {}", member.name));
                    if let Some(section) = member
                        .section
                        .and_then(|id| self.session.state().model.section(id))
                    {
                        crate::theme::name_label(ui, &format!("断面: {}", section.name));
                    }
                    ui.label("偏心は表示専用です。荷重伝達・重量・検定には使いません。");
                    for (side, offset) in member.end_offsets_mm.iter().enumerate() {
                        ui.label(format!(
                            "{}端 XYZ偏心 [mm]: {:.1}, {:.1}, {:.1}",
                            if side == 0 { "i" } else { "j" },
                            offset[0],
                            offset[1],
                            offset[2]
                        ));
                    }
                    if let Ok(placement) = self
                        .session
                        .state()
                        .model
                        .beam_placement(sepika_app::model::SupportMemberId::Secondary(id))
                    {
                        for (side, p) in placement.actual_ends.iter().enumerate() {
                            ui.label(format!(
                                "{}端 表示位置 [mm]: {:.1}, {:.1}, {:.1}",
                                if side == 0 { "i" } else { "j" },
                                p[0],
                                p[1],
                                p[2]
                            ));
                        }
                    }
                    ui.separator();
                }
            }
            if let Some(elem_id) = self.ui.scoped.selection.active_member() {
                if let Some(e) = display_model.element(elem_id) {
                    ui.label(format!("部材 ID: {}", e.id.0));
                    let n0 = e.nodes.first().map(|n| n.0).unwrap_or(0);
                    let n1 = e.nodes.get(1).map(|n| n.0).unwrap_or(0);
                    ui.label(format!("節点 I/J: {} / {}", n0, n1));
                    if let Ok(Some(ends)) = display_model.primary_frame_axis_ends(e) {
                        for (side, position) in ends.iter().enumerate() {
                            let offset = e.end_offsets_mm[side];
                            let end = if side == 0 { "i" } else { "j" };
                            ui.label(format!(
                                "{end}端 XYZ偏心 [mm]: {:.1}, {:.1}, {:.1}",
                                offset[0], offset[1], offset[2]
                            ));
                            ui.label(format!(
                                "{end}端 実材軸位置 [mm]: {:.1}, {:.1}, {:.1}",
                                position[0], position[1], position[2]
                            ));
                        }
                    }

                    if display_model.has_member_end_sections(e) {
                        crate::tables::members::show_section_positions(ui, &display_model, e);
                        ui.strong("中央断面（弾性剛性・自重）");
                    }
                    if let Some(sec_id) = e.section {
                        if let Some(sec) = self
                            .session
                            .state()
                            .model
                            .sections
                            .get(sec_id.index())
                            .filter(|s| s.id == sec_id)
                        {
                            crate::theme::name_label(ui, &format!("断面: {}", sec.name));
                            ui.label(format!("断面 ID: {}", sec_id.0));
                            ui.label(format!(
                                "  A = {} cm²",
                                fmt_section_prop(area_cm2(sec.area))
                            ));
                            ui.label(format!(
                                "  Iy= {} cm⁴",
                                fmt_section_prop(inertia_cm4(sec.iy))
                            ));
                            ui.label(format!(
                                "  Iz= {} cm⁴",
                                fmt_section_prop(inertia_cm4(sec.iz))
                            ));
                            let n_used = section_member_ids(&display_model, sec_id).len();
                            ui.colored_label(
                                crate::theme::UI_ACCENT,
                                format!("この断面を使う {} 部材に影響", n_used),
                            );
                            ui.label("編集操作: 断面を複製して割当");
                            if self.session.state().model.element(elem_id).is_some()
                                && ui.button("📋 複製してこの部材だけ別断面に").clicked()
                            {
                                duplicate_member = Some(elem_id);
                            }
                        }
                    } else {
                        ui.label("断面: 未割当");
                    }
                    if let Some(mat) = self.session.state().model.element_material(e) {
                        crate::theme::name_label(ui, &format!("材料: {}", mat.name));
                        ui.label(format!("材料 ID: {}", mat.id.0));
                        ui.label(format!("  E = {:.1} N/mm²", mat.young));
                        if let Some(fc) = mat.fc {
                            ui.label(format!("  Fc = {:.1} N/mm²", fc));
                        }
                    }
                    ui.separator();
                    if let Some(r) = self.current_design_results() {
                        let positions = r
                            .member_checks
                            .iter()
                            .find(|m| m.elem == elem_id)
                            .map(|m| m.positions.as_slice())
                            .unwrap_or(&[]);
                        ui.label(format!("検定結果（{} 件）", positions.len()));
                        if let Some(scope) = positions.iter().find_map(|position| {
                            position.seismic_scope.as_ref().map(|s| s.overview())
                        }) {
                            ui.add(egui::Label::new(scope).wrap());
                        }
                        let labels =
                            crate::app::CheckPositionLabels::new(&self.session.state().model);
                        for (p, evidence) in position_evidence(positions).take(8) {
                            let location = labels.display(elem_id, p.xi);
                            match evidence {
                                CheckEvidence::Complete { ratio, ok, .. } => {
                                    let (color, state) = crate::theme::ratio_status(ratio);
                                    let line = if ok {
                                        format!("{location} 検定比={ratio:.3}")
                                    } else {
                                        format!("{location} 検定比={ratio:.3} {state}")
                                    };
                                    ui.colored_label(color, line);
                                }
                                CheckEvidence::Incomplete {
                                    known_ng, reason, ..
                                } => {
                                    if let Some(ratio) = known_ng {
                                        let (color, _) = crate::theme::ratio_status(ratio);
                                        ui.colored_label(
                                            color,
                                            format!(
                                                "{location} 検定比={ratio:.3} NG（未評価あり）"
                                            ),
                                        );
                                    }
                                    ui.colored_label(
                                        crate::theme::UI_MUTED,
                                        format!("{location} {reason}"),
                                    );
                                }
                                CheckEvidence::Skipped(reason) => {
                                    ui.colored_label(
                                        crate::theme::UI_MUTED,
                                        format!("{location} 検定不能（{reason}）"),
                                    );
                                }
                            }
                        }
                        if positions.len() > 8 {
                            ui.label(format!("  ... 他 {} 件", positions.len() - 8));
                        }
                    }
                } else {
                    ui.colored_label(crate::theme::UI_MUTED, "部材を選択してください");
                }
            } else {
                ui.colored_label(crate::theme::UI_MUTED, "部材を選択してください");
            }

            if let Some(sec_id) = self.ui.scoped.nav.focus_section {
                if let Some(sec) = self.session.state().model.section(sec_id) {
                    ui.separator();
                    ui.strong("表示中の断面");
                    crate::theme::name_label(ui, &format!("名前: {}", sec.name));
                    ui.label(format!("断面 ID: {}", sec_id.0));
                    ui.label(format!(
                        "  A = {} cm²",
                        fmt_section_prop(area_cm2(sec.area))
                    ));
                    ui.label(format!(
                        "  Iy= {} cm⁴",
                        fmt_section_prop(inertia_cm4(sec.iy))
                    ));
                    ui.label(format!(
                        "  Iz= {} cm⁴",
                        fmt_section_prop(inertia_cm4(sec.iz))
                    ));
                    let used = section_member_ids(&display_model, sec_id);
                    ui.label(format!("使用部材数: {}", used.len()));
                    if ui.button("🔍 使用部材を3Dハイライト").clicked() {
                        highlight_section_members = Some(used);
                    }
                }
            }

            ui.separator();
            if let Some(node_id) = self.ui.scoped.selection.active_node() {
                if let Some(node) = self.session.state().model.node(node_id) {
                    ui.label(format!("節点 ID: {}", node.id.0));
                    ui.label(format!(
                        "座標: ({:.3}, {:.3}, {:.3})",
                        node.coord[0], node.coord[1], node.coord[2]
                    ));
                    let is_fixed = node.restraint.0 != 0;
                    if is_fixed {
                        ui.label("拘束: あり");
                    } else {
                        ui.label("拘束: なし");
                    }
                }
            }
        });

        if let Some(member) = duplicate_member {
            self.apply_model_edit(Box::new(sepika_app::edit::DuplicateSectionForMember {
                member,
            }));
        }
        if let Some(members) = highlight_section_members {
            self.select_members(members, None);
        }
    }
}
