use super::*;
use crate::tables::members::{assigned_sections, end_section_label};
use sepika_app::analysis::AnalysisSettings;
pub(crate) use sepika_app::app::references::*;
pub(crate) fn recorded_member_material_lines(
    model: &sepika_app::model::Model,
    member: &sepika_app::model::ElementData,
) -> Vec<String> {
    [
        ("主材料", model.element_material(member)),
        ("主筋", model.element_rebar_material(member)),
        ("せん断補強筋", model.element_shear_rebar_material(member)),
    ].into_iter().map(|(role, material)| {
        material.map_or_else(
            || format!("計算時の実解決材料 / {role}: 未割当・解決不能（形状により対象外の役割を含む）"),
            |material| format!("計算時の実解決材料 / {role}: #{} {} / Fc={:?} N/mm² / Fy={:?} N/mm² / E={} N/mm²", material.id.0, material.name, material.fc, material.fy, material.young),
        )
    }).collect()
}
#[derive(Clone, Copy)]
pub enum ReferenceView {
    Diagram,
    Table,
    Detail,
}

impl App {
    pub fn current_display_conditions(&self) -> Result<DisplayConditions, String> {
        use crate::viewer::ViewMode;
        let content = self.active_workspace_content();
        if content != super::workspace::Content::Drawing
            && !(content == super::workspace::Content::Results
                && self.ui.view.results_view == ResultsView::Spatial)
        {
            return Err(
                "表・グラフからの表示条件固定には未対応です。主領域の図を選択してください。".into(),
            );
        }
        let view = self.active_viewport();
        let diagram = match view.view_mode {
            ViewMode::Shape => ReferenceDiagram::Shape,
            ViewMode::Deformed => ReferenceDiagram::Deformed,
            ViewMode::Force => ReferenceDiagram::Force,
            ViewMode::Mode => ReferenceDiagram::Mode,
            ViewMode::Hinge => ReferenceDiagram::Hinge,
            ViewMode::TimeHistory => ReferenceDiagram::TimeHistory,
            ViewMode::LumpedMode => ReferenceDiagram::LumpedMode,
            ViewMode::LumpedTimeHistory => ReferenceDiagram::LumpedTimeHistory,
            _ => return Err("この表示種別の結果参照固定には未対応です。形状・変形・応力・モード・ヒンジ・時刻歴の図で固定してください。".into()),
        };
        let frame = view.frame_target.map(|target| match target {
            sepika_app::geometry::FrameTarget::Story(id) => ReferenceTarget::Story(id),
            sepika_app::geometry::FrameTarget::Axis { group, axis } => {
                ReferenceTarget::Axis { group, axis }
            }
        });
        let force_components = (diagram == ReferenceDiagram::Force)
            .then(|| crate::viewer::ForceComponent::ALL.map(|c| view.force_components.is_on(c)));
        let unit = match diagram {
            ReferenceDiagram::Force => "kN・kN·m",
            ReferenceDiagram::Deformed
            | ReferenceDiagram::TimeHistory
            | ReferenceDiagram::LumpedTimeHistory => "mm",
            _ => "無次元／形状",
        };
        Ok(DisplayConditions {
            combination_id: None,
            check: None,
            diagram: Some(diagram),
            force_components,
            frame,
            component: (diagram == ReferenceDiagram::Force).then(|| {
                view.force_components
                    .selected()
                    .map(|c| format!("{c:?}"))
                    .collect::<Vec<_>>()
                    .join("/")
            }),
            unit: Some(unit.into()),
            direction: matches!(diagram, ReferenceDiagram::Hinge).then(|| {
                format!(
                    "{:?}",
                    view.pushover_dir
                        .unwrap_or(self.session.state().scoped.pushover_view_dir)
                )
            }),
            mode: matches!(
                diagram,
                ReferenceDiagram::Mode | ReferenceDiagram::LumpedMode
            )
            .then_some(view.view_mode_idx as u32),
            step: match diagram {
                ReferenceDiagram::TimeHistory | ReferenceDiagram::LumpedTimeHistory => {
                    Some(view.th_frame as u32)
                }
                ReferenceDiagram::Hinge => view.hinge_step.map(|step| step as u32),
                _ => None,
            },
            position: None,
        })
    }

    pub fn show_result_reference(
        &mut self,
        reference: &ResultReference,
        view: ReferenceView,
        reveal: bool,
    ) -> Result<(), String> {
        self.resolve_result_reference(reference)?;
        self.validate_reference_display(reference)?;
        if let Some(frame) = reference.display.frame {
            if !matches!(
                frame,
                ReferenceTarget::Story(_) | ReferenceTarget::Axis { .. }
            ) || !self.reference_target_exists(frame)
            {
                return Err("表示条件の階・通りが取得不能です。".into());
            }
        }
        let frame = reference.display.frame.map(|frame| match frame {
            ReferenceTarget::Story(id) => sepika_app::geometry::FrameTarget::Story(id),
            ReferenceTarget::Axis { group, axis } => {
                sepika_app::geometry::FrameTarget::Axis { group, axis }
            }
            _ => unreachable!(),
        });
        if !reveal && self.reference_hidden_in(reference.target.target, frame) {
            return Err(
                "対象は保存した階・通りで非表示です。「対象を表示」で表示できます。".into(),
            );
        }
        let static_key = match &reference.kind {
            ResultInputKey::Static(key) => Some(StaticKey::Case(*key)),
            ResultInputKey::Combo(id) => Some(StaticKey::Combo(
                self.session
                    .state()
                    .scoped
                    .results
                    .as_ref()
                    .and_then(|b| b.combos.iter().position(|(_, c)| &c.id == id))
                    .ok_or("組合せ結果は取得不能です。")?,
            )),
            _ => None,
        };
        let playback = match (&reference.kind, reference.display.step) {
            (ResultInputKey::TimeHistory(id), Some(step)) => self
                .session
                .state()
                .scoped
                .results
                .as_ref()
                .and_then(|bundle| bundle.time_history_for(*id))
                .and_then(|result| result.recording.as_ref())
                .and_then(|recording| recording.frame_time.get(step as usize))
                .map(|time| (step as usize, *time)),
            (ResultInputKey::LumpedTimeHistory(id), Some(step)) => self
                .session
                .state()
                .scoped
                .results
                .as_ref()
                .and_then(|bundle| bundle.lumped_result_for(*id))
                .and_then(|result| result.response.as_ref())
                .and_then(|response| response.time.get(step as usize))
                .map(|time| (step as usize, *time)),
            _ => None,
        };
        if playback.is_some_and(|(_, time)| !time.is_finite()) {
            return Err("参照するステップの時刻は取得不能です。".into());
        }
        self.show_reference_at(&reference.target, view, true, Tab::Results)?;
        self.ui.view.frame_target = if reveal {
            None
        } else {
            reference.display.frame.map(|frame| match frame {
                ReferenceTarget::Story(id) => sepika_app::geometry::FrameTarget::Story(id),
                ReferenceTarget::Axis { group, axis } => {
                    sepika_app::geometry::FrameTarget::Axis { group, axis }
                }
                _ => unreachable!(),
            })
        };
        if let Some(diagram) = reference.display.diagram {
            use crate::viewer::ViewMode;
            self.ui.view.view_mode = match diagram {
                ReferenceDiagram::Shape => ViewMode::Shape,
                ReferenceDiagram::Deformed => ViewMode::Deformed,
                ReferenceDiagram::Force => ViewMode::Force,
                ReferenceDiagram::Mode => ViewMode::Mode,
                ReferenceDiagram::Hinge => ViewMode::Hinge,
                ReferenceDiagram::TimeHistory => ViewMode::TimeHistory,
                ReferenceDiagram::LumpedMode => ViewMode::LumpedMode,
                ReferenceDiagram::LumpedTimeHistory => ViewMode::LumpedTimeHistory,
            };
        }
        if let Some(flags) = reference.display.force_components {
            for (component, enabled) in crate::viewer::ForceComponent::ALL.into_iter().zip(flags) {
                *self.ui.view.force_components.flag_mut(component) = enabled;
            }
        }
        if let Some(mode) = reference.display.mode {
            self.ui.view.view_mode_idx = mode as usize;
        }
        if reference.display.diagram == Some(ReferenceDiagram::Hinge) {
            self.ui.view.hinge_step = reference.display.step.map(|step| step as usize);
        } else if let Some(step) = reference.display.step {
            self.ui.view.th_frame = step as usize;
        }
        match reference.kind {
            ResultInputKey::Pushover(dir) => self.ui.view.viewport.pushover_dir = Some(dir),
            ResultInputKey::TimeHistory(id) => self.bind_spatial_case_to_active_view(id),
            ResultInputKey::LumpedTimeHistory(id) => self.bind_lumped_case_to_active_view(id),
            _ => {}
        }
        if let Some((frame, time)) = playback {
            self.ui.view.th_frame = frame;
            self.ui.view.th_play_time = time;
            self.ui.view.th_playing = false;
        }
        if let Some(id) = reference.display.combination_id {
            let i = self
                .session
                .state()
                .scoped
                .results
                .as_ref()
                .ok_or("検定結果なし")?
                .check_index(id)?;
            if !self.session.select_check_detail(i) {
                return Err("検定組合せが欠落しています".into());
            }
            self.ui.view.viewport.check_scope = crate::app::CheckScope::Combination(id);
        }
        if let Some(key) = static_key {
            self.ui.view.viewport.static_key = Some(key);
            self.ui.view.viewport.static_unavailable = false;
        }
        Ok(())
    }

    fn validate_reference_display(&self, reference: &ResultReference) -> Result<(), String> {
        let Some(diagram) = reference.display.diagram else {
            return Err("表示種別が未指定です。".into());
        };
        let compatible = match diagram {
            ReferenceDiagram::Shape => true,
            ReferenceDiagram::Deformed | ReferenceDiagram::Force => matches!(
                reference.kind,
                ResultInputKey::Static(_) | ResultInputKey::Combo(_)
            ),
            ReferenceDiagram::Mode => reference.kind == ResultInputKey::Modal,
            ReferenceDiagram::Hinge => matches!(reference.kind, ResultInputKey::Pushover(_)),
            ReferenceDiagram::TimeHistory => {
                matches!(reference.kind, ResultInputKey::TimeHistory(_))
            }
            ReferenceDiagram::LumpedMode | ReferenceDiagram::LumpedTimeHistory => {
                matches!(reference.kind, ResultInputKey::LumpedTimeHistory(_))
            }
        };
        if !compatible {
            return Err("結果種別と表示条件が一致しません。".into());
        }
        let expected_unit = match diagram {
            ReferenceDiagram::Force => "kN・kN·m",
            ReferenceDiagram::Deformed
            | ReferenceDiagram::TimeHistory
            | ReferenceDiagram::LumpedTimeHistory => "mm",
            _ => "無次元／形状",
        };
        if reference.display.unit.as_deref() != Some(expected_unit) {
            return Err("この表示単位には未対応です。単位を現在値で代用しません。".into());
        }
        if diagram == ReferenceDiagram::Force {
            let flags = reference
                .display
                .force_components
                .ok_or("応力成分が未指定です。")?;
            let components = crate::viewer::ForceComponent::ALL
                .into_iter()
                .zip(flags)
                .filter(|(_, enabled)| *enabled)
                .map(|(component, _)| format!("{component:?}"))
                .collect::<Vec<_>>()
                .join("/");
            if reference.display.component.as_ref() != Some(&components) {
                return Err("応力成分の指定が一致しません。".into());
            }
        }
        if matches!(
            diagram,
            ReferenceDiagram::Mode | ReferenceDiagram::LumpedMode
        ) && reference.display.mode.is_none()
        {
            return Err("モードが未指定です。".into());
        }
        if matches!(
            diagram,
            ReferenceDiagram::TimeHistory | ReferenceDiagram::LumpedTimeHistory
        ) && reference.display.step.is_none()
        {
            return Err("ステップが未指定です。".into());
        }
        if let ResultInputKey::Pushover(direction) = reference.kind {
            if diagram == ReferenceDiagram::Hinge
                && reference.display.direction.as_deref() != Some(&format!("{direction:?}"))
            {
                return Err("加力方向の指定が一致しません。".into());
            }
        }
        if reference.display.position.is_some() {
            return Err("この図の評価位置指定には未対応です。位置を現在値で代用しません。".into());
        }
        let bundle = self
            .session
            .state()
            .scoped
            .results
            .as_ref()
            .ok_or("結果がありません。")?;
        if let Some(mode) = reference.display.mode {
            let count = match reference.kind {
                ResultInputKey::Modal => bundle.modal.as_ref().map_or(0, |m| m.shapes.len()),
                ResultInputKey::LumpedTimeHistory(id) => bundle
                    .lumped_result_for(id)
                    .map_or(0, |r| r.modal.shapes.len()),
                _ => 0,
            };
            if mode as usize >= count {
                return Err("参照するモードは取得不能です。".into());
            }
        }
        if let Some(step) = reference.display.step {
            let count = match reference.kind {
                ResultInputKey::TimeHistory(id) => bundle
                    .time_history_for(id)
                    .and_then(|r| r.recording.as_ref())
                    .map_or(0, |r| r.frame_time.len()),
                ResultInputKey::LumpedTimeHistory(id) => bundle
                    .lumped_result_for(id)
                    .and_then(|r| r.response.as_ref())
                    .map_or(0, |r| r.time.len()),
                ResultInputKey::Pushover(dir) => {
                    let run = match dir {
                        SeismicDir::X => bundle.pushover_x.as_ref(),
                        SeismicDir::Y => bundle.pushover_y.as_ref(),
                    };
                    let member = match reference.target.target {
                        ReferenceTarget::Member(id) => Some(id),
                        _ => None,
                    };
                    run.and_then(|r| r.member_history.iter().find(|h| Some(h.elem) == member))
                        .map_or(0, |h| h.records.len())
                }
                _ => 0,
            };
            if step as usize >= count {
                return Err("参照するステップは取得不能です。".into());
            }
        }
        Ok(())
    }

    pub fn freeze_selected_references(&mut self) -> Result<(), String> {
        let mut selected: Vec<_> = self
            .ui
            .scoped
            .selection
            .nodes()
            .iter()
            .copied()
            .map(ReferenceTarget::Node)
            .chain(
                self.ui
                    .scoped
                    .selection
                    .members()
                    .iter()
                    .copied()
                    .map(ReferenceTarget::Member),
            )
            .collect();
        if selected.is_empty() {
            if let Some(id) = self.ui.scoped.nav.focus_section {
                selected.push(ReferenceTarget::Section(id));
            }
            if let Some(id) = self.ui.scoped.nav.focus_material {
                selected.push(ReferenceTarget::Material(id));
            }
            if let Some(id) = self.ui.scoped.nav.focus_load_case {
                selected.push(ReferenceTarget::LoadCase(id));
            }
            if let Some(frame) = self.active_viewport().frame_target {
                selected.push(match frame {
                    sepika_app::geometry::FrameTarget::Story(id) => ReferenceTarget::Story(id),
                    sepika_app::geometry::FrameTarget::Axis { group, axis } => {
                        ReferenceTarget::Axis { group, axis }
                    }
                });
            }
        }
        self.session.freeze_references(selected)
    }

    pub fn show_reference(
        &mut self,
        reference: &TargetReference,
        view: ReferenceView,
        reveal: bool,
    ) -> Result<(), String> {
        let destination = if matches!(
            reference.target,
            ReferenceTarget::Vibration(_) | ReferenceTarget::LumpedVibration(_)
        ) {
            Tab::Results
        } else {
            Tab::Model
        };
        self.show_reference_at(reference, view, reveal, destination)
    }

    fn show_reference_at(
        &mut self,
        reference: &TargetReference,
        view: ReferenceView,
        reveal: bool,
        destination: Tab,
    ) -> Result<(), String> {
        let target = self.resolve_target_reference(reference)?;
        self.require_reference_view(target, view)?;
        self.show_resolved_reference(reference, target, view, reveal, destination)
    }

    pub(super) fn require_reference_view(
        &self,
        target: ReferenceTarget,
        view: ReferenceView,
    ) -> Result<(), String> {
        match (target, view) {
            (
                ReferenceTarget::Material(_)
                | ReferenceTarget::LoadCase(_)
                | ReferenceTarget::Combination(_),
                ReferenceView::Diagram,
            ) => {
                return Err(
                    "この対象の図表示には未対応です。表または詳細を使用してください。".into(),
                )
            }
            (
                ReferenceTarget::Story(_)
                | ReferenceTarget::Vibration(_)
                | ReferenceTarget::LumpedVibration(_),
                ReferenceView::Table,
            ) => return Err("この対象の表表示には未対応です。詳細を使用してください。".into()),
            (ReferenceTarget::Vibration(id), ReferenceView::Diagram) => {
                self.require_result_input(ResultInputKey::TimeHistory(id))?
            }
            (ReferenceTarget::LumpedVibration(id), ReferenceView::Diagram) => {
                self.require_result_input(ResultInputKey::LumpedTimeHistory(id))?
            }
            (ReferenceTarget::Section(id), ReferenceView::Diagram)
                if !self.session.state().model.elements.iter().any(|member| {
                    assigned_sections(&self.session.state().model, member).any(|s| s == id)
                }) =>
            {
                return Err("この断面を使う表示対象部材がありません。".into())
            }
            _ => {}
        }
        Ok(())
    }

    fn show_resolved_reference(
        &mut self,
        reference: &TargetReference,
        target: ReferenceTarget,
        view: ReferenceView,
        reveal: bool,
        destination: Tab,
    ) -> Result<(), String> {
        if self.reference_hidden(target) && !reveal {
            return Err("対象は現在の階・通りで非表示です。「対象を表示」で表示できます。".into());
        }
        if matches!(view, ReferenceView::Diagram) {
            self.ui.view.active_tab = destination;
            self.show_workspace_reference_diagram();
        }
        if reveal {
            self.ui.view.frame_target = None;
        }
        self.ui.scoped.opened_reference = Some(reference.clone());
        self.ui.scoped.nav.focus_section = None;
        self.ui.scoped.nav.focus_material = None;
        self.ui.scoped.nav.focus_load_case = None;
        self.ui.scoped.nav.focus_vibration_case = None;
        self.ui.scoped.nav.focus_lumped_vibration_case = None;
        if !matches!(
            target,
            ReferenceTarget::Node(_) | ReferenceTarget::Member(_)
        ) {
            self.clear_geometry_selection();
        }
        match target {
            ReferenceTarget::Node(id) => self.select_node(id),
            ReferenceTarget::Member(id) => self.select_member(id),
            ReferenceTarget::Section(id) => {
                self.ui.scoped.nav.focus_section = Some(id);
                if matches!(view, ReferenceView::Diagram) {
                    let members = self
                        .session
                        .state()
                        .model
                        .elements
                        .iter()
                        .filter(|member| {
                            assigned_sections(&self.session.state().model, member).any(|s| s == id)
                        })
                        .map(|member| member.id)
                        .collect();
                    self.select_members(members, None);
                }
            }
            ReferenceTarget::Material(id) => self.ui.scoped.nav.focus_material = Some(id),
            ReferenceTarget::Story(id) => {
                self.ui.view.frame_target = Some(sepika_app::geometry::FrameTarget::Story(id))
            }
            ReferenceTarget::Axis { group, axis } => {
                self.ui.view.frame_target =
                    Some(sepika_app::geometry::FrameTarget::Axis { group, axis })
            }
            ReferenceTarget::LoadCase(id) => self.ui.scoped.nav.focus_load_case = Some(id),
            ReferenceTarget::Combination(index) => {
                let id = &self.session.state().model.combinations[index].id;
                let result = self
                    .session
                    .state()
                    .scoped
                    .results
                    .as_ref()
                    .and_then(|b| b.combos.iter().position(|(_, c)| &c.id == id));
                self.ui.scoped.nav.focus_result = result.map(StaticKey::Combo);
            }
            ReferenceTarget::Vibration(id) => {
                self.ui.scoped.nav.focus_vibration_case = Some(id);
                if matches!(view, ReferenceView::Diagram) {
                    self.bind_spatial_case_to_active_view(id);
                    self.ui.view.viewport.view_mode = crate::viewer::ViewMode::TimeHistory;
                }
            }
            ReferenceTarget::LumpedVibration(id) => {
                self.ui.scoped.nav.focus_lumped_vibration_case = Some(id);
                if matches!(view, ReferenceView::Diagram) {
                    self.bind_lumped_case_to_active_view(id);
                    self.ui.view.viewport.view_mode = crate::viewer::ViewMode::LumpedTimeHistory;
                }
            }
        }
        match view {
            ReferenceView::Diagram => {
                if !matches!(
                    target,
                    ReferenceTarget::Vibration(_) | ReferenceTarget::LumpedVibration(_)
                ) {
                    self.ui.view.active_tab = destination;
                    self.ui.view.view_mode = crate::viewer::ViewMode::Shape;
                }
                self.show_workspace_reference_diagram();
            }
            ReferenceView::Table => {
                self.enter_workspace();
                self.ui.view.bottom_dock_open = true;
                self.ui.view.bottom_tab = BottomTab::Model;
                self.ui.view.model_tab = match target {
                    ReferenceTarget::Node(_) => ModelTab::Nodes,
                    ReferenceTarget::Member(_) => ModelTab::Members,
                    ReferenceTarget::Section(_) => ModelTab::Sections,
                    ReferenceTarget::Material(_) => ModelTab::Materials,
                    ReferenceTarget::Axis { .. } => ModelTab::Axes,
                    _ => {
                        self.ui.view.bottom_tab = BottomTab::Loads;
                        ModelTab::Nodes
                    }
                };
                self.promote_table(if self.ui.view.bottom_tab == BottomTab::Loads {
                    super::workspace::Content::Loads
                } else {
                    super::workspace::Content::Model
                });
            }
            ReferenceView::Detail => {
                self.ui.view.right_dock_open = true;
                self.ui.view.right_panel = RightPanel::Inspector;
                self.ui.view.workspace.compact_dock = Some(false);
            }
        }
        Ok(())
    }

    pub(super) fn reference_hidden(&self, target: ReferenceTarget) -> bool {
        self.reference_hidden_in(target, self.ui.view.frame_target)
    }

    fn reference_hidden_in(
        &self,
        target: ReferenceTarget,
        frame: Option<sepika_app::geometry::FrameTarget>,
    ) -> bool {
        let frame = frame.and_then(|target| {
            sepika_app::geometry::build_frame(&self.session.state().model, target)
        });
        match (frame, target) {
            (Some(frame), ReferenceTarget::Node(id)) => {
                !frame.node_on.get(id.index()).copied().unwrap_or(false)
            }
            (Some(frame), ReferenceTarget::Member(id)) => {
                !frame.elem_on.get(id.index()).copied().unwrap_or(false)
            }
            _ => false,
        }
    }

    pub(crate) fn reference_panel(&mut self, ui: &mut egui::Ui) {
        if let Some(reference) = &self.ui.scoped.opened_reference {
            ui.strong("参照から開いた対象");
            match self.resolve_target_reference(reference) {
                Err(reason) => {
                    ui.label(reason);
                }
                Ok(target) => {
                    ui.label(self.reference_target_description(target));
                }
            }
        }
        ui.collapsing("共通参照・固定対象", |ui| {
            let input = self.input_reference();
            ui.label(format!("編集世代 {}", input.generation));
            ui.label(format!("プロジェクト: {}", input.project));
            ui.label(format!(
                "読込セッション（保存しない）: {}",
                self.session.state().scoped.reference_session
            ));
            ui.label(format!(
                "画面選択: {}件 / 固定対象: {}件",
                self.ui.scoped.selection.nodes().len() + self.ui.scoped.selection.members().len(),
                self.session.state().scoped.references.fixed.len()
            ));
            if ui.button("画面選択を固定対象にする").clicked() {
                if let Err(reason) = self.freeze_selected_references() {
                    self.session.report_notice(reason);
                }
            }
            for reference in self.session.state().scoped.references.fixed.clone() {
                ui.label(format!(
                    "固定: {:?} / 世代 {}",
                    reference.target, reference.source.generation
                ));
                match self.resolve_target_reference_at(&reference, &input) {
                    Err(reason) => {
                        ui.label(reason);
                    }
                    Ok(target) => {
                        if self.reference_hidden(target) {
                            ui.label("非表示（階・通りの絞込み）");
                        }
                        ui.horizontal(|ui| {
                            for (label, view) in [
                                ("図へ", ReferenceView::Diagram),
                                ("表へ", ReferenceView::Table),
                                ("詳細へ", ReferenceView::Detail),
                            ] {
                                if ui.button(label).clicked() {
                                    if let Err(reason) =
                                        self.show_reference(&reference, view, false)
                                    {
                                        self.session.report_notice(reason);
                                    }
                                }
                            }
                            if ui.button("対象を表示").clicked() {
                                if let Err(reason) =
                                    self.show_reference(&reference, ReferenceView::Diagram, true)
                                {
                                    self.session.report_notice(reason);
                                }
                            }
                        });
                    }
                }
            }
            ui.separator();
            ui.strong("結果の計算時入力（読み取り専用）");
            let keys: Vec<_> = self
                .session
                .state()
                .scoped
                .results
                .as_ref()
                .map(|bundle| {
                    bundle
                        .input_records
                        .iter()
                        .map(|(key, _)| key.clone())
                        .collect()
                })
                .unwrap_or_default();
            for key in keys {
                if ui
                    .button(format!("{:?} の固定対象・結果参照を保存", key))
                    .clicked()
                {
                    let fixed = self.session.state().scoped.references.fixed.clone();
                    for target in fixed {
                        let display = match self.current_display_conditions() {
                            Ok(display) => display,
                            Err(reason) => {
                                self.session.report_notice(reason);
                                break;
                            }
                        };
                        match self.result_reference(target, key.clone(), display) {
                            Ok(reference) => match self.validate_reference_display(&reference) {
                                Ok(()) => {
                                    self.session.pin_result_reference(reference);
                                }
                                Err(reason) => self.session.report_notice(reason),
                            },
                            Err(reason) => self.session.report_notice(reason),
                        }
                    }
                }
                if ui.button(format!("{:?} の計算時入力を開く", key)).clicked() {
                    match self.recorded_calculation_input(&key) {
                        Ok((source, model)) => {
                            self.ui.scoped.reference_snapshot = Some((
                                format!(
                                    "計算時入力 / プロジェクト {} / 世代 {} / {:?}",
                                    source.project, source.generation, key
                                ),
                                model,
                            ))
                        }
                        Err(reason) => self.session.report_notice(reason),
                    }
                }
            }
            for reference in self.session.state().scoped.references.fixed_results.clone() {
                ui.label(format!(
                    "固定結果: {:?} / run {} / 世代 {}",
                    reference.kind, reference.run, reference.source.generation
                ));
                if ui.button("固定した結果の図へ戻る").clicked() {
                    if let Err(reason) =
                        self.show_result_reference(&reference, ReferenceView::Diagram, false)
                    {
                        self.session.report_notice(reason);
                    }
                }
                if ui.button("固定した結果の対象を表示").clicked() {
                    if let Err(reason) =
                        self.show_result_reference(&reference, ReferenceView::Diagram, true)
                    {
                        self.session.report_notice(reason);
                    }
                }
                if ui.button("固定結果の計算時入力を開く").clicked() {
                    match self.recorded_result_input(&reference) {
                        Ok(model) => {
                            self.ui.scoped.reference_snapshot = Some((
                                format!("固定結果の計算時入力 / run {}", reference.run),
                                model,
                            ))
                        }
                        Err(reason) => self.session.report_notice(reason),
                    }
                }
            }
            ui.label("現在の入力を編集するには、この閲覧を閉じて現在の図・入力表を使用します。");
        });
    }

    pub(crate) fn reference_target_description(&self, target: ReferenceTarget) -> String {
        let model = &self.session.state().model;
        match target {
            ReferenceTarget::Node(id) => model
                .node(id)
                .map(|node| format!("節点 #{} / 座標 {:?} mm", id.0, node.coord)),
            ReferenceTarget::Member(id) => model.element(id).map(|member| {
                format!(
                    "部材 #{} / 節点 {:?} / 断面 {:?} / {}",
                    id.0, member.nodes, member.section, end_section_label(model, member)
                )
            }),
            ReferenceTarget::Section(id) => model.section(id).map(|section| {
                format!(
                    "断面 #{} {} / A={} mm² / 影響部材 {}件",
                    id.0,
                    section.name,
                    section.area,
                    model
                        .elements
                        .iter()
                        .filter(|member| assigned_sections(model,member).any(|s|s==id))
                        .count()
                )
            }),
            ReferenceTarget::Material(id) => model
                .materials
                .iter()
                .find(|material| material.id == id)
                .map(|material| {
                    format!(
                        "材料 #{} {} / {} / E={} N/mm² / ν={} / 密度={} t/mm³ / G={:?} N/mm² / Fc={:?} N/mm² / Fy={:?} N/mm²",
                        id.0, material.name, material.category.label(), material.young, material.poisson, material.density, material.shear, material.fc, material.fy
                    )
                }),
            ReferenceTarget::Story(id) => model
                .stories
                .iter()
                .find(|story| story.id == id)
                .map(|story| format!("階 #{} {}", id.0, story.name)),
            ReferenceTarget::Axis { group, axis } => model
                .axes
                .get(group)
                .and_then(|g| g.axes.get(axis))
                .map(|axis| format!("通り {}", axis.name)),
            ReferenceTarget::LoadCase(id) => model
                .load_cases
                .iter()
                .find(|case| case.id == id)
                .map(|case| format!("荷重ケース #{} {}", id.0, case.name)),
            ReferenceTarget::Combination(index) => model.combinations.get(index).map(|combo| {
                format!(
                    "荷重組合せ #{} {} / 係数 {:?}",
                    index, combo.name, combo.terms
                )
            }),
            ReferenceTarget::Vibration(id) => model
                .vibration_cases
                .iter()
                .find(|case| case.id == id)
                .map(|case| format!("立体振動ケース #{} {}", id.0, case.name)),
            ReferenceTarget::LumpedVibration(id) => model
                .lumped_vibration_cases
                .iter()
                .find(|case| case.id == id)
                .map(|case| format!("質点系振動ケース #{} {}", id.0, case.name)),
        }
        .unwrap_or_else(|| "対象が取得不能です。".into())
    }

    pub(crate) fn reference_snapshot_window(&mut self, ctx: &egui::Context) {
        let Some((title, input)) = self.ui.scoped.reference_snapshot.as_ref() else {
            return;
        };
        let current = self.input_reference();
        let mut open = true;
        let mut edit_current = false;
        let mut move_to_current = false;
        let window = egui::Window::new(title).open(&mut open).show(ctx, |ui| {
            ui.strong("読み取り専用・計算時の計算用入力");
            ui.label("通り・保存波形設定等を含む完全な編集モデルは取得不能です。");
            ui.label("現在の編集入力とは独立した、結果生成時の入力です。");
            Self::recorded_settings_ui(ui, &input.settings);
            egui::ScrollArea::vertical()
                .max_height(450.0)
                .show(ui, |ui| Self::recorded_input_contents_ui(ui, input));
            ui.label(format!(
                "現在表示の入力: プロジェクト {} / 入力世代 {}",
                current.project, current.generation
            ));
            if ui.button("元の結果へ戻る（閲覧を閉じる）").clicked() {
                edit_current = true;
            }
            if ui
                .button("現在の入力表へ移動（計算時入力の閲覧は保持）")
                .clicked()
            {
                move_to_current = true;
            }
        });
        if let Some(window) = window {
            crate::theme::window_outline(&window.response);
        }
        if move_to_current {
            let return_to = self.enter_evidence_editor(self.ui.view.model_tab);
            self.ui
                .scoped
                .reference_snapshot_return
                .get_or_insert(return_to);
        }
        if !open || edit_current {
            self.ui.scoped.reference_snapshot = None;
            if let Some(return_to) = self.ui.scoped.reference_snapshot_return.take() {
                self.return_from_evidence_editor(return_to);
            }
        }
    }

    pub(crate) fn recorded_input_contents_ui(ui: &mut egui::Ui, input: &RecordedCalculationInput) {
        let model = &input.model;
        ui.collapsing("節点 [mm]", |ui| {
            for node in &model.nodes {
                ui.label(format!(
                    "{:?}: {:?} / 所属階 {:?}",
                    node.id, node.coord, node.story
                ));
                ui.label(format!(
                    "拘束 {:?} / 支点ばね {:?}",
                    node.restraint, node.support_spring
                ));
            }
        });
        ui.collapsing("階の配置 [mm]", |ui| {
            for story in &model.stories {
                ui.label(format!(
                    "階 #{} {} / FL {:?} mm / ΔSL {:?} mm",
                    story.id.0, story.name, story.elevation, story.sl_offset_mm
                ));
            }
        });
        ui.collapsing("部材・断面", |ui| {
            for member in &model.elements {
                ui.label(format!(
                    "{:?}: 節点 {:?} / 断面 {:?} / {}",
                    member.id, member.nodes, member.section, end_section_label(model, member)
                ));
                for line in recorded_member_material_lines(model, member) { ui.label(line); }
                ui.label(format!("種別 {:?} / フェース距離 i={:?} mm・j={:?} mm（Noneは未算定） / 端別XYZ偏心 {:?} mm / 局所軸参照方向 {:?}", member.kind, member.rigid_zone.face_i, member.rigid_zone.face_j, member.end_offsets_mm, member.local_axis.ref_vector));
                if let Some(wall) = model.wall_attrs.iter().find(|attr| attr.elem == member.id) { ui.label(format!("壁の開口面積 {} mm² / 個別開口 {:?}（寸法・位置 mm）", wall.opening_area, wall.openings)); }
            }
            for section in &model.sections {
                ui.label(format!(
                    "#{} {} / A={} mm² / Iy={} mm⁴ / Iz={} mm⁴",
                    section.id.0, section.name, section.area, section.iy, section.iz
                ));
                ui.label(format!("断面の明示割当: 主材料 {:?} / 主筋 {:?} / せん断補強筋 {:?}", section.material, section.rebar_material, section.shear_rebar_material));
                ui.label(format!("断面形状・配筋 {:?}", section.shape));
                ui.label(format!("断面用途 {:?} / 幅 {} mm / せい {} mm / 実板厚 {:?} mm / 断面積の採用元 {:?}", section.frame_use, section.width, section.depth, section.thickness, section.property_basis.area));
            }
        });
        ui.collapsing("荷重ケース・組合せ", |ui| {
            for case in &model.load_cases {
                ui.label(format!("{:?}: {} / {:?}", case.id, case.name, case.kind));
                for load in &case.nodal {
                    ui.label(format!(
                        "節点 #{} / {} / [Fx,Fy,Fz] N・[Mx,My,Mz] N·mm: {:?}",
                        load.node.0, load.name, load.values
                    ));
                }
                for load in &case.member {
                    ui.label(format!(
                        "部材 #{} / 全体座標方向 {:?} / 荷重 {:?}（位置mm・集中N・分布N/mm）",
                        load.elem.0, load.dir, load.kind
                    ));
                }
            }
            for combo in &model.combinations {
                ui.label(format!("{}: {:?}", combo.name, combo.terms));
            }
        });
        ui.collapsing("材料", |ui| {
            for material in &model.materials {
                ui.label(format!(
                    "#{} {} / 種別 {:?} / E={} N/mm² / ν={} / 密度={} t/mm³ / Fc={:?} N/mm² / Fy={:?} N/mm²",
                    material.id.0, material.name, material.category, material.young, material.poisson, material.density, material.fc, material.fy
                ));
            }
        });
    }

    fn recorded_settings_ui(ui: &mut egui::Ui, settings: &RecordedSettings) {
        ui.strong("保存された計算条件（読み取り専用）");
        match settings {
            RecordedSettings::Analysis {
                kind,
                cfg,
                period_s,
            } => {
                Self::recorded_analysis_settings_ui(ui, cfg);
                if matches!(kind, ResultInputKey::Pushover(_)) {
                    ui.label(format!("増分解析方向: {:?} / 基準分割数: {} / 目標変位 [mm]: {} / 長期荷重: {} / 柱・梁の長期曲げ省略: {} / 靭性評価方式: {:?}", cfg.push_dir, cfg.push_steps, cfg.push_max_disp, cfg.push_apply_long_term, cfg.push_omit_gravity_bending, cfg.ductility_method));
                    if cfg.push_use_drift_angle || cfg.push_use_max_disp {
                        ui.label(format!("荷重係数上限 {}", cfg.push_load_factor_limit));
                    }
                    if let Some(ratio) = cfg.push_min_stiffness_ratio {
                        ui.label(format!("層の増分剛性比による停止値 {ratio}"));
                    }
                    ui.label(format!(
                        "目標変位条件: {} / 層間変形角条件: {} / 変形角分母: {}",
                        cfg.push_use_max_disp, cfg.push_use_drift_angle, cfg.push_drift_denom
                    ));
                }
                ui.label(format!("地震荷重生成に採用した周期 [s]: {period_s:?}"));
                ui.label("照合に含まれない条件・要求モード数・完全な編集時設定は取得不能です。");
            }
            RecordedSettings::Design {
                short_term,
                rc_damage_control,
                qd_method,
                rc_shear_amplification,
                rc_beam_checks,
                rc_column_checks,
                rc_attached_shear,
                steel_compression_method,
                steel_route_two,
                column_beam,
                wall_safety,
                source,
            } => {
                ui.label(format!(
                    "継続時間: {} / RC損傷制御: {} / 設計用せん断力方式: {:?}",
                    if *short_term { "短期" } else { "長期" },
                    rc_damage_control,
                    qd_method
                ));
                ui.label(format!(
                    "RC梁　{} / {} / {}",
                    if rc_beam_checks.average_only {
                        "平均付着（打切り筋を含む）"
                    } else {
                        "曲げ付着＋通し筋の平均付着"
                    },
                    if rc_beam_checks.centroid_bending {
                        "矩形梁の重心置換（照合用）"
                    } else {
                        "段別曲げ"
                    },
                    if rc_beam_checks.three_point_shear {
                        "せん断3点略算（照合用）"
                    } else {
                        "設計用せん断力に対応するα"
                    }
                ));
                ui.label(if rc_column_checks.proportional {
                    "最低地震力は地震時の軸力・曲げ・せん断を同率割増"
                } else {
                    "最低地震力は柱中央反曲点・地震時軸力維持"
                });
                if rc_column_checks.uniaxial_sum {
                    ui.label("柱本体の単軸曲げ比の和を参考表示");
                }
                ui.label(if *rc_attached_shear {
                    "壁付き断面の許容せん断力　第19条"
                } else {
                    "壁付き断面の許容せん断力　第15条（柱・梁本体）"
                });
                for (axis, cfg) in ["X", "Y"].into_iter().zip(rc_shear_amplification) {
                    ui.label(format!(
                        "RC柱・梁 {axis}方向 {}　基本割増率 {}",
                        if cfg.route_two {
                            "ルート2-1・2-2"
                        } else {
                            "RC規準式(15.9)"
                        },
                        cfg.confirmed()
                            .map_or_else(|_| "不正".into(), |n| n.to_string())
                    ));
                }
                ui.label(format!(
                    "鋼材の許容圧縮応力度 {}",
                    steel_compression_method.label()
                ));
                ui.label(format!(
                    "柱梁耐力比　X {}　Y {}　地震時軸力倍率 {}",
                    column_beam.routes[0].label(),
                    column_beam.routes[1].label(),
                    column_beam.seismic_factor
                ));
                ui.label(if *steel_route_two {
                    "S造ルート2の応力割増しを指定"
                } else {
                    "通常の部材検定"
                });
                match wall_safety.confirmed() {
                    Ok((route, n)) => {
                        ui.label(format!("RC壁の短期安全性: {}、n={n:.3}", route.label()));
                    }
                    Err((_, reason)) => {
                        ui.label(reason);
                    }
                }
                if let Some((key, input)) = source {
                    ui.label(format!("応力の生成元: {key:?}"));
                    if let Some(input) = input {
                        ui.collapsing("応力生成時の条件", |ui| {
                            Self::recorded_settings_ui(ui, &input.settings)
                        });
                    } else {
                        ui.label("応力生成時の条件は取得不能です。");
                    }
                } else {
                    ui.label("応力源を使用しない直接検定です。");
                }
            }
            RecordedSettings::Vibration {
                analysis_identity,
                identity,
                cfg,
            } => {
                ui.label(format!("実波形・実効条件の識別: {analysis_identity}"));
                ui.label(format!("計算モデルと実波形の組の識別: {identity}"));
                if let Some(cfg) = cfg {
                    Self::recorded_analysis_settings_ui(ui, cfg);
                    ui.label(format!(
                        "積分法　{} / 積分分割数 {}",
                        cfg.th_method.label(),
                        cfg.th_substeps
                    ));
                    ui.label(format!("時刻歴方向: {:?} / 非線形: {} / 入力間隔 {} s / 積分刻み {} s / 質点系方向: {:?} / 質点系非線形: {}", cfg.th_dir, cfg.th_nonlinear, cfg.th_dt, cfg.integration_dt_s(cfg.th_dt), cfg.lumped_dir, cfg.lumped_nonlinear));
                    ui.label(format!("減衰モデル: {:?} / 減衰定数: {} / 第2減衰定数: {} / 長期荷重: {} / 最大反復: {} / 許容誤差: {} / 記録間隔: {}", cfg.th_damping_model, cfg.th_damping, cfg.th_h2, cfg.th_apply_long_term, cfg.th_max_iter, cfg.th_tol, cfg.th_record_every));
                    ui.label(format!(
                        "波形生成設定: 継続時間 {} s / 周期 {} s / 振幅 {} mm/s²",
                        cfg.th_duration, cfg.th_period, cfg.th_amp
                    ));
                    ui.label(format!(
                        "質点系: {:?} / {:?} / 剛性 {} / 割線剛性比 {} / モード数 {}",
                        cfg.lumped_dim,
                        cfg.lumped_mass_type,
                        cfg.spatial_lumped_stiffness.label(),
                        cfg.lumped_secant_ratio,
                        cfg.lumped_n_modes
                    ));
                    ui.label(format!(
                        "質点系減衰 {} / h {} / 入力間隔 {} s / 積分刻み {} s / 継続時間 {} s / 周期 {} s / 振幅 {} mm/s²",
                        cfg.lumped_damping_basis.label(),
                        cfg.lumped_th_damping,
                        cfg.lumped_th_dt,
                        cfg.integration_dt_s(cfg.lumped_th_dt),
                        cfg.lumped_th_duration,
                        cfg.lumped_th_period,
                        cfg.lumped_th_amp
                    ));
                } else {
                    ui.label("計算時の時刻歴設定は記録されていないため取得不能です。");
                }
                ui.label("この記録は波形の識別を保持します。実波形列はこの記録に保存されていないため取得不能です。");
            }
        }
    }

    fn recorded_analysis_settings_ui(ui: &mut egui::Ui, cfg: &AnalysisSettings) {
        ui.label(format!(
            "標準せん断力係数 C0: {} / 地域係数 Z: {} / 地盤種別: {:?} / Ai算定: {:?}",
            cfg.c0, cfg.z, cfg.soil, cfg.ai_mode
        ));
        ui.label(format!(
            "質量方式: {:?} / 多雪区域: {} / 積雪係数 δ1: {} / δ3: {} / 計算スレッド数: {}",
            cfg.mass_method, cfg.heavy_snow_zone, cfg.snow_delta1, cfg.snow_delta3, cfg.threads
        ));
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample() -> App {
        let mut app = App::default();
        assert!(app.load_model(crate::sample::portal_frame()));
        app
    }

    fn calculate(app: &mut App) -> ResultReference {
        let id = app.session.core.model.load_cases[0].id;
        app.run_linear_static(id);
        let target = app
            .target_reference(ReferenceTarget::Member(ElemId(0)))
            .unwrap();
        app.result_reference(
            target,
            ResultInputKey::Static(StaticCaseKey::User(id)),
            DisplayConditions::default(),
        )
        .unwrap()
    }

    #[test]
    fn 同整数idでも別プロジェクトと別入力版を解決しない() {
        let mut app = sample();
        let reference = app
            .target_reference(ReferenceTarget::Member(ElemId(0)))
            .unwrap();
        let other = sample();
        assert!(other
            .resolve_target_reference(&reference)
            .unwrap_err()
            .contains("別プロジェクト"));
        app.session.core.model.nodes[0].coord[0] += 1.0;
        assert!(app
            .resolve_target_reference(&reference)
            .unwrap_err()
            .contains("入力版"));
    }

    #[test]
    fn 固定対象は選択変更と削除再配置とundoで読み替えない() {
        let mut app = sample();
        app.select_member(ElemId(0));
        app.freeze_selected_references().unwrap();
        let fixed = app.session.core.scoped.references.fixed.clone();
        app.select_member(ElemId(1));
        assert_eq!(app.session.core.scoped.references.fixed, fixed);
        let section = app
            .target_reference(ReferenceTarget::Section(SectionId(0)))
            .unwrap();
        assert!(app.apply_model_edit(Box::new(sepika_edit::SetNodeCoord {
            node: NodeId(0),
            coord: [1.0, 0.0, 0.0]
        })));
        let edited = app.input_reference().generation;
        assert!(app.resolve_target_reference(&fixed[0]).is_err());
        app.undo_action();
        assert!(app.input_reference().generation > edited);
        assert!(app.resolve_target_reference(&section).is_err());
        app.redo_action();
        assert_eq!(app.session.core.scoped.references.fixed, fixed);
    }

    #[test]
    fn 表の直接undo経路でも編集世代を再使用しない() {
        let mut app = sample();
        let reference = app
            .target_reference(ReferenceTarget::Node(NodeId(0)))
            .unwrap();
        assert!(app.session.core.scoped.undo.run(
            &mut app.session.core.model,
            Box::new(sepika_edit::SetNodeCoord {
                node: NodeId(0),
                coord: [1.0, 0.0, 0.0]
            })
        ));
        app.session
            .core
            .scoped
            .undo
            .undo(&mut app.session.core.model);
        assert!(app.resolve_target_reference(&reference).is_err());
        assert!(app.input_reference().generation >= 2);
    }

    #[test]
    fn 保存参照は同入力の再読込で解決し欠落は理由を返す() {
        let mut app = sample();
        app.select_member(ElemId(0));
        app.freeze_selected_references().unwrap();
        let reference = app.session.core.scoped.references.fixed[0].clone();
        let connection = app.connection_reference();
        let path =
            std::env::temp_dir().join(format!("sepika-reference-{}.ovika", uuid::Uuid::new_v4()));
        app.save_project_to(path.clone());
        assert!(app.session.core.scoped.last_error.is_none());
        let mut loaded = App::default();
        loaded.open_project_from(path.clone());
        std::fs::remove_file(path).unwrap();
        assert_eq!(
            loaded.resolve_target_reference(&reference),
            Ok(reference.target)
        );
        assert_eq!(
            loaded.session.core.scoped.references.fixed,
            vec![reference.clone()]
        );
        assert!(loaded.session.core.scoped.job.is_none());
        assert!(loaded
            .validate_connection_reference(&connection)
            .unwrap_err()
            .contains("接続セッション"));
        assert!(loaded
            .validate_connection_reference(&loaded.connection_reference())
            .is_ok());
        let mut missing = reference;
        missing.target = ReferenceTarget::Member(ElemId(999));
        assert!(loaded
            .resolve_target_reference(&missing)
            .unwrap_err()
            .contains("存在"));
    }

    #[test]
    fn 設定と実効組合せとrunが異なる結果を取り違えない() {
        let mut app = sample();
        let reference = calculate(&mut app);
        assert!(app.resolve_result_reference(&reference).is_ok());
        app.session.core.analysis_cfg.c0 *= 1.1;
        assert!(app.resolve_result_reference(&reference).is_err());
        assert!(app.result_input_snapshot(&reference).is_ok());
        app.session.core.analysis_cfg.c0 /= 1.1;
        let second = calculate(&mut app);
        assert_ne!(reference.run, second.run);
        assert!(app.result_input_snapshot(&reference).is_err());
    }

    #[test]
    fn 古い結果の入力閲覧は現在入力とundoと有効性を変えない() {
        let mut app = sample();
        let reference = calculate(&mut app);
        let original = app.session.core.model.nodes[0].coord;
        assert!(app.apply_model_edit(Box::new(sepika_edit::SetNodeCoord {
            node: NodeId(0),
            coord: [1.0, 0.0, 0.0]
        })));
        let input = app.input_reference();
        let revision = app.session.core.scoped.undo.revision();
        let stale = app.session.core.scoped.staleness.results_stale;
        let snapshot = app.result_input_snapshot(&reference).unwrap();
        assert_eq!(snapshot.nodes[0].coord, original);
        assert_ne!(
            snapshot.nodes[0].coord,
            app.session.core.model.nodes[0].coord
        );
        assert!(app.resolve_result_reference(&reference).is_err());
        assert_eq!(app.input_reference(), input);
        assert_eq!(app.session.core.scoped.undo.revision(), revision);
        assert_eq!(app.session.core.scoped.staleness.results_stale, stale);
        app.session
            .core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .input_records
            .clear();
        assert!(app
            .result_input_snapshot(&reference)
            .unwrap_err()
            .contains("取得不能"));
    }

    #[test]
    fn 共通表示と表示条件変更はモデルと結果を変更しない() {
        let mut app = sample();
        let reference = calculate(&mut app);
        let input = app.input_reference();
        let revision = app.session.core.scoped.undo.revision();
        for view in [
            ReferenceView::Diagram,
            ReferenceView::Table,
            ReferenceView::Detail,
        ] {
            app.show_reference(&reference.target, view, false).unwrap();
        }
        let mut with_units = reference.clone();
        with_units.display.unit = Some("kN".into());
        with_units.display.component = Some("N".into());
        with_units.display.mode = Some(1);
        assert!(app.resolve_result_reference(&with_units).is_ok());
        assert_eq!(app.ui.scoped.selection.active_member(), Some(ElemId(0)));
        assert_eq!(app.input_reference(), input);
        assert_eq!(app.session.core.scoped.undo.revision(), revision);
        assert!(!app.session.core.scoped.staleness.results_stale);
    }

    #[test]
    fn 非計算編集後に古い結果の入力版を現在版へ付け替えない() {
        let mut app = sample();
        let reference = calculate(&mut app);
        let axes = sepika_core::axis_gen::generate_axes(&app.session.core.model);
        assert!(app.apply_model_edit(Box::new(sepika_edit::ReplaceAxes { axes })));
        let target = app.target_reference(reference.target.target).unwrap();
        assert!(app
            .result_reference(target, reference.kind.clone(), DisplayConditions::default())
            .unwrap_err()
            .contains("計算時"));
        let (source, _) = app.calculation_snapshot(&reference.kind).unwrap();
        assert_eq!(source, reference.source);
    }

    #[test]
    fn 削除再利用と下位削除の再配置でも旧対象を拒否する() {
        let mut app = sample();
        app.session.core.model.elements.clear();
        let original = app.session.core.model.sections[1].clone();
        let reference = app
            .target_reference(ReferenceTarget::Section(original.id))
            .unwrap();
        assert!(app.apply_model_edit(Box::new(sepika_edit::DeleteSection { id: SectionId(0) })));
        assert!(app.resolve_target_reference(&reference).is_err());
        app.undo_action();
        assert!(app.resolve_target_reference(&reference).is_err());
        let before_delete = app
            .target_reference(ReferenceTarget::Section(original.id))
            .unwrap();
        assert!(app.apply_model_edit(Box::new(sepika_edit::DeleteSection { id: original.id })));
        app.session.core.model.sections.push(original);
        let replacement = app.target_reference(before_delete.target).unwrap();
        assert_ne!(before_delete.lifetime, replacement.lifetime);
        assert!(app.resolve_target_reference(&before_delete).is_err());
    }

    #[test]
    fn 非表示参照は明示表示まで選択とフィルタを変えない() {
        let mut app = sample();
        let reference = app
            .target_reference(ReferenceTarget::Member(ElemId(2)))
            .unwrap();
        app.ui.view.frame_target = Some(sepika_core::frame::FrameTarget::Story(
            sepika_core::ids::StoryId(0),
        ));
        let input = app.input_reference();
        assert!(app
            .show_reference(&reference, ReferenceView::Diagram, false)
            .unwrap_err()
            .contains("非表示"));
        assert_eq!(app.ui.scoped.selection, GeometrySelection::None);
        assert!(app.ui.view.frame_target.is_some());
        app.show_reference(&reference, ReferenceView::Diagram, true)
            .unwrap();
        assert!(app.ui.view.frame_target.is_none());
        assert_eq!(app.ui.scoped.selection.active_member(), Some(ElemId(2)));
        assert_eq!(app.input_reference(), input);
    }

    #[test]
    fn 結果と固定参照の保存再読込でも生成版とrunを保持する() {
        let mut app = sample();
        let reference = calculate(&mut app);
        app.session
            .core
            .scoped
            .references
            .fixed_results
            .push(reference.clone());
        let path = std::env::temp_dir().join(format!(
            "sepika-result-reference-{}.ovika",
            uuid::Uuid::new_v4()
        ));
        app.save_project_to(path.clone());
        let mut loaded = App::default();
        loaded.open_project_from(path.clone());
        std::fs::remove_file(path).unwrap();
        assert_eq!(
            loaded.session.core.scoped.references.fixed_results,
            vec![reference.clone()]
        );
        assert!(loaded.resolve_result_reference(&reference).is_ok());
        assert!(loaded.result_input_snapshot(&reference).is_ok());
        assert!(loaded.session.core.scoped.job.is_none());
    }

    #[test]
    fn 非同期完了時の非計算編集で開始版を付け替えない() {
        let mut app = sample();
        let id = app.session.core.model.load_cases[0].id;
        app.session.start_eigen_job(2);
        let source = app
            .session
            .core
            .scoped
            .job
            .as_ref()
            .unwrap()
            .reference_source
            .clone();
        let axes = sepika_core::axis_gen::generate_axes(&app.session.core.model);
        assert!(app.apply_model_edit(Box::new(sepika_edit::ReplaceAxes { axes })));
        for _ in 0..200 {
            if app.poll_job() {
                break;
            }
            std::thread::sleep(std::time::Duration::from_millis(10));
        }
        let (recorded, _) = app.calculation_snapshot(&ResultInputKey::Modal).unwrap();
        assert_eq!(recorded, source);
        assert_ne!(recorded.generation, app.input_reference().generation);
        assert_eq!(app.session.core.model.load_cases[0].id, id);
    }

    #[test]
    fn 同名組合せの係数変更は別の計算入力となる() {
        let mut app = sample();
        app.session
            .core
            .model
            .combinations
            .push(sepika_core::model::LoadCombination {
                id: sepika_core::ids::LoadCombinationId(0),
                display_only: false,
                name: "確認".into(),
                terms: vec![(LoadCaseId(0), 1.0)],
            });
        app.run_combination(0);
        let target = app
            .target_reference(ReferenceTarget::Member(ElemId(0)))
            .unwrap();
        let reference = app
            .result_reference(
                target,
                ResultInputKey::Combo(sepika_core::ids::LoadCombinationId(0)),
                DisplayConditions::default(),
            )
            .unwrap();
        app.session.core.model.combinations[0].terms[0].1 = 2.0;
        assert!(app.resolve_result_reference(&reference).is_err());
        app.run_combination(0);
        let target = app
            .target_reference(ReferenceTarget::Member(ElemId(0)))
            .unwrap();
        let changed = app
            .result_reference(
                target,
                ResultInputKey::Combo(sepika_core::ids::LoadCombinationId(0)),
                DisplayConditions::default(),
            )
            .unwrap();
        assert_ne!(reference.calculation_input, changed.calculation_input);
        assert_ne!(reference.run, changed.run);
    }

    #[test]
    fn 画面参照パネルと過去入力窓の描画だけでは編集しない() {
        let mut app = sample();
        let reference = calculate(&mut app);
        app.select_member(ElemId(0));
        app.freeze_selected_references().unwrap();
        app.ui.scoped.reference_snapshot = Some((
            "計算用入力の確認".into(),
            app.recorded_result_input(&reference).unwrap(),
        ));
        let before = app.input_reference();
        let revision = app.session.core.scoped.undo.revision();
        let ctx = egui::Context::default();
        let _ = ctx.run_ui(egui::RawInput::default(), |ui| {
            app.reference_panel(ui);
            app.reference_snapshot_window(ui.ctx());
        });
        assert_eq!(app.input_reference(), before);
        assert_eq!(app.session.core.scoped.undo.revision(), revision);
        assert!(app.resolve_result_reference(&reference).is_ok());
    }

    #[test]
    fn 固定結果の応力成分と階通りへ戻っても計算と履歴は変わらない() {
        let mut app = sample();
        let result = calculate(&mut app);
        app.ui.view.view_mode = crate::viewer::ViewMode::Force;
        app.ui.view.force_components = crate::viewer::ForceComponents::PRESET_N;
        let reference = app
            .result_reference(
                result.target.clone(),
                result.kind.clone(),
                app.current_display_conditions().unwrap(),
            )
            .unwrap();
        let input = app.input_reference();
        let before = rmp_serde::to_vec_named(&app.session.core.scoped.results).unwrap();
        let revision = app.session.core.scoped.undo.revision();
        app.ui.view.view_mode = crate::viewer::ViewMode::Shape;
        app.ui.view.force_components = crate::viewer::ForceComponents::PRESET_M;
        app.ui.view.frame_target = Some(sepika_core::frame::FrameTarget::Story(
            sepika_core::ids::StoryId(0),
        ));
        app.show_result_reference(&reference, ReferenceView::Diagram, false)
            .unwrap();
        assert_eq!(app.ui.view.view_mode, crate::viewer::ViewMode::Force);
        assert_eq!(
            app.ui.view.force_components,
            crate::viewer::ForceComponents::PRESET_N
        );
        assert!(app.ui.view.frame_target.is_none());
        assert_eq!(app.input_reference(), input);
        assert_eq!(app.session.core.scoped.undo.revision(), revision);
        assert_eq!(
            rmp_serde::to_vec_named(&app.session.core.scoped.results).unwrap(),
            before
        );
        let mut missing_step = reference.clone();
        missing_step.display.step = Some(999);
        assert!(app
            .show_result_reference(&missing_step, ReferenceView::Diagram, false)
            .unwrap_err()
            .contains("ステップ"));
        let mut wrong_unit = reference;
        wrong_unit.display.unit = Some("N".into());
        assert!(app
            .show_result_reference(&wrong_unit, ReferenceView::Diagram, false)
            .unwrap_err()
            .contains("単位"));
        assert_eq!(app.input_reference(), input);
        assert_eq!(app.session.core.scoped.undo.revision(), revision);
    }

    #[test]
    fn 同じ保存モデルから同数の独立編集をしても異なる入力を一致させない() {
        let app = sample();
        let path = std::env::temp_dir().join(format!(
            "sepika-branch-reference-{}.ovika",
            uuid::Uuid::new_v4()
        ));
        let mut app = app;
        app.save_project_to(path.clone());
        let mut left = App::default();
        let mut right = App::default();
        left.open_project_from(path.clone());
        right.open_project_from(path.clone());
        std::fs::remove_file(path).unwrap();
        assert!(left.apply_model_edit(Box::new(sepika_edit::SetNodeCoord {
            node: NodeId(0),
            coord: [1.0, 0.0, 0.0]
        })));
        assert!(right.apply_model_edit(Box::new(sepika_edit::SetNodeCoord {
            node: NodeId(0),
            coord: [2.0, 0.0, 0.0]
        })));
        let reference = left
            .target_reference(ReferenceTarget::Node(NodeId(0)))
            .unwrap();
        assert_eq!(
            left.input_reference().generation,
            right.input_reference().generation
        );
        assert_eq!(
            left.input_reference().project,
            right.input_reference().project
        );
        assert!(right
            .resolve_target_reference(&reference)
            .unwrap_err()
            .contains("入力版"));
    }

    #[test]
    fn 同世代の別波形は部材と振動対象と結果を取り違えない() {
        use sepika_solver::dynamic::timehistory::GroundMotion;
        let mut left = sample();
        calculate(&mut left);
        let mut right = sample();
        right.session.core.model = left.session.core.model.clone();
        right.session.core.scoped.references = left.saved_references();
        right.session.core.scoped.results = left.session.core.scoped.results.clone();
        let member = left
            .target_reference(ReferenceTarget::Member(ElemId(0)))
            .unwrap();
        for (app, accel) in [(&mut left, 10.0), (&mut right, 20.0)] {
            let input = app.time_history_input(
                GroundMotion {
                    dt: 0.02,
                    accel_x: vec![0.0, accel, -accel],
                    accel_y: None,
                },
                "同名の波".into(),
            );
            app.session.accept_test_wave(&input.source, false);
            app.session.apply_test_result(JobResult::TimeHistory(
                Box::new(Ok(super::super::tests::dummy_th(vec![0.0, 0.02]))),
                Box::new(input.source),
            ));
        }
        assert_eq!(
            left.input_reference().generation,
            right.input_reference().generation
        );
        assert_ne!(left.input_reference().input, right.input_reference().input);
        assert!(right.resolve_target_reference(&member).is_err());
        let member = left
            .target_reference(ReferenceTarget::Member(ElemId(0)))
            .unwrap();
        assert!(right.resolve_target_reference(&member).is_err());
        let target = left
            .target_reference(ReferenceTarget::Vibration(VibrationCaseId(0)))
            .unwrap();
        assert!(right
            .resolve_target_reference(&target)
            .unwrap_err()
            .contains("入力版"));
        let result = left
            .result_reference(
                member,
                ResultInputKey::TimeHistory(VibrationCaseId(0)),
                DisplayConditions::default(),
            )
            .unwrap();
        assert!(right.result_input_snapshot(&result).is_err());
        assert!(left.result_input_snapshot(&result).is_ok());
        let snapshot = left.recorded_result_input(&result).unwrap();
        assert!(matches!(
            snapshot.settings,
            RecordedSettings::Vibration { cfg: Some(_), .. }
        ));
        left.session
            .core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .reference_vibration_settings
            .clear();
        let snapshot = left.recorded_result_input(&result).unwrap();
        assert!(matches!(
            snapshot.settings,
            RecordedSettings::Vibration { cfg: None, .. }
        ));
    }

    #[test]
    fn 同世代の別質点波形と領域名を取り違えない() {
        let mut left = sample();
        left.session
            .core
            .model
            .floor_regions
            .push(sepika_core::model::FloorRegion {
                id: sepika_core::ids::FloorRegionId(0),
                name: "元の領域".into(),
                boundary: Vec::new(),
                secondary_beams: Vec::new(),
                slab_ids: Vec::new(),
            });
        let mut right = sample();
        right.session.core.model = left.session.core.model.clone();
        right.session.core.scoped.references = left.session.core.scoped.references.clone();
        for (app, name) in [(&mut left, "左の領域"), (&mut right, "右の領域")] {
            assert!(
                app.apply_model_edit(Box::new(sepika_edit::SetFloorRegionName {
                    id: sepika_core::ids::FloorRegionId(0),
                    name: name.into()
                }))
            );
        }
        let member = left
            .target_reference(ReferenceTarget::Member(ElemId(0)))
            .unwrap();
        assert_eq!(
            left.input_reference().generation,
            right.input_reference().generation
        );
        assert!(right
            .resolve_target_reference(&member)
            .unwrap_err()
            .contains("入力版"));
        right.session.core.model = left.session.core.model.clone();
        for (app, identity) in [(&mut left, "wave-A"), (&mut right, "wave-B")] {
            app.session.core.model.upsert_lumped_vibration_case(
                "同名".into(),
                crate::app::vibration::lumped_vibration_dir_from_seismic(SeismicDir::X),
                false,
                crate::app::vibration::lumped_vibration_dim_from_stick(
                    app.session.core.analysis_cfg.lumped_dim,
                ),
                Some(identity.into()),
            );
        }
        let target = left
            .target_reference(ReferenceTarget::LumpedVibration(LumpedVibrationCaseId(0)))
            .unwrap();
        assert!(right
            .resolve_target_reference(&target)
            .unwrap_err()
            .contains("存続"));
    }

    #[test]
    fn 結果の図入口は別の結果パネルから立体図へ戻る() {
        let mut app = sample();
        let result = calculate(&mut app);
        app.ui.view.view_mode = crate::viewer::ViewMode::Force;
        let reference = app
            .result_reference(
                result.target,
                result.kind,
                app.current_display_conditions().unwrap(),
            )
            .unwrap();
        app.ui.view.results_view = ResultsView::TimeHistory;
        app.show_result_reference(&reference, ReferenceView::Diagram, false)
            .unwrap();
        assert_eq!(
            app.active_workspace_content(),
            super::super::workspace::Content::Drawing
        );
        assert_eq!(app.ui.view.active_tab, Tab::Results);
        assert_eq!(app.ui.view.view_mode, crate::viewer::ViewMode::Force);
    }

    #[test]
    fn 対象詳細は残存部材と混ぜず未対応の表は無変更で拒否する() {
        let mut app = sample();
        app.select_member(ElemId(0));
        app.ui.scoped.nav.focus_section = Some(SectionId(0));
        let story = app
            .target_reference(ReferenceTarget::Story(sepika_core::ids::StoryId(0)))
            .unwrap();
        let revision = app.session.core.scoped.undo.revision();
        assert!(app
            .show_reference(&story, ReferenceView::Table, false)
            .unwrap_err()
            .contains("未対応"));
        assert_eq!(app.ui.scoped.selection.active_member(), Some(ElemId(0)));
        assert_eq!(app.ui.scoped.nav.focus_section, Some(SectionId(0)));
        let material = app
            .target_reference(ReferenceTarget::Material(MaterialId(0)))
            .unwrap();
        app.show_reference(&material, ReferenceView::Detail, false)
            .unwrap();
        assert_eq!(app.ui.scoped.selection, GeometrySelection::None);
        assert!(app.ui.scoped.nav.focus_section.is_none());
        assert_eq!(app.ui.scoped.opened_reference, Some(material.clone()));
        let details = app.reference_target_description(material.target);
        assert!(details.contains(&app.session.core.model.materials[0].name));
        assert!(details.contains("密度="));
        assert_eq!(app.session.core.scoped.undo.revision(), revision);
    }

    #[test]
    fn 過去の解析検定設定を記録から開き現在値で補わない() {
        let mut app = sample();
        let result = calculate(&mut app);
        let old_c0 = app.session.core.analysis_cfg.c0;
        let old_damage = app.session.core.analysis_cfg.rc_damage_control;
        let old_qd = app.session.core.analysis_cfg.qd_method;
        let old_steel_compression_method = app.session.core.analysis_cfg.steel_compression_method;
        app.session.core.analysis_cfg.c0 = 0.91;
        app.session.core.analysis_cfg.rc_damage_control = !old_damage;
        app.session.core.analysis_cfg.steel_compression_method =
            sepika_design_jp::SteelCompressionMethod::Notice1024;
        let (_, analysis) = app.recorded_calculation_input(&result.kind).unwrap();
        let RecordedSettings::Analysis { cfg, .. } = analysis.settings else {
            panic!("解析条件が必要")
        };
        assert_eq!(cfg.c0, old_c0);
        let (_, design) = app
            .recorded_calculation_input(&ResultInputKey::Design)
            .unwrap();
        let RecordedSettings::Design {
            rc_damage_control,
            qd_method,
            steel_compression_method,
            source,
            ..
        } = design.settings
        else {
            panic!("検定条件が必要")
        };
        assert_eq!(rc_damage_control, old_damage);
        assert_eq!(qd_method, old_qd);
        assert_eq!(steel_compression_method, old_steel_compression_method);
        assert!(source.is_some_and(|(_, input)| input.is_some()));
        assert_eq!(app.session.core.analysis_cfg.c0, 0.91);
    }

    #[test]
    fn 固定時刻歴stepは記録時刻へ戻り再生を停止する() {
        for lumped in [false, true] {
            let mut app = sample();
            calculate(&mut app);
            let times = vec![0.0, 0.27, 0.91];
            let kind = if lumped {
                let input = app.lumped_time_history_input(vec![0.0, 10.0, -10.0], "入力波".into());
                let mut result = super::super::tests::dummy_lumped(0.5, true);
                result.response.as_mut().unwrap().time = times.clone();
                app.session
                    .apply_lumped_mass_result(Ok(result), Some(input.source));
                app.ui.view.view_mode = crate::viewer::ViewMode::LumpedTimeHistory;
                ResultInputKey::LumpedTimeHistory(LumpedVibrationCaseId(0))
            } else {
                let input = app.time_history_input(
                    sepika_solver::dynamic::timehistory::GroundMotion {
                        dt: 0.02,
                        accel_x: vec![0.0, 10.0, -10.0],
                        accel_y: None,
                    },
                    "入力波".into(),
                );
                let mut result = super::super::tests::dummy_th(times.clone());
                result.recording = Some(sepika_solver::dynamic::timehistory::ThRecording {
                    frame_time: times.clone(),
                    ..Default::default()
                });
                app.session.apply_test_result(JobResult::TimeHistory(
                    Box::new(Ok(result)),
                    Box::new(input.source),
                ));
                app.ui.view.view_mode = crate::viewer::ViewMode::TimeHistory;
                ResultInputKey::TimeHistory(VibrationCaseId(0))
            };
            app.ui.view.th_frame = 1;
            let target = app
                .target_reference(ReferenceTarget::Member(ElemId(0)))
                .unwrap();
            let reference = app
                .result_reference(target, kind, app.current_display_conditions().unwrap())
                .unwrap();
            let before = app.input_reference();
            let revision = app.session.core.scoped.undo.revision();
            app.ui.view.th_frame = 2;
            app.ui.view.th_play_time = times[2];
            app.ui.view.th_playing = true;
            app.show_result_reference(&reference, ReferenceView::Diagram, false)
                .unwrap();
            assert_eq!(app.ui.view.th_frame, 1);
            assert_eq!(app.ui.view.th_play_time, times[1]);
            assert!(!app.ui.view.th_playing);
            assert_eq!(app.input_reference(), before);
            assert_eq!(app.session.core.scoped.undo.revision(), revision);
            assert!(app.resolve_result_reference(&reference).is_ok());
        }
    }

    fn raw_wave(value: f64) -> sepika_solver::dynamic::timehistory::GroundMotion {
        sepika_solver::dynamic::timehistory::GroundMotion {
            dt: 0.02,
            accel_x: vec![0.0, value, -value],
            accel_y: None,
        }
    }

    #[test]
    fn 受理済み元波形と全解析設定は一般対象の入力版に含める() {
        let mut saved = sample();
        let path =
            std::env::temp_dir().join(format!("sepika-wave-branch-{}.ovika", uuid::Uuid::new_v4()));
        saved.save_project_to(path.clone());
        let mut left = App::default();
        let mut right = App::default();
        left.open_project_from(path.clone());
        right.open_project_from(path.clone());
        std::fs::remove_file(path).unwrap();
        for (app, value) in [(&mut left, 1.0), (&mut right, 2.0)] {
            let mut wave = raw_wave(10.0);
            wave.accel_y = Some(vec![0.0, value, -value]);
            let input = app.time_history_input(wave, "同名".into());
            app.session.accept_test_wave(&input.source, false);
        }
        let reference = left
            .target_reference(ReferenceTarget::Node(NodeId(0)))
            .unwrap();
        assert_eq!(
            left.input_reference().generation,
            right.input_reference().generation
        );
        assert!(right.resolve_target_reference(&reference).is_err());
        right.session.core.scoped.references = left.saved_references();
        right.session.core.analysis_cfg.th_record_every += 1;
        assert!(right.resolve_target_reference(&reference).is_err());
        right.session.core.analysis_cfg = left.session.core.analysis_cfg;
        for (app, value) in [(&mut left, 1.0), (&mut right, 2.0)] {
            let input = app.lumped_time_history_input(vec![0.0, value, -value], "同名".into());
            app.session.accept_test_wave(&input.source, true);
        }
        let reference = left
            .target_reference(ReferenceTarget::Member(ElemId(0)))
            .unwrap();
        assert_eq!(
            left.input_reference().generation,
            right.input_reference().generation
        );
        assert!(right.resolve_target_reference(&reference).is_err());
    }

    #[test]
    fn 元波形を戻しても旧世代を再使用せず同波形再受理では世代を変えない() {
        for lumped in [false, true] {
            let mut app = sample();
            let mut versions = Vec::new();
            for value in [10.0, 20.0, 10.0, 10.0] {
                let source = if lumped {
                    app.lumped_time_history_input(vec![0.0, value, -value], "入力波".into())
                        .source
                } else {
                    app.time_history_input(raw_wave(value), "入力波".into())
                        .source
                };
                app.session.accept_test_wave(&source, lumped);
                versions.push(app.input_reference());
            }
            assert!(versions[0].generation < versions[1].generation);
            assert!(versions[1].generation < versions[2].generation);
            assert_ne!(versions[0], versions[2]);
            assert_eq!(versions[2], versions[3]);
        }
    }

    #[test]
    fn 同期非同期の受理入力版は成功時にも維持し同波形ではrunだけ更新する() {
        for background in [false, true] {
            let mut app = sample();
            app.session.core.analysis_cfg.th_apply_long_term = false;
            app.session.core.analysis_cfg.th_duration = 0.04;
            app.session.core.analysis_cfg.th_dt = 0.02;
            let mut previous: Option<ResultReference> = None;
            for _ in 0..2 {
                let started = if background {
                    app.session.start_time_history_job(raw_wave(10.0));
                    let source = app
                        .session
                        .core
                        .scoped
                        .job
                        .as_ref()
                        .expect("時刻歴が開始する")
                        .reference_source
                        .clone();
                    super::super::tests::wait_for_job(&mut app);
                    Some(source)
                } else {
                    app.session.run_time_history(raw_wave(10.0));
                    None
                };
                assert!(
                    app.session.core.scoped.last_error.is_none(),
                    "{:?}",
                    app.session.core.scoped.last_error
                );
                let target = app
                    .target_reference(ReferenceTarget::Member(ElemId(0)))
                    .unwrap();
                let result = app
                    .result_reference(
                        target,
                        ResultInputKey::TimeHistory(VibrationCaseId(0)),
                        DisplayConditions::default(),
                    )
                    .unwrap();
                assert_eq!(result.source, app.input_reference());
                if let Some(started) = started {
                    assert_eq!(result.source, started);
                }
                if let Some(previous) = previous {
                    assert_eq!(result.source, previous.source);
                    assert_ne!(result.run, previous.run);
                }
                previous = Some(result);
            }
        }
    }

    #[test]
    fn 結果を除外して保存しても受理済み波形と入力版を再読込する() {
        let mut app = sample();
        app.session.core.analysis_cfg.c0 = 0.33;
        for lumped in [false, true] {
            let source = if lumped {
                app.lumped_time_history_input(vec![0.0, 10.0, -10.0], "波".into())
                    .source
            } else {
                app.time_history_input(raw_wave(10.0), "波".into()).source
            };
            app.session.accept_test_wave(&source, lumped);
        }
        let reference = app
            .target_reference(ReferenceTarget::Member(ElemId(0)))
            .unwrap();
        let input = app.input_reference();
        let path = std::env::temp_dir().join(format!(
            "sepika-wave-identity-{}.ovika",
            uuid::Uuid::new_v4()
        ));
        app.save_project_to(path.clone());
        let mut loaded = App::default();
        loaded.open_project_from(path.clone());
        std::fs::remove_file(path).unwrap();
        assert_eq!(loaded.input_reference(), input);
        assert!(loaded.resolve_target_reference(&reference).is_ok());
        assert!(loaded.session.core.scoped.results.is_none());
        assert!(loaded.session.core.scoped.job.is_none());
        assert!(loaded
            .session
            .core
            .scoped
            .references
            .accepted_time_history
            .is_some());
        assert!(loaded
            .session
            .core
            .scoped
            .references
            .accepted_lumped_time_history
            .is_some());
    }

    #[test]
    fn 受理前の設定変更で解析を拒否しても入力版と結果を変えない() {
        let mut app = sample();
        calculate(&mut app);
        let results = rmp_serde::to_vec_named(&app.session.core.scoped.results).unwrap();
        let input = app.time_history_input(raw_wave(10.0), "波".into());
        app.session.core.analysis_cfg.th_dt *= 2.0;
        let changed = app.input_reference();
        app.session.start_time_history_input_job(input);
        assert_eq!(app.input_reference(), changed);
        assert!(app
            .session
            .core
            .scoped
            .references
            .accepted_time_history
            .is_none());
        assert_eq!(
            rmp_serde::to_vec_named(&app.session.core.scoped.results).unwrap(),
            results
        );
    }

    #[test]
    fn 受理後の計算失敗でも受理した元波形の入力版を残す() {
        let mut app = sample();
        app.session.core.analysis_cfg.th_apply_long_term = false;
        let before = app.input_reference();
        app.session.start_time_history_job(raw_wave(10.0));
        let accepted = app
            .session
            .core
            .scoped
            .job
            .as_ref()
            .unwrap()
            .reference_source
            .clone();
        let (tx, rx) = std::sync::mpsc::channel();
        tx.send(JobResult::TimeHistory(
            Box::new(Err("計算失敗fixture".into())),
            Box::new(app.time_history_input(raw_wave(10.0), "波".into()).source),
        ))
        .unwrap();
        app.session
            .core
            .scoped
            .job
            .as_mut()
            .unwrap()
            .replace_receiver(rx);
        assert!(app.poll_job());
        assert_ne!(before, accepted);
        assert_eq!(app.input_reference(), accepted);
        assert!(app
            .session
            .core
            .scoped
            .references
            .accepted_time_history
            .is_some());
        assert!(app
            .session
            .core
            .scoped
            .last_error
            .as_ref()
            .is_some_and(|reason| reason.contains("計算失敗fixture")));
    }

    #[test]
    fn 初回準備と再準備だけでは節点参照を失効させず人のundo_redoは旧版を拒否する() {
        let mut app = sample();
        let reference = app
            .target_reference(ReferenceTarget::Node(NodeId(0)))
            .unwrap();
        let before = app.input_reference();
        assert_eq!(app.session.core.model.load_cases.len(), 2);
        app.run_preparation();
        assert!(app.session.core.model.load_cases.len() > 2);
        assert_eq!(app.input_reference(), before);
        assert!(app.resolve_target_reference(&reference).is_ok());
        app.run_preparation();
        assert_eq!(app.input_reference(), before);
        app.undo_action();
        assert!(app.resolve_target_reference(&reference).is_err());
        let after_undo = app.input_reference().generation;
        app.redo_action();
        assert!(app.input_reference().generation > after_undo);
        assert!(app.resolve_target_reference(&reference).is_err());
    }

    #[test]
    fn 明示の空ケースと自動適用前のkindを準備の入力識別から落とさない() {
        use sepika_core::model::{LoadCase, LoadCaseKind, LoadCaseOrigin};
        let mut app = sample();
        app.session.core.model.load_cases.push(LoadCase {
            origin: LoadCaseOrigin::Explicit,
            id: LoadCaseId(2),
            name: "DL".into(),
            kind: LoadCaseKind::Other,
            nodal: Vec::new(),
            member: Vec::new(),
        });
        let before = app.input_reference();
        let reference = app
            .target_reference(ReferenceTarget::LoadCase(LoadCaseId(2)))
            .unwrap();
        app.run_preparation();
        assert_eq!(
            app.session.core.model.load_cases[2].origin,
            LoadCaseOrigin::ExplicitWithGeneratedKind(LoadCaseKind::Other)
        );
        assert_eq!(app.input_reference(), before);
        assert!(app.resolve_target_reference(&reference).is_ok());
        assert!(app.apply_model_edit(Box::new(sepika_edit::SetLoadCaseKind {
            id: LoadCaseId(2),
            kind: LoadCaseKind::Live
        })));
        let changed = app.input_reference();
        assert_ne!(changed.input, before.input);
        app.run_preparation();
        assert_eq!(
            app.session.core.model.load_cases[2].origin,
            LoadCaseOrigin::ExplicitWithGeneratedKind(LoadCaseKind::Live)
        );
        assert_eq!(app.input_reference(), changed);
        assert!(app.apply_model_edit(Box::new(sepika_edit::AddLoadCase {
            name: "空の明示入力".into()
        })));
        assert_ne!(app.input_reference().input, changed.input);
    }

    #[test]
    fn 自動ケースの利用者編集は明示入力へ昇格し最後の手入力削除後も保持する() {
        use sepika_core::model::{LoadCaseOrigin, LoadSource, NodalLoad};
        let mut app = sample();
        app.run_preparation();
        let generated = app
            .session
            .core
            .model
            .load_cases
            .iter()
            .find(|case| case.name == "DL")
            .unwrap()
            .id;
        let before = app.input_reference();
        assert_eq!(
            app.session.core.model.load_cases[generated.index()].origin,
            LoadCaseOrigin::Generated
        );
        assert!(app.apply_model_edit(Box::new(sepika_edit::AddNodalLoad {
            lc: generated,
            load: NodalLoad {
                node: NodeId(2),
                values: [1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                name: "明示".into(),
                source: LoadSource::Manual
            }
        })));
        assert_eq!(
            app.session.core.model.load_cases[generated.index()].origin,
            LoadCaseOrigin::Explicit
        );
        let index = app.session.core.model.load_cases[generated.index()]
            .nodal
            .iter()
            .position(|load| load.source == LoadSource::Manual)
            .unwrap();
        assert!(app.apply_model_edit(Box::new(sepika_edit::DeleteNodalLoad {
            lc: generated,
            index
        })));
        assert_eq!(
            app.session.core.model.load_cases[generated.index()].origin,
            LoadCaseOrigin::Explicit
        );
        assert_ne!(app.input_reference().input, before.input);
        let explicit = app.input_reference();
        app.run_preparation();
        assert_eq!(app.input_reference(), explicit);
        assert!(app.apply_model_edit(Box::new(sepika_edit::SetLoadCaseName {
            id: generated,
            name: "利用者の固定荷重".into()
        })));
        let renamed = app.input_reference();
        app.run_preparation();
        assert_eq!(app.input_reference(), renamed);
        assert_ne!(renamed.input, explicit.input);
    }

    #[test]
    fn 自動case属性と手入力荷重が矛盾していても明示入力を識別から消さない() {
        use sepika_core::model::{LoadSource, NodalLoad};
        let mut app = sample();
        app.run_preparation();
        let index = app
            .session
            .core
            .model
            .load_cases
            .iter()
            .position(|case| case.name == "DL")
            .unwrap();
        let before = app.input_reference();
        app.session.core.model.load_cases[index]
            .nodal
            .push(NodalLoad {
                node: NodeId(2),
                values: [1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                name: "明示".into(),
                source: LoadSource::Manual,
            });
        assert_ne!(app.input_reference().input, before.input);
    }

    #[test]
    fn 設定を元へ戻しても旧版を再使用せず同フレーム開始版は確定済み設定となる() {
        let mut app = sample();
        let before = app.input_reference();
        let original = app.session.core.analysis_cfg;
        let mut changed = original;
        changed.c0 = 0.7;
        assert!(app.commit_analysis_settings(changed));
        let first = app.input_reference();
        assert!(!app.commit_analysis_settings(changed));
        assert_eq!(app.input_reference(), first);
        assert!(app.commit_analysis_settings(original));
        assert_ne!(app.input_reference(), before);
        assert!(app.input_reference().generation > first.generation);
        assert!(app.commit_analysis_settings(changed));
        app.session.start_eigen_job(2);
        let started = app
            .session
            .core
            .scoped
            .job
            .as_ref()
            .unwrap()
            .reference_source
            .clone();
        assert_eq!(started, app.input_reference());
        super::super::tests::wait_for_job(&mut app);
        assert_eq!(
            app.calculation_snapshot(&ResultInputKey::Modal).unwrap().0,
            started
        );
    }

    #[test]
    fn 派生仕口パネルを正規化しても手入力剛域と準備前の入力参照を保持する() {
        use sepika_core::model::{ElementKind, ZoneSource};

        let mut app = sample();
        app.session.core.model.elements[0].rigid_zone.source_i = ZoneSource::Manual;
        app.session.core.model.elements[0].rigid_zone.length_i = 120.0;
        let input = app.input_reference();
        assert_eq!(app.session.core.model.elements.len(), 3);

        app.run_preparation();
        assert!(app
            .session
            .core
            .model
            .elements
            .iter()
            .any(|element| element.kind == ElementKind::PanelZone));
        assert_eq!(app.input_reference(), input);
        let rigid_zone = &app.session.core.model.elements[0].rigid_zone;
        assert_eq!(rigid_zone.source_i, ZoneSource::Manual);
        assert_eq!(rigid_zone.length_i, 120.0);

        app.session.core.model.elements[0].rigid_zone.length_i = 150.0;
        assert_ne!(app.input_reference().input, input.input);
    }

    #[test]
    fn 質量方式を確定した後の準備は同じ入力版を維持する() {
        let mut app = sample();
        let mut cfg = app.session.core.analysis_cfg;
        cfg.mass_method = sepika_core::model::MassMethod::LumpedOnly;
        app.commit_analysis_settings(cfg);
        let input = app.input_reference();
        app.run_preparation();
        assert_eq!(app.session.core.model.mass_method, cfg.mass_method);
        assert_eq!(app.input_reference(), input);
    }

    #[test]
    fn 未準備の質量方式を保存再読込して固定参照と入力版を維持する() {
        let mut app = sample();
        calculate(&mut app);
        let mut cfg = app.session.core.analysis_cfg;
        cfg.mass_method = sepika_core::model::MassMethod::LumpedOnly;
        app.commit_analysis_settings(cfg);
        app.select_member(ElemId(0));
        app.freeze_selected_references().unwrap();
        let member = app.session.core.scoped.references.fixed[0].clone();
        let node = app
            .target_reference(ReferenceTarget::Node(NodeId(0)))
            .unwrap();
        let input = app.input_reference();
        let model = rmp_serde::to_vec_named(&app.session.core.model).unwrap();
        let revision = app.session.core.scoped.undo.revision();
        let path = std::env::temp_dir().join(format!(
            "sepika-pending-mass-{}.ovika",
            uuid::Uuid::new_v4()
        ));
        app.save_project_to(path.clone());
        assert_eq!(
            rmp_serde::to_vec_named(&app.session.core.model).unwrap(),
            model
        );
        assert_eq!(app.session.core.scoped.undo.revision(), revision);
        assert_eq!(app.input_reference(), input);
        let mut loaded = App::default();
        loaded.open_project_from(path.clone());
        std::fs::remove_file(path).unwrap();
        assert_eq!(
            loaded.session.core.analysis_cfg.mass_method,
            cfg.mass_method
        );
        assert_eq!(loaded.session.core.model.mass_method, cfg.mass_method);
        assert_eq!(loaded.input_reference(), input);
        assert!(loaded.resolve_target_reference(&member).is_ok());
        assert!(loaded.resolve_target_reference(&node).is_ok());
        assert!(loaded.session.core.scoped.preparation.is_none());
        assert!(loaded.session.core.scoped.results.is_none());
        loaded.run_preparation();
        assert_eq!(loaded.input_reference(), input);
        assert!(loaded.resolve_target_reference(&member).is_ok());
        assert!(loaded.resolve_target_reference(&node).is_ok());
    }
    #[test]
    fn issue975_saved_spatial_and_lumped_reference_rebinds_the_destination_before_restoring_time() {
        for lumped in [false, true] {
            let mut app = sample();
            calculate(&mut app);
            let times = vec![0.0, 0.27, 0.91];
            for value in [1.0, 2.0] {
                if lumped {
                    let input = app
                        .lumped_time_history_input(vec![0.0, value, -value], format!("波{value}"));
                    let mut result = super::super::tests::dummy_lumped(value, true);
                    result.response.as_mut().unwrap().time = times.clone();
                    app.session
                        .apply_lumped_mass_result(Ok(result), Some(input.source));
                } else {
                    let input = app.time_history_input(raw_wave(value), format!("波{value}"));
                    let mut result = super::super::tests::dummy_th(times.clone());
                    result.peak_disp = vec![[value; 6]; app.session.core.model.nodes.len()];
                    result.recording = Some(sepika_solver::dynamic::timehistory::ThRecording {
                        frame_time: times.clone(),
                        ..Default::default()
                    });
                    app.session.apply_test_result(JobResult::TimeHistory(
                        Box::new(Ok(result)),
                        Box::new(input.source),
                    ));
                }
            }
            app.ui.view.active_tab = Tab::Results;
            app.enter_workspace();
            app.ui.view.workspace.placement.arrangement =
                super::super::workspace::Arrangement::Horizontal;
            app.ui.view.workspace.placement.contents = [
                super::super::workspace::Content::Drawing,
                super::super::workspace::Content::Results,
            ];
            app.ui.view.results_view = if lumped {
                ResultsView::LumpedMass
            } else {
                ResultsView::TimeHistory
            };
            app.ui.view.view_mode = if lumped {
                crate::viewer::ViewMode::LumpedTimeHistory
            } else {
                crate::viewer::ViewMode::TimeHistory
            };
            app.ui.view.th_frame = 1;
            let kind = if lumped {
                ResultInputKey::LumpedTimeHistory(LumpedVibrationCaseId(1))
            } else {
                ResultInputKey::TimeHistory(VibrationCaseId(1))
            };
            let target = app
                .target_reference(ReferenceTarget::Member(ElemId(0)))
                .unwrap();
            let reference = app
                .result_reference(target, kind, app.current_display_conditions().unwrap())
                .unwrap();
            let mut previous = app.ui.view.viewport.clone();
            if lumped {
                previous.select_lumped_case(&app, LumpedVibrationCaseId(0));
            } else {
                previous.select_spatial_case(&app, VibrationCaseId(0));
            }
            app.ui.view.viewport = previous.clone();
            app.ui.view.workspace.secondary = previous;
            app.ui.view.th_playing = true;
            if lumped {
                assert!(app
                    .session
                    .set_lumped_time_history_view(LumpedVibrationCaseId(0)));
            } else {
                assert!(app
                    .session
                    .set_spatial_time_history_view(VibrationCaseId(0)));
            }
            let before = app.input_reference();
            let results_before = rmp_serde::to_vec_named(&app.session.core.scoped.results).unwrap();
            let graph_kind = app.ui.view.results_view;
            app.show_result_reference(&reference, ReferenceView::Diagram, false)
                .unwrap();
            assert_eq!(app.ui.view.workspace.placement.active, 0);
            assert_eq!(
                app.active_workspace_content(),
                super::super::workspace::Content::Drawing
            );
            assert_eq!(app.ui.view.th_frame, 1);
            assert_eq!(app.ui.view.th_play_time, times[1]);
            assert!(!app.ui.view.th_playing);
            if lumped {
                assert_eq!(
                    app.ui
                        .view
                        .viewport
                        .lumped_result(&app)
                        .unwrap()
                        .modal
                        .period[0],
                    2.0
                );
                assert_eq!(
                    app.ui
                        .view
                        .workspace
                        .secondary
                        .lumped_result(&app)
                        .unwrap()
                        .modal
                        .period[0],
                    1.0
                );
            } else {
                assert_eq!(
                    app.ui.view.viewport.spatial_result(&app).unwrap().peak_disp[0][0],
                    2.0
                );
                assert_eq!(
                    app.ui
                        .view
                        .workspace
                        .secondary
                        .spatial_result(&app)
                        .unwrap()
                        .peak_disp[0][0],
                    1.0
                );
            }
            assert_eq!(app.input_reference(), before);
            assert_eq!(app.ui.view.results_view, graph_kind);
            assert_eq!(
                rmp_serde::to_vec_named(&app.session.core.scoped.results).unwrap(),
                results_before
            );
        }
    }
    #[test]
    fn issue975_reference_diagram_preserves_the_adjacent_graph_kind_and_static_case() {
        let mut app = sample();
        let first = calculate(&mut app);
        let second_id = app.session.core.model.load_cases[1].id;
        app.run_linear_static(second_id);
        app.ui.view.view_mode = crate::viewer::ViewMode::Force;
        let target = app
            .target_reference(ReferenceTarget::Member(ElemId(0)))
            .unwrap();
        let reference = app
            .result_reference(
                target,
                ResultInputKey::Static(StaticCaseKey::User(second_id)),
                app.current_display_conditions().unwrap(),
            )
            .unwrap();
        let ResultInputKey::Static(first_key) = first.kind else {
            unreachable!()
        };
        app.select_displayed_result(StaticKey::Case(first_key));
        app.ui.view.active_tab = Tab::Results;
        app.enter_workspace();
        app.ui.view.workspace.placement.arrangement =
            super::super::workspace::Arrangement::Horizontal;
        app.ui.view.workspace.placement.contents = [
            super::super::workspace::Content::Drawing,
            super::super::workspace::Content::Results,
        ];
        app.ui.view.results_view = ResultsView::Pushover;
        app.ui.view.workspace.secondary.static_key = Some(StaticKey::Case(first_key));
        let before = rmp_serde::to_vec_named(&app.session.core.scoped.results).unwrap();
        app.show_result_reference(&reference, ReferenceView::Diagram, false)
            .unwrap();
        assert_eq!(app.ui.view.results_view, ResultsView::Pushover);
        assert_eq!(
            app.ui.view.workspace.placement.contents[1],
            super::super::workspace::Content::Results
        );
        assert_eq!(
            app.ui.view.viewport.static_key,
            Some(StaticKey::Case(StaticCaseKey::User(second_id)))
        );
        assert_eq!(
            app.ui.view.workspace.secondary.static_key,
            Some(StaticKey::Case(first_key))
        );
        assert_eq!(
            app.session.core.scoped.last_static,
            Some(StaticKey::Case(first_key))
        );
        assert_eq!(
            rmp_serde::to_vec_named(&app.session.core.scoped.results).unwrap(),
            before
        );
    }
}
