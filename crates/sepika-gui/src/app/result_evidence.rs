use super::*;
use references::{
    DisplayConditions, InputReference, RecordedCalculationInput, ReferenceTarget, ResultReference,
};

pub(crate) struct ResultEvidence {
    title: String,
    source: Option<InputReference>,
    reference: Option<ResultReference>,
    input: Result<RecordedCalculationInput, String>,
    lines: Vec<String>,
    return_to: Option<workspace::EvidenceReturn>,
}

impl App {
    pub(crate) fn static_evidence_key(&self, key: StaticKey) -> Option<ResultInputKey> {
        match key {
            StaticKey::Case(key) => Some(ResultInputKey::Static(key)),
            StaticKey::Combo(index) => self
                .session
                .core
                .scoped
                .results
                .as_ref()?
                .combos
                .get(index)
                .map(|(name, _)| ResultInputKey::Combo(name.clone())),
        }
    }

    pub(crate) fn result_origin_ui(&mut self, ui: &mut egui::Ui, kind: ResultInputKey) {
        let recorded = self.recorded_calculation_input(&kind);
        let source = self
            .session
            .core
            .scoped
            .results
            .as_ref()
            .and_then(|bundle| {
                bundle
                    .reference_sources
                    .iter()
                    .find(|(key, _)| *key == kind)
            })
            .map(|(_, source)| source.clone());
        if let Some(source) = source {
            ui.label(format!(
                "計算元の案 {} / 入力世代 {}",
                source.proposal, source.generation
            ));
            ui.small(format!("入力識別: {}", source.input));
            ui.label("案の識別と入力版で計算元を区別します。");
        } else {
            ui.label("計算元の案・入力版は取得不能です。");
        }
        let state = if kind == ResultInputKey::Design {
            self.require_design_input()
        } else {
            self.require_result_input(kind.clone())
        };
        match state {
            Ok(()) => {
                ui.label("状態: 現行の生成入力と一致（個々の合否・未検定は結果欄を確認）");
            }
            Err(reason) => {
                ui.colored_label(
                    crate::theme::WARN_TEXT,
                    format!("状態: 要再計算・現行入力の最新結果として利用不可 / {reason}"),
                );
            }
        }
        match recorded {
            Ok((source, input)) => {
                if ui.button("計算時の入力を見る（読み取り専用）").clicked() {
                    self.ui.scoped.reference_snapshot = Some((
                        format!(
                            "計算時入力 / 案 {} / 世代 {}",
                            source.proposal, source.generation
                        ),
                        input,
                    ));
                }
            }
            Err(reason) => {
                ui.label(reason);
            }
        }
    }

    /// 共通参照が指す保存入力を根拠として開く。閲覧で現行モデルを変更しない。
    pub fn open_result_evidence(&mut self, reference: &ResultReference) -> Result<(), String> {
        if let Some(session) = self.study_result_view(reference) {
            let mut saved = App {
                session,
                ..Default::default()
            };
            saved.open_result_evidence(reference)?;
            self.ui.scoped.result_evidence = saved.ui.scoped.result_evidence.take();
            return Ok(());
        }
        let input = self.recorded_result_input(reference)?;
        if reference.kind == ResultInputKey::Design {
            if let (ReferenceTarget::Member(elem), Some(position)) =
                (reference.target.target, reference.display.position)
            {
                self.open_member_check_evidence(elem, position);
                return Ok(());
            }
        }
        let lines = if reference.kind == ResultInputKey::Design {
            self.other_design_reference_lines(reference, &input.model)?
        } else {
            self.static_reference_lines(reference, &input.model)?
        };
        self.ui.scoped.result_evidence = Some(ResultEvidence {
            title: "参照した結果の根拠".into(),
            source: Some(reference.source.clone()),
            reference: Some(reference.clone()),
            input: Ok(input),
            lines,
            return_to: None,
        });
        Ok(())
    }

    fn other_design_reference_lines(
        &self,
        reference: &ResultReference,
        model: &sepika_core::model::Model,
    ) -> Result<Vec<String>, String> {
        self.require_design_input()?;
        let bundle = self
            .session
            .core
            .scoped
            .results
            .as_ref()
            .ok_or("検定結果なし")?;
        let references::DesignCheckEvidence {
            label: component,
            outcome,
            recommendation,
            scope,
        } = bundle.design_check_evidence(reference, model)?;
        let target = match reference.target.target {
            ReferenceTarget::Member(id) => format!("部材{}", id.0),
            ReferenceTarget::Node(id) => format!("節点{}", id.0),
            _ => "保存された対象".into(),
        };
        let source = bundle.design_source.as_ref().map_or_else(
            || "取得不能".into(),
            |key| load_label(key, Some(&self.session.core.model)),
        );
        let mut lines = vec![format!(
            "検定対象: {component} / {target} / 応力源 {source}"
        )];
        append_check_scope(&mut lines, scope);
        match outcome {
            sepika_design_jp::CheckOutcome::Checked(check) => {
                let evaluation = sepika_design_jp::evaluate_check(check);
                if !evaluation.complete {
                    lines.push(
                        "未評価: 検定成分が欠落・非有限・負のため、検定比と合否を確定しません。"
                            .into(),
                    );
                    if let Some(ratio) = evaluation.known_ng {
                        lines.push(format!("確認済みNG: 検定比 {ratio:.4}（未評価あり）"));
                        for component in check
                            .components
                            .iter()
                            .filter(|c| sepika_design_jp::ratio_verdict(c.ratio) == Some(false))
                        {
                            lines.push(format!(
                                "{} / 確認済みNG {:.4} / {}",
                                component.kind.label(),
                                component.ratio,
                                component.detail
                            ));
                        }
                    }
                } else {
                    lines.push(check.basis.clone());
                    lines.push(check.detail.clone());
                    for c in &check.components {
                        lines.push(format!(
                            "{} / 比 {} / {}",
                            c.kind.label(),
                            c.ratio,
                            c.detail
                        ));
                    }
                }
            }
            sepika_design_jp::CheckOutcome::Skipped { reason } => {
                if recommendation {
                    lines.push(format!("算定値 {reason}"));
                } else {
                    lines.push(format!("未検定: {reason}"));
                }
            }
        }
        Ok(lines)
    }

    fn static_reference_lines(
        &self,
        reference: &ResultReference,
        model: &sepika_core::model::Model,
    ) -> Result<Vec<String>, String> {
        let ReferenceTarget::Node(id) = reference.target.target else {
            return Ok(vec![format!("対象: {:?}", reference.target.target)]);
        };
        let component = match reference.display.direction.as_deref() {
            Some("X") => 0,
            Some("Y") => 1,
            Some("Z") => 2,
            _ => return Err("変位の全体座標方向は未対応・取得不能です。".into()),
        };
        if reference.display.component.as_deref() != Some("節点変位")
            || reference.display.unit.as_deref() != Some("mm")
        {
            return Err("変位の成分・単位は未対応です。".into());
        }
        let index = model
            .nodes
            .iter()
            .position(|node| node.id == id)
            .ok_or("計算時節点は取得不能です。")?;
        let bundle = self
            .session
            .core
            .scoped
            .results
            .as_ref()
            .ok_or("結果がありません。")?;
        let result = match &reference.kind {
            ResultInputKey::Static(key) => bundle
                .statics
                .iter()
                .find(|(saved, _)| saved == key)
                .map(|(_, result)| result),
            ResultInputKey::Combo(name) => bundle
                .combos
                .iter()
                .find(|(saved, _)| saved == name)
                .map(|(_, result)| result),
            _ => return Err("この参照の静的変位表示は未対応です。".into()),
        }
        .ok_or("参照した静的結果は取得不能です。")?;
        let value = result
            .disp
            .get(index)
            .map(|values| values[component])
            .filter(|value| value.is_finite())
            .ok_or("指定節点の変位は欠落・取得不能です。")?;
        Ok(vec![
            format!(
                "計算時節点 #{} / 座標 {:?} mm / 全体座標 {} / {value:.6} mm",
                id.0,
                model.nodes[index].coord,
                reference.display.direction.as_deref().unwrap()
            ),
            format!("荷重状態: {}", load_label(&reference.kind, Some(model))),
        ])
    }

    pub(crate) fn member_check_positions(&self, elem: Option<ElemId>) -> Vec<(ElemId, f64)> {
        let mut seen = std::collections::HashSet::new();
        self.session
            .core
            .scoped
            .results
            .iter()
            .flat_map(|bundle| &bundle.member_checks)
            .filter(|member| elem.is_none_or(|id| member.elem == id))
            .flat_map(|member| member.positions.iter().map(|p| (member.elem, p.xi)))
            .filter(|&(id, xi)| seen.insert((id, xi.to_bits())))
            .collect()
    }

    pub(crate) fn open_member_check_evidence(&mut self, elem: ElemId, position: f64) {
        let key = ResultInputKey::Design;
        let mut n_checks = 0;
        let mut complete = true;
        let recorded = self.recorded_calculation_input(&key);
        let model = recorded
            .as_ref()
            .map_or(&self.session.core.model, |(_, input)| &input.model);
        let location = crate::app::CheckPositionLabels::new(model).detail(elem, position);
        let mut lines = vec![format!("部材 #{} / {location} / 検定比 [無次元]", elem.0)];
        if let Some(bundle) = &self.session.core.scoped.results {
            for check in bundle
                .member_checks
                .iter()
                .filter(|m| m.elem == elem)
                .flat_map(|m| &m.positions)
                .filter(|p| p.xi == position)
            {
                n_checks += 1;
                if !matches!(
                    check.seismic_scope,
                    Some(sepika_design_jp::steel_route_two::SeismicScope::Unavailable)
                ) {
                    append_check_scope(&mut lines, check.scope_description());
                }
                match &check.outcome {
                    sepika_design_jp::CheckOutcome::Checked(check) => {
                        let evaluation = sepika_design_jp::evaluate_check(check);
                        if !evaluation.complete {
                            complete = false;
                            lines.push(result_validity::INVALID_CHECK_COMPONENTS.into());
                            if let Some(ratio) = evaluation.known_ng {
                                lines.push(format!("確認済みNG: 検定比 {ratio:.4}（未評価あり）"));
                                for component in check.components.iter().filter(|c| {
                                    sepika_design_jp::ratio_verdict(c.ratio) == Some(false)
                                }) {
                                    lines.push(format!(
                                        "{} / 確認済みNG {:.4} / {}",
                                        component.kind.label(),
                                        component.ratio,
                                        component.detail
                                    ));
                                }
                            }
                        } else {
                            lines.push(format!(
                                "検定比 {:.4} / {} / 式名・根拠: {}",
                                check.ratio(),
                                if check.ok() { "OK" } else { "NG" },
                                check.basis
                            ));
                            lines.push(if check.detail.is_empty() {
                                "既存詳細は記録がなく取得不能です。".into()
                            } else {
                                check.detail.clone()
                            });
                            for component in &check.components {
                                lines.push(format!(
                                    "{} / 比 {:.4} / {}",
                                    component.kind.label(),
                                    component.ratio,
                                    component.detail
                                ));
                            }
                        }
                    }
                    sepika_design_jp::CheckOutcome::Skipped { reason } => {
                        complete = false;
                        lines.push(format!("未検定・検定不能: {reason}"));
                    }
                }
            }
        }
        if n_checks == 0 {
            lines.push("検定詳細は取得不能です。".into());
        } else if n_checks > 1 && !complete {
            lines.insert(1, "材軸位置全体: 未検定の項目あり".into());
        }
        if let Ok((_, input)) = recorded {
            if let references::RecordedSettings::Design { source, .. } = &input.settings {
                match source {
                    Some((source_key, source_input)) => {
                        lines.push(format!(
                            "比較ケース集合: 1件 / {}",
                            load_label(source_key, source_input.as_deref().map(|s| &s.model))
                        ));
                        if n_checks > 0 && complete {
                            lines.push(format!("支配ケース: {}（この1件の応力による検定。複数ケースの包絡比較は行っていません）", load_label(source_key, source_input.as_deref().map(|s| &s.model))));
                        } else {
                            lines.push(format!(
                                "採用応力源: {} / 支配ケース: 未検定のため未確定",
                                load_label(source_key, source_input.as_deref().map(|s| &s.model))
                            ));
                        }
                    }
                    None => lines
                        .push("主架構の応力源・比較ケース集合・支配ケースは取得不能です。".into()),
                }
            }
            append_member_input(&mut lines, &input.model, elem);
        }
        self.open_evidence(
            key,
            ReferenceTarget::Member(elem),
            DisplayConditions {
                position: Some(position),
                unit: Some("無次元".into()),
                ..Default::default()
            },
            "部材検定の根拠",
            lines,
        );
    }

    fn open_evidence(
        &mut self,
        key: ResultInputKey,
        target: ReferenceTarget,
        display: DisplayConditions,
        title: &str,
        mut lines: Vec<String>,
    ) {
        let reference = match self.recorded_target_result_reference(key.clone(), target, display) {
            Ok(reference) => Some(reference),
            Err(reason) => {
                lines.push(reason);
                None
            }
        };
        let recorded = self.recorded_calculation_input(&key);
        let source = self
            .session
            .core
            .scoped
            .results
            .as_ref()
            .and_then(|bundle| {
                bundle
                    .reference_sources
                    .iter()
                    .find(|(saved, _)| *saved == key)
            })
            .map(|(_, source)| source.clone());
        let input = recorded.map(|(_, input)| input);
        self.ui.scoped.result_evidence = Some(ResultEvidence {
            title: title.into(),
            source,
            reference,
            input,
            lines,
            return_to: None,
        });
    }

    pub(crate) fn static_evidence_ui(&mut self, ui: &mut egui::Ui, key: StaticKey) {
        let Some(kind) = self.static_evidence_key(key) else {
            ui.label("静的結果: 未計算・取得不能");
            return;
        };
        egui::CollapsingHeader::new("表示結果の計算元・変位の根拠").id_salt("static_result_evidence").show(ui, |ui| {
            self.result_origin_ui(ui, kind.clone());
            let recorded = self.calculation_snapshot(&kind);
            let model = recorded.as_ref().ok().map(|(_, model)| model);
            let same_input = recorded.as_ref().is_ok_and(|(source, _)| *source == self.input_reference());
            ui.label(format!("荷重状態: {}", load_label(&kind, model)));
            ui.label("変位は節点の全体座標 X・Y・Z [mm]。部材の局所軸方向ではありません。");
            let source_identity = recorded.as_ref().ok().map(|(source, _)| (&source.proposal, source.generation, &source.input));
            let old_member_id = ui.id().with(("recorded_member", format!("{kind:?}/{source_identity:?}")));
            let old_node_id = ui.id().with(("recorded_node", format!("{kind:?}/{source_identity:?}")));
            let mut member = if same_input { self.ui.scoped.selection.active_member() } else { ui.data(|data| data.get_temp::<ElemId>(old_member_id)) };
            let mut selected = if same_input { self.ui.scoped.selection.active_node() } else { ui.data(|data| data.get_temp::<NodeId>(old_node_id)) };
            if !same_input {
                ui.label("現在選択は入力版が異なるため使いません。計算時入力の対象を明示して選択してください。");
                if let Some(model) = model {
                    egui::ComboBox::from_id_salt(old_node_id).selected_text(selected.map_or_else(|| "計算時節点を選択".into(), |id| format!("計算時節点 #{}", id.0))).show_ui(ui, |ui| {
                        for node in &model.nodes { ui.selectable_value(&mut selected, Some(node.id), format!("#{} / {:?} mm", node.id.0, node.coord)); }
                    });
                    egui::ComboBox::from_id_salt(old_member_id).selected_text(member.map_or_else(|| "計算時部材を選択".into(), |id| format!("計算時部材 #{}", id.0))).show_ui(ui, |ui| {
                        for element in &model.elements { ui.selectable_value(&mut member, Some(element.id), format!("#{} / 節点 {:?}", element.id.0, element.nodes)); }
                    });
                    ui.data_mut(|data| {
                        if let Some(id) = selected { data.insert_temp(old_node_id, id); }
                        if let Some(id) = member { data.insert_temp(old_member_id, id); }
                    });
                }
            }
            let design_matches = self.session.core.scoped.results.as_ref().and_then(|bundle| bundle.reference_sources.iter().find(|(key, _)| *key == ResultInputKey::Design)).is_some_and(|(_, source)| recorded.as_ref().is_ok_and(|(static_source, _)| source == static_source));
            if !design_matches { ui.label("検定の入力版はこの静的結果と異なるか取得不能です。検定表の履歴から計算時の部材・位置を選択してください。"); }
            if let Some(elem) = member.filter(|_| design_matches) {
                let positions = self.member_check_positions(Some(elem));
                if positions.is_empty() { ui.label("選択番号の部材に主架構検定結果はありません（未検定・欠落）。"); }
                for (_, position) in positions {
                    if ui.button(format!("計算時部材 #{} / ξ={position:.3} の検定根拠", elem.0)).clicked() { self.open_member_check_evidence(elem, position); }
                }
            }
            let Some(id) = selected else { ui.label("図で節点を選択すると指定変位の値と根拠を確認できます。"); return; };
            let Some(model) = model else { ui.label("計算時節点が取得不能のため変位と現行節点を対応付けません。"); return; };
            let Some(index) = model.nodes.iter().position(|node| node.id == id) else { ui.label("選択番号の計算時節点は取得不能です。"); return; };
            ui.label(format!("計算時節点 #{} / 座標 {:?} mm", id.0, model.nodes[index].coord));
            let values = self.session.core.scoped.results.as_ref().and_then(|bundle| match key {
                StaticKey::Case(key) => bundle.statics.iter().find(|(k, _)| *k == key).map(|(_, r)| r),
                StaticKey::Combo(index) => bundle.combos.get(index).map(|(_, r)| r),
            }).and_then(|result| result.disp.get(index)).copied();
            if let Some(values) = values {
                for (component, value) in ["X", "Y", "Z"].into_iter().zip(values) {
                    if !value.is_finite() { ui.label(format!("{component}: 取得不能")); continue; }
                    if ui.button(format!("{component}: {value:.6} mm / 根拠")).clicked() {
                        match self.recorded_target_result_reference(kind.clone(), ReferenceTarget::Node(id), DisplayConditions { direction: Some(component.into()), component: Some("節点変位".into()), unit: Some("mm".into()), ..Default::default() }) {
                            Ok(reference) => { if let Err(reason) = self.open_result_evidence(&reference) { self.session.report_notice(reason); } }
                            Err(reason) => self.session.report_notice(reason),
                        }
                    }
                }
            } else { ui.label("指定節点の変位は欠落・取得不能です。"); }
        });
    }

    fn evidence_state(&self, evidence: &ResultEvidence) -> String {
        match &evidence.reference {
            Some(reference) => {
                if let Err(reason) = self.result_input_snapshot(reference) { return format!("状態: 参照した実行は現在保持する結果と異なるか取得不能です。表示値は開いた時点の記録です / {reason}"); }
                if !self.session.core.scoped.results.as_ref().is_some_and(|bundle| bundle.reference_runs.iter().any(|(kind, run)| *kind == reference.kind && *run == reference.run)) {
                    return "状態: 保持した計算履歴。現在表示の結果・入力とは独立した根拠です。".into();
                }
                let state = if reference.kind == ResultInputKey::Design { self.require_design_input() } else { self.require_result_input(reference.kind.clone()) };
                state.err().map_or_else(|| "状態: 現行の生成入力と一致（合否・未検定は個々の結果を確認）".into(), |reason| format!("状態: 履歴・要再計算 / {reason}"))
            }
            None => "状態: 生成元の参照は取得不能です。表示値は保持されていた記録であり、最新結果として利用できません。".into(),
        }
    }

    pub(crate) fn result_evidence_window(&mut self, ctx: &egui::Context) {
        let Some(mut evidence) = self.ui.scoped.result_evidence.take() else {
            return;
        };
        let mut open = true;
        let state = self.evidence_state(&evidence);
        let window = egui::Window::new(&evidence.title).id(egui::Id::new("result_evidence")).default_width(680.0).open(&mut open).show(ctx, |ui| {
            ui.strong("結果生成時の根拠（読み取り専用）");
            if let Some(source) = &evidence.source {
                ui.label(format!("案 {} / 入力世代 {} / 入力識別 {}", source.proposal, source.generation, source.input));
            } else { ui.label("計算元の案・入力版は取得不能です。"); }
            if let Some(reference) = &evidence.reference { ui.small(format!("実行 {} / 計算契約 {}", reference.run, reference.contract)); }
            ui.label(&state);
            egui::ScrollArea::vertical().id_salt("evidence_lines").max_height(330.0).show(ui, |ui| {
                for line in &evidence.lines { ui.label(line); }
            });
            match &evidence.input {
                Ok(input) => {
                    if ui.button("計算時の入力を見る（読み取り専用）").clicked() {
                        let title = evidence.source.as_ref().map_or_else(|| evidence.title.clone(), |source| format!("{} / 案 {} / 入力世代 {}", evidence.title, source.proposal, source.generation));
                        self.ui.scoped.reference_snapshot = Some((title, input.clone()));
                    }
                }
                Err(reason) => { ui.label(reason); ui.label("現在の入力で補完しません。"); }
            }
            let current = self.input_reference();
            ui.separator();
            ui.label(format!("現在表示の入力: 案 {} / 入力世代 {}", current.proposal, current.generation));
            ui.label(if evidence.source.as_ref() == Some(&current) { "根拠と現在編集の入力版は一致します。" } else { "根拠と現在編集の案・入力版は異なるか取得不能です。対象の対応は推定しません。" });
            ui.label("断面・材料の編集先は本案です。基準案・比較案・計算時入力の定義は変更しません。");
            ui.horizontal(|ui| {
                for (label, tab) in [("本案の断面入力を編集", ModelTab::Sections), ("本案の材料入力を編集", ModelTab::Materials)] {
                    if ui.button(label).clicked() {
                        match self.enter_evidence_editor(tab) {
                            Ok(return_to) => { if evidence.return_to.is_none() { evidence.return_to = Some(return_to); } }
                            Err(reason) => self.report_error(reason),
                        }
                    }
                }
                if evidence.return_to.is_some() && ui.button("元の結果へ戻る").clicked() {
                        self.return_from_evidence_editor(evidence.return_to.take().unwrap());
                }
            });
            ui.label("閲覧後はこの窓を閉じると元の図表に戻ります。AIの説明は補足であり、検定や計算値の保証を置き換えません。");
        });
        if let Some(window) = window {
            crate::theme::window_outline(&window.response);
        }
        if open {
            self.ui.scoped.result_evidence = Some(evidence);
        } else if let Some(return_to) = evidence.return_to {
            self.return_from_evidence_editor(return_to);
        }
    }
}

fn append_check_scope(lines: &mut Vec<String>, scope: Option<&str>) {
    if let Some(scope) = scope.filter(|&scope| !lines.iter().any(|line| line.as_str() == scope)) {
        lines.push(scope.into());
    }
}

fn append_member_input(lines: &mut Vec<String>, model: &sepika_core::model::Model, elem: ElemId) {
    if let Some(member) = model.element(elem) {
        lines.push(format!("計算時部材 #{} / 節点 {:?}", elem.0, member.nodes));
        if let Some(section) = member.section.and_then(|id| model.section(id)) {
            lines.push(format!(
                "計算時断面 #{} {} / A={} mm² / Iy={} mm⁴ / Iz={} mm⁴",
                section.id.0, section.name, section.area, section.iy, section.iz
            ));
        } else {
            lines.push("計算時断面は取得不能です。".into());
        }
        lines.extend(references::recorded_member_material_lines(model, member));
    } else {
        lines.push("計算時部材は取得不能です。".into());
    }
}

fn load_label(kind: &ResultInputKey, model: Option<&sepika_core::model::Model>) -> String {
    match kind {
        ResultInputKey::Static(StaticCaseKey::User(id)) => model
            .and_then(|model| model.load_cases.iter().find(|c| c.id == *id))
            .map(|case| format!("ケース #{} {} / {:?}", id.0, case.name, case.kind))
            .unwrap_or_else(|| format!("ケース #{}（名称・条件は取得不能）", id.0)),
        ResultInputKey::Static(StaticCaseKey::Seismic(dir)) => format!("地震静的 {dir:?}"),
        ResultInputKey::Combo(name) => model
            .and_then(|model| model.combinations.iter().find(|c| c.name == *name))
            .map(|combo| format!("組合せ {} / 係数 {:?}", name, combo.terms))
            .unwrap_or_else(|| format!("組合せ {name}（係数は取得不能）")),
        _ => "荷重状態は取得不能です。".into(),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sepika_design_jp::{joint_wiring::JointCheck, steel_route_two::PositionCheck};

    fn calculated() -> App {
        let mut app = App::default();
        assert!(app.load_model(crate::sample::portal_frame()));
        app.run_linear_static(LoadCaseId(0));
        app.run_design_check();
        assert!(
            app.session.core.scoped.last_error.is_none(),
            "{:?}",
            app.session.core.scoped.last_error
        );
        assert!(!app
            .session
            .core
            .scoped
            .results
            .as_ref()
            .unwrap()
            .member_checks
            .is_empty());
        app
    }

    fn study_app() -> (App, usize) {
        let mut app = App::default();
        let mut model = crate::sample::portal_frame();
        model.panel_zone = sepika_core::model::PanelZoneMode::None;
        assert!(app.load_model(model));
        app.session.core.analysis_cfg.threads = 1;
        let study = app
            .create_study("固定根拠".into(), vec![ElemId(2)])
            .unwrap();
        (app, study)
    }
    fn bytes(value: &impl serde::Serialize) -> Vec<u8> {
        rmp_serde::to_vec_named(value).unwrap()
    }
    fn input_value(input: &RecordedCalculationInput) -> (Vec<u8>, String) {
        (bytes(&input.model), format!("{:?}", input.settings))
    }
    #[test]
    fn issue979_保存済み元と追加検定と静的の根拠は表示中bundleを混ぜず本案編集から元ビューに戻る() {
        use study::Location;
        let (mut app, s) = study_app();
        app.session.start_study_calculation(s, 0).unwrap();
        let deadline = std::time::Instant::now() + std::time::Duration::from_secs(30);
        while app.session.studies.running.is_some() {
            app.poll_study_calculation();
            assert!(std::time::Instant::now() < deadline);
            std::thread::sleep(std::time::Duration::from_millis(5));
        }
        app.switch_study(Location::History(s, 0)).unwrap();
        let check = app
            .session
            .core
            .scoped
            .results
            .as_ref()
            .unwrap()
            .member_checks[0]
            .clone();
        let display = DisplayConditions {
            position: Some(check.positions[0].xi),
            unit: Some("無次元".into()),
            ..Default::default()
        };
        let original = app
            .recorded_target_result_reference(
                ResultInputKey::Design,
                ReferenceTarget::Member(check.elem),
                display.clone(),
            )
            .unwrap();
        app.session
            .core
            .scoped
            .references
            .fixed_results
            .push(original.clone());
        app.session.retain_study_view_references();
        app.open_result_evidence(&original).unwrap();
        let original_lines = app
            .ui
            .scoped
            .result_evidence
            .as_ref()
            .unwrap()
            .lines
            .clone();
        let original_input = input_value(&app.recorded_result_input(&original).unwrap());
        app.select_displayed_result(StaticKey::Case(StaticCaseKey::User(LoadCaseId(0))));
        let extra = app
            .recorded_target_result_reference(
                ResultInputKey::Design,
                ReferenceTarget::Member(check.elem),
                display,
            )
            .unwrap();
        assert_ne!(original.run, extra.run);
        app.session
            .core
            .scoped
            .references
            .fixed_results
            .push(extra.clone());
        app.session.retain_study_view_references();
        app.open_result_evidence(&extra).unwrap();
        let extra_lines = app
            .ui
            .scoped
            .result_evidence
            .as_ref()
            .unwrap()
            .lines
            .clone();
        let extra_input = input_value(&app.recorded_result_input(&extra).unwrap());
        let static_ref = app
            .recorded_target_result_reference(
                ResultInputKey::Static(StaticCaseKey::User(LoadCaseId(0))),
                ReferenceTarget::Node(NodeId(2)),
                DisplayConditions {
                    direction: Some("X".into()),
                    component: Some("節点変位".into()),
                    unit: Some("mm".into()),
                    ..Default::default()
                },
            )
            .unwrap();
        app.open_result_evidence(&static_ref).unwrap();
        let static_lines = app
            .ui
            .scoped
            .result_evidence
            .as_ref()
            .unwrap()
            .lines
            .clone();
        let static_input = input_value(&app.recorded_result_input(&static_ref).unwrap());
        let run = bytes(&app.session.studies.items[s].runs[0]);
        let display_bundle = bytes(&app.session.core.scoped.results);
        let input = app.input_reference();
        app.ui.scoped.reference_snapshot = Some((
            "固定検定".into(),
            app.recorded_result_input(&extra).unwrap(),
        ));
        app.ui.view.active_tab = Tab::Design;
        app.enter_workspace();
        let layout = bytes(&app.ui.view.workspace.placement);
        let return_to = app.enter_evidence_editor(ModelTab::Materials).unwrap();
        assert_eq!(app.session.studies.active, Location::Main);
        assert!(app.ui.scoped.reference_snapshot.is_some());
        assert!(!app.study_read_only());
        assert!(app.session.core.scoped.undo.run(
            &mut app.session.core.model,
            Box::new(sepika_edit::SetNodeCoord {
                node: NodeId(0),
                coord: [10., 0., 0.]
            })
        ));
        app.return_from_evidence_editor(return_to);
        assert_eq!(app.session.studies.active, Location::History(s, 0));
        assert_eq!(bytes(&app.session.core.scoped.results), display_bundle);
        assert_eq!(app.input_reference(), input);
        assert_eq!(bytes(&app.ui.view.workspace.placement), layout);
        assert!(app.ui.scoped.reference_snapshot.is_some());
        assert!(app.study_read_only());
        assert_eq!(bytes(&app.session.studies.items[s].runs[0]), run);
        let path = std::env::temp_dir().join(format!(
            "sepika-study-evidence-{}.ovika",
            uuid::Uuid::new_v4()
        ));
        let return_to = app.enter_evidence_editor(ModelTab::Sections).unwrap();
        app.switch_study(Location::History(s, 0)).unwrap();
        app.session
            .core
            .scoped
            .references
            .fixed_results
            .push(static_ref.clone());
        app.session.core.scoped.staleness.mark_non_calc_edited();
        app.switch_study(Location::Main).unwrap();
        app.save_project_to(path.clone());
        assert!(app.session.core.scoped.last_error.is_none());
        assert!(!app.project_unsaved());
        app.return_from_evidence_editor(return_to);
        assert!(!app.project_unsaved());
        assert!(app
            .session
            .core
            .scoped
            .references
            .fixed_results
            .contains(&static_ref));
        assert_eq!(bytes(&app.session.core.scoped.results), display_bundle);
        let mut loaded = App::default();
        loaded.open_project_from(path.clone());
        for app in [&mut app, &mut loaded] {
            app.switch_study(Location::Main).unwrap();
            let displayed = bytes(&app.session.core.scoped.results);
            let current = app.input_reference();
            let history = bytes(&app.session.studies.items[s].runs[0]);
            for (reference, lines, input) in [
                (&original, &original_lines, &original_input),
                (&extra, &extra_lines, &extra_input),
                (&original, &original_lines, &original_input),
                (&static_ref, &static_lines, &static_input),
            ] {
                app.open_result_evidence(reference).unwrap();
                let evidence = app.ui.scoped.result_evidence.as_ref().unwrap();
                assert_eq!(&evidence.lines, lines);
                assert_eq!(&input_value(evidence.input.as_ref().unwrap()), input);
                let Some(saved) = &evidence.reference else {
                    panic!()
                };
                assert_eq!(saved.run, reference.run);
                assert_eq!(app.session.studies.active, Location::Main);
                assert_eq!(bytes(&app.session.core.scoped.results), displayed);
                assert_eq!(app.input_reference(), current);
                assert_eq!(bytes(&app.session.studies.items[s].runs[0]), history);
            }
        }
        std::fs::remove_file(path).unwrap();
    }
    #[test]
    fn issue978_古い検定の根拠は計算時断面と条件を保持し閲覧では編集しない() {
        let mut app = calculated();
        let before = app.input_reference();
        let revision = app.session.core.scoped.undo.revision();
        let check = app
            .session
            .core
            .scoped
            .results
            .as_ref()
            .unwrap()
            .member_checks[0]
            .clone();
        let section = app
            .session
            .core
            .model
            .element(check.elem)
            .unwrap()
            .section
            .unwrap();
        let original = app
            .session
            .core
            .model
            .section(section)
            .unwrap()
            .name
            .clone();
        app.open_member_check_evidence(check.elem, check.positions[0].xi);
        let evidence = app.ui.scoped.result_evidence.as_ref().unwrap();
        assert!(evidence
            .lines
            .iter()
            .any(|line| line.contains("比較ケース集合: 1件")));
        assert!(evidence
            .lines
            .iter()
            .any(|line| line.contains("支配ケース:")));
        assert!(evidence.lines.iter().any(|line| line.contains(&original)));
        assert_eq!(app.input_reference(), before);
        assert_eq!(app.session.core.scoped.undo.revision(), revision);
        app.session
            .core
            .model
            .sections
            .iter_mut()
            .find(|s| s.id == section)
            .unwrap()
            .area *= 2.0;
        app.open_member_check_evidence(check.elem, check.positions[0].xi);
        let evidence = app.ui.scoped.result_evidence.as_ref().unwrap();
        assert!(app.evidence_state(evidence).contains("履歴・要再計算"));
        assert_ne!(
            evidence
                .input
                .as_ref()
                .unwrap()
                .model
                .section(section)
                .unwrap()
                .area,
            app.session.core.model.section(section).unwrap().area
        );
    }

    #[test]
    fn issue978_欠落入力と新しいrunを現行入力で補わない() {
        let mut app = calculated();
        let check = app
            .session
            .core
            .scoped
            .results
            .as_ref()
            .unwrap()
            .member_checks[0]
            .clone();
        let reference = app
            .recorded_target_result_reference(
                ResultInputKey::Design,
                ReferenceTarget::Member(check.elem),
                DisplayConditions::default(),
            )
            .unwrap();
        app.run_design_check();
        assert!(app.open_result_evidence(&reference).is_err());
        app.session
            .core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .input_records
            .retain(|(key, _)| *key != ResultInputKey::Design);
        app.open_member_check_evidence(check.elem, check.positions[0].xi);
        let evidence = app.ui.scoped.result_evidence.as_ref().unwrap();
        assert!(evidence.input.as_ref().unwrap_err().contains("取得不能"));
        assert!(evidence.reference.is_none());
        assert!(evidence.lines.iter().any(|line| line.contains("検定比")));
        assert!(!evidence
            .lines
            .iter()
            .any(|line| line.starts_with("計算時断面")));
    }

    #[test]
    fn issue978_根拠窓と静的変位の描画だけではモデルや結果を変更しない() {
        let mut app = calculated();
        let check = app
            .session
            .core
            .scoped
            .results
            .as_ref()
            .unwrap()
            .member_checks[0]
            .clone();
        app.open_member_check_evidence(check.elem, check.positions[0].xi);
        app.select_node(NodeId(2));
        let input = app.input_reference();
        let results =
            bincode::serialize(app.session.core.scoped.results.as_ref().unwrap()).unwrap();
        let revision = app.session.core.scoped.undo.revision();
        let ctx = egui::Context::default();
        ctx.memory_mut(|memory| memory.set_everything_is_visible(true));
        let output = ctx.run_ui(
            egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_size(
                    egui::Pos2::ZERO,
                    egui::vec2(1600.0, 2000.0),
                )),
                ..Default::default()
            },
            |root| {
                egui::CentralPanel::default().show_inside(root, |ui| {
                    app.static_evidence_ui(ui, StaticKey::Case(StaticCaseKey::User(LoadCaseId(0))))
                });
                app.result_evidence_window(root.ctx());
            },
        );
        let text = rendered_text(output);
        assert!(text.contains("計算時節点 #2 / 座標"), "{text}");
        assert!(text.contains("mm / 根拠"), "{text}");
        assert_eq!(app.input_reference(), input);
        assert_eq!(app.session.core.scoped.undo.revision(), revision);
        assert_eq!(
            bincode::serialize(app.session.core.scoped.results.as_ref().unwrap()).unwrap(),
            results
        );
    }

    fn rendered_text(output: egui::FullOutput) -> String {
        fn collect(shape: &egui::Shape, out: &mut String) {
            match shape {
                egui::Shape::Text(text) => {
                    out.push_str(text.galley.text());
                    out.push('\n');
                }
                egui::Shape::Vec(shapes) => {
                    for shape in shapes {
                        collect(shape, out);
                    }
                }
                _ => {}
            }
        }
        let mut text = String::new();
        for shape in output.shapes {
            collect(&shape.shape, &mut text);
        }
        text
    }

    #[test]
    fn issue978_旧入力の変位根拠は現在選択を流用せず計算時対象を明示選択する() {
        let mut app = calculated();
        app.select_node(NodeId(2));
        app.session.core.model.nodes[2].coord[0] += 1.0;
        let ctx = egui::Context::default();
        ctx.memory_mut(|memory| memory.set_everything_is_visible(true));
        let output = ctx.run_ui(
            egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_size(
                    egui::Pos2::ZERO,
                    egui::vec2(1600.0, 2000.0),
                )),
                ..Default::default()
            },
            |ui| {
                app.static_evidence_ui(ui, StaticKey::Case(StaticCaseKey::User(LoadCaseId(0))));
            },
        );
        let text = rendered_text(output);
        assert!(
            text.contains("現在選択は入力版が異なるため使いません"),
            "{text}"
        );
        assert!(text.contains("計算時節点を選択"), "{text}");
        assert!(!text.contains("計算時節点 #2 / 座標"), "{text}");
        assert!(!text.contains("mm / 根拠"), "{text}");
    }

    #[test]
    fn issue978_静的共通参照から値座標荷重状態を再構成し開いた後の失効と別runを表示する() {
        let mut app = calculated();
        let reference = app
            .recorded_target_result_reference(
                ResultInputKey::Static(StaticCaseKey::User(LoadCaseId(0))),
                ReferenceTarget::Node(NodeId(2)),
                DisplayConditions {
                    direction: Some("Z".into()),
                    component: Some("節点変位".into()),
                    unit: Some("mm".into()),
                    ..Default::default()
                },
            )
            .unwrap();
        app.open_result_evidence(&reference).unwrap();
        let evidence = app.ui.scoped.result_evidence.as_ref().unwrap();
        assert!(evidence
            .lines
            .iter()
            .any(|line| line.contains("全体座標 Z") && line.contains("mm")));
        assert!(evidence
            .lines
            .iter()
            .any(|line| line.starts_with("荷重状態: ケース #0")));
        assert!(app
            .evidence_state(evidence)
            .contains("現行の生成入力と一致"));
        let lines = evidence.lines.clone();
        app.session.core.model.nodes[2].coord[0] += 1.0;
        assert!(app
            .evidence_state(app.ui.scoped.result_evidence.as_ref().unwrap())
            .contains("履歴・要再計算"));
        assert_eq!(app.ui.scoped.result_evidence.as_ref().unwrap().lines, lines);
        app.run_linear_static(LoadCaseId(0));
        assert!(app
            .evidence_state(app.ui.scoped.result_evidence.as_ref().unwrap())
            .contains("参照した実行"));
    }

    #[test]
    fn issue978_未検定の応力生成元を支配ケースとして確定しない() {
        let mut app = calculated();
        let member = &mut app
            .session
            .core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .member_checks[0];
        let elem = member.elem;
        let position = member.positions[0].xi;
        member.positions[0].outcome = sepika_design_jp::CheckOutcome::Skipped {
            reason: "未対応の条件".into(),
        };
        app.open_member_check_evidence(elem, position);
        let lines = &app.ui.scoped.result_evidence.as_ref().unwrap().lines;
        assert!(lines
            .iter()
            .any(|line| line.contains("比較ケース集合: 1件")));
        assert!(lines
            .iter()
            .any(|line| line.contains("採用応力源:") && line.contains("未検定のため未確定")));
        assert!(!lines.iter().any(|line| line.starts_with("支配ケース:")));
    }

    fn role_material_model() -> sepika_core::model::Model {
        use sepika_core::model::MaterialCategory;
        use sepika_core::section_shape::{RcRectColumnRebar, RectColumnHoop, SectionShape};
        let mut model = crate::sample::portal_frame();
        model.sections[0] = SectionShape::RcColumnRect {
            b: 400.0,
            d: 600.0,
            rebar: RcRectColumnRebar {
                main_dia: sepika_core::section_shape::RebarSize::DiameterMm(25.0),
                x: vec![2],
                y: vec![2],
                cover: 40.0,
                hoop: RectColumnHoop {
                    dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                    pitch: 100.0,
                    legs_x: 2,
                    legs_y: 2,
                },
            },
        }
        .to_section(SectionId(0), "役割別RC柱".into());
        for (id, name, category, fc, fy) in [
            (
                1,
                "割当コンクリート",
                MaterialCategory::Concrete,
                Some(30.0),
                None,
            ),
            (2, "割当主筋", MaterialCategory::Rebar, None, Some(390.0)),
            (
                3,
                "割当せん断補強筋",
                MaterialCategory::Rebar,
                None,
                Some(295.0),
            ),
        ] {
            let mut material = model.materials[0].clone();
            material.id = MaterialId(id);
            material.name = name.into();
            material.category = category;
            material.fc = fc;
            material.fy = fy;
            model.materials.push(material);
        }
        let section = &mut model.sections[0];
        section.material = Some(MaterialId(1));
        section.rebar_material = Some(MaterialId(2));
        section.shear_rebar_material = Some(MaterialId(3));

        model
    }

    #[test]
    fn issue978_固定入力の役割別材料と未割当を根拠と読み取り専用入力で区別する() {
        let model = role_material_model();
        let mut lines = Vec::new();
        append_member_input(&mut lines, &model, ElemId(0));
        for expected in [
            "主材料: #1 割当コンクリート",
            "主筋: #2 割当主筋",
            "せん断補強筋: #3 割当せん断補強筋",
        ] {
            assert!(
                lines.iter().any(|line| line.contains(expected)),
                "{lines:?}"
            );
        }
        let mut app = App::default();
        app.load_model(model.clone());
        app.ui.scoped.reference_snapshot = Some((
            "固定RC材料".into(),
            RecordedCalculationInput {
                model: model.clone(),
                settings: references::RecordedSettings::Analysis {
                    kind: ResultInputKey::Static(StaticCaseKey::User(LoadCaseId(0))),
                    cfg: Default::default(),
                    period_s: None,
                },
            },
        ));
        for material in &mut app.session.core.model.materials {
            material.name = "現在の変更済み材料".into();
        }
        let before = app.input_reference();
        let ctx = egui::Context::default();
        ctx.memory_mut(|memory| memory.set_everything_is_visible(true));
        let mut text = String::new();
        for _ in 0..2 {
            text = rendered_text(ctx.run_ui(
                egui::RawInput {
                    screen_rect: Some(egui::Rect::from_min_size(
                        egui::Pos2::ZERO,
                        egui::vec2(2000.0, 1800.0),
                    )),
                    ..Default::default()
                },
                |ui| app.reference_snapshot_window(ui.ctx()),
            ));
        }
        let fixed_input = app.ui.scoped.reference_snapshot.as_ref().unwrap().1.clone();
        text.push_str(&rendered_text(ctx.run_ui(
            egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_size(
                    egui::Pos2::ZERO,
                    egui::vec2(2400.0, 12000.0),
                )),
                ..Default::default()
            },
            |ui| App::recorded_input_contents_ui(ui, &fixed_input),
        )));
        for expected in [
            "主材料: #1 割当コンクリート",
            "主筋: #2 割当主筋",
            "せん断補強筋: #3 割当せん断補強筋",
            "Fc=Some(30.0)",
            "Fy=Some(390.0)",
        ] {
            assert!(text.contains(expected), "{expected}: {text}");
        }
        assert!(!text.contains("現在の変更済み材料"), "{text}");
        assert_eq!(app.input_reference(), before);
        let mut missing = model;
        missing.sections[0].rebar_material = None;
        missing.sections[0].shear_rebar_material = None;

        let mut lines = Vec::new();
        append_member_input(&mut lines, &missing, ElemId(0));
        for role in ["主筋", "せん断補強筋"] {
            assert!(
                lines
                    .iter()
                    .any(|line| line.contains(&format!("{role}: 未割当・解決不能"))),
                "{lines:?}"
            );
        }
    }

    #[test]
    fn issue978_断面名変更後も履歴表の断面名は保存入力の名前を表示する() {
        let mut app = calculated();
        let original = app.session.core.model.sections[0].name.clone();
        app.session.core.model.sections[0].name = "現在だけ変更した断面名".into();
        assert!(app.require_design_input().is_err());
        let ctx = egui::Context::default();
        ctx.memory_mut(|memory| memory.set_everything_is_visible(true));
        let text = rendered_text(ctx.run_ui(
            egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_size(
                    egui::Pos2::ZERO,
                    egui::vec2(2400.0, 12000.0),
                )),
                ..Default::default()
            },
            |ui| crate::design_view::design_table(ui, &mut app),
        ));
        assert!(text.contains(&format!("計算時断面 {original}")), "{text}");
        assert!(!text.contains("現在だけ変更した断面名"), "{text}");
    }

    #[test]
    fn issue978_図単独の入力工程でも表を開き元の結果配置を復帰する() {
        let mut app = App::default();
        app.load_model(crate::sample::portal_frame());
        app.run_linear_static(sepika_core::ids::LoadCaseId(0));
        app.run_design_check();
        app.ui.view.active_tab = crate::app::Tab::Model;
        app.enter_workspace();
        app.ui.view.workspace.placement.contents = [workspace::Content::Drawing; 2];
        app.ui.view.bottom_dock_open = false;
        app.capture_workspace();
        app.ui.view.active_tab = crate::app::Tab::Design;
        app.enter_workspace();
        let original = bincode::serialize(&app.ui.view.workspace.placement).unwrap();
        app.select_member(ElemId(1));
        let check = app
            .session
            .core
            .scoped
            .results
            .as_ref()
            .unwrap()
            .member_checks[0]
            .clone();
        app.open_member_check_evidence(check.elem, check.positions[0].xi);
        let selection = app.ui.scoped.selection.members().to_vec();
        let return_to = app
            .enter_evidence_editor(crate::app::ModelTab::Sections)
            .unwrap();
        assert!(app.table_in_workspace(workspace::Content::Model));
        assert_eq!(app.ui.view.model_tab, crate::app::ModelTab::Sections);
        assert_eq!(app.ui.scoped.selection.members(), selection);
        app.return_from_evidence_editor(return_to);
        assert_eq!(app.ui.view.active_tab, crate::app::Tab::Design);
        assert_eq!(
            bincode::serialize(&app.ui.view.workspace.placement).unwrap(),
            original
        );
    }

    #[test]
    #[ignore = "Windows実機確認用のプロジェクトを明示生成する"]
    fn issue978_gui_fixtures() {
        let directory =
            std::path::Path::new(env!("CARGO_MANIFEST_DIR")).join("../../target/issue978-fixtures");
        std::fs::create_dir_all(&directory).unwrap();
        let mut app = calculated();
        app.save_project_to(directory.join("representative.ovika"));
        assert!(app.session.core.scoped.last_error.is_none());
        let path = directory.join("missing-input.ovika");
        let mut saved = SavedResults {
            bundle: app.session.core.scoped.results.clone().unwrap(),
            last_static: app.session.core.scoped.last_static,
            pushover_view_dir: Some(app.session.core.scoped.pushover_view_dir),
            view_vibration_case: None,
            view_lumped_vibration_case: None,
            last_run: app.session.core.scoped.staleness.last_run,
        };
        saved.bundle.input_records.clear();
        let bytes = rmp_serde::to_vec_named(&saved).unwrap();
        let cfg = rmp_serde::to_vec_named(&SavedAnalysisSettings {
            design_settings: None,
            references: Some(app.saved_references()),
            cfg: app.session.core.analysis_cfg,
            wave_name: None,
            wave_sha256: None,
            lumped_wave_name: None,
            lumped_wave_sha256: None,
        })
        .unwrap();
        sepika_io::ovika::save_ovika(
            &path,
            &app.session.core.model,
            sepika_io::ovika::OvikaExtras {
                results: Some(&bytes),
                analysis_settings: Some(&cfg),
                preparation: None,
                studies: None,
            },
        )
        .unwrap();
        println!("GUI fixtures: {}", directory.display());
    }
    #[test]
    fn malformed_check_components_stay_unrated_in_common_member_and_joint_evidence() {
        let scope =
            "通常の地震時応力による検定。S造ルート2の応力割増しと周辺部材・下階への伝達は未確認";
        for invalid in [None, Some(f64::NAN), Some(f64::INFINITY), Some(-0.5)] {
            let mut app = calculated();
            let member = app
                .session
                .core
                .scoped
                .results
                .as_ref()
                .unwrap()
                .member_checks[0]
                .elem;
            let position = app
                .session
                .core
                .scoped
                .results
                .as_ref()
                .unwrap()
                .member_checks[0]
                .positions[0]
                .xi;
            let components = invalid
                .map(|ratio| sepika_design_jp::CheckComponent {
                    kind: sepika_design_jp::CheckKind::AxialBending,
                    ratio,
                    detail: "欠落状態の回帰".into(),
                })
                .into_iter()
                .collect();
            let outcome = sepika_design_jp::CheckOutcome::Checked(sepika_design_jp::CheckResult {
                basis: "不正成分".into(),
                detail: "既存詳細".into(),
                components,
            });
            let bundle = app.session.core.scoped.results.as_mut().unwrap();
            bundle.member_checks[0].positions[0].outcome = outcome.clone();
            bundle.member_checks[0].positions[0].seismic_scope =
                Some(sepika_design_jp::steel_route_two::SeismicScope::Ordinary);
            bundle.joint_checks.push(JointCheck {
                node: NodeId(0),
                label: "不正成分".into(),
                kind: sepika_design_jp::joint_wiring::JointKind::RcInput,
                seismic_scope: Some(sepika_design_jp::steel_route_two::SeismicScope::Ordinary),
                outcome,
            });
            let before = bytes(&app.session.core.scoped.results);
            app.open_member_check_evidence(member, position);
            let lines = &app.ui.scoped.result_evidence.as_ref().unwrap().lines;
            assert!(lines.iter().any(|l| l.contains("未評価:")));
            assert!(!lines.iter().any(|l| l.contains(" / OK")));
            assert_eq!(
                lines.iter().filter(|line| line.as_str() == scope).count(),
                1
            );
            let reference = app
                .recorded_target_result_reference(
                    ResultInputKey::Design,
                    ReferenceTarget::Node(NodeId(0)),
                    DisplayConditions {
                        check: Some(references::DesignCheckKey::Joint(
                            NodeId(0),
                            sepika_design_jp::joint_wiring::JointKind::RcInput,
                        )),
                        component: Some("保存時の表示名".into()),
                        unit: Some("無次元".into()),
                        ..Default::default()
                    },
                )
                .unwrap();
            app.open_result_evidence(&reference).unwrap();
            let lines = &app.ui.scoped.result_evidence.as_ref().unwrap().lines;
            assert!(lines.iter().any(|line| line.contains("節点0/不正成分")));
            assert!(lines.iter().any(|l| l.contains("未評価:")));
            assert!(!lines.iter().any(|l| l.contains(" / OK")));
            assert_eq!(
                lines.iter().filter(|line| line.as_str() == scope).count(),
                1
            );
            assert_eq!(before, bytes(&app.session.core.scoped.results));
        }
    }
    #[test]
    fn malformed_components_remain_unrated_when_opening_normal_design_table() {
        for ratio in [None, Some(f64::NAN), Some(f64::INFINITY), Some(-0.5)] {
            let mut app = calculated();
            let outcome = sepika_design_jp::CheckOutcome::Checked(sepika_design_jp::CheckResult {
                basis: "検定成分回帰".into(),
                detail: String::new(),
                components: ratio
                    .map(|ratio| sepika_design_jp::CheckComponent {
                        kind: sepika_design_jp::CheckKind::AxialBending,
                        ratio,
                        detail: String::new(),
                    })
                    .into_iter()
                    .collect(),
            });
            for member in &mut app
                .session
                .core
                .scoped
                .results
                .as_mut()
                .unwrap()
                .member_checks
            {
                for position in &mut member.positions {
                    position.outcome = outcome.clone();
                }
            }
            let before = bytes(&app.session.core.scoped.results);
            let ctx = egui::Context::default();
            let mut rendered = String::new();
            for _ in 0..3 {
                let output = ctx.run_ui(
                    egui::RawInput {
                        screen_rect: Some(egui::Rect::from_min_size(
                            egui::Pos2::ZERO,
                            egui::vec2(2400.0, 1800.0),
                        )),
                        ..Default::default()
                    },
                    |ui| crate::design_view::design_table(ui, &mut app),
                );
                rendered.push_str(&rendered_text(output));
            }
            assert!(rendered.contains("未評価:"), "{rendered}");
            assert!(rendered.contains("検定済み 0 件"), "{rendered}");
            assert_eq!(before, bytes(&app.session.core.scoped.results));
        }
    }
    #[test]
    fn member_evidence_keeps_all_checks_and_marks_a_shared_position_incomplete() {
        use sepika_design_jp::{CheckComponent, CheckKind, CheckOutcome, CheckResult};

        let mut app = calculated();
        let bundle = app.session.core.scoped.results.as_mut().unwrap();
        let member = &mut bundle.member_checks[0];
        let elem = member.elem;
        let xi = 0.5;
        member.positions.retain(|p| p.xi != xi);
        for (basis, ratio) in [("RC梁の長期曲げ", 0.6), ("RC梁の短期曲げ", 0.4)] {
            member.positions.push(PositionCheck {
                seismic_scope: None,
                xi,
                outcome: CheckOutcome::Checked(CheckResult {
                    basis: basis.into(),
                    detail: String::new(),
                    components: vec![CheckComponent {
                        kind: CheckKind::Bending,
                        ratio,
                        detail: String::new(),
                    }],
                }),
            });
        }
        let before = bytes(&app.session.core.scoped.results);
        app.open_member_check_evidence(elem, xi);
        let lines = &app.ui.scoped.result_evidence.as_ref().unwrap().lines;
        assert!(lines.iter().any(|line| line.starts_with("支配ケース: ")));
        assert!(!lines
            .iter()
            .any(|line| line.contains("材軸位置全体: 未検定")));
        assert_eq!(bytes(&app.session.core.scoped.results), before);

        app.session
            .core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .member_checks[0]
            .positions
            .push(PositionCheck {
                seismic_scope: None,
                xi,
                outcome: CheckOutcome::Skipped {
                    reason: "長期たわみ未算定（部材集中荷重は対象外です）".into(),
                },
            });
        assert_eq!(
            app.member_check_positions(Some(elem))
                .iter()
                .filter(|(_, pos)| *pos == xi)
                .count(),
            1
        );
        let before = bytes(&app.session.core.scoped.results);
        app.open_member_check_evidence(elem, xi);
        let lines = app
            .ui
            .scoped
            .result_evidence
            .as_ref()
            .unwrap()
            .lines
            .join("\n");
        assert!(
            lines.contains("0.6000 / OK / 式名・根拠: RC梁の長期曲げ"),
            "{lines}"
        );
        assert!(
            lines.contains("0.4000 / OK / 式名・根拠: RC梁の短期曲げ"),
            "{lines}"
        );
        assert!(
            lines.contains("長期たわみ未算定（部材集中荷重は対象外です）"),
            "{lines}"
        );
        assert!(lines.contains("中央 (ξ=0.500)"), "{lines}");
        assert!(lines.contains("材軸位置全体: 未検定の項目あり"), "{lines}");
        assert!(lines.contains("支配ケース: 未検定のため未確定"), "{lines}");
        assert_eq!(bytes(&app.session.core.scoped.results), before);
    }

    #[test]
    fn same_position_partial_ng_remains_visible_in_normal_table_and_common_roots() {
        use sepika_design_jp::{CheckComponent, CheckKind, CheckOutcome, CheckResult};
        for invalid in [f64::NAN, f64::INFINITY, -0.5] {
            for valid in [Some(1.2), Some(0.6), None] {
                let mut app = calculated();
                let mut components = vec![CheckComponent {
                    kind: CheckKind::Shear,
                    ratio: invalid,
                    detail: String::new(),
                }];
                if let Some(ratio) = valid {
                    components.push(CheckComponent {
                        kind: CheckKind::Bending,
                        ratio,
                        detail: String::new(),
                    });
                }
                let outcome = CheckOutcome::Checked(CheckResult {
                    basis: String::new(),
                    detail: String::new(),
                    components,
                });
                let bundle = app.session.core.scoped.results.as_mut().unwrap();
                for member in &mut bundle.member_checks {
                    for p in &mut member.positions {
                        p.outcome = outcome.clone();
                    }
                }
                bundle.joint_checks = vec![JointCheck {
                    node: NodeId(0),
                    label: "partial".into(),
                    kind: sepika_design_jp::joint_wiring::JointKind::RcInput,
                    seismic_scope: None,
                    outcome,
                }];
                let member = bundle.member_checks[0].elem;
                let position = bundle.member_checks[0].positions[0].xi;
                let before = bytes(&app.session.core.scoped.results);
                app.open_member_check_evidence(member, position);
                let lines = app
                    .ui
                    .scoped
                    .result_evidence
                    .as_ref()
                    .unwrap()
                    .lines
                    .join(" ");
                assert!(lines.contains("未評価:"));
                assert_eq!(
                    lines.contains("確認済みNG: 検定比 1.2000"),
                    valid == Some(1.2),
                    "{lines}"
                );
                let reference = app
                    .recorded_target_result_reference(
                        ResultInputKey::Design,
                        ReferenceTarget::Node(NodeId(0)),
                        DisplayConditions {
                            check: Some(references::DesignCheckKey::Joint(
                                NodeId(0),
                                sepika_design_jp::joint_wiring::JointKind::RcInput,
                            )),
                            component: Some("保存時の表示名".into()),
                            unit: Some("無次元".into()),
                            ..Default::default()
                        },
                    )
                    .unwrap();
                app.open_result_evidence(&reference).unwrap();
                let lines = app
                    .ui
                    .scoped
                    .result_evidence
                    .as_ref()
                    .unwrap()
                    .lines
                    .join(" ");
                assert!(lines.contains("未評価:"));
                assert_eq!(
                    lines.contains("確認済みNG: 検定比 1.2000"),
                    valid == Some(1.2),
                    "{lines}"
                );
                let ctx = egui::Context::default();
                let mut rendered = String::new();
                for _ in 0..3 {
                    rendered.push_str(&rendered_text(ctx.run_ui(
                        egui::RawInput {
                            screen_rect: Some(egui::Rect::from_min_size(
                                egui::Pos2::ZERO,
                                egui::vec2(2400.0, 1800.0),
                            )),
                            ..Default::default()
                        },
                        |ui| crate::design_view::design_table(ui, &mut app),
                    )));
                }
                assert!(rendered.contains("検定済み 0 件"), "{rendered}");
                assert!(rendered.contains("未評価:"), "{rendered}");
                assert_eq!(rendered.contains("1.200"), valid == Some(1.2), "{rendered}");
                assert_eq!(before, bytes(&app.session.core.scoped.results));
            }
        }
    }
}
