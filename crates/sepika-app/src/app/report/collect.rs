use super::*;
use sepika_design_jp::{CheckOutcome, SectionComparison};

impl App {
    /// 指定した章の記録を出力時と同じ条件で照合する。作図・組版・再計算は行わない。
    pub fn report_summary(&self, options: ReportOptions) -> Result<Vec<String>, String> {
        let report = Report::collect_with(self, options)?;
        report.validate()?;
        Ok(report.summary())
    }
}

impl<'a> Report<'a> {
    pub(super) fn summary(&self) -> Vec<String> {
        let mut rows = vec![format!(
            "入力版 {}　準備計算 {}",
            self.input.generation,
            if self.preparation.is_some() {
                "記録あり"
            } else {
                "有効な記録なし"
            }
        )];
        if self.options.analysis {
            let combos = self
                .analysis
                .iter()
                .filter(|r| matches!(r.key, ResultInputKey::Combo(_)))
                .count();
            let count: usize = self.analysis.iter().map(|a| a.cuts.len()).sum();
            let reactions = self
                .analysis
                .iter()
                .filter(|r| r.reactions.is_some())
                .count();
            rows.push(format!("応力解析　ケース {}　組合せ {combos}　支点反力の記録 {reactions} 件　取付点の左右 {count} 組", self.analysis.len()-combos));
        }
        if self.options.checks {
            let c = &self.checks;
            let pending = c
                .positions
                .iter()
                .filter(|p| p.ok.is_none() || p.envelope_incomplete)
                .count();
            rows.push(format!(
                "断面検定　延べ {} 位置（未検定を含む {pending}）　床板 {}　小梁・間柱 {}",
                c.positions.len(),
                c.slabs.len(),
                c.secondary_members.len()
            ));
            rows.extend(c.loads.iter().filter_map(|l| {
                l.reason
                    .as_ref()
                    .map(|reason| format!("{}　{reason}", l.name))
            }));
        }
        for (show, name, count) in [
            (
                self.options.drift,
                "層間変形角",
                self.drift.iter().filter(|d| d.angle.is_some()).count(),
            ),
            (
                self.options.metrics,
                "剛性率・偏心率等",
                self.metrics.rows.len(),
            ),
            (self.options.holding, "保有水平耐力", self.holding.len()),
        ] {
            if show {
                rows.push(format!("{name}　{count} 件"));
            }
        }
        rows.extend(self.gaps.iter().cloned());
        for a in &self.analysis {
            rows.extend(a.gaps.iter().map(|gap| format!("{}　{gap}", a.label)));
        }
        rows
    }

    pub(super) fn drawing_axes(&self, recorded: bool) -> &'a [sepika_core::model::AxisGroup] {
        if recorded {
            &self.model.axes
        } else {
            &[]
        }
    }

    #[cfg(test)]
    pub(super) fn collect(app: &'a App) -> Result<Self, String> {
        Self::collect_with(app, ReportOptions::default())
    }

    pub(super) fn collect_with(app: &'a App, options: ReportOptions) -> Result<Self, String> {
        let mut report = Self {
            options,
            info: app.calculation_report_info(),
            methods: serde_json::from_str(METHODS_JSON).map_err(|e| e.to_string())?,
            metrics: Metrics {
                method_id: "story-metrics",
                sources: Vec::new(),
                rows: Vec::new(),
            },
            holding: Vec::new(),
            id: uuid::Uuid::new_v4().to_string(),
            generated_unix_ms: SystemTime::now()
                .duration_since(SystemTime::UNIX_EPOCH)
                .map_err(|e| e.to_string())?
                .as_millis() as u64,
            input: app.input_reference(),
            model: &app.core.model,
            preparation: app.core.scoped.preparation.as_ref().filter(|p| {
                !app.core.scoped.staleness.preparation_stale
                    && app.core.model.mass_method == app.core.analysis_cfg.mass_method
                    && p.is_current_contract()
            }),
            diagnostics: app.recorded_diagnostics(),
            saved_diagnostics: &app.core.scoped.saved_diagnostics,
            inputs: BTreeMap::new(),
            sources: Vec::new(),
            analysis: Vec::new(),
            checks: Checks::default(),
            drift: Vec::new(),
            gaps: Vec::new(),
        };
        let bundle = app.core.scoped.results.as_ref();
        for dir in [SeismicDir::X, SeismicDir::Y] {
            if options.drift {
                report.drift_rows(app, bundle, dir);
            }
        }
        if options.metrics || options.holding {
            report.secondary_rows(app, bundle);
        }
        if options.analysis {
            if let Some(b) = bundle {
                report.analysis_rows(app, b);
            }
            if report.analysis.is_empty() {
                report
                    .gaps
                    .push("応力解析　出力可能な静的解析結果なし".into());
            }
        }
        if options.checks {
            if let Err(reason) = report.design_rows(app, bundle) {
                report.checks = Checks::default();
                report.gaps.push(format!("断面検定　{reason}"));
            }
        }
        if options.analysis {
            report.attach_cuts(app)?;
        }
        Ok(report)
    }

    pub(super) fn source(
        &mut self,
        app: &App,
        b: &ResultsBundle,
        key: ResultInputKey,
    ) -> Result<String, String> {
        if let Some(source) = self.sources.iter().find(|s| s.kind == key) {
            return Ok(source.id.clone());
        }
        let id = b.run_id(&key)?.to_owned();
        if b.reference_runs
            .iter()
            .filter(|(_, run)| *run == id)
            .count()
            != 1
        {
            return Err("異なる工程で実行IDが重複しています".into());
        }
        let mut refs = b.reference_sources.iter().filter(|(k, _)| *k == key);
        let input = refs.next().ok_or("計算時の入力版がありません")?.1.clone();
        if input.project != self.input.project || refs.next().is_some() {
            return Err("入力版が別プロジェクトまたは重複しています".into());
        }
        let bytes = b.unique_input(&key)?;
        let calculation_input = b.reference_digest(&key, bytes)?;
        let snapshot_id = references::digest(bytes);
        let mut upstream = Vec::new();
        let mut terms = Vec::new();
        let mut name = None;
        let contract = match key {
            ResultInputKey::Design => {
                let record = b
                    .calculation_records
                    .design
                    .as_ref()
                    .ok_or("検定時の記録がありません")?;
                for (source, _, _) in &record.upstream {
                    upstream.push(self.source(app, b, source.clone())?);
                }
                let (model, settings) = result_validity::design_snapshot(b)?;
                let settings = CalculationSettings::Design(Box::new(settings));
                self.inputs
                    .insert(snapshot_id.clone(), CalculationInput { model, settings });
                b.design_contract_version
            }
            ResultInputKey::Static(_) | ResultInputKey::Combo(_) => {
                app.require_input_record(key.clone())?;
                if let ResultInputKey::Static(case) = key {
                    app.unique_case(case)?;
                    if self.diagnostics.iter().any(|s| {
                        s.scope == Some(Scope::Static(case))
                            && matches!(s.status, Status::Previous | Status::Stale | Status::Failed)
                    }) {
                        return Err("静的解析は前回結果または現在入力に無効です".into());
                    }
                }
                if let ResultInputKey::Combo(combo) = key {
                    let (label, saved) = b.recorded_combination(combo)?;
                    name = Some(label.to_owned());
                    for &(case, factor) in &saved.terms {
                        if !factor.is_finite() {
                            return Err("荷重係数が非有限です".into());
                        }
                        let source_id = self.source(app, b, ResultInputKey::Static(case))?;
                        upstream.push(source_id.clone());
                        terms.push(Term {
                            case,
                            factor,
                            source_id,
                        });
                    }
                }
                if !self.inputs.contains_key(&snapshot_id) {
                    let recorded = result_validity::decode_recorded_input(&key, bytes, None)?;
                    let RecordedSettings::Analysis { cfg, period_s, .. } = recorded.settings else {
                        return Err("解析設定がありません".into());
                    };
                    self.inputs.insert(
                        snapshot_id.clone(),
                        CalculationInput {
                            model: recorded.model,
                            settings: CalculationSettings::Analysis {
                                analysis: cfg,
                                period_s,
                            },
                        },
                    );
                }
                if let ResultInputKey::Static(case) = key {
                    let model = &self.inputs[&snapshot_id].model;
                    name = case
                        .recorded_id(model)
                        .and_then(|id| model.load_cases.iter().find(|c| c.id == id))
                        .map(|c| c.name.clone());
                }
                b.analysis_contract_version
            }
            _ => return Err("対象外の工程です".into()),
        }
        .ok_or("計算契約版がありません")?;
        self.sources.push(Source {
            id: id.clone(),
            kind: key,
            input,
            calculation_input,
            snapshot_id,
            contract,
            upstream,
            terms,
            name,
        });
        Ok(id)
    }

    fn secondary_rows(&mut self, app: &App, bundle: Option<&'a ResultsBundle>) {
        use sepika_core::result_contract::DESIGN_CONTRACT_VERSION;
        use sepika_solver::nonlinear::pushover::PushoverSign;
        let runs = (|| {
            let b = bundle.ok_or("地震静的解析結果がありません")?;
            let runs = b.seismic_runs()?;
            for dir in [SeismicDir::X, SeismicDir::Y] {
                if b.seismic(dir).is_some() {
                    self.source(app, b, ResultInputKey::Static(StaticCaseKey::Seismic(dir)))?;
                }
            }
            Ok::<_, String>(runs)
        })();
        if self.options.metrics {
            if let Some(record) = bundle
                .and_then(|b| b.calculation_records.metrics.as_ref())
                .filter(|r| {
                    r.contract == DESIGN_CONTRACT_VERSION && runs.as_ref() == Ok(&r.sources)
                })
            {
                self.metrics.sources.clone_from(&record.sources);
                self.metrics.rows.extend(&record.rows);
            }
            for dir in [SeismicDir::X, SeismicDir::Y] {
                if !self.metrics.rows.iter().any(|r| r.direction == dir) {
                    self.gaps.push(format!(
                        "剛性率・偏心率 {dir:?}　{}",
                        runs.as_deref()
                            .err()
                            .map_or("現在の実行に対応する記録がありません", String::as_str)
                    ));
                }
            }
        }
        if !self.options.holding {
            return;
        }
        for direction in [SeismicDir::X, SeismicDir::Y] {
            for sign in [PushoverSign::Positive, PushoverSign::Negative] {
                let record = bundle.and_then(|b| {
                    b.calculation_records
                        .holding
                        .iter()
                        .find(|r| r.direction == direction && r.sign == sign)
                });
                let missing = match record {
                    None => Some("判定の実行記録がありません".to_owned()),
                    Some(r)
                        if r.contract != DESIGN_CONTRACT_VERSION
                            || r.input.project != self.input.project
                            || r.settings_id != app.holding_settings_id(direction, sign)
                            || runs.as_ref() != Ok(&r.sources)
                            || self.diagnostics.iter().any(|s| {
                                s.scope == Some(Scope::Pushover(direction, sign))
                                    && matches!(s.status, Status::Previous | Status::Failed)
                            }) =>
                    {
                        Some("現在の入力・契約版・解析実行と一致しません".to_owned())
                    }
                    _ => None,
                };
                if let Some(reason) = missing.as_ref().or_else(|| {
                    record
                        .filter(|r| {
                            !r.details
                                .evaluation
                                .as_ref()
                                .is_some_and(|e| e.verdict().is_some())
                        })
                        .and_then(|r| r.reason.as_ref())
                }) {
                    self.gaps.push(format!(
                        "保有水平耐力 {direction:?}{}　{reason}",
                        sign.label()
                    ));
                }
                self.holding.push(Holding {
                    method_id: "holding",
                    direction,
                    sign,
                    record: record.filter(|_| missing.is_none()),
                    missing,
                });
            }
        }
    }

    fn drift_rows(&mut self, app: &App, bundle: Option<&ResultsBundle>, dir: SeismicDir) {
        use sepika_design_jp::secondary::story_metrics::drift_target_text;
        let source = (|| {
            let b = bundle
                .filter(|b| b.seismic(dir).is_some())
                .ok_or(format!("{dir:?}方向の地震静的解析結果がありません"))?;
            let run = self.source(app, b, ResultInputKey::Static(StaticCaseKey::Seismic(dir)))?;
            let records = &b
                .calculation_records
                .drift
                .iter()
                .find(|(d, id, _)| *d == dir && *id == run)
                .ok_or("この実行の層間変形角は未記録です")?
                .2;
            Ok::<_, String>((run, records))
        })();
        if self.model.stories.len() < 2 {
            self.gaps
                .push(format!("層間変形角 {dir:?}　上下階を特定できません"));
        }
        for floors in self.model.stories.windows(2) {
            let (bottom, top) = (floors[0].id, floors[1].id);
            let mut row = Drift {
                evidence_id: format!("drift-{dir:?}-{}-{}", bottom.0, top.0),
                method_id: "story-drift",
                source_id: None,
                direction: dir,
                bottom,
                top,
                story: floors[0].name.clone(),
                above_ground: None,
                height_mm: None,
                target: None,
                target_label: None,
                position_mm: None,
                displacement_mm: None,
                angle: None,
                limit: None,
                within_one_over_120: None,
                ok: None,
                reason: None,
                separate_checks: Vec::new(),
            };
            match &source {
                Err(reason) => row.reason = Some(reason.clone()),
                Ok((run, records)) => {
                    row.source_id = Some(run.clone());
                    if let Some(r) = records.iter().find(|r| r.bottom == bottom && r.top == top) {
                        row.above_ground = Some(r.above_ground);
                        row.height_mm = r.height_mm.is_finite().then_some(r.height_mm);
                        row.limit = Some(r.limit);
                        row.separate_checks.clone_from(&r.drift_separate_checks);
                        match &r.drift {
                            Ok(Some(v)) => {
                                row.target = Some(v.member.target);
                                row.target_label = Some(drift_target_text(&v.member.target));
                                row.position_mm = Some(v.member.pos);
                                row.displacement_mm = Some(v.member.drift);
                                row.angle = Some(v.angle);
                                row.ok = r.drift_ok;
                                row.within_one_over_120 = r.within_one_over_120;
                                if row.ok.is_none() {
                                    row.reason = Some("別途照査が必要です".into())
                                }
                            }
                            Ok(None) => row.reason = Some("対象の柱・壁端がありません".into()),
                            Err(reason) => row.reason = Some(reason.clone()),
                        }
                    } else {
                        row.reason = Some("この層の算定記録がありません".into())
                    }
                }
            }
            self.drift.push(row);
        }
    }

    fn design_rows(&mut self, app: &App, bundle: Option<&'a ResultsBundle>) -> Result<(), String> {
        let b = bundle
            .filter(|b| b.has_design_results())
            .ok_or("検定結果がありません")?;
        if self
            .diagnostics
            .iter()
            .any(|s| s.scope == Some(Scope::Design) && s.status == Status::Previous)
        {
            return Err("今回失敗のため前回結果を除外しました".into());
        }
        let record = app.recorded_design(b)?;
        let run = self.source(app, b, ResultInputKey::Design)?;
        let model = &self.inputs[&self
            .sources
            .iter()
            .find(|s| s.id == run)
            .unwrap()
            .snapshot_id]
            .model;
        self.checks.source_id = Some(run);
        self.checks.bars = &record.bars;
        self.checks.axes = self.drawing_axes(!record.axes.is_empty());
        self.checks.slabs = &b.slab_checks;
        self.checks.secondary_members = &b.beam_checks;
        let mut additional = record.additional.iter();
        for (load, frame) in b.checked_frames() {
            use references::DesignCheckKey;
            let joints = frame.joint_checks.iter().map(|j| {
                (
                    DesignCheckKey::Joint(j.node, j.kind.clone()),
                    "joint",
                    &j.outcome,
                    j.seismic_scope.as_ref(),
                )
            });
            let walls = frame.wall_checks.iter().map(|w| {
                (
                    DesignCheckKey::wall(w),
                    "wall",
                    &w.outcome,
                    w.seismic_scope.as_ref(),
                )
            });
            for (target, method_id, outcome, seismic_scope) in joints.chain(walls) {
                let record = additional
                    .next()
                    .filter(|r| r.load == load && r.target == target)
                    .ok_or("接合部・耐力壁の判定記録が不足または不一致です")?;
                self.checks.additional.push(Additional {
                    seismic_scope,
                    method_id,
                    record,
                    outcome,
                });
            }
        }
        if additional.next().is_some() {
            return Err("対応する接合部・耐力壁がない判定記録があります".into());
        }
        let profiles = model.resolve_girder_profiles()?;
        let mut positions = record.positions.iter();
        for row in &b.design_rows {
            let key = ResultInputKey::from(row.source);
            let source = self.sources.iter().find(|s| s.kind == key);
            let name = match key {
                ResultInputKey::Combo(id) => model
                    .combinations
                    .iter()
                    .find(|c| c.id == id)
                    .map(|c| c.name.clone()),
                _ => source.and_then(|s| s.name.clone()),
            }
            .unwrap_or_else(|| format!("{:?}", row.source));
            let (status, reason) = match &row.status {
                CheckStatus::DisplayOnly => ("excluded", Some("表示専用".into())),
                CheckStatus::Failed(reason) => ("failed", Some(reason.clone())),
                CheckStatus::Checked(_) => ("checked", None),
            };
            self.checks.loads.push(Load {
                column_beam_ratios: row
                    .checks()
                    .map(|f| f.column_beam_ratios.as_slice())
                    .unwrap_or_default(),
                route_two_stories: row
                    .checks()
                    .map(|f| f.route_two_stories.as_slice())
                    .unwrap_or_default(),
                key: key.clone(),
                name,
                state: row.state,
                status,
                reason,
                source_id: row.checks().and_then(|_| source.map(|s| s.id.clone())),
            });
            let Some(frame) = row.checks() else { continue };
            for (member, xi, check) in &frame.rc_section_references {
                self.checks.reference_only.push(Reference {
                    load: key.clone(),
                    member: *member,
                    xi: *xi,
                    check,
                });
            }
            for m in &frame.member_checks {
                let section = model
                    .element(m.elem)
                    .and_then(|e| model.element_section(e))
                    .map(|s| s.id);
                if m.positions.is_empty() {
                    self.gaps
                        .push(format!("部材 #{} の検定位置がありません", m.elem.0))
                }
                for p in &m.positions {
                    let assessment = positions
                        .next()
                        .filter(|a| a.load == key && a.member == m.elem && a.xi == p.xi)
                        .ok_or("位置別の判定記録が一致しません")?;
                    let evidence_id = format!("member-{}", assessment.id);
                    let mut components = Vec::new();
                    let (basis, detail) = match &p.outcome {
                        CheckOutcome::Skipped { .. } => ("", ""),
                        CheckOutcome::Checked(c) => {
                            if c.components.len() != assessment.components.len() {
                                return Err("検定成分の記録が一致しません".into());
                            }
                            for (i, item) in c.components.iter().enumerate() {
                                let section_check = item.section.as_deref();
                                let method_id = match section_check.map(|s| &s.comparison) {
                                    Some(SectionComparison::RcBeamBending { .. }) => "rc-bending",
                                    Some(SectionComparison::RcShear { .. }) => "rc-shear",
                                    Some(SectionComparison::RcBond { .. }) => "rc-bond",
                                    Some(
                                        SectionComparison::RcAxial { .. }
                                        | SectionComparison::RcBiaxial { .. }
                                        | SectionComparison::RcMomentBounds { .. },
                                    ) => "rc-column",
                                    Some(
                                        SectionComparison::SteelInteraction { .. }
                                        | SectionComparison::SteelSlenderness { .. }
                                        | SectionComparison::SteelStress { .. }
                                        | SectionComparison::SteelCombinedShear { .. },
                                    ) => "steel",
                                    None => "component",
                                };
                                let ok = assessment.components[i];
                                components.push(Component {
                                    evidence_id: format!("{evidence_id}-c{i}"),
                                    method_id,
                                    kind: item.kind,
                                    ratio: ok.map(|_| item.ratio),
                                    ok,
                                    reason: ok.is_none().then_some("有効な検定比がありません"),
                                    governing: assessment.governing_component == Some(i),
                                    detail: &item.detail,
                                    section_check,
                                });
                            }
                            (c.basis.as_str(), c.detail.as_str())
                        }
                    };
                    let checked_shape = record
                        .details
                        .as_ref()
                        .and_then(|d| d.shapes.get(&m.elem))
                        .and_then(|v| v.iter().find(|(xi, _)| *xi == p.xi))
                        .and_then(|(_, shape)| shape.as_ref());
                    let run_position_mm = model.girder_run(m.elem).and_then(|_| {
                        let e = model.element(m.elem)?;
                        let span = model.girder_profile_span(m.elem, &profiles);
                        Some(span.start_mm + model.member_length(e) * p.xi)
                    });
                    self.checks.positions.push(Position {
                        checked_shape,
                        run_position_mm,
                        seismic_scope: p.seismic_scope.as_ref(),
                        evidence_id,
                        load: key.clone(),
                        member: m.elem,
                        section,
                        xi: p.xi,
                        ratio: assessment.ratio,
                        ok: assessment.ok,
                        reason: assessment.reason.as_deref(),
                        envelope_incomplete: assessment.incomplete,
                        duration_peak: assessment.duration_peak,
                        basis,
                        detail,
                        components,
                    });
                }
            }
        }
        if positions.next().is_some() {
            return Err("対応する検定位置のない判定記録があります".into());
        }
        if self.checks.positions.is_empty() {
            self.gaps.push("部材の位置別検定記録はありません".into())
        }
        Ok(())
    }
}
