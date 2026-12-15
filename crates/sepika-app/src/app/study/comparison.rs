use super::*;

pub(super) fn require_static_result(app: &App, key: &ResultInputKey) -> Result<(), String> {
    app.require_result_input(key.clone())?;
    if app
        .core
        .scoped
        .results
        .as_ref()
        .is_some_and(|bundle| match key {
            ResultInputKey::Static(key) => bundle.statics.iter().any(|(k, _)| k == key),
            ResultInputKey::Combo(name) => bundle.combos.iter().any(|(n, _)| n == name),
            _ => false,
        })
    {
        Ok(())
    } else {
        Err("静的結果の欠落・未計算です。再計算してください".into())
    }
}

#[derive(Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub(in crate::app::study) struct ExpectedPosition {
    xi: u64,
    components: Option<Vec<sepika_design_jp::CheckKind>>,
}
#[derive(Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub(in crate::app::study) struct ExpectedMember {
    elem: ElemId,
    positions: Vec<ExpectedPosition>,
}
#[derive(Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub(in crate::app::study) struct ExpectedJoint {
    node: NodeId,
    label: String,
    components: Option<Vec<sepika_design_jp::CheckKind>>,
}
#[derive(Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub(in crate::app::study) struct ExpectedWall {
    label: String,
    node: Option<NodeId>,
    seismic_target: bool,
    components: Option<Vec<sepika_design_jp::CheckKind>>,
}
#[derive(Clone, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ExpectedChecks {
    source: Option<ResultInputKey>,
    run: Option<String>,
    members: Vec<ExpectedMember>,
    joints: Vec<ExpectedJoint>,
    walls: Vec<ExpectedWall>,
}
impl ExpectedChecks {
    pub fn capture(bundle: &ResultsBundle) -> Self {
        fn components(
            outcome: &sepika_design_jp::CheckOutcome,
        ) -> Option<Vec<sepika_design_jp::CheckKind>> {
            match outcome {
                sepika_design_jp::CheckOutcome::Checked(check) => {
                    let mut kinds: Vec<_> = check.components.iter().map(|c| c.kind).collect();
                    kinds.sort_by_key(|k| k.label());
                    Some(kinds)
                }
                sepika_design_jp::CheckOutcome::Skipped { .. } => None,
            }
        }
        let mut members: Vec<_> = bundle
            .member_checks
            .iter()
            .map(|member| {
                let mut positions: Vec<_> = member
                    .positions
                    .iter()
                    .map(|p| ExpectedPosition {
                        xi: p.xi.to_bits(),
                        components: components(&p.outcome),
                    })
                    .collect();
                positions.sort_by_key(|p| p.xi);
                ExpectedMember {
                    elem: member.elem,
                    positions,
                }
            })
            .collect();
        members.sort_by_key(|m| m.elem.0);
        let mut joints: Vec<_> = bundle
            .joint_checks
            .iter()
            .map(|j| ExpectedJoint {
                node: j.node,
                label: j.label.clone(),
                components: components(&j.outcome),
            })
            .collect();
        joints.sort_by(|a, b| (a.node.0, &a.label).cmp(&(b.node.0, &b.label)));
        let mut walls: Vec<_> = bundle
            .wall_checks
            .iter()
            .map(|w| ExpectedWall {
                label: w.label(),
                node: w.node,
                seismic_target: w.seismic_target,
                components: components(&w.outcome),
            })
            .collect();
        walls.sort_by(|a, b| {
            (&a.label, a.node.map(|id| id.0)).cmp(&(&b.label, b.node.map(|id| id.0)))
        });
        Self {
            source: bundle.design_source.clone(),
            run: bundle
                .reference_runs
                .iter()
                .find(|(key, _)| *key == ResultInputKey::Design)
                .map(|(_, run)| run.clone()),
            members,
            joints,
            walls,
        }
    }
}

pub(in crate::app::study) fn validate_expected_checks(
    evidence: &ReferencedResult,
) -> Result<(), String> {
    validate_expected_bundle(evidence.expected_checks.as_ref(), &evidence.bundle)
}

pub(in crate::app::study) fn validate_expected_bundle(
    expected: Option<&ExpectedChecks>,
    bundle: &ResultsBundle,
) -> Result<(), String> {
    let expected =
        expected.ok_or("計算時に保持した検定対象・位置・項目の範囲情報が欠落しています")?;
    let actual = ExpectedChecks::capture(bundle);
    if expected.source.is_none()
        || expected.run.is_none()
        || expected.source != actual.source
        || expected.run != actual.run
    {
        return Err("検定の実行・ケースと保持した算定範囲が一致しません".into());
    }
    if expected.members != actual.members || actual.members.iter().any(|m| m.positions.is_empty()) {
        return Err(
            "部材の検定対象・位置・項目が欠落・空、または保持した算定範囲と一致しません".into(),
        );
    }
    if expected.joints != actual.joints {
        return Err("接合部の検定対象・項目が保持した算定範囲と一致しません".into());
    }
    if expected.walls != actual.walls {
        return Err("壁の検定対象・項目が保持した算定範囲と一致しません".into());
    }
    Ok(())
}

pub(in crate::app::study) fn capture_checks(worker: &App) -> Vec<ReferencedResult> {
    let Some(bundle) = &worker.core.scoped.results else {
        return Vec::new();
    };
    let mut view = App {
        core: StudyInput::capture(&worker.core).core(),
        ..Default::default()
    };
    view.core.scoped.results = Some(bundle.clone());
    view.core.scoped.last_static = worker.core.scoped.last_static;
    view.validate_restored_results();
    let keys: Vec<_> = bundle
        .statics
        .iter()
        .map(|(key, _)| StaticKey::Case(*key))
        .chain((0..bundle.combos.len()).map(StaticKey::Combo))
        .collect();
    let mut saved = Vec::new();
    for key in keys {
        view.core.scoped.last_static = Some(key);
        if view.require_selected_static_input().is_err() {
            continue;
        }
        view.select_displayed_result(key);
        if view.require_design_input().is_ok() {
            saved.push(ReferencedResult {
                expected_checks: Some(ExpectedChecks::capture(
                    view.core.scoped.results.as_ref().unwrap(),
                )),
                input: StudyInput::capture(&view.core),
                bundle: view.core.scoped.results.as_ref().unwrap().clone(),
                last_static: Some(key),
            });
        }
    }
    saved
}

pub mod projection {
    use super::*;
    use references::{DisplayConditions, ReferenceTarget, ResultReference};

    pub(in crate::app::study) fn fixed_members(study: &Study) -> Vec<ElemId> {
        let mut members: Vec<_> = study
            .fixed
            .iter()
            .filter_map(|r| {
                if let ReferenceTarget::Member(id) = r.target {
                    Some(id)
                } else {
                    None
                }
            })
            .collect();
        members.sort_by_key(|id| id.0);
        members.dedup();
        members
    }

    pub(in crate::app::study) fn same_conditions(
        baseline: &StudyInput,
        input: &StudyInput,
        fixed: &[ElemId],
    ) -> bool {
        if baseline.references.project != input.references.project
            || !baseline.settings.same_input_conditions(&input.settings)
        {
            return false;
        }
        let mut candidate = input.model.clone();
        for id in fixed {
            let Some(before) = baseline.model.element(*id) else {
                return false;
            };
            let Some(after) = candidate.elements.iter_mut().find(|e| e.id == *id) else {
                return false;
            };
            after.section = before.section;
        }
        bincode::serialize(&baseline.model).unwrap() == bincode::serialize(&candidate).unwrap()
    }

    pub(in crate::app::study) fn condition_differences(
        baseline: &StudyInput,
        input: &StudyInput,
        fixed: &[ElemId],
    ) -> Vec<String> {
        let mut differences = Vec::new();
        let a = &baseline.model;
        let b = &input.model;
        let supports = |model: &sepika_core::model::Model| {
            bincode::serialize(&(
                model
                    .nodes
                    .iter()
                    .map(|n| (n.id, n.restraint, n.support_spring))
                    .collect::<Vec<_>>(),
                &model.constraints,
            ))
            .unwrap()
        };
        if supports(a) != supports(b) {
            differences.push("支点・拘束条件が不一致".into());
        }
        let manual_loads = |model: &sepika_core::model::Model| {
            bincode::serialize(
                &model
                    .load_cases
                    .iter()
                    .map(|c| {
                        (
                            c.id,
                            c.nodal
                                .iter()
                                .filter(|l| !l.source.is_auto())
                                .collect::<Vec<_>>(),
                            c.member
                                .iter()
                                .filter(|l| !l.source.is_auto())
                                .collect::<Vec<_>>(),
                        )
                    })
                    .collect::<Vec<_>>(),
            )
            .unwrap()
        };
        if manual_loads(a) != manual_loads(b) {
            differences.push("ユーザー入力荷重が不一致".into());
        }
        let definitions = |model: &sepika_core::model::Model| {
            bincode::serialize(&(
                model
                    .load_cases
                    .iter()
                    .map(|c| (c.id, &c.name, c.explicit_input_kind(), c.origin))
                    .collect::<Vec<_>>(),
                &model.combinations,
            ))
            .unwrap()
        };
        if definitions(a) != definitions(b) {
            differences.push("ケース／組合せの定義・集合が不一致".into());
        }
        if bincode::serialize(&baseline.settings.analysis_cfg).unwrap()
            != bincode::serialize(&input.settings.analysis_cfg).unwrap()
        {
            differences.push("解析・検定設定が不一致".into());
        }
        if !baseline.settings.same_input_conditions(&input.settings) {
            differences.push("検定条件・設定が不一致".into());
        }
        if !same_conditions(baseline, input, fixed) {
            differences.push("断面割当以外の入力・対象・範囲に差があります（上記以外の形状・材料・検定属性を含む）".into());
        }
        differences
    }

    pub fn result_app(input: &StudyInput, bundle: &ResultsBundle, last: Option<StaticKey>) -> App {
        let mut app = App {
            core: input.core(),
            ..Default::default()
        };
        app.core.scoped.results = Some(bundle.clone());
        app.core.scoped.last_static = last;
        app.validate_restored_results();
        app.core.scoped.undo.restrict_sections(Vec::new());
        app.studies.active = Location::Proposal(0, 0);
        app
    }

    #[derive(Clone, Debug, PartialEq)]
    pub struct CheckRow {
        pub key: String,
        pub case: String,
        pub target: Option<ReferenceTarget>,
        pub position: Option<f64>,
        pub ratio: Option<f64>,
        pub complete: bool,
        pub invalid_components: bool,
        pub reason: String,
        pub items: Vec<sepika_design_jp::CheckKind>,
        pub governing_items: Vec<sepika_design_jp::CheckKind>,
        pub evidence: Option<references::ResultReference>,
    }

    pub(in crate::app::study) fn fixed_coverage(
        evidence: &ReferencedResult,
        fixed: &[ElemId],
    ) -> Result<(), String> {
        for id in fixed {
            if !evidence
                .bundle
                .member_checks
                .iter()
                .any(|m| m.elem == *id && !m.positions.is_empty())
            {
                return Err(format!("固定対象部材{}の検定結果・位置が欠落または空です。範囲を取得できないため未検定行数へ0として補完しません",id.0));
            }
        }
        Ok(())
    }

    pub fn fixed_rows<'a>(
        rows: impl IntoIterator<Item = &'a CheckRow>,
        fixed: &[ElemId],
    ) -> Vec<&'a CheckRow> {
        rows.into_iter().filter(|row| matches!(row.target, Some(ReferenceTarget::Member(id)) if fixed.contains(&id))).collect()
    }

    pub fn case_label(key: &ResultInputKey, model: &sepika_core::model::Model) -> String {
        match key {
            ResultInputKey::Static(StaticCaseKey::User(id)) => {
                model.load_cases.iter().find(|c| c.id == *id).map_or_else(
                    || format!("荷重ケース{}（定義欠落）", id.0),
                    |c| format!("荷重ケース{} {}", id.0, c.name),
                )
            }
            ResultInputKey::Static(StaticCaseKey::Seismic(direction)) => {
                format!("地震{direction:?}")
            }
            ResultInputKey::Combo(name) => format!("組合せ {name}"),
            _ => "静的応力源の欠落・未対応".into(),
        }
    }

    pub fn check_rows(evidence: &ReferencedResult) -> Result<Vec<CheckRow>, String> {
        validate_expected_checks(evidence)?;
        let app = result_app(&evidence.input, &evidence.bundle, evidence.last_static);
        app.require_design_input()?;
        let case_key = evidence
            .bundle
            .design_source
            .as_ref()
            .ok_or("検定の静的応力源が欠落しています")?;
        let case = case_label(case_key, &evidence.input.model);
        let reference_source = app
            .recorded_result_reference_source(ResultInputKey::Design)
            .ok();
        let mut rows = Vec::new();
        let mut add = |target: Option<ReferenceTarget>,
                       position: Option<f64>,
                       key: String,
                       outcome: &sepika_design_jp::CheckOutcome| {
            let (mut ratio, mut reason, unrated, invalid_components) = match outcome {
                sepika_design_jp::CheckOutcome::Checked(check) => {
                    let evaluation = result_validity::evaluate_check(check);
                    let ratio = if evaluation.complete {
                        evaluation.valid_max
                    } else {
                        evaluation.known_ng
                    };
                    let reason = if evaluation.complete {
                        check.basis.clone()
                    } else {
                        result_validity::INVALID_CHECK_COMPONENTS.into()
                    };
                    (ratio, reason, !evaluation.complete, !evaluation.complete)
                }
                sepika_design_jp::CheckOutcome::Skipped { reason } => {
                    (None, reason.clone(), true, false)
                }
            };
            if position.is_some_and(|p: f64| !p.is_finite() || !(0.0..=1.0).contains(&p)) {
                ratio = None;
                reason = "検定位置の欠落・不正".into();
            }
            let items = match outcome {
                sepika_design_jp::CheckOutcome::Checked(c) => {
                    c.components.iter().map(|c| c.kind).collect()
                }
                _ => Vec::new(),
            };
            let governing_items = match outcome {
                sepika_design_jp::CheckOutcome::Checked(check) => check
                    .components
                    .iter()
                    .filter(|c| Some(c.ratio) == ratio)
                    .map(|c| c.kind)
                    .collect(),
                _ => Vec::new(),
            };
            let reference = target.and_then(|target| {
                reference_source
                    .as_ref()?
                    .reference(
                        target,
                        DisplayConditions {
                            position,
                            component: Some(key.clone()),
                            unit: Some("無次元".into()),
                            ..Default::default()
                        },
                    )
                    .ok()
            });
            rows.push(CheckRow {
                key: format!("{case}/{key}"),
                case: case.clone(),
                target,
                position,
                ratio,
                complete: !unrated && ratio.is_some(),
                invalid_components,
                reason,
                items,
                governing_items,
                evidence: reference,
            });
        };
        let mut occurrences = std::collections::HashMap::new();
        for member in &evidence.bundle.member_checks {
            for p in &member.positions {
                let xi = p.xi.to_bits();
                let index = occurrences.entry((member.elem, xi)).or_insert(0);
                let mut key = format!("部材{}/位置{xi:016x}", member.elem.0);
                if *index > 0 {
                    key.push_str(&format!("/{}", *index + 1));
                }
                *index += 1;
                add(
                    Some(ReferenceTarget::Member(member.elem)),
                    Some(p.xi),
                    key,
                    &p.outcome,
                );
            }
        }
        for joint in evidence
            .bundle
            .joint_checks
            .iter()
            .filter(|joint| joint.is_assessment())
        {
            add(
                Some(ReferenceTarget::Node(joint.node)),
                None,
                format!("節点{}/{}", joint.node.0, joint.label),
                &joint.outcome,
            );
        }
        for wall in &evidence.bundle.wall_checks {
            if !wall.seismic_target {
                continue;
            }
            let target = wall
                .elem
                .map(ReferenceTarget::Member)
                .or_else(|| wall.node.map(ReferenceTarget::Node))
                .or_else(|| {
                    wall.plate
                        .and_then(|id| evidence.input.model.wall_plates.iter().find(|p| p.id == id))
                        .and_then(|plate| plate.boundary_nodes(&evidence.input.model))
                        .and_then(|nodes| nodes.first().copied())
                        .map(ReferenceTarget::Node)
                });
            add(target, None, wall.label(), &wall.outcome);
        }
        Ok(rows)
    }

    pub fn displacement(
        app: &App,
        key: StaticKey,
        node: NodeId,
        component: usize,
    ) -> Result<(f64, ResultReference), String> {
        if component > 2 {
            return Err("全体座標X/Y/Zの並進成分を指定してください".into());
        }
        displacement_source(app, key)?.at(node, component)
    }

    pub(in crate::app::study) fn displacement_source(
        app: &App,
        key: StaticKey,
    ) -> Result<DisplacementSource<'_>, String> {
        let kind = match key {
            StaticKey::Case(key) => ResultInputKey::Static(key),
            StaticKey::Combo(i) => ResultInputKey::Combo(
                app.core
                    .scoped
                    .results
                    .as_ref()
                    .and_then(|b| b.combos.get(i))
                    .ok_or("組合せ結果が欠落")?
                    .0
                    .clone(),
            ),
        };
        app.require_result_input(kind.clone())?;
        let bundle = app.core.scoped.results.as_ref().ok_or("結果なし")?;
        let result = match key {
            StaticKey::Case(key) => bundle
                .statics
                .iter()
                .find(|(k, _)| *k == key)
                .map(|(_, r)| r),
            StaticKey::Combo(i) => bundle.combos.get(i).map(|(_, r)| r),
        }
        .ok_or("指定ケース結果が欠落")?;
        Ok(DisplacementSource {
            result,
            nodes: &app.core.model.nodes,
            reference_source: app.recorded_result_reference_source(kind),
        })
    }

    pub(in crate::app::study) struct DisplacementSource<'a> {
        result: &'a sepika_solver::statics::linear::StaticOnce,
        nodes: &'a [sepika_core::model::Node],
        reference_source: Result<references::RecordedResultReferenceSource, String>,
    }

    impl DisplacementSource<'_> {
        pub(in crate::app::study) fn at(
            &self,
            node: NodeId,
            component: usize,
        ) -> Result<(f64, ResultReference), String> {
            let direction = ["X", "Y", "Z"]
                .get(component)
                .ok_or("全体座標X/Y/Zの並進成分を指定してください")?;
            let index = self
                .nodes
                .iter()
                .position(|n| n.id == node)
                .ok_or("指定節点が欠落")?;
            let value = self
                .result
                .disp
                .get(index)
                .and_then(|v| v.get(component))
                .copied()
                .filter(|v| v.is_finite())
                .ok_or("指定節点変位が欠落・不正")?;
            let reference = self
                .reference_source
                .as_ref()
                .map_err(Clone::clone)?
                .reference(
                    ReferenceTarget::Node(node),
                    DisplayConditions {
                        direction: Some((*direction).into()),
                        component: Some("節点変位".into()),
                        unit: Some("mm".into()),
                        ..Default::default()
                    },
                )?;
            Ok((value, reference))
        }
    }

    #[derive(Default)]
    pub struct Summary {
        pub maximum: Option<CheckRow>,
        pub checked: usize,
        pub skipped: usize,
        pub ng: usize,
    }
    impl CheckRow {
        pub fn verdict(&self) -> Option<bool> {
            self.ratio.and_then(sepika_design_jp::ratio_verdict)
        }
    }

    pub fn summarize<'a>(rows: impl IntoIterator<Item = &'a CheckRow>) -> Summary {
        let mut summary = Summary::default();
        let mut maximum: Option<&CheckRow> = None;
        for row in rows {
            if let Some(ratio) = row.ratio {
                summary.checked += usize::from(row.complete);
                if row.verdict() == Some(false) {
                    summary.ng += 1;
                }
                if maximum.is_none_or(|r| r.ratio.unwrap() < ratio) {
                    maximum = Some(row);
                }
            }
            if !row.complete {
                summary.skipped += 1;
            }
        }
        summary.maximum = maximum.cloned();
        summary
    }
    pub(in crate::app::study) fn same_evaluation_set<'a>(
        baseline: impl IntoIterator<Item = &'a CheckRow>,
        rows: impl IntoIterator<Item = &'a CheckRow>,
    ) -> bool {
        let baseline: Vec<_> = baseline.into_iter().collect();
        let rows: Vec<_> = rows.into_iter().collect();
        let before: std::collections::BTreeMap<_, _> = baseline
            .iter()
            .map(|r| (r.key.as_str(), (r.target, &r.items)))
            .collect();
        let after: std::collections::BTreeMap<_, _> = rows
            .iter()
            .map(|r| (r.key.as_str(), (r.target, &r.items)))
            .collect();
        baseline.len() == before.len() && rows.len() == after.len() && before == after
    }

    pub(in crate::app::study) fn same_check_scope<'a>(
        baseline: impl IntoIterator<Item = &'a CheckRow>,
        rows: impl IntoIterator<Item = &'a CheckRow>,
    ) -> bool {
        fn scopes<'a>(
            rows: impl IntoIterator<Item = &'a CheckRow>,
        ) -> std::collections::BTreeMap<String, Vec<&'static str>> {
            let mut scopes: std::collections::BTreeMap<String, Vec<&'static str>> =
                Default::default();
            for row in rows {
                let key = match (row.target, row.position) {
                    (Some(ReferenceTarget::Member(id)), Some(_)) => {
                        format!("{}/部材{}", row.case, id.0)
                    }
                    _ => row.key.clone(),
                };
                let items = scopes.entry(key).or_default();
                for item in &row.items {
                    if !items.contains(&item.label()) {
                        items.push(item.label());
                    }
                }
            }
            for items in scopes.values_mut() {
                items.sort();
            }
            scopes
        }
        scopes(baseline) == scopes(rows)
    }

    pub(in crate::app::study) fn same_evaluation_range<'a>(
        baseline: impl IntoIterator<Item = &'a CheckRow>,
        rows: impl IntoIterator<Item = &'a CheckRow>,
    ) -> bool {
        let baseline: Vec<_> = baseline.into_iter().collect();
        let rows: Vec<_> = rows.into_iter().collect();
        if baseline
            .iter()
            .chain(rows.iter())
            .any(|r| r.invalid_components)
        {
            return false;
        }
        if !same_check_scope(baseline.iter().copied(), rows.iter().copied()) {
            return false;
        }
        fn groups<'a>(
            rows: &[&'a CheckRow],
        ) -> std::collections::BTreeMap<String, Vec<&'a CheckRow>> {
            let mut groups: std::collections::BTreeMap<_, Vec<_>> = Default::default();
            for row in rows {
                let key = match (row.target, row.position) {
                    (Some(ReferenceTarget::Member(id)), Some(_)) => {
                        format!("{}/部材{}", row.case, id.0)
                    }
                    _ => row.key.clone(),
                };
                groups.entry(key).or_default().push(*row);
            }
            groups
        }
        let before = groups(&baseline);
        let after = groups(&rows);
        before.iter().all(|(key, base)| {
            let Some(candidate) = after.get(key) else {
                return false;
            };
            if base.iter().all(|r| r.complete) && candidate.iter().all(|r| r.complete) {
                return true;
            }
            if !same_evaluation_set(base.iter().copied(), candidate.iter().copied()) {
                return false;
            }
            let states: std::collections::HashMap<_, _> =
                base.iter().map(|r| (r.key.as_str(), r.complete)).collect();
            candidate
                .iter()
                .all(|r| states.get(r.key.as_str()) == Some(&r.complete))
        })
    }

    #[derive(Clone)]
    pub struct MemberImpact {
        pub before: Option<CheckRow>,
        pub after: CheckRow,
        pub difference: Option<f64>,
        pub skipped_before: usize,
        pub skipped_after: usize,
        pub positions_changed: bool,
        pub items_changed: bool,
        pub new_ng: bool,
    }
    pub(in crate::app::study) fn member_impacts(
        baseline: &[CheckRow],
        rows: &[CheckRow],
        fixed: &[ElemId],
    ) -> Vec<MemberImpact> {
        let mut groups: std::collections::BTreeMap<_, Vec<&CheckRow>> = Default::default();
        for row in rows {
            if let (Some(ReferenceTarget::Member(id)), Some(_)) = (row.target, row.position) {
                if !fixed.contains(&id) {
                    groups
                        .entry((row.case.as_str(), id.0))
                        .or_default()
                        .push(row);
                }
            }
        }
        let mut impacts = Vec::new();
        for ((case, id), values) in groups {
            let before: Vec<_> = baseline
                .iter()
                .filter(|r| {
                    r.case == case
                        && r.target == Some(ReferenceTarget::Member(ElemId(id)))
                        && r.position.is_some()
                })
                .collect();
            let base = summarize(before.iter().copied());
            let candidate = summarize(values.iter().copied());
            let Some(after) = candidate.maximum else {
                continue;
            };
            let before_keys: std::collections::BTreeSet<_> =
                before.iter().map(|r| r.key.as_str()).collect();
            let after_keys: std::collections::BTreeSet<_> =
                values.iter().map(|r| r.key.as_str()).collect();
            let positions_changed = before_keys != after_keys;
            let items_changed = !same_check_scope(before.iter().copied(), values.iter().copied());
            let comparable_range = !items_changed
                && base.skipped == 0
                && candidate.skipped == 0
                && base.maximum.is_some();
            let difference = comparable_range
                .then(|| after.ratio.unwrap() - base.maximum.as_ref().unwrap().ratio.unwrap());
            let comparable_ng = comparable_range
                && !positions_changed
                && same_evaluation_set(before.iter().copied(), values.iter().copied());
            let new_ng = comparable_ng
                && base.maximum.as_ref().and_then(CheckRow::verdict) == Some(true)
                && after.verdict() == Some(false);
            if difference.is_some_and(|d| d > 0.0)
                || !comparable_range
                || after.verdict() == Some(false) && !comparable_ng
            {
                impacts.push(MemberImpact {
                    before: base.maximum,
                    after,
                    difference,
                    skipped_before: base.skipped,
                    skipped_after: candidate.skipped,
                    positions_changed,
                    items_changed,
                    new_ng,
                });
            }
        }
        impacts
    }

    pub fn unmatched_positions<'a>(
        baseline: impl IntoIterator<Item = &'a CheckRow>,
        rows: impl IntoIterator<Item = &'a CheckRow>,
    ) -> (usize, usize) {
        let before: std::collections::HashMap<_, _> = baseline
            .into_iter()
            .filter(|r| r.position.is_some())
            .map(|r| (r.key.as_str(), &r.items))
            .collect();
        let after: std::collections::HashMap<_, _> = rows
            .into_iter()
            .filter(|r| r.position.is_some())
            .map(|r| (r.key.as_str(), &r.items))
            .collect();
        let missing_before = before
            .iter()
            .filter(|(key, items)| after.get(**key) != Some(*items))
            .count();
        let missing_after = after
            .iter()
            .filter(|(key, items)| before.get(**key) != Some(*items))
            .count();
        (missing_before, missing_after)
    }

    pub fn worsening<'a>(
        baseline: &[CheckRow],
        rows: impl IntoIterator<Item = &'a CheckRow>,
        fixed: &[ElemId],
    ) -> Vec<(&'a CheckRow, f64, bool)> {
        let baseline: std::collections::HashMap<_, _> =
            baseline.iter().map(|r| (r.key.as_str(), r)).collect();
        rows.into_iter().filter(|row| !matches!(row.target, Some(ReferenceTarget::Member(id)) if fixed.contains(&id)))
            .filter_map(|row| {
                let before = baseline.get(row.key.as_str())?;
                if !before.complete || !row.complete || before.target != row.target || before.items != row.items { return None; }
                let new_ng = before.verdict() == Some(true) && row.verdict() == Some(false);
                let before = before.ratio?;
                let after = row.ratio?;
                (after > before).then_some((row, after - before, new_ng))
            }).collect()
    }
}

use projection::*;
pub use projection::{CheckRow, MemberImpact, Summary};
use references::ResultReference;

pub struct Entry {
    pub name: String,
    pub input: StudyInput,
    pub app: App,
    pub rows: Vec<CheckRow>,
    pub state: String,
    pub current: bool,
    generation: u64,
    run_time: Option<SystemTime>,
    pub retained_run: Option<usize>,
    case_evidence: Vec<ReferencedResult>,
    pub cases: Vec<ResultInputKey>,
    pub failures: Vec<String>,
}
impl Entry {
    pub fn new(owner: &App, study: usize, proposal: usize, fixed: &[ElemId]) -> Self {
        let input = owner.proposal_input(study, proposal);
        let retained_run = owner.studies.items[study]
            .runs
            .iter()
            .rposition(|r| r.proposal == input.references.proposal);
        let run = retained_run.map(|r| &owner.studies.items[study].runs[r]);
        let mut failures = Vec::new();
        let mut rows = Vec::new();
        let (mut app, source, current, state) = if let Some(run) = run {
            let mut app = App {
                core: run.prepared.core(),
                ..Default::default()
            };
            app.core.scoped.results = run.results.clone();
            app.core.scoped.last_static = run.last_static;
            app.validate_restored_results();
            let current = App {
                core: input.core(),
                ..Default::default()
            }
            .input_reference()
                == App {
                    core: run.input.core(),
                    ..Default::default()
                }
                .input_reference();
            let state = if let Some(reason) = &run.error {
                format!("計算失敗を含む: {reason}")
            } else if !current {
                "古い結果（現在案は再編集済み）".into()
            } else {
                "保持した計算結果".into()
            };
            for evidence in &run.comparison_checks {
                match fixed_coverage(evidence, fixed).and_then(|()| check_rows(evidence)) {
                    Ok(values) => rows.extend(values),
                    Err(reason) => failures.push(format!(
                        "{}: {reason}",
                        evidence.bundle.design_source.as_ref().map_or_else(
                            || "検定ケース不明".into(),
                            |case| case_label(case, &evidence.input.model)
                        )
                    )),
                }
            }
            if run.comparison_checks.is_empty() {
                failures.push("ケース別検定の保存根拠なし・未計算".into());
            }
            (
                app,
                run.input.clone(),
                current && run.error.is_none(),
                state,
            )
        } else {
            (
                App {
                    core: input.core(),
                    ..Default::default()
                },
                input.clone(),
                false,
                "未計算".into(),
            )
        };
        let cases: Vec<_> = app
            .core
            .model
            .load_cases
            .iter()
            .map(|case| {
                ResultInputKey::Static(
                    app.standard_lateral_case(case.id)
                        .unwrap_or(StaticCaseKey::User(case.id)),
                )
            })
            .chain(
                app.core
                    .model
                    .combinations
                    .iter()
                    .map(|combo| ResultInputKey::Combo(combo.name.clone())),
            )
            .collect();
        if let Some(run) = run {
            for case in &cases {
                if require_static_result(&app, case).is_err() {
                    failures.push(format!(
                        "静的結果の欠落・古い・失敗: {}",
                        case_label(case, &app.core.model)
                    ));
                }
                if !run
                    .comparison_checks
                    .iter()
                    .any(|e| e.bundle.design_source.as_ref() == Some(case))
                {
                    failures.push(format!(
                        "未評価ケース: {}",
                        case_label(case, &app.core.model)
                    ));
                }
            }
        }
        app.core.scoped.undo.restrict_sections(Vec::new());
        app.studies.active = Location::Proposal(0, 0);
        Self {
            name: owner.studies.items[study].proposals[proposal].name.clone(),
            input: source,
            app,
            rows,
            state,
            current,
            generation: input.references.generation,
            run_time: run.map(|run| run.created),
            retained_run,
            case_evidence: run.map(|r| r.comparison_checks.clone()).unwrap_or_default(),
            cases,
            failures,
        }
    }
    pub fn key(&self, kind: &ResultInputKey) -> Option<StaticKey> {
        match kind {
            ResultInputKey::Static(key) => self
                .app
                .core
                .scoped
                .results
                .as_ref()?
                .statics
                .iter()
                .any(|(k, _)| k == key)
                .then_some(StaticKey::Case(*key)),
            ResultInputKey::Combo(name) => self
                .app
                .core
                .scoped
                .results
                .as_ref()?
                .combos
                .iter()
                .position(|(n, _)| n == name)
                .map(StaticKey::Combo),
            _ => None,
        }
    }
    pub fn compatible(&self, baseline: &Self, fixed: &[ElemId]) -> bool {
        self.current
            && baseline.current
            && self.failures.is_empty()
            && baseline.failures.is_empty()
            && same_conditions(&baseline.input, &self.input, fixed)
            && self.cases == baseline.cases
    }
}

pub struct Comparison {
    pub study: usize,
    pub entries: Vec<Entry>,
    pub fixed: Vec<ElemId>,
    pub node: u32,
    pub component: usize,
    pub case: Option<ResultInputKey>,
    pub comparable: Vec<bool>,
    pub differences: Vec<Vec<String>>,
    pub displacements: Vec<Result<(f64, ResultReference), String>>,
    pub impacts: Vec<Vec<MemberImpact>>,
}
pub struct SectionChange<'a> {
    pub member: ElemId,
    pub story: Option<&'a str>,
    pub before: Option<&'a str>,
    pub after: Option<&'a str>,
}

impl Comparison {
    /// 固定対象のうち、本案から断面割当が変わった部材を固定順に返す。
    pub fn section_changes<'a>(
        &'a self,
        owner: &'a App,
        proposal: usize,
    ) -> Vec<SectionChange<'a>> {
        let baseline = &owner.studies.items[self.study].baseline.model;
        let current = &self.entries[proposal].input.model;
        self.fixed
            .iter()
            .filter_map(|&member| {
                let before = baseline.element(member)?;
                let after = current.element(member)?;
                if before.section == after.section {
                    return None;
                }
                Some(SectionChange {
                    member,
                    story: baseline
                        .member_story(before)
                        .and_then(|id| baseline.stories.iter().find(|story| story.id == id))
                        .map(|story| story.name.as_str()),
                    before: before
                        .section
                        .and_then(|id| baseline.section(id))
                        .map(|s| s.name.as_str()),
                    after: after
                        .section
                        .and_then(|id| current.section(id))
                        .map(|s| s.name.as_str()),
                })
            })
            .collect()
    }

    /// 表示対象の準備済み荷重を先頭案の同じケース ID と比較する。
    pub fn auto_loads(
        &self,
        proposal: usize,
    ) -> impl Iterator<Item = (&str, sepika_job::auto_loads::AutoLoadComparison)> {
        let baseline = &self.entries[0].app.core.model;
        self.entries[proposal]
            .app
            .core
            .model
            .load_cases
            .iter()
            .map(move |case| {
                (
                    case.name.as_str(),
                    sepika_job::auto_loads::compare_auto_loads(case, baseline),
                )
            })
    }

    /// 階名、地震用階重量、先頭案の同じ階との差を N で返す。重量が欠ける場合は差を返さない。
    pub fn seismic_weights(
        &self,
        proposal: usize,
    ) -> impl Iterator<Item = (&str, Option<f64>, Option<f64>)> {
        let baseline = &self.entries[0].app.core.model;
        self.entries[proposal]
            .app
            .core
            .model
            .stories
            .iter()
            .map(move |story| {
                let base = baseline
                    .stories
                    .iter()
                    .find(|s| s.id == story.id)
                    .and_then(|s| s.seismic_weight);
                (
                    story.name.as_str(),
                    story.seismic_weight,
                    story.seismic_weight.zip(base).map(|(a, b)| a - b),
                )
            })
    }

    pub fn new(owner: &App, study: usize) -> Result<Self, String> {
        let item = owner.studies.items.get(study).ok_or("検討なし")?;
        let fixed = fixed_members(item);
        for target in &item.fixed {
            owner.resolve_study_fixed_target(study, target)?;
        }
        let entries: Vec<_> = (0..item.proposals.len())
            .map(|p| Entry::new(owner, study, p, &fixed))
            .collect();
        let baseline = entries.first().ok_or("基準案がありません")?;
        let case = baseline.cases.first().cloned();
        let node = entries[0].input.model.nodes.last().map_or(0, |n| n.id.0);
        let comparable = entries
            .iter()
            .map(|e| e.compatible(&entries[0], &fixed))
            .collect();
        let differences = entries
            .iter()
            .map(|e| condition_differences(&entries[0].input, &e.input, &fixed))
            .collect();
        let impacts = entries
            .iter()
            .map(|e| member_impacts(&entries[0].rows, &e.rows, &fixed))
            .collect();
        let mut view = Self {
            study,
            entries,
            fixed,
            node,
            component: 0,
            case,
            comparable,
            differences,
            displacements: Vec::new(),
            impacts,
        };
        view.bind_case();
        view.refresh_displacements();
        Ok(view)
    }
    pub fn bind_case(&mut self) {
        if let Some(case) = &self.case {
            for entry in &mut self.entries {
                if let Some(evidence) = entry
                    .case_evidence
                    .iter()
                    .find(|e| e.bundle.design_source.as_ref() == Some(case))
                {
                    entry.app = result_app(&evidence.input, &evidence.bundle, evidence.last_static);
                    if let Err(reason) = fixed_coverage(evidence, &self.fixed)
                        .and_then(|()| validate_expected_checks(evidence))
                    {
                        entry.app.reject_incomplete_study_design(reason);
                    }
                } else {
                    entry.app.core.scoped.last_static = entry.key(case);
                    if let Some(bundle) = &mut entry.app.core.scoped.results {
                        bundle.clear_design_results();
                    }
                    entry.app.core.scoped.staleness.design_stale = true;
                }
            }
        }
    }
    pub fn refresh_displacements(&mut self) {
        self.displacements = self
            .entries
            .iter()
            .map(|entry| {
                let kind = self.case.as_ref().ok_or("指定ケースなし")?;
                let key = entry.key(kind).ok_or("指定結果欠落")?;
                displacement(&entry.app, key, NodeId(self.node), self.component)
            })
            .collect();
    }

    /// 表示用に保持した結果と現入力・最新実行を照合し、編集・再計算後の差分を無効にする。
    pub fn refresh_validity(&mut self, owner: &App) {
        if owner.studies.items.get(self.study).is_none() {
            self.comparable.fill(false);
            for entry in &mut self.entries {
                entry.current = false;
            }
            return;
        }
        for (p, entry) in self.entries.iter_mut().enumerate() {
            let core = if owner.studies.active == Location::Proposal(self.study, p) {
                Some(&owner.core)
            } else {
                owner.studies.items[self.study]
                    .proposals
                    .get(p)
                    .and_then(|p| p.state.as_ref())
                    .map(|s| &s.core)
            };
            let generation = core
                .filter(|core| core.scoped.references.proposal == entry.input.references.proposal)
                .map(|core| {
                    core.scoped.references.generation + core.scoped.undo.revision()
                        - core.scoped.reference_preparation_revisions
                });
            let run_time = owner.studies.items[self.study]
                .runs
                .iter()
                .rev()
                .find(|r| r.proposal == entry.input.references.proposal)
                .map(|r| r.created);
            if generation != Some(entry.generation) || run_time != entry.run_time {
                entry.current = false;
                entry.state = "現在案の編集または新しい計算があります。表示中の保持入力・結果は固定です。再表示してください。".into();
                self.comparable[p] = false;
            }
        }
        if !self.entries[0].current {
            self.comparable.fill(false);
        }
    }

    /// 静的ケース、節点、全体座標の成分（X/Y/Z の順に 0〜2）を指定する。
    pub fn select(&mut self, case: ResultInputKey, node: NodeId, component: usize) {
        self.case = Some(case);
        self.node = node.0;
        self.component = component;
        self.bind_case();
        self.refresh_displacements();
    }

    pub fn cases(&self) -> &[ResultInputKey] {
        &self.entries[0].cases
    }

    /// 基準案を先頭に、指定ケースまたは全ケースの集計を返す。
    pub fn results(&mut self, owner: &App, envelope: bool) -> Vec<ProposalResult<'_>> {
        self.refresh_validity(owner);
        self.summaries(envelope)
    }

    pub fn summaries(&self, envelope: bool) -> Vec<ProposalResult<'_>> {
        let selected = |entry: &Entry, case: &str| {
            envelope
                || self
                    .case
                    .as_ref()
                    .is_some_and(|key| case == case_label(key, &entry.app.core.model))
        };
        let selected_rows = |index: usize| {
            let entry = &self.entries[index];
            entry
                .rows
                .iter()
                .filter(|row| selected(entry, &row.case))
                .collect::<Vec<_>>()
        };
        let baseline_rows = selected_rows(0);
        let fixed_baseline = fixed_rows(baseline_rows.iter().copied(), &self.fixed);
        let baseline = summarize(baseline_rows.iter().copied());
        let fixed_base = summarize(fixed_baseline.iter().copied());
        self.entries
            .iter()
            .enumerate()
            .map(|(p, entry)| {
                let rows = selected_rows(p);
                let fixed = fixed_rows(rows.iter().copied(), &self.fixed);
                let compatible = self.comparable[p];
                let summary = summarize(rows.iter().copied());
                let fixed_summary = summarize(fixed.iter().copied());
                let displacement = &self.displacements[p];
                let displacement_delta_mm = if compatible {
                    displacement
                        .as_ref()
                        .ok()
                        .zip(self.displacements[0].as_ref().ok())
                        .map(|(value, base)| value.0 - base.0)
                } else {
                    None
                };
                let compare = compatible && p > 0;
                ProposalResult {
                    name: &entry.name,
                    compatible,
                    failures: &entry.failures,
                    differences: &self.differences[p],
                    state: &entry.state,
                    retained_run: entry.retained_run,
                    displacement,
                    displacement_delta_mm,
                    maximum_delta: maximum_delta(
                        compatible,
                        &baseline_rows,
                        &rows,
                        &baseline,
                        &summary,
                    ),
                    fixed_delta: maximum_delta(
                        compatible,
                        &fixed_baseline,
                        &fixed,
                        &fixed_base,
                        &fixed_summary,
                    ),
                    fixed_count: fixed.len(),
                    fixed_summary,
                    summary,
                    unmatched: compare.then(|| {
                        unmatched_positions(baseline_rows.iter().copied(), rows.iter().copied())
                    }),
                    impacts: self.impacts[p]
                        .iter()
                        .filter(|impact| compare && selected(entry, &impact.after.case))
                        .collect(),
                    worsening: if compare {
                        worsening(&self.entries[0].rows, rows.iter().copied(), &self.fixed)
                    } else {
                        Vec::new()
                    },
                    rows,
                }
            })
            .collect()
    }
}

fn maximum_delta(
    compatible: bool,
    original: &[&CheckRow],
    selected: &[&CheckRow],
    baseline: &Summary,
    summary: &Summary,
) -> Option<(f64, bool)> {
    if !compatible || !same_evaluation_range(original.iter().copied(), selected.iter().copied()) {
        return None;
    }
    let base = baseline.maximum.as_ref()?;
    let current = summary.maximum.as_ref()?;
    Some((current.ratio? - base.ratio?, current.case != base.case))
}

/// 検定比の差は（案−基準、支配ケース変更）。比較できない差は None。
pub struct ProposalResult<'a> {
    pub name: &'a str,
    pub state: &'a str,
    pub retained_run: Option<usize>,
    pub compatible: bool,
    pub differences: &'a [String],
    pub failures: &'a [String],
    pub displacement: &'a Result<(f64, ResultReference), String>,
    pub displacement_delta_mm: Option<f64>,
    pub rows: Vec<&'a CheckRow>,
    pub summary: Summary,
    pub maximum_delta: Option<(f64, bool)>,
    pub fixed_count: usize,
    pub fixed_summary: Summary,
    pub fixed_delta: Option<(f64, bool)>,
    pub unmatched: Option<(usize, usize)>,
    pub impacts: Vec<&'a MemberImpact>,
    pub worsening: Vec<(&'a CheckRow, f64, bool)>,
}

impl MemberImpact {
    pub fn status(&self) -> &'static str {
        if self.items_changed {
            "検定項目集合不一致・差／悪化／新規NGは比較不可"
        } else if self.difference.is_none() {
            if self.after.verdict() == Some(false) {
                "案側NG・基準未評価あり（評価範囲比較不可）"
            } else {
                "未検定・欠落により評価範囲比較不可"
            }
        } else if self.new_ng {
            "新規NG"
        } else if self.after.verdict() == Some(false)
            && (self.positions_changed || self.skipped_before > 0 || self.before.is_none())
        {
            "案側NG・基準未評価／未比較あり"
        } else {
            "悪化（算定済み範囲）"
        }
    }
}

#[cfg(test)]
pub(super) mod tests;

pub fn decision_case_label(confirmation: &super::adoption::Confirmation) -> String {
    confirmation.case.as_ref().map_or_else(
        || "指定なし".into(),
        |case| projection::case_label(case, &confirmation.run.prepared.model),
    )
}
