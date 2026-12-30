//! 登録順の検定対象と、個別の計算根拠。
use super::*;
pub use sepika_design_jp::design_batch::{
    batch_summary, compare_positions, envelope, frames, governing_column_assumption,
    group_member_checks, CheckScope, CheckStatus, CheckTarget, ComponentComparison, DesignCheck,
    Envelope, EnvelopeSummary, FrameChecks, GoverningCheck, Maximum, MemberChecks,
    PositionComparison,
};
use sepika_design_jp::{design_load::DesignLoad, CheckRatioFilter};

impl From<DesignLoad> for ResultInputKey {
    fn from(source: DesignLoad) -> Self {
        match source {
            DesignLoad::Combination(id) => Self::Combo(id),
            DesignLoad::Case(id) => Self::Static(StaticCaseKey::User(id)),
            DesignLoad::Seismic(dir) => Self::Static(StaticCaseKey::Seismic(dir)),
        }
    }
}
impl ResultsBundle {
    /// 選択した結果の部材別検定位置の総数。未検定位置も含む。
    pub fn member_check_position_count(&self) -> usize {
        self.member_checks
            .iter()
            .map(|member| member.positions.len())
            .sum()
    }

    pub fn frames(&self, scope: CheckScope) -> impl Iterator<Item = (Option<usize>, &FrameChecks)> {
        frames(&self.design_rows, self.check_all_combinations, scope).chain(
            (self.design_rows.is_empty() && !self.check_all_combinations)
                .then_some((None, &self.unassigned)),
        )
    }
    pub fn envelope(&self, scope: CheckScope, filter: CheckRatioFilter) -> Envelope<'_> {
        if self.design_rows.is_empty() && !self.check_all_combinations {
            return Envelope::for_frame(&self.unassigned, filter);
        }
        envelope(
            &self.design_rows,
            self.check_all_combinations,
            scope,
            filter,
        )
    }
}
impl std::ops::Deref for ResultsBundle {
    type Target = FrameChecks;
    fn deref(&self) -> &Self::Target {
        self.row_index()
            .and_then(|i| self.design_rows.get(i)?.checks())
            .unwrap_or(&self.unassigned)
    }
}
impl std::ops::DerefMut for ResultsBundle {
    fn deref_mut(&mut self) -> &mut Self::Target {
        if let Some(DesignCheck {
            status: CheckStatus::Checked(frame),
            ..
        }) = self.row_index().and_then(|i| self.design_rows.get_mut(i))
        {
            frame
        } else {
            &mut self.unassigned
        }
    }
}

impl App {
    /// 応力図と独立に保存済み検定の詳細を選ぶ。
    pub fn select_check_detail(&mut self, index: usize) -> bool {
        let Some(bundle) = self.core.scoped.results.as_mut() else {
            return false;
        };
        if !bundle.check_all_combinations {
            return false;
        }
        let Some(row) = bundle
            .design_rows
            .get(index)
            .filter(|row| row.checks().is_some())
        else {
            return false;
        };
        bundle.detail_index = Some(index);
        if let Some(term) = row.term() {
            self.core.design_term = term;
        }
        true
    }
}

impl ResultsBundle {
    pub fn check_name(&self, index: Option<usize>) -> &str {
        let Some(DesignLoad::Combination(id)) = index
            .and_then(|i| self.design_rows.get(i))
            .map(|r| r.source)
        else {
            return "";
        };
        self.combos
            .iter()
            .find(|(_, c)| c.id == id)
            .map_or("", |(name, _)| name)
    }

    pub fn row_index(&self) -> Option<usize> {
        if self.check_all_combinations {
            self.detail_index
        } else {
            Some(0)
        }
    }

    pub fn design_source(&self) -> Option<ResultInputKey> {
        self.design_rows
            .get(self.row_index()?)
            .map(|row| row.source.into())
    }

    pub fn design_load_terms(
        &self,
        model: &sepika_core::model::Model,
        index: Option<usize>,
    ) -> Vec<(LoadCaseId, f64)> {
        let id_for = |key: StaticCaseKey| key.recorded_id(model);
        let Some(row) = self
            .design_rows
            .get(index.unwrap_or(0))
            .filter(|r| r.checks().is_some())
        else {
            return Vec::new();
        };
        match ResultInputKey::from(row.source) {
            ResultInputKey::Static(key) => id_for(key).map(|id| (id, 1.)).into_iter().collect(),
            ResultInputKey::Combo(id) => self
                .combos
                .iter()
                .find(|(_, c)| c.id == id)
                .into_iter()
                .flat_map(|(_, c)| &c.terms)
                .filter_map(|&(key, k)| Some((id_for(key)?, k)))
                .collect(),
            _ => unreachable!(),
        }
    }

    pub fn detail_id(&self) -> Option<sepika_core::ids::LoadCombinationId> {
        self.design_rows.get(self.detail_index?)?.combination_id()
    }

    pub fn check_index(&self, id: sepika_core::ids::LoadCombinationId) -> Result<usize, String> {
        let mut matches = self
            .design_rows
            .iter()
            .enumerate()
            .filter(|(_, r)| r.combination_id() == Some(id));
        let (i, _) = matches.next().ok_or("検定組合せが欠落しています")?;
        if matches.next().is_some() {
            return Err("検定組合せIDが重複しています".into());
        }
        Ok(i)
    }

    pub fn matches_check_view(&self, displayed: Option<StaticKey>, unavailable: bool) -> bool {
        self.check_all_combinations || !unavailable && self.detail_key() == displayed
    }

    pub fn detail_key(&self) -> Option<StaticKey> {
        match self.design_source().as_ref()? {
            ResultInputKey::Static(key) => Some(StaticKey::Case(*key)),
            ResultInputKey::Combo(id) => self
                .combos
                .iter()
                .position(|(_, c)| &c.id == id)
                .map(StaticKey::Combo),
            _ => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sepika_core::model::{LoadCase, LoadCaseKind, LoadCombination};
    use sepika_design_jp::{CheckComponent, CheckKind, CheckOutcome, CheckResult};

    fn row(name: &str, term: LoadTerm, ratios: [f64; 3]) -> DesignCheck {
        let positions = [0., 0.5, 1.]
            .into_iter()
            .zip(ratios)
            .map(|(xi, ratio)| PositionCheck {
                xi,
                seismic_scope: None,
                outcome: CheckOutcome::Checked(CheckResult {
                    basis: String::new(),
                    detail: String::new(),
                    components: vec![CheckComponent {
                        kind: CheckKind::Bending,
                        ratio,
                        detail: name.into(),
                        section: None,
                    }],
                }),
            })
            .collect();
        DesignCheck {
            source: DesignLoad::Combination(sepika_core::ids::LoadCombinationId(0)),
            state: Some(sepika_design_jp::design_load::DesignLoadState {
                duration: if term == LoadTerm::Long {
                    sepika_design_jp::design_load::LoadDuration::Long
                } else {
                    sepika_design_jp::design_load::LoadDuration::Short
                },
                action: sepika_design_jp::design_load::LoadAction::Gravity,
                combination: true,
            }),
            status: CheckStatus::Checked(FrameChecks {
                member_checks: vec![MemberChecks {
                    elem: ElemId(1),
                    positions,
                }],
                ..Default::default()
            }),
        }
    }

    #[test]
    fn position_term_ties_and_missing_response_preserve_governing_rows() {
        let mut bundle = ResultsBundle {
            check_all_combinations: true,
            design_rows: vec![
                row("常時", LoadTerm::Long, [0.42, 0.85, 0.45]),
                row("正", LoadTerm::Short, [0.93, 0.55, 0.62]),
                row("負", LoadTerm::Short, [0.93, 0.54, 1.02]),
            ],
            ..Default::default()
        };
        let env = bundle.envelope(CheckScope::All, CheckRatioFilter::Max);
        assert_eq!(env.overall.displayed(), Some((1.02, false)));
        assert_eq!(
            env.position_maximum(ElemId(1), -0.0).unwrap().displayed(),
            Some((0.93, true))
        );
        assert!(!bundle.member_evidence(ElemId(1), 1.0, None).complete());
        let evidence = bundle.member_evidence(ElemId(1), 1.0, Some(2));
        assert!(evidence.complete());
        assert!(matches!(
            evidence.checks.as_slice(),
            [(
                _,
                references::CheckEvidence::Complete {
                    ratio: 1.02,
                    ok: false,
                    ..
                }
            )]
        ));
        let sources: Vec<_> = env.positions[&ElemId(1)]
            .values()
            .map(|p| p.governing.unwrap().component.detail.as_str())
            .collect();
        assert_eq!(sources, ["正", "常時", "負"]);
        assert_eq!(
            bundle
                .envelope(CheckScope::Long, CheckRatioFilter::Max)
                .overall
                .displayed(),
            Some((0.85, true))
        );
        assert_eq!(
            bundle
                .envelope(CheckScope::Short, CheckRatioFilter::Kind(CheckKind::Shear))
                .overall
                .verdict(),
            "対象外"
        );
        bundle.design_rows.push(DesignCheck {
            source: DesignLoad::Combination(sepika_core::ids::LoadCombinationId(3)),
            state: Some(sepika_design_jp::design_load::DesignLoadState {
                duration: sepika_design_jp::design_load::LoadDuration::Long,
                action: sepika_design_jp::design_load::LoadAction::Gravity,
                combination: true,
            }),
            status: CheckStatus::Failed("解析失敗".into()),
        });
        let duration_peaks: Vec<_> = bundle
            .position_records()
            .iter()
            .filter_map(|p| {
                let peak = p.duration_peak?;
                Some((p.ratio?, p.xi, peak.component, peak.incomplete))
            })
            .collect();
        assert_eq!(duration_peaks, [(0.85, 0.5, 0, true), (1.02, 1., 0, false)]);
        let (env, rows) = batch_summary(&bundle.design_rows);
        assert_eq!(
            rows.iter().map(|row| row.displayed()).collect::<Vec<_>>(),
            [
                Some((0.85, true)),
                Some((0.93, true)),
                Some((1.02, false)),
                None
            ]
        );
        assert_eq!(rows[3].verdict(), "未検定");
        assert_eq!(env.overall.verdict(), "NG（未検定あり）");
        assert_eq!(env.overall.governing.unwrap().index, Some(2));
        assert_eq!(
            bundle
                .envelope(CheckScope::Long, CheckRatioFilter::Max)
                .overall
                .displayed(),
            None
        );
        assert_eq!(
            bundle
                .envelope(CheckScope::Short, CheckRatioFilter::Max)
                .overall
                .verdict(),
            "NG"
        );
        bundle.design_rows.push(DesignCheck {
            source: DesignLoad::Combination(sepika_core::ids::LoadCombinationId(4)),
            state: None,
            status: CheckStatus::DisplayOnly,
        });
        let mut verdicts = Vec::new();
        let (included, overall) = Envelope::batch_overview(&bundle.design_rows, |max| {
            verdicts.push(max.verdict());
        });
        assert_eq!(included, 4);
        assert_eq!(verdicts, ["OK", "OK", "NG", "未検定", "対象外"]);
        assert_eq!(overall.displayed(), Some((1.02, false)));
        assert_eq!(overall.verdict(), "NG（未検定あり）");
        assert_eq!(overall.governing.unwrap().index, Some(2));
    }

    #[test]
    fn missing_middle_check_does_not_withhold_member_ends() {
        let mut load = row("風", LoadTerm::Short, [0.88, 0.0, 1.13]);
        let CheckStatus::Checked(frame) = &mut load.status else {
            unreachable!()
        };
        frame.member_checks[0].positions[1].outcome = CheckOutcome::Skipped {
            reason: "中央の設計応力を確認できません".into(),
        };
        let rows = [load];
        let (env, _) = batch_summary(&rows);
        let elem = ElemId(1);
        let comparisons = compare_positions(&rows, elem);
        assert_eq!(env.position_maximum(elem, 0.5).unwrap().verdict(), "未検定");
        for (xi, verdict) in [(0.0, "OK"), (1.0, "NG")] {
            assert_eq!(env.position_maximum(elem, xi).unwrap().verdict(), verdict);
            let end = &comparisons[&xi.to_bits()];
            assert!(end.missing.is_empty());
            assert_eq!(
                end.components[&CheckKind::Bending].maximum.verdict(),
                verdict
            );
        }
    }

    #[test]
    fn empty_member_positions_withhold_all_positions_in_other_combinations() {
        let mut empty = row("長期", LoadTerm::Long, [0.; 3]);
        let CheckStatus::Checked(frame) = &mut empty.status else {
            unreachable!()
        };
        frame.member_checks[0].positions.clear();
        let rows = [empty, row("風", LoadTerm::Short, [0.88, 0.72, 1.13])];
        let (env, _) = batch_summary(&rows);
        let elem = ElemId(1);
        let comparisons = compare_positions(&rows, elem);
        for (xi, verdict) in [(0.0, "未検定"), (0.5, "未検定"), (1.0, "NG（未検定あり）")]
        {
            assert_eq!(env.position_maximum(elem, xi).unwrap().verdict(), verdict);
            let pos = &comparisons[&xi.to_bits()];
            assert_eq!(
                pos.components[&CheckKind::Bending].maximum.verdict(),
                verdict
            );
        }
    }

    #[test]
    fn comparisons_propagate_failed_combinations_and_known_ng() {
        let mut missing = row("欠落", LoadTerm::Short, [0.; 3]);
        missing.status = CheckStatus::Failed("応答不足".into());
        let rows = [row("風", LoadTerm::Short, [0.88, 1.13, 0.74]), missing];
        let comparisons = compare_positions(&rows, ElemId(1));
        for (xi, expected) in [(0.0_f64, None), (0.5, Some((1.13, false)))] {
            let pos = &comparisons[&xi.to_bits()];
            let maximum = pos.components[&CheckKind::Bending].maximum;
            assert_eq!(maximum.displayed(), expected);
            assert!(maximum.incomplete);
            assert_eq!(pos.missing, [(Some(1), Some("応答不足"))]);
        }
    }

    fn portal() -> App {
        let mut model = crate::sample::portal_frame();
        model.load_cases.push(LoadCase {
            origin: Default::default(),
            id: LoadCaseId(2),
            name: "積載".into(),
            kind: LoadCaseKind::Live,
            nodal: vec![],
            member: vec![],
        });
        model.combinations = [("長期", 0.), ("正", 1.), ("応力図", -2.), ("負", -1.)]
            .into_iter()
            .enumerate()
            .map(|(i, (name, k))| {
                let mut terms = vec![(LoadCaseId(0), 1.), (LoadCaseId(2), 1.)];
                if k != 0. {
                    terms.push((LoadCaseId(1), k));
                }
                LoadCombination {
                    id: sepika_core::ids::LoadCombinationId(i as u32),
                    name: name.into(),
                    display_only: name == "応力図",
                    terms,
                }
            })
            .collect();
        let mut app = App::default();
        assert!(app.load_model(model));
        app
    }

    #[test]
    fn 検定比図の期間と位置ごとに丸め前の支配項目を判定し未検定時は既知の超過だけを示す() {
        let app = portal();
        let mut bundle = ResultsBundle {
            check_all_combinations: true,
            design_rows: vec![
                row("長期", LoadTerm::Long, [0.3, 0.9, 0.5]),
                row("正", LoadTerm::Short, [0.7001, 0.3, 1.05]),
                row("応力図", LoadTerm::Short, [2.; 3]),
                row("負", LoadTerm::Short, [0.7002, 0.4, 0.8]),
            ],
            ..Default::default()
        };
        for (r, c) in bundle
            .design_rows
            .iter_mut()
            .zip(&app.core.model.combinations)
        {
            r.source = DesignLoad::Combination(c.id);
        }
        bundle.design_rows[2].status = CheckStatus::DisplayOnly;
        if let CheckStatus::Checked(f) = &mut bundle.design_rows[3].status {
            if let CheckOutcome::Checked(r) = &mut f.member_checks[0].positions[0].outcome {
                r.components[0].kind = CheckKind::Shear;
            }
        }
        let report = |b: &ResultsBundle| {
            super::super::ratio_preview::RatioPreview::from_batch(&app.core.model, b, vec![])
        };
        let v = report(&bundle);
        let id = ElemId(1);
        assert_eq!(v.long.members[&id].peak.ratio, Some(0.9));
        let m = &v.short.members[&id];
        assert_eq!(m.peak.ratio, Some(1.05));
        assert_eq!(m.peak.combination, "正");
        assert_eq!(m.stations[0].peak.item, "せん断");
        assert_eq!(m.stations[0].peak.combination, "負");
        assert_eq!(m.stations[0].cases.len(), 2);
        bundle.design_rows[3].status = CheckStatus::Failed("未計算".into());
        let v = report(&bundle);
        let m = &v.short.members[&id];
        assert_eq!(m.peak.verdict, "NG（未検定あり）");
        assert!(m.stations[0].peak.ratio.is_none());
        assert_eq!(m.stations[0].peak.verdict, "未検定");
        assert_eq!(v.short.failures, ["負　未計算"]);
    }

    #[test]
    fn 既存の一括断面検定を別の入力複製で実行し未保存物件の状態を保つ() {
        let app = portal();
        let v = app.ratio_preview_task()().unwrap();
        assert_eq!(v.long.combinations, ["長期"]);
        assert_eq!(v.short.combinations, ["正", "負"]);
        assert!(!v.long.members.is_empty());
        assert!(v.short.members.values().any(|m| m.stations.len() >= 3));
        assert!(app.core.scoped.results.is_none());
    }

    #[test]
    fn 計算実行の位置別記録がない検定は記録から検定比図を開く前に再計算を案内する() {
        let mut app = portal();
        app.run_static_all();
        assert!(app.current_design_results().is_some());
        assert!(app.recorded_ratios().is_err());
        assert_eq!(
            app.calculation_status(),
            crate::app::calculation::CalculationStatus::RecalculateDesign
        );
    }

    #[test]
    fn same_label_keeps_distinct_signed_sources_after_individual_and_batch_analysis() {
        let mut app = portal();
        app.core.model.combinations[1].name = "地震".into();
        app.core.model.combinations[3].name = "地震".into();
        app.run_combination(3);
        app.run_static_all();
        let b = app.current_design_results().unwrap();
        assert_eq!(b.combos.len(), 4);
        assert_eq!(b.check_name(Some(1)), "地震（ID 1）");
        assert_eq!(b.check_name(Some(3)), "地震（ID 3）");
        let key = ResultInputKey::Combo(app.core.model.combinations[1].id);
        let (_, recorded) = app.calculation_snapshot(&key).unwrap();
        assert_eq!(recorded.combinations[0].name, "地震");
        assert_eq!(
            b.design_load_terms(&app.core.model, Some(1))[2],
            (LoadCaseId(1), 1.0)
        );
        assert_eq!(
            b.design_load_terms(&app.core.model, Some(3))[2],
            (LoadCaseId(1), -1.0)
        );
        assert_eq!(
            b.design_rows[1].checks().unwrap().member_checks.len(),
            b.design_rows[3].checks().unwrap().member_checks.len()
        );
        assert!(app.select_check_detail(3));
        let id = sepika_core::ids::LoadCombinationId(3);
        let bundle = app.current_design_results().unwrap();
        assert_eq!(bundle.detail_id(), Some(id));
        assert_eq!(bundle.check_index(id), Ok(3));
        let csv = crate::summary::build_report_csv(&app);
        assert!(csv.contains("保存組合せ,combo:3,\"地震（ID 3）\""));
        assert_eq!(
            app.current_design_results().unwrap().detail_key(),
            Some(StaticKey::Combo(0))
        );
    }

    #[test]
    fn recorded_static_name_survives_display_renames_and_reopening() {
        use references::ReferenceTarget;

        let mut app = portal();
        app.run_static_all();
        let id = app.core.model.combinations[1].id;
        let key = ResultInputKey::Combo(id);
        let reference = app
            .recorded_target_result_reference(
                key.clone(),
                ReferenceTarget::Node(app.core.model.nodes[0].id),
                Default::default(),
            )
            .unwrap();
        app.pin_result_reference(reference);
        let check = |app: &App, label: &str| {
            let bundle = app.core.scoped.results.as_ref().unwrap();
            assert_eq!(bundle.combos[1].0, label);
            let fixed = &app.core.scoped.references.fixed_results[0];
            let input = app.recorded_result_input(fixed).unwrap();
            assert_eq!(input.model.combinations[0].name, "正");
            let (_, snapshot) = app.calculation_snapshot(&key).unwrap();
            assert_eq!(snapshot.combinations[0].name, "正");
        };
        check(&app, "正");
        for (name, label) in [("負", "負（ID 1）"), ("再変更", "再変更")] {
            assert!(
                app.apply_model_edit(Box::new(sepika_edit::SetCombinationTerms {
                    id,
                    name: name.into(),
                    terms: app.core.model.combinations[1].terms.clone(),
                }))
            );
            check(&app, label);
        }
        app.run_all_design_checks();
        assert_eq!(
            app.current_design_results().unwrap().check_name(Some(1)),
            "再変更"
        );
        let path = std::env::temp_dir().join(format!("sepika-name-{}.ovika", uuid::Uuid::new_v4()));
        app.save_project_to(path.clone());
        let mut loaded = App::default();
        loaded.open_project_from(path.clone());
        std::fs::remove_file(path).unwrap();
        check(&loaded, "再変更");
        assert!(loaded.current_design_results().is_some());
    }

    #[test]
    fn recorded_design_source_keeps_original_effective_terms_after_edit() {
        use references::{RecordedSettings, ReferenceTarget};
        for batch in [false, true] {
            let mut app = portal();
            app.core.model.combinations[3].name = "正".into();
            let combo = &mut app.core.model.combinations[1];
            let id = combo.id;
            combo.terms[2].1 = 0.25;
            combo.terms.push((LoadCaseId(1), 0.75));
            if batch {
                app.run_static_all();
                assert!(app.select_check_detail(1));
            } else {
                app.run_combination(1);
            }
            let reference = app
                .recorded_target_result_reference(
                    ResultInputKey::Design,
                    ReferenceTarget::Member(app.core.model.elements[0].id),
                    Default::default(),
                )
                .unwrap();
            assert!(
                app.apply_model_edit(Box::new(sepika_edit::SetCombinationTerms {
                    id,
                    name: "変更後".into(),
                    terms: app.core.model.combinations[3].terms.clone(),
                }))
            );
            assert!(app.current_design_results().is_none());
            let updated = app
                .calculation_snapshot(&ResultInputKey::Combo(id))
                .unwrap()
                .1;
            assert_eq!(updated.combinations[0].terms[2], (LoadCaseId(1), -1.));
            for input in [
                app.recorded_calculation_input(&ResultInputKey::Design)
                    .unwrap()
                    .1,
                app.recorded_result_input(&reference).unwrap(),
            ] {
                let RecordedSettings::Design {
                    source: Some((ResultInputKey::Combo(source_id), Some(source))),
                    ..
                } = input.settings
                else {
                    panic!("検定時の応力生成元がありません");
                };
                assert_eq!(source_id, id);
                let [original] = source.model.combinations.as_slice() else {
                    panic!("応力生成元の組合せは1件です");
                };
                assert_eq!(original.id, id);
                assert_eq!(original.terms.len(), 3);
                assert_eq!(original.terms[2], (LoadCaseId(1), 1.));
                assert_eq!(original.name, "正");
            }
        }
    }

    #[test]
    fn recorded_design_source_rejects_replaced_analysis_input() {
        let mut app = portal();
        app.run_static_all();
        assert!(app.select_check_detail(1));
        let key = ResultInputKey::Combo(app.core.model.combinations[1].id);
        app.core.model.sections[0].area *= 2.;
        let other = app.result_input(&key);
        let bundle = app.core.scoped.results.as_mut().unwrap();
        bundle.input_records.replace(key.clone(), other.into());
        let (_, input) = app
            .recorded_calculation_input(&ResultInputKey::Design)
            .unwrap();
        assert!(matches!(
            input.settings,
            references::RecordedSettings::Design {
                source: Some((source, None)), ..
            } if source == key
        ));
    }

    #[test]
    fn recheck_keeps_all_combinations_while_displaying_a_case() {
        let mut app = portal();
        app.run_static_all();
        let key = StaticKey::Case(StaticCaseKey::User(LoadCaseId(0)));
        assert!(app.select_displayed_result(key));
        app.run_design_check();
        assert_eq!(app.core.scoped.last_static, Some(key));
        let b = app.current_design_results().unwrap();
        assert_eq!(
            b.envelope(CheckScope::All, CheckRatioFilter::Max).included,
            3
        );
        app.run_linear_static(LoadCaseId(0));
        assert!(!app.current_design_results().unwrap().check_all_combinations);
        assert!(app.select_displayed_result(StaticKey::Combo(1)));
        let individual = app.current_design_results().unwrap();
        assert!(!individual.matches_check_view(app.core.scoped.last_static, false));
        assert!(individual.matches_check_view(Some(key), false));
        assert!(!app.selected_design_load_state().unwrap().combination);
        app.run_design_check();
        assert_eq!(
            app.current_design_results().unwrap().detail_key(),
            Some(key)
        );
    }

    fn portal_with_32_combinations() -> App {
        let mut app = portal();
        for i in 4..32 {
            let mut combo = app.core.model.combinations[i % 4].clone();
            combo.id = sepika_core::ids::LoadCombinationId(i as u32);
            app.core.model.combinations.push(combo);
        }
        app.run_static_all();
        app
    }

    #[test]
    #[ignore = "組合せ数を増やしたときの集計時間と入力の保存量を計測"]
    fn measure_batch_summary() {
        let app = portal_with_32_combinations();
        let b = app.current_design_results().unwrap();
        let (all, maxima) = batch_summary(&b.design_rows);
        assert_eq!(all.included, 24);
        for (row, max) in b.design_rows.iter().zip(maxima) {
            let single = b.envelope(
                CheckScope::Combination(row.combination_id().unwrap()),
                CheckRatioFilter::Max,
            );
            assert_eq!(single.overall.displayed(), max.displayed());
            assert_eq!(single.overall.verdict(), max.verdict());
        }
        let start = std::time::Instant::now();
        for _ in 0..200 {
            std::hint::black_box(b.envelope(CheckScope::All, CheckRatioFilter::Max));
            for row in &b.design_rows {
                std::hint::black_box(b.envelope(
                    CheckScope::Combination(row.combination_id().unwrap()),
                    CheckRatioFilter::Max,
                ));
            }
        }
        let separate = start.elapsed();
        let start = std::time::Instant::now();
        for _ in 0..200 {
            std::hint::black_box(batch_summary(&b.design_rows));
        }
        let batch = start.elapsed();
        let start = std::time::Instant::now();
        for _ in 0..200 {
            let mut maxima = Vec::with_capacity(b.design_rows.len());
            let overview = Envelope::batch_overview(&b.design_rows, |max| maxima.push(max));
            std::hint::black_box((overview, maxima));
        }
        eprintln!(
            "separate={separate:?} batch={batch:?} overview={:?} design={} source={}",
            start.elapsed(),
            b.unique_input(&ResultInputKey::Design).unwrap().len(),
            b.unique_input(&ResultInputKey::Combo(app.core.model.combinations[0].id))
                .unwrap()
                .len()
        );
    }

    #[test]
    #[ignore = "部材数を増やして見出しと部材・位置別の集約、項目別比較の時間を計測"]
    fn measure_large_batch_summary() {
        fn median(mut run: impl FnMut()) -> std::time::Duration {
            run();
            let mut times = [std::time::Duration::ZERO; 9];
            for elapsed in &mut times {
                let start = std::time::Instant::now();
                run();
                *elapsed = start.elapsed();
            }
            times.sort_unstable();
            times[times.len() / 2]
        }

        let app = portal_with_32_combinations();
        let original = &app.current_design_results().unwrap().design_rows;
        let (base, _) = batch_summary(original);
        for count in [300, 1200] {
            let mut rows = original.clone();
            for row in &mut rows {
                if let CheckStatus::Checked(frame) = &mut row.status {
                    frame.member_checks = frame
                        .member_checks
                        .iter()
                        .cycle()
                        .take(count)
                        .cloned()
                        .enumerate()
                        .map(|(i, mut member)| {
                            member.elem = ElemId(i as u32);
                            member
                        })
                        .collect();
                }
            }
            let overview = || {
                let mut maxima = Vec::with_capacity(rows.len());
                let total = Envelope::batch_overview(&rows, |max| maxima.push(max));
                (total, maxima)
            };
            let ((included, overall), maxima) = overview();
            let (details, per_row) = batch_summary(&rows);
            assert_eq!(included, 24);
            assert_eq!(details.positions.len(), count);
            assert_eq!(
                overall.governing.unwrap().component.ratio,
                base.overall.governing.unwrap().component.ratio
            );
            for (a, b) in maxima
                .iter()
                .zip(&per_row)
                .chain([(&overall, &details.overall)])
            {
                assert_eq!(a.displayed(), b.displayed());
                assert_eq!(a.verdict(), b.verdict());
                assert_eq!(a.governing.map(|g| g.index), b.governing.map(|g| g.index));
            }
            let id = ElemId(count as u32 - 1);
            assert_eq!(
                compare_positions(&rows, id).len(),
                details.positions[&id].len()
            );
            let header = median(|| {
                std::hint::black_box(overview());
            });
            let detail = median(|| {
                std::hint::black_box(envelope(
                    &rows,
                    true,
                    CheckScope::All,
                    CheckRatioFilter::Max,
                ));
            });
            let item = median(|| {
                std::hint::black_box(compare_positions(&rows, id));
            });
            eprintln!("members={count} positions={} max={} header={header:?} details={detail:?} one_member={item:?}",
                details.positions.values().map(|p| p.len()).sum::<usize>(), overall.governing.unwrap().component.ratio);
        }
    }

    #[test]
    fn edited_combinations_reuse_verified_cases_and_keep_their_run_ids() {
        let mut app = portal();
        app.run_static_all();
        let saved_runs = |app: &App| {
            app.core
                .scoped
                .results
                .as_ref()
                .unwrap()
                .reference_runs
                .iter()
                .filter(|(k, _)| matches!(k, ResultInputKey::Static(_)))
                .cloned()
                .collect::<Vec<_>>()
        };
        let runs = saved_runs(&app);
        let original = app.current_design_results().unwrap().reference_runs.clone();
        let mut combo = app.core.model.combinations[1].clone();
        combo.name = "手入力".into();
        assert!(app.apply_model_edit(Box::new(sepika_edit::AddCombination { combo })));
        assert!(!app.core.scoped.staleness.results_stale);
        app.run_all_design_checks();
        assert_eq!(app.current_design_results().unwrap().design_rows.len(), 5);
        let mut changed = app.core.model.combinations[4].clone();
        let changed_key = ResultInputKey::Combo(changed.id);
        let added_run = app
            .current_design_results()
            .unwrap()
            .reference_runs
            .iter()
            .find(|(key, _)| key == &changed_key)
            .unwrap()
            .clone();
        changed.terms[2].1 = -1.;
        assert!(
            app.apply_model_edit(Box::new(sepika_edit::SetCombinationTerms {
                id: changed.id,
                name: changed.name,
                terms: changed.terms
            }))
        );
        app.run_design_check();
        let b = app.current_design_results().unwrap();
        for run in original
            .iter()
            .filter(|(k, _)| matches!(k, ResultInputKey::Combo(_)))
        {
            assert!(b.reference_runs.contains(run));
        }
        assert!(!b.reference_runs.contains(&added_run));
        let shared = b.unique_input(&changed_key).unwrap();
        for (key, input) in b
            .input_records
            .iter()
            .filter(|(key, _)| matches!(key, ResultInputKey::Static(_) | ResultInputKey::Combo(_)))
        {
            assert!(std::sync::Arc::ptr_eq(shared, input), "{key:?}");
        }
        let snapshot = app.calculation_snapshot(&changed_key).unwrap().1;
        assert_eq!(snapshot.combinations.len(), 1);
        assert_eq!(
            snapshot.combinations[0].terms,
            app.core.model.combinations[4].terms
        );
        assert_eq!(
            b.design_load_terms(&app.core.model, Some(4))[2],
            (LoadCaseId(1), -1.)
        );
        assert_eq!(
            b.combo_response(4).unwrap().member_forces,
            b.combo_response(3).unwrap().member_forces
        );
        app.undo_action();
        app.run_design_check();
        assert_eq!(
            app.current_design_results()
                .unwrap()
                .design_load_terms(&app.core.model, Some(4))[2],
            (LoadCaseId(1), 1.)
        );
        assert_eq!(saved_runs(&app), runs);
        app.core.model.sections[0].area *= 2.;
        assert!(app.design_case_response(LoadCaseId(0)).is_err());
    }

    #[test]
    fn batch_reuses_signed_checks_after_switch_save_and_reopen() {
        let mut app = portal();
        app.run_static_all();
        let b = app.current_design_results().unwrap();
        assert_eq!(b.design_rows.len(), 4);
        assert!(matches!(b.design_rows[2].status, CheckStatus::DisplayOnly));
        assert_eq!(
            b.envelope(CheckScope::All, CheckRatioFilter::Max).included,
            3
        );
        let runs = b.reference_runs.clone();
        for i in [0, 1, 3] {
            let mut individual = portal();
            individual.run_combination(i);
            let expected = individual.current_design_results().unwrap();
            assert!(app.select_displayed_result(StaticKey::Combo(i)));
            let b = app.current_design_results().unwrap();
            assert_eq!(b.detail_index, Some(i));
            assert_eq!(
                b.design_load_terms(&app.core.model, Some(i)),
                expected.design_load_terms(&individual.core.model, None)
            );
            assert!(!b.member_checks.is_empty());
            assert_eq!(
                rmp_serde::to_vec_named(&b.member_checks).unwrap(),
                rmp_serde::to_vec_named(&expected.member_checks).unwrap()
            );
            assert_eq!(runs, b.reference_runs);
        }
        assert!(app.select_displayed_result(StaticKey::Combo(2)));
        let csv = crate::summary::build_report_csv(&app);
        assert!(csv.contains("[全組合せの最大検定比]") && csv.contains("表示専用"));
        let overall: Vec<_> = csv
            .lines()
            .filter_map(|line| line.split_once(",\"主架構全体\","))
            .collect();
        assert_eq!(
            overall.iter().map(|(scope, _)| *scope).collect::<Vec<_>>(),
            ["全組合せ", "長期", "短期"]
        );
        assert!(overall[1].1.contains(",\"長期\","));
        assert!(overall[2].1.contains(",\"正\",") || overall[2].1.contains(",\"負\","));
        let path =
            std::env::temp_dir().join(format!("sepika-batch-{}.ovika", uuid::Uuid::new_v4()));
        app.save_project_to(path.clone());
        let mut loaded = App::default();
        loaded.open_project_from(path.clone());
        std::fs::remove_file(path).unwrap();
        assert!(
            loaded.require_design_input().is_ok(),
            "{:?}",
            loaded.require_design_input()
        );
        assert_eq!(csv, crate::summary::build_report_csv(&loaded));
        assert!(
            loaded.apply_model_edit(Box::new(sepika_edit::SetCombinationDisplayOnly {
                index: 0,
                display_only: true
            }))
        );
        assert!(loaded.require_design_input().is_err());
        assert!(loaded.require_selected_static_input().is_ok());
        loaded.run_all_design_checks();
        assert_eq!(
            loaded
                .current_design_results()
                .unwrap()
                .envelope(CheckScope::All, CheckRatioFilter::Max)
                .included,
            2
        );
    }
}
