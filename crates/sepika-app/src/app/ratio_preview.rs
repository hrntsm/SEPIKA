//! 一括断面検定の主架構部材を荷重期間別に参照する。
use super::{
    combination_label,
    design_batch::{CheckTarget, Maximum},
    App, CheckPositionLabels, CheckScope, CheckStatus, DesignSettings, ResultsBundle,
};
use sepika_core::diagnostic::DiagSeverity;
use sepika_core::{ids::ElemId, model::Model};
use sepika_design_jp::{CheckOutcome, CheckRatioFilter, CutSide};
use sepika_job::member_design::GirderCuts;
use std::collections::BTreeMap;

#[derive(Debug)]
pub struct RatioPreview {
    pub long: PeriodChecks,
    pub short: PeriodChecks,
    pub notices: Vec<(DiagSeverity, String)>,
}

#[derive(Debug)]
pub struct PeriodChecks {
    pub combinations: Vec<String>,
    pub failures: Vec<String>,
    pub members: BTreeMap<ElemId, MemberRatios>,
}

#[derive(Debug)]
pub struct MemberRatios {
    pub peak: Reading,
    pub stations: Vec<Station>,
}

#[derive(Debug)]
pub struct Station {
    /// 実材軸の i 端からの位置（0～1）。検定済みの位置だけを記録する。
    pub xi: f64,
    pub label: String,
    pub peak: Reading,
    pub cases: Vec<Reading>,
}

#[derive(Debug)]
pub struct Reading {
    pub ratio: Option<f64>,
    pub verdict: &'static str,
    pub incomplete: bool,
    pub combination: String,
    pub item: &'static str,
    pub detail: String,
    pub xi: Option<f64>,
    /// 取付点の組合せ別の局所 [Mx, My, Mz] [N·mm]。i 端側、j 端側の順。
    pub moment_sides_nmm: Option<[[f64; 3]; 2]>,
    /// 取付点の組合せ別の局所 [N,Qy,Qz] [N]。i 端側、j 端側の順。
    pub force_sides_n: Option<[[f64; 3]; 2]>,
}

impl Reading {
    fn from_maximum(top: Maximum<'_>, names: &[String]) -> Self {
        let ratio = top.displayed().map(|(value, _)| value);
        let best = top.governing.filter(|_| ratio.is_some());
        let mut result = Self {
            ratio,
            verdict: top.verdict(),
            incomplete: top.incomplete,
            combination: String::new(),
            item: "",
            detail: String::new(),
            xi: None,
            moment_sides_nmm: None,
            force_sides_n: None,
        };
        if let Some(g) = best {
            result.combination = g.index.map_or_else(String::new, |i| names[i].clone());
            result.item = g.component.kind.label();
            result.xi = g.position.map(|p| p.xi);
            let side = match g.component.section.as_ref().map(|s| s.side) {
                Some(CutSide::I) => "i端側　",
                Some(CutSide::J) => "j端側　",
                _ => "",
            };
            result.detail = format!("{side}{}", g.component.detail);
        }
        result
    }
}

impl PeriodChecks {
    fn collect(
        bundle: &ResultsBundle,
        labels: &CheckPositionLabels<'_>,
        names: &[String],
        scope: CheckScope,
        cuts: &GirderCuts,
    ) -> Self {
        let env = bundle.envelope(scope, CheckRatioFilter::Max);
        let mut members = BTreeMap::new();
        for (&target, &top) in &env.targets {
            let CheckTarget::Member(id) = target else {
                continue;
            };
            let stations = env
                .positions
                .get(&id)
                .into_iter()
                .flatten()
                .map(|(&bits, &peak)| {
                    let xi = f64::from_bits(bits);
                    Station {
                        xi,
                        label: labels.display(id, xi),
                        peak: Reading::from_maximum(peak, names),
                        cases: Vec::new(),
                    }
                })
                .collect();
            members.insert(
                id,
                MemberRatios {
                    peak: Reading::from_maximum(top, names),
                    stations,
                },
            );
        }
        let mut combinations = Vec::new();
        let mut failures = Vec::new();
        for (index, row) in bundle
            .design_rows
            .iter()
            .enumerate()
            .filter(|(_, r)| scope.includes(r))
        {
            let name = &names[index];
            combinations.push(name.clone());
            if let CheckStatus::Failed(reason) = &row.status {
                failures.push(format!("{name}　{reason}"));
                continue;
            }
            if row.state.is_none() {
                failures.push(format!("{name}　荷重期間が未判定です"));
                continue;
            }
            let Some(id) = row.combination_id() else {
                continue;
            };
            let single = bundle.envelope(CheckScope::Combination(id), CheckRatioFilter::Max);
            for (&elem, positions) in &single.positions {
                let Some(member) = members.get_mut(&elem) else {
                    continue;
                };
                for station in &mut member.stations {
                    if let Some(&peak) = positions.get(&station.xi.to_bits()) {
                        let mut reading = Reading::from_maximum(peak, names);
                        reading.combination.clone_from(name);
                        let cut = cuts
                            .get(&id)
                            .and_then(|members| members.get(&elem))
                            .and_then(|points| points.iter().find(|p| p.xi == station.xi));
                        reading.moment_sides_nmm = cut.map(|p| [p.i_nmm, p.j_nmm]);
                        reading.force_sides_n = cut.map(|p| p.force_sides_n);
                        station.cases.push(reading);
                    }
                }
            }
            if let Some(frame) = row.checks() {
                for m in &frame.member_checks {
                    let Some(member) = members.get_mut(&m.elem) else {
                        continue;
                    };
                    for p in &m.positions {
                        if let CheckOutcome::Skipped { reason } = &p.outcome {
                            if let Some(case) = member
                                .stations
                                .iter_mut()
                                .find(|s| s.xi == p.xi)
                                .and_then(|s| s.cases.last_mut())
                                .filter(|c| c.combination == *name)
                            {
                                if !case.detail.is_empty() {
                                    case.detail.push('　');
                                }
                                case.detail.push_str(reason);
                            }
                        }
                    }
                }
            }
        }
        Self {
            members,
            combinations,
            failures,
        }
    }
}

impl App {
    /// 使用中の小梁符号に標準摩擦面の高力ボルト条件を設定する編集。径・面数・片端本数を確認する。
    pub fn beam_bolt_edit(
        &self,
        symbol: &str,
        input: sepika_core::model::SecondaryBeamBoltConnection,
    ) -> Result<sepika_edit::SetSecondaryBeamBolts, String> {
        let model = &self.core.model;
        if !model.beams().any(|b| {
            b.section
                .and_then(|id| model.section(id))
                .is_some_and(|s| s.name == symbol)
        }) {
            return Err(format!("使用中の小梁符号「{symbol}」がありません"));
        }
        if input.count == 0 {
            return Err("小梁端部の高力ボルトは片端1本以上を指定してください".into());
        }
        sepika_design_jp::floor_bolt::allowable_bolt_shear(&input)?;
        Ok(sepika_edit::SetSecondaryBeamBolts {
            symbol: symbol.into(),
            input: Some(input),
        })
    }

    /// 現入力と解析・設計条件の複製で一括静的解析と断面検定を実行する。保存結果は更新しない。
    pub fn ratio_preview_task(
        &self,
    ) -> impl FnOnce() -> Result<RatioPreview, String> + Send + 'static {
        let model = self.core.model.clone();
        let analysis = self.core.analysis_cfg;
        let settings = DesignSettings::capture(&self.core);
        move || {
            if !model.combinations.iter().any(|c| !c.display_only) {
                return Err("断面検定の対象となる荷重組合せがありません".into());
            }
            let split = !model.frame_connections.is_empty()
                && model
                    .linear_frame_topology()?
                    .segments
                    .values()
                    .any(|parts| parts.len() > 1);
            if split
                || !model.girder_runs.is_empty()
                || !model.elastic_members.is_empty()
                || model.has_column_base_springs()
                || model.needs_wall_segments()
                || !model.edge_slabs.is_empty()
                || !model.resolve_girder_profiles()?.is_empty()
                || (model.beams().next().is_some()
                    && model.wall_plates.is_empty()
                    && !model
                        .elements
                        .iter()
                        .any(|e| e.kind == sepika_core::model::ElementKind::Wall))
            {
                let run = sepika_job::member_design::check_girders(&model, &analysis)?;
                let bundle = ResultsBundle {
                    design_rows: run.rows,
                    check_all_combinations: true,
                    ..Default::default()
                };
                let notices = run
                    .notices
                    .into_iter()
                    .map(|d| (d.severity, d.message))
                    .chain(
                        run.support_errors
                            .into_iter()
                            .map(|msg| (DiagSeverity::Error, msg)),
                    )
                    .collect();
                let mut preview =
                    RatioPreview::with_cuts(&run.prepared, &bundle, notices, &run.cuts);
                for period in [&mut preview.long, &mut preview.short] {
                    for (id, points) in &run.attachments {
                        let Some(member) = period.members.get_mut(id) else {
                            continue;
                        };
                        let length_mm = run
                            .prepared
                            .member_length(&run.prepared.elements[id.index()]);
                        for station in &mut member.stations {
                            if points.contains(&station.xi) {
                                station.label = if run.prepared.elements[id.index()].kind
                                    == sepika_core::model::ElementKind::Brace
                                {
                                    format!("交差 {:.0} mm", station.xi * length_mm)
                                } else if station.xi == 0.5 {
                                    "中央・取付".into()
                                } else {
                                    format!("取付 {:.0} mm", station.xi * length_mm)
                                };
                            }
                        }
                    }
                }
                return Ok(preview);
            }
            model.check_frame_analysis()?;
            let mut app = Box::<App>::default();
            if !app.load_model(model) {
                return Err(app
                    .core
                    .scoped
                    .last_error
                    .take()
                    .unwrap_or_else(|| "建物モデルを読み込めません".into()));
            }
            app.core.analysis_cfg = analysis;
            settings.apply(&mut app.core);
            app.run_static_all();
            let scoped = &app.core.scoped;
            app.require_design_input()
                .map_err(|e| scoped.last_error.clone().unwrap_or(e))?;
            let bundle = scoped.results.as_ref().ok_or("断面検定結果がありません")?;
            if !bundle.check_all_combinations || scoped.staleness.design_stale {
                return Err("一括断面検定結果が無効です".into());
            }
            Ok(RatioPreview::from_batch(
                &app.core.model,
                bundle,
                scoped
                    .last_error
                    .iter()
                    .cloned()
                    .map(|msg| (DiagSeverity::Error, msg))
                    .chain(
                        scoped
                            .last_notice
                            .iter()
                            .cloned()
                            .map(|msg| (DiagSeverity::Warning, msg)),
                    )
                    .collect(),
            ))
        }
    }
}

impl RatioPreview {
    pub(super) fn from_batch(
        model: &Model,
        bundle: &ResultsBundle,
        notices: Vec<(DiagSeverity, String)>,
    ) -> Self {
        Self::with_cuts(model, bundle, notices, &GirderCuts::new())
    }

    fn with_cuts(
        model: &Model,
        bundle: &ResultsBundle,
        notices: Vec<(DiagSeverity, String)>,
        cuts: &GirderCuts,
    ) -> Self {
        let names = model
            .combinations
            .iter()
            .map(|combo| combination_label(model, combo).into_owned())
            .collect::<Vec<_>>();
        let labels = CheckPositionLabels::new(model);
        let period = |scope| PeriodChecks::collect(bundle, &labels, &names, scope, cuts);
        Self {
            long: period(CheckScope::Long),
            short: period(CheckScope::Short),
            notices,
        }
    }
}
