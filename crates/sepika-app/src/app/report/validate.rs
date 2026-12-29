use super::*;
use std::collections::HashSet;

impl Report<'_> {
    pub(super) fn validate(&self) -> Result<(), String> {
        let mut sources = HashSet::new();
        let finite = |id: &str, values: &[Option<f64>]| {
            if values.iter().flatten().all(|v| v.is_finite()) {
                Ok(())
            } else {
                Err(format!("根拠 {id} に非有限値があります"))
            }
        };
        for s in &self.sources {
            if !self.inputs.contains_key(&s.snapshot_id)
                || s.upstream.iter().any(|id| !sources.contains(id))
                || s.terms.iter().any(|t| !s.upstream.contains(&t.source_id))
                || !sources.insert(&s.id)
            {
                return Err(format!("実行記録 {} の参照が不正です", s.id));
            }
        }
        let refs = self
            .checks
            .source_id
            .iter()
            .chain(
                self.checks
                    .loads
                    .iter()
                    .filter_map(|l| l.source_id.as_ref()),
            )
            .chain(self.drift.iter().filter_map(|r| r.source_id.as_ref()))
            .chain(self.analysis.iter().map(|a| &a.source_id))
            .chain(&self.metrics.sources)
            .chain(
                self.holding
                    .iter()
                    .filter_map(|h| h.record)
                    .flat_map(|r| &r.sources),
            );
        for id in refs {
            if !sources.contains(id) {
                return Err(format!("実行記録 {id} がありません"));
            }
        }
        let mut ids = HashSet::new();
        let mut evidence = |id: &str, method: Option<&str>| {
            if id.is_empty() || !ids.insert(id.to_owned()) {
                return Err(format!("根拠IDが空または重複しています　{id}"));
            }
            if method.is_some_and(|m| !self.methods["methods"][m].is_object()) {
                return Err(format!("根拠 {id} の方法が未定義です"));
            }
            Ok(())
        };
        if let Some(p) = self.preparation {
            for w in &p.stories {
                finite(
                    &w.name,
                    &[
                        Some(w.elevation),
                        Some(w.height),
                        Some(w.weight),
                        w.calculated_weight,
                        Some(w.cumulative_weight),
                    ],
                )?;
                for wall in &w.wall_weights {
                    finite(
                        &w.name,
                        &[
                            wall.total.design_n,
                            wall.band.design_n,
                            wall.center_xy_mm[0],
                            wall.center_xy_mm[1],
                        ]
                        .map(Some),
                    )?;
                }
            }
            for w in &p.load_cases {
                finite(&w.name, &w.sum_force.map(Some))?;
            }
            for w in &p.beam_upstands {
                finite(
                    "梁の嵩上げ",
                    &[
                        w.interval_mm[0],
                        w.interval_mm[1],
                        w.width_mm,
                        w.volume_mm3,
                        w.design_unit_weight_n_per_mm3,
                        w.design_weight_n,
                    ]
                    .map(Some),
                )?;
            }
            for w in &p.slab_loads {
                finite(
                    "床板の固定荷重",
                    &[w.self_weight_n_per_mm2, Some(w.finish_n_per_mm2)],
                )?;
                if let Some(live) = w.live_n_per_mm2 {
                    finite("床板の積載荷重", &live.map(Some))?;
                }
            }
            for w in &p.girder_self_weights {
                finite(
                    "梁自重",
                    &[Some(w.body_weight_n), Some(w.slab_overlap_weight_n)],
                )?;
            }
            if let Some(s) = &p.seismic {
                finite(
                    "準備計算の地震力",
                    &[s.t, s.tc, s.rt, s.z, s.c0, s.base_shear].map(Some),
                )?;
                for v in &s.rows {
                    finite(
                        &v.name,
                        &[
                            v.weight,
                            v.cumulative_weight,
                            v.alpha,
                            v.ai,
                            v.ci,
                            v.qi,
                            v.pi,
                        ]
                        .map(Some),
                    )?;
                }
            }
        }
        for a in &self.analysis {
            for w in a.wall_shares {
                finite(&a.evidence_id, &[Some(w.bottom_sl_mm)])?;
                if let Ok(v) = &w.result {
                    finite(&a.evidence_id, &[v.total_n, v.wall_n, v.ratio].map(Some))?;
                    let mut elements = HashSet::new();
                    for member in &v.members {
                        finite(&a.evidence_id, &[Some(member.shear_n), Some(member.ratio)])?;
                        if !elements.insert(member.element) {
                            return Err(format!(
                                "{} 層内の分担部材が重複しています",
                                a.evidence_id
                            ));
                        }
                    }
                }
            }
            evidence(&a.evidence_id, None)?;
            let mut nodes = HashSet::new();
            let mut ids = HashSet::new();
            if a.displacements.iter().flatten().any(|v| !v.is_finite())
                || a.members.iter().any(|(id, m)| {
                    !ids.insert(id)
                        || m.at
                            .iter()
                            .any(|(xi, v)| !xi.is_finite() || v.iter().any(|v| !v.is_finite()))
                })
                || a.peaks.iter().flatten().any(|v| !v.is_finite())
                || a.reactions.as_ref().is_some_and(|r| {
                    r.total_n.iter().any(|v| !v.is_finite())
                        || r.nodes.iter().any(|(id, row)| {
                            !nodes.insert(id)
                                || id.index() >= a.displacements.len()
                                || row.iter().any(|v| !v.is_finite())
                        })
                })
            {
                return Err(format!("応力解析 {} の節点・部材・数値が不正です", a.label));
            }
        }
        for row in &self.drift {
            finite(
                &row.evidence_id,
                &[row.angle, row.height_mm, row.limit, row.displacement_mm],
            )?;
            evidence(&row.evidence_id, Some(row.method_id))?;
        }
        for row in &self.metrics.rows {
            let m = &row.metric;
            finite(
                &row.evidence_id,
                &[
                    Some(m.height_mm),
                    m.rs.as_ref().ok().copied(),
                    m.re.as_ref().ok().copied(),
                    m.re_reference,
                    m.fes.as_ref().ok().copied(),
                ],
            )?;
            if let Some(factors) = m.factors {
                finite(&row.evidence_id, &factors.map(Some))?;
            }
            if let Some(b) = &m.rs_basis {
                for v in &b.cases {
                    finite(
                        &row.evidence_id,
                        &[v.displacement_mm, v.relative, v.mean, v.rs].map(Some),
                    )?;
                }
            }
            if m.rs_cases.iter().flatten().any(|v| !v.is_finite()) {
                return Err(format!("雑壁条件別の剛性率が不正です　{}", row.evidence_id));
            }
            let check_center =
                |gravity: [f64; 2],
                 center: [f64; 2],
                 e: &sepika_design_jp::secondary::eccentricity::Eccentricity| {
                    finite(
                        &row.evidence_id,
                        &[
                            Some(gravity[0]),
                            Some(gravity[1]),
                            Some(center[0]),
                            Some(center[1]),
                            Some(e.ex),
                            Some(e.ey),
                            Some(e.rex),
                            Some(e.rey),
                            Some(e.kr),
                            e.re_x.as_ref().ok().copied(),
                            e.re_y.as_ref().ok().copied(),
                        ],
                    )
                };
            if let Some(cases) = &m.rigidity_cases {
                for case in [&cases.bare, &cases.added] {
                    finite(&row.evidence_id, &case.stiffness_n_per_mm.map(Some))?;
                    check_center(cases.gravity_mm, case.center_mm, &case.eccentricity)?;
                }
            }
            if let Some(floor) = &m.rigid_floor {
                check_center(floor.gravity_mm, floor.center_mm, &floor.eccentricity)?;
            }
            evidence(&row.evidence_id, Some(self.metrics.method_id))?;
        }
        for row in &self.holding {
            if let Some(r) = row.record {
                evidence(&r.evidence_id, Some(row.method_id))?;
                if let Some(e) = &r.details.evaluation {
                    use sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose;
                    if let Some(history) = &e.history {
                        validate_history(e, history)
                            .map_err(|reason| format!("{reason}　{}", r.evidence_id))?;
                    }
                    for group in &e.groups {
                        if let Ok((_, ds)) = group.candidate {
                            finite(&r.evidence_id, &[Some(ds)])?;
                        }
                    }
                    for l in &e.layers {
                        if let Ok((_, c)) = &l.comparison {
                            if let Some(factors) = c.shape.factors {
                                finite(&r.evidence_id, &factors.map(Some))?;
                            }
                            finite(
                                &r.evidence_id,
                                &[
                                    Some(c.qu_n),
                                    Some(c.qun_n),
                                    Some(c.qud_n),
                                    Some(c.ds),
                                    Some(c.shape.fes()),
                                ],
                            )?;
                        }
                    }
                    for (p, purpose) in [
                        (&e.ds, EvaluationPurpose::Ds),
                        (&e.capacity, EvaluationPurpose::HoldingCapacity),
                    ] {
                        if p.purpose != purpose
                            || p.run_id.is_empty()
                            || p.load_factor.is_some_and(|v| !v.is_finite())
                            || p.cuts.iter().flatten().any(|cut| {
                                cut.layer == usize::MAX
                                    || !cut.elevation_mm.is_finite()
                                    || cut.forces.iter().any(|f| !f.force_n.is_finite())
                            })
                            || p.member_capacities_n.iter().any(|(_, v)| !v.is_finite())
                            || p.hinges.iter().any(|h| {
                                h.step != p.step
                                    || !(0.0..=1.0).contains(&h.pos)
                                    || !h.ductility.is_finite()
                            })
                            || p.earlier_hinges.iter().flatten().any(|h| {
                                h.step >= p.step
                                    || !(0.0..=1.0).contains(&h.pos)
                                    || !h.ductility.is_finite()
                            })
                            || p.forces.iter().flatten().any(|v| {
                                [
                                    v.qu_n,
                                    v.wall_n,
                                    v.brace_n,
                                    v.frame_n,
                                    v.support_n,
                                    v.residual_n,
                                    v.tolerance_n,
                                    v.beta_u,
                                ]
                                .iter()
                                .any(|x| !x.is_finite())
                                    || !v.external_n.is_finite()
                                    || !v.reference_n.is_finite()
                                    || v.layer == usize::MAX
                            })
                            || p.members.iter().any(|m| {
                                m.member_section_forces
                                    .iter()
                                    .flatten()
                                    .flatten()
                                    .any(|v| !v.is_finite())
                                    || [m.axial, m.shear_strong, m.shear_weak, m.m_strong, m.m_weak]
                                        .iter()
                                        .any(|v| !v.is_finite())
                            })
                            || p.conditions.push_sign != row.sign
                            || p.conditions.push_dir != row.direction
                        {
                            return Err(format!("評価点の参照が不正です　{}", r.evidence_id));
                        }
                    }
                }
            }
        }
        for l in &self.checks.loads {
            for row in l.column_beam_ratios {
                if let Ok(v) = row.result {
                    finite(
                        "柱梁耐力比",
                        &[v.columns_nmm, v.denominator_nmm, v.lower_limit, v.ratio()].map(Some),
                    )?;
                }
            }
            for s in l.route_two_stories {
                finite("ルート2割増し", &[s.total_n, s.brace_n, s.factor].map(Some))?;
            }
        }
        for (_, s) in self.checks.slabs {
            if let Ok(f) = &s.flexure {
                finite("床板の内法", &f.clear_spans_mm.map(Some))?;
                for v in &f.checks {
                    finite(
                        "床配筋の長期曲げ",
                        &[
                            v.moment_nmm_per_mm,
                            v.depth_mm,
                            v.required_mm2_per_m,
                            v.provided_mm2_per_m,
                            v.ratio,
                        ]
                        .map(Some),
                    )?;
                }
            }
            if let Some(b) = &s.basis {
                finite(
                    "床板の検定条件",
                    &[b.moment_coef, b.cover_mm, b.ft_rebar_mpa, b.j_ratio].map(Some),
                )?;
            }
            finite(
                "床板",
                &[
                    s.span,
                    s.w,
                    s.thickness,
                    s.effective_depth,
                    s.moment,
                    s.as_req_per_m,
                ]
                .map(Some),
            )?;
        }
        for (_, _, s) in self.checks.secondary_members {
            if let Some(t) = &s.transfer {
                finite("小梁反力", &t.reactions_n.map(Some))?;
                for p in t.endpoints_mm {
                    finite("小梁端部", &p.map(Some))?;
                }
            }
            finite("たわみ制限", &[s.deflection_limit_denom])?;
            if s.forces_available() && s.post.is_none() {
                finite(
                    "小梁",
                    &[
                        s.span,
                        s.w,
                        s.m_max,
                        s.q_max,
                        s.sigma,
                        s.sigma_allow,
                        s.deflection,
                        s.deflection_span_ratio,
                        s.deflection_ratio,
                        s.bending_ratio,
                    ]
                    .map(Some),
                )?;
            }
        }
        for p in &self.checks.positions {
            if p.duration_peak
                .is_some_and(|peak| peak.component >= p.components.len())
            {
                return Err(format!(
                    "荷重期間別の最大検定項目がありません　{}",
                    p.evidence_id
                ));
            }
            finite(&p.evidence_id, &[Some(p.xi), p.ratio])?;
            evidence(&p.evidence_id, None)?;
            for c in &p.components {
                finite(&c.evidence_id, &[c.ratio])?;
                evidence(&c.evidence_id, Some(c.method_id))?;
            }
        }
        for row in &self.checks.additional {
            finite(&row.record.evidence_id, &[row.record.ratio])?;
            evidence(&row.record.evidence_id, Some(row.method_id))?;
        }
        Ok(())
    }
}

fn validate_history(
    e: &sepika_job::holding::HoldingEvidence,
    h: &sepika_job::holding::HoldingHistory,
) -> Result<(), &'static str> {
    let mut members = HashSet::new();
    if h.members_mm
        .iter()
        .any(|(id, points)| !members.insert(id) || points.iter().flatten().any(|v| !v.is_finite()))
        || h.layers
            .iter()
            .any(|(_, levels)| levels.iter().any(|v| !v.is_finite()))
    {
        return Err("増分解析の部材・階の座標が不正です");
    }
    let mut runs = HashSet::from([&e.ds.run_id, &e.capacity.run_id]);
    for series in &h.series {
        if !runs.remove(&series.run_id) {
            return Err("応答履歴の実行IDが評価点と不一致または重複しています");
        }
        let mut previous = None;
        for step in &series.steps {
            if previous.is_some_and(|p| p >= step.step)
                || !step.roof_mm.is_finite()
                || !step.base_n.is_finite()
                || step.stories.len() != h.layers.len()
                || step.stories.iter().any(|s| {
                    [s.angle_rad, s.shear_n]
                        .into_iter()
                        .flatten()
                        .any(|v| !v.is_finite())
                })
            {
                return Err("確定ステップの順序・層数・応答が不正です");
            }
            previous = Some(step.step);
        }
    }
    if !runs.is_empty() {
        return Err("評価点と対応する実行が応答履歴にありません");
    }
    Ok(())
}
