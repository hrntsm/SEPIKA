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
        let methods: serde_json::Value =
            serde_json::from_str(include_str!("methods.json")).map_err(|e| e.to_string())?;
        let mut ids = HashSet::new();
        let mut evidence = |id: &str, method: Option<&str>| {
            if id.is_empty() || !ids.insert(id.to_owned()) {
                return Err(format!("根拠IDが空または重複しています　{id}"));
            }
            if method.is_some_and(|m| !methods["methods"][m].is_object()) {
                return Err(format!("根拠 {id} の方法が未定義です"));
            }
            Ok(())
        };
        for a in &self.analysis {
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
                    m.rs.as_ref().ok().copied(),
                    m.re.as_ref().ok().copied(),
                    m.re_reference,
                    m.fes.as_ref().ok().copied(),
                ],
            )?;
            evidence(&row.evidence_id, Some(self.metrics.method_id))?;
        }
        for row in &self.holding {
            if let Some(r) = row.record {
                evidence(&r.evidence_id, Some(row.method_id))?;
                if let Some(e) = &r.details.evaluation {
                    use sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose;
                    for l in &e.layers {
                        if let Ok((_, c)) = &l.comparison {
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
                            || p.hinges.iter().any(|h| h.step != p.step)
                            || p.conditions.push_sign != row.sign
                            || p.conditions.push_dir != row.direction
                        {
                            return Err(format!("評価点の参照が不正です　{}", r.evidence_id));
                        }
                    }
                }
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
