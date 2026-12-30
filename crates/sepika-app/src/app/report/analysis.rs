//! 静的解析の実行と入力版が一致する、確定済みの応答だけを借りる。
use super::*;
use sepika_core::{
    ids::ElemId,
    model::{AxisGroup, LoadCaseKind},
};
use sepika_element::frame::beam::MemberForces;
use sepika_solver::statics::linear::{
    GirderColumnFaceEnds, RcColumnFaceEnds, SteelPanelColumnFaceForce, SupportReactions,
};

#[derive(Serialize)]
pub(super) struct Analysis<'a> {
    pub evidence_id: String,
    pub source_id: String,
    pub snapshot_id: String,
    pub key: ResultInputKey,
    pub label: String,
    pub peaks: Option<[f64; 6]>,
    #[serde(skip)]
    pub axes: &'a [AxisGroup],
    pub displacements: &'a [[f64; 6]],
    pub members: &'a [(ElemId, MemberForces)],
    pub girder_faces: &'a [(ElemId, GirderColumnFaceEnds)],
    pub column_faces: &'a [(ElemId, RcColumnFaceEnds)],
    pub panel_faces: &'a [SteelPanelColumnFaceForce],
    pub wall_shares: &'a [sepika_solver::statics::linear::StoryWallShare],
    pub reactions: Option<SupportReactions>,
    pub gaps: Vec<String>,
    pub cuts: Vec<Cut<'a>>,
}

#[derive(Serialize)]
pub(super) struct Cut<'a> {
    pub design_run: &'a str,
    pub member: ElemId,
    #[serde(flatten)]
    pub point: &'a sepika_job::member_design::GirderCut,
}

impl Analysis<'_> {
    pub fn member_id(&self, id: ElemId) -> String {
        format!("{}-member-{}", self.evidence_id, id.0)
    }
    pub fn displacement_id(&self, i: usize) -> String {
        format!("{}-node-{i}", self.evidence_id)
    }
    pub fn reaction_id(&self, i: usize) -> String {
        format!("{}-support-{i}", self.evidence_id)
    }
}

fn load_kind(model: &Model, case: StaticCaseKey) -> &'static str {
    use LoadCaseKind::*;
    let kind = case
        .recorded_id(model)
        .and_then(|id| model.load_case(id))
        .map(|c| c.kind);
    match kind {
        Some(Dead) => "固定荷重",
        Some(Live) => "積載荷重",
        Some(LiveSeismic) => "地震重量用積載荷重",
        Some(Snow) => "積雪荷重",
        Some(Seismic) => "地震荷重",
        Some(Wind) => "風荷重",
        _ => "種別未指定",
    }
}

impl<'a> Report<'a> {
    pub(super) fn attach_cuts(&mut self, app: &'a App) -> Result<(), String> {
        if !self
            .analysis
            .iter()
            .any(|a| matches!(a.key, ResultInputKey::Combo(_)))
        {
            return Ok(());
        }
        let Ok((b, details)) = app.recorded_batch() else {
            self.gaps.push(
                "応力解析　取付点の左右は「断面算定まで」の照合済み記録がある場合に収録します"
                    .into(),
            );
            return Ok(());
        };
        if details.cuts.is_empty() {
            return Ok(());
        }
        if self.diagnostics.iter().any(|s| {
            s.scope == Some(Scope::Design)
                && matches!(s.status, Status::Previous | Status::Failed | Status::Stale)
        }) || (self.options.checks && self.checks.source_id.is_none())
        {
            self.gaps
                .push("応力解析　検定記録が無効のため取付点の左右を除外しました".into());
            return Ok(());
        }
        let record = b
            .calculation_records
            .design
            .as_ref()
            .ok_or("検定記録がありません")?;
        for a in &mut self.analysis {
            let ResultInputKey::Combo(id) = a.key else {
                continue;
            };
            let Some(points) = details.cuts.get(&id) else {
                continue;
            };
            if points.is_empty() {
                continue;
            }
            let forces: BTreeMap<_, _> = a.members.iter().map(|(id, m)| (*id, m)).collect();
            for (&member, cuts) in points {
                let m = forces
                    .get(&member)
                    .ok_or("取付点に対応する部材の応力がありません")?;
                for point in cuts {
                    if !(0.0..=1.0).contains(&point.xi)
                        || !m.at.iter().any(|(xi, _)| *xi == point.xi)
                        || !point
                            .force_sides_n
                            .iter()
                            .flatten()
                            .chain(&point.i_nmm)
                            .chain(&point.j_nmm)
                            .all(|x| x.is_finite())
                    {
                        return Err(format!(
                            "部材 #{} の取付点の位置または断面力が不正です",
                            member.0
                        ));
                    }
                    a.cuts.push(Cut {
                        design_run: &record.run,
                        member,
                        point,
                    });
                }
            }
            a.cuts.sort_by(|a, b| {
                a.member
                    .cmp(&b.member)
                    .then(a.point.xi.total_cmp(&b.point.xi))
            });
        }
        Ok(())
    }

    pub(super) fn analysis_rows(&mut self, app: &'a App, b: &'a ResultsBundle) {
        let keys = b
            .statics
            .iter()
            .map(|(k, _)| ResultInputKey::Static(*k))
            .chain(b.combos.iter().map(|(_, c)| ResultInputKey::Combo(c.id)));
        for key in keys {
            match self.analysis_row(app, b, key.clone()) {
                Ok(row) => self.analysis.push(row),
                Err(reason) => self.gaps.push(format!(
                    "応力解析　{}　{reason}",
                    document::inputs::load_label(&key)
                )),
            }
        }
    }

    fn analysis_row(
        &mut self,
        app: &'a App,
        b: &'a ResultsBundle,
        key: ResultInputKey,
    ) -> Result<Analysis<'a>, String> {
        let source_id = self.source(app, b, key.clone())?;
        let source = self.sources.iter().find(|s| s.id == source_id).unwrap();
        let snapshot_id = source.snapshot_id.clone();
        let model = &self.inputs[&snapshot_id].model;
        let mut records = b
            .calculation_records
            .layouts
            .iter()
            .filter(|r| r.key == key);
        let layout = records.next();
        if records.next().is_some() || layout.is_some_and(|r| r.run != source_id) {
            return Err("解析時の通りと実行IDが一致しません".into());
        }
        let mut gaps = Vec::new();
        let mut label = format!(
            "{}　{}",
            document::inputs::load_label(&key),
            source.name.as_deref().unwrap_or("")
        );
        let result = match key {
            ResultInputKey::Static(case) => {
                label.push_str(&format!("　{}", load_kind(model, case)));
                app.unique_case(case)?
            }
            ResultInputKey::Combo(id) => {
                if self.diagnostics.iter().any(|s| {
                    s.scope == Some(Scope::Combo(id))
                        && matches!(s.status, Status::Previous | Status::Failed | Status::Stale)
                }) {
                    return Err("組合せが前回結果または無効です".into());
                }
                let saved = layout.ok_or("組合せの構成ケースの実行記録なし")?;
                if saved.terms.iter().map(|(k, f, s)| (*k, *f, s)).ne(source
                    .terms
                    .iter()
                    .map(|t| (t.case, t.factor, &t.source_id)))
                {
                    return Err("組合せの構成ケース・実効係数・実行IDが一致しません".into());
                }
                for t in &source.terms {
                    label.push_str(&format!(
                        "　{} {} × {:+}",
                        document::inputs::load_label(&ResultInputKey::Static(t.case)),
                        load_kind(model, t.case),
                        t.factor
                    ));
                }
                b.recorded_combination(id)?.1.recorded_response()?
            }
            _ => unreachable!(),
        };
        if result.disp.len() < model.nodes.len() {
            return Err("節点変位が不足しています".into());
        }
        let axes = self.drawing_axes(layout.is_some_and(|r| !r.axes.is_empty()));
        if axes.is_empty() {
            gaps.push("解析時の通りの記録なし".into());
        }
        if result.support_reactions.is_none() {
            gaps.push("支点反力の記録なし".into());
        }
        if result.member_forces.iter().any(|(_, m)| m.at.is_empty()) {
            gaps.push("評価点が未記録の部材あり".into());
        }
        if result.member_forces.is_empty() {
            gaps.push("部材断面力の記録なし".into());
        }
        Ok(Analysis {
            evidence_id: format!("analysis-{source_id}"),
            source_id,
            snapshot_id,
            key,
            label,
            axes,
            peaks: layout.and_then(|r| r.peaks),
            displacements: &result.disp,
            members: &result.member_forces,
            girder_faces: &result.girder_column_face_forces,
            column_faces: &result.rc_column_face_forces,
            panel_faces: &result.steel_panel_column_face_forces,
            wall_shares: &result.wall_shares,
            reactions: result.support_reactions.as_ref().map(|record| {
                let mut rows = record.clone();
                // 剛床主節点の未使用自由度の自動拘束を支点に見せない。実反力があれば必ず残す。
                rows.nodes.retain(|(id, forces)| {
                    sepika_job::calculation::is_recorded_support(model, *id, forces)
                });
                rows
            }),
            gaps,
            cuts: Vec::new(),
        })
    }
}
