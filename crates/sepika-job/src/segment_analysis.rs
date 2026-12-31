//! 元材への準備計算と、区間単位の線形静的応答。
use crate::{AnalysisSettings, JobError, JobResult};
use sepika_core::{
    diagnostic::Diagnostic,
    ids::LoadCaseId,
    model::{FrameInspection, LoadCaseKind, Model, LL_FRAME_CASE_NAME},
};
pub use sepika_solver::statics::linear::segments::{
    MpcSource, PreparedFrame, PreparedMpc, PreparedSegment, SegmentAnalysis, SegmentResponse,
};

use crate::static_analysis::{combination_terms, is_empty_lateral_case};
use sepika_design_jp::design_load::{case_design_state, effective_design_state, LoadDuration};
pub use sepika_load::edge_slab::EdgeAction;
pub use sepika_load::gravity_trace::{
    FloorAction, GravityBasis, GravitySource, GravityTrace, TransferTarget,
};
use sepika_solver::statics::linear::segments::SegmentSolver;

#[derive(Debug)]
pub struct PreviewSource {
    pub name: String,
    pub combination: bool,
    pub duration: Option<LoadDuration>,
    pub formula: String,
    pub gravity: Option<Box<GravityTrace>>,
    terms: Result<Vec<(LoadCaseId, f64)>, String>,
}

impl PreviewSource {
    pub fn unavailable(&self) -> Option<&str> {
        self.terms.as_ref().err().map(String::as_str)
    }
}

#[derive(Debug)]
pub struct LinearPreview {
    /// 短期の水平作用を正負で比較できる組合せの候補番号。片側欠落時は理由を保持する。
    pub signed_short: Result<Vec<usize>, String>,
    pub response: SegmentAnalysis,
    pub notices: Vec<Diagnostic>,
    pub sources: Vec<PreviewSource>,
    pub active: usize,
    pub vertical: sepika_load::resultant::VerticalLoads,
    dl_index: Option<usize>,
    member_weights: sepika_load::self_weight::MemberWeights,
    solver: SegmentSolver,
}

fn vertical(response: &SegmentAnalysis) -> sepika_load::resultant::VerticalLoads {
    sepika_load::resultant::VerticalLoads::from_loads(&response.loads.nodal, &response.loads.member)
}

impl LinearPreview {
    /// 標準 DL の単独表示でのみ元材の設計自重を返す。
    pub fn member_weight(
        &self,
        id: sepika_core::ids::ElemId,
    ) -> Option<&sepika_load::self_weight::MemberWeight> {
        if self.dl_index != Some(self.active) {
            return None;
        }
        self.member_weights.get(&id)
    }

    /// 同じ準備計算の短期正負の組合せを登録順に解く。表示中の単独応答は変更しない。
    pub fn short_responses(&mut self) -> JobResult<Vec<SegmentAnalysis>> {
        self.signed_short
            .as_ref()
            .map_err(|e| JobError::InvalidInput(e.clone()))?
            .iter()
            .map(|&i| calculate(&mut self.solver, &self.sources[i]))
            .collect()
    }

    /// 同じ準備計算の候補番号で切り替える。失敗時は表示中の応答を保持する。
    pub fn select(&mut self, index: usize) -> JobResult<()> {
        let source = self
            .sources
            .get(index)
            .ok_or_else(|| JobError::InvalidInput("荷重の選択範囲外です".into()))?;
        if index != self.active {
            self.response = calculate(&mut self.solver, source)?;
            self.vertical = vertical(&self.response);
            self.active = index;
        }
        Ok(())
    }
}

fn calculate(solver: &mut SegmentSolver, source: &PreviewSource) -> JobResult<SegmentAnalysis> {
    let terms = source
        .terms
        .as_ref()
        .map_err(|e| JobError::InvalidInput(e.clone()))?;
    solver
        .response(&source.name, terms)
        .map_err(crate::compute::dynamic_solve_error)
}

fn signed_short(work: &Model, sources: &[PreviewSource]) -> Result<Vec<usize>, String> {
    let mut indices = Vec::new();
    for (index, source) in sources.iter().enumerate().filter(|(_, s)| s.combination) {
        let terms = source
            .terms
            .as_ref()
            .map_err(|reason| format!("{}　{reason}", source.name))?;
        if source.duration != Some(LoadDuration::Short) {
            continue;
        }
        let mut opposite = terms.clone();
        opposite.retain(|&(_, k)| k != 0.);
        let Some((_, factor)) = opposite.iter_mut().find(|(id, _)| {
            matches!(
                work.load_case(*id).unwrap().kind,
                LoadCaseKind::Seismic | LoadCaseKind::Wind
            )
        }) else {
            continue;
        };
        *factor = -*factor;
        if !sources.iter().any(|other| {
            other.combination
                && other.duration == Some(LoadDuration::Short)
                && other.terms.as_ref().is_ok_and(|t| {
                    t.iter().filter(|(_, k)| *k != 0.).count() == opposite.len()
                        && opposite.iter().all(|term| t.contains(term))
                })
        }) {
            return Err(format!("{} の逆方向の組合せがありません", source.name));
        }
        indices.push(index);
    }
    if indices.is_empty() {
        return Err("短期の水平作用の正負の組合せがありません".into());
    }
    Ok(indices)
}

fn sources(work: &Model) -> Vec<PreviewSource> {
    let cases = &work.load_cases;
    let mut choices = cases
        .iter()
        .map(|case| {
            let terms = if is_empty_lateral_case(case) {
                Err(format!(
                    "{} の水平力がありません。標準 EX/EY は Ai 地震力を確認してください",
                    case.name
                ))
            } else if case.member.is_empty() && case.nodal.is_empty() {
                Err(format!("荷重ケース「{}」に荷重がありません", case.name))
            } else {
                Ok(vec![(case.id, 1.)])
            };
            PreviewSource {
                name: case.name.clone(),
                combination: false,
                duration: case_design_state(case.kind).ok().map(|s| s.duration),
                formula: String::new(),
                gravity: None,
                terms,
            }
        })
        .collect::<Vec<_>>();
    for combo in &work.combinations {
        let terms = combination_terms(work, combo.id).and_then(|terms| {
            if terms.is_empty() {
                return Err("組合せに荷重ケースがありません".into());
            }
            for &(id, _) in &terms {
                let c = work.load_case(id).unwrap();
                if c.nodal.is_empty() && c.member.is_empty() && c.kind != LoadCaseKind::Live {
                    return Err(format!("構成ケース「{}」に荷重がありません", c.name));
                }
            }
            Ok(terms)
        });
        let mut formula = String::new();
        let mut duration = None;
        if let Ok(t) = &terms {
            duration = effective_design_state(t, cases).ok().map(|s| s.duration);
            for &(id, k) in t {
                let c = work.load_case(id).unwrap();
                if k < 0. {
                    formula.push_str(" − ")
                } else if !formula.is_empty() {
                    formula.push_str(" ＋ ")
                }
                if k.abs() != 1. {
                    formula.push_str(&format!("{}×", k.abs()))
                }
                formula.push_str(&c.name);
                if c.nodal.is_empty() && c.member.is_empty() {
                    formula.push_str("（荷重0）")
                }
            }
        }
        let name = if work
            .combinations
            .iter()
            .filter(|other| other.name == combo.name)
            .count()
            > 1
        {
            format!("{} #{}", combo.name, combo.id.0)
        } else {
            combo.name.clone()
        };
        choices.push(PreviewSource {
            name,
            combination: true,
            duration,
            formula,
            gravity: None,
            terms,
        });
    }
    choices
}

/// 元の一本で自動荷重・剛域・仕口パネルを準備する。表示専用で保存結果や検定には使わない。
pub fn analyze_segments(
    input: &Model,
    settings: &AnalysisSettings,
    name: &str,
) -> JobResult<LinearPreview> {
    let (work, report) = prepare_segments(input, settings)?;
    let sources = sources(&work);
    let lookup = if name.eq_ignore_ascii_case("LL")
        && !sources.iter().any(|s| s.name.eq_ignore_ascii_case(name))
    {
        LL_FRAME_CASE_NAME
    } else {
        name
    };
    let mut matches = sources
        .iter()
        .enumerate()
        .filter(|(_, s)| s.name.eq_ignore_ascii_case(lookup));
    let (active, _) = matches.next().ok_or_else(|| {
        JobError::InvalidInput(format!("荷重ケース・組合せ「{name}」がありません"))
    })?;
    if matches.next().is_some() {
        return Err(JobError::InvalidInput(format!(
            "荷重ケース・組合せ「{name}」を一意に特定できません"
        )));
    }
    preview(work, report, sources, active)
}

/// 選んだ鉛直荷重の寄与を同じ架構で求める。追加ケースを既存の荷重組合せ・検定には含めない。
pub fn analyze_gravity(
    input: &Model,
    settings: &AnalysisSettings,
    source: GravitySource,
) -> JobResult<LinearPreview> {
    let (mut work, report) = prepare_segments(input, settings)?;
    let mut choices = sources(&work);
    let (case, trace) =
        sepika_load::gravity_trace::trace_gravity(&work, source).map_err(JobError::InvalidInput)?;
    let active = choices.len();
    choices.push(PreviewSource {
        name: case.name.clone(),
        combination: false,
        duration: case_design_state(case.kind).ok().map(|s| s.duration),
        formula: "鉛直荷重の寄与・表示専用".into(),
        gravity: Some(Box::new(trace)),
        terms: Ok(vec![(case.id, 1.)]),
    });
    work.load_cases.push(case);
    preview(work, report, choices, active)
}

fn preview(
    work: Model,
    report: crate::PrepareReport,
    sources: Vec<PreviewSource>,
    active: usize,
) -> JobResult<LinearPreview> {
    let mut solver = SegmentSolver::new(&work).map_err(crate::compute::dynamic_solve_error)?;
    let response = calculate(&mut solver, &sources[active])?;
    Ok(LinearPreview {
        signed_short: signed_short(&work, &sources),
        vertical: vertical(&response),
        dl_index: crate::auto_loads::auto_load_case_index(&work, sepika_core::model::DL_CASE_NAME),
        member_weights: report.member_weights,
        response,
        notices: report.notices,
        sources,
        active,
        solver,
    })
}

mod seismic;
pub use seismic::{LayerResponse, PreparedSeismic, SeismicFloor};

pub use sepika_load::story_gen::{StoryWeightBreakdown, WeightPair, WeightReceiver, WeightSource};

#[derive(Clone, Debug)]
pub struct PreparedWeights {
    pub floors: Vec<StoryWeightBreakdown>,
    pub cases: std::collections::BTreeMap<LoadCaseId, String>,
}

fn checked_weights(
    model: &Model,
    floors: Vec<StoryWeightBreakdown>,
) -> Result<PreparedWeights, String> {
    if model.stories.len() != floors.len() || floors.is_empty() {
        return Err("準備した階と重量内訳の階数が一致しません".into());
    }
    for (story, floor) in model.stories.iter().zip(&floors) {
        let matches = |a: f64, b: f64| {
            a.is_finite() && b.is_finite() && (a - b).abs() <= 1e-9 * a.abs().max(b.abs()).max(1.)
        };
        let mut sum = WeightPair::default();
        for (_, value) in &floor.entries {
            sum.design_n += value.design_n;
            sum.physical_n += value.physical_n;
        }
        let total = floor.automatic;
        if floor.story != story.id
            || story.weight_override != floor.override_n
            || !crate::preparation_result::calculated_weight_n(model, story.id)
                .is_some_and(|n| matches(n, total.design_n))
            || !story
                .seismic_weight
                .is_some_and(|n| matches(n, floor.override_n.unwrap_or(total.design_n)))
            || !story
                .dynamic_mass
                .as_ref()
                .is_some_and(|m| matches(m.mass_equiv_weight_n, total.physical_n))
            || !matches(total.design_n, sum.design_n)
            || !matches(total.physical_n, sum.physical_n)
        {
            return Err(format!(
                "{} の重量内訳が準備計算の階重量・物理質量と一致しません",
                story.name
            ));
        }
    }
    Ok(PreparedWeights {
        floors,
        cases: model
            .load_cases
            .iter()
            .map(|case| (case.id, case.name.clone()))
            .collect(),
    })
}

pub struct CheckedSegments {
    pub weights: Result<PreparedWeights, String>,
    pub frame: PreparedFrame,
    pub seismic: Result<PreparedSeismic, String>,
    pub notices: Vec<Diagnostic>,
}

/// 区間対応の準備と解析前検査を実行する。変位・応力の求解は行わない。
pub fn check_segments(
    inspection: &FrameInspection<'_>,
    settings: &AnalysisSettings,
) -> JobResult<CheckedSegments> {
    review_segments(inspection, settings, false)
}

/// 標準 EX・EY を準備後に線形解析する。方向別の求解失敗は地震力の記録に残す。
pub fn analyze_story_response(
    inspection: &FrameInspection<'_>,
    settings: &AnalysisSettings,
) -> JobResult<CheckedSegments> {
    review_segments(inspection, settings, true)
}

fn review_segments(
    inspection: &FrameInspection<'_>,
    settings: &AnalysisSettings,
    solve: bool,
) -> JobResult<CheckedSegments> {
    let input = inspection.linear_input().map_err(JobError::InvalidInput)?;
    input
        .validate_reference_ids()
        .map_err(|e| JobError::InvalidInput(e.to_string()))?;
    let (work, report) = prepare_checked_segments(input, settings, true)?;
    let mut solver = SegmentSolver::new(&work).map_err(crate::compute::dynamic_solve_error)?;
    let seismic = report
        .generated_seismic
        .and_then(|data| seismic::collect(&work, settings, data, solve.then_some(&mut solver)));
    let frame = solver
        .into_prepared_frame()
        .map_err(JobError::InvalidInput)?;
    Ok(CheckedSegments {
        weights: report
            .story_weights
            .and_then(|rows| checked_weights(&work, rows)),
        frame,
        seismic,
        notices: report.notices,
    })
}

pub(crate) fn prepare_segments(
    input: &Model,
    settings: &AnalysisSettings,
) -> JobResult<(Model, crate::PrepareReport)> {
    input
        .validate_reference_ids()
        .map_err(|e| JobError::InvalidInput(e.to_string()))?;
    input
        .linear_frame_topology()
        .map_err(JobError::InvalidInput)?;
    prepare_checked_segments(input, settings, false)
}

fn prepare_checked_segments(
    input: &Model,
    settings: &AnalysisSettings,
    review: bool,
) -> JobResult<(Model, crate::PrepareReport)> {
    let mut work = input.clone();
    work.frame_connections
        .retain(|c| matches!(c, sepika_core::model::FrameConnection::Post { .. }));
    let report = crate::prepare::prepare_linear_members(&mut work, settings, review)?;
    if report.nodes_renumbered
        || input.nodes.len() > work.nodes.len()
        || input.nodes.iter().zip(&work.nodes).any(|(a, b)| {
            a.id != b.id || (a.coord != b.coord && !input.generated_masters.contains(&a.id))
        })
        || input
            .elements
            .iter()
            .filter(|e| e.is_member_load_target())
            .any(|e| {
                work.element(e.id)
                    .is_none_or(|w| e.nodes != w.nodes || e.kind != w.kind)
            })
    {
        return Err(JobError::InvalidInput(
            "準備計算で節点・部材の対応が変わったため区間を特定できません".into(),
        ));
    }
    work.frame_connections.clone_from(&input.frame_connections);
    Ok((work, report))
}

#[cfg(test)]
mod tests {
    use super::*;
    use sepika_core::ids::{ElemId, LoadCaseId, NodeId};
    use sepika_core::model::{
        AttachmentPosition, FrameConnection, LoadCase, MemberLoad, MemberLoadKind, NodalLoad,
        PanelZoneMode,
    };
    const HOST: ElemId = ElemId(0);
    const DOWN: [f64; 3] = [0., 0., -1.];

    #[test]
    fn 階の自動重量と物理質量と内訳のいずれが不一致でも表示を止める() {
        use sepika_load::story_gen::{generate_stories_with_record, SelfWeightMode};
        let mut m = crate::prepare::steel_panel_fixture::steel_panel_model();
        let method = sepika_core::model::MassMethod::default();
        m.stories[1].weight_override = Some(100_000.);
        let (generated, floors) =
            generate_stories_with_record(&m, &[], SelfWeightMode::Density, method, true).unwrap();
        crate::weight_preparation::apply_generated_weights(&mut m, generated, method);
        checked_weights(&m, floors.clone()).unwrap();
        let mut wrong = floors.clone();
        wrong[1].entries[0].1.design_n += 1.;
        assert!(checked_weights(&m, wrong).is_err());
        let mut changed = m.clone();
        changed.stories[1]
            .dynamic_mass
            .as_mut()
            .unwrap()
            .mass_equiv_weight_n += 1.;
        assert!(checked_weights(&changed, floors.clone()).is_err());
        m.seismic_weight_generation
            .as_mut()
            .unwrap()
            .calculated_weights[1]
            .1 += 1.;
        assert!(checked_weights(&m, floors).is_err());
    }

    fn cantilever() -> Model {
        let mut m = crate::prepare::steel_panel_fixture::steel_panel_model();
        m.stories.clear();
        m.panel_zone = PanelZoneMode::None;
        m.nodes.swap(1, 3);
        m.nodes.truncate(2);
        m.nodes[1].id = NodeId(1);
        m.nodes[0].restraint = sepika_core::dof::Dof6Mask::FIXED;
        let mut beam = m.elements.pop().unwrap();
        beam.id = HOST;
        beam.nodes[1] = NodeId(1);
        m.elements = vec![beam];
        m.load_cases.push(LoadCase {
            id: LoadCaseId(0),
            name: "P".into(),
            kind: LoadCaseKind::Other,
            origin: Default::default(),
            nodal: vec![],
            member: vec![],
        });
        m
    }

    fn cantilever_with_specified_shear_areas() -> Model {
        use sepika_core::model::PropertyBasis;
        let mut m = cantilever();
        let section = &mut m.sections[m.elements[0].section.unwrap().index()];
        section.as_y = 16800.;
        section.as_z = 5200.;
        section.property_basis.as_y = PropertyBasis::Supplied;
        section.property_basis.as_z = PropertyBasis::Supplied;
        m
    }

    fn cut(m: &mut Model, x_mm: f64) -> NodeId {
        let mut point = m.nodes[1].clone();
        point.restraint = sepika_core::dof::Dof6Mask::FREE;
        point.id = NodeId(m.nodes.len() as u32);
        point.coord[0] = x_mm;
        let node = point.id;
        m.nodes.push(point);
        m.frame_connections.push(FrameConnection::Attachment {
            host: HOST,
            node,
            position: AttachmentPosition::FromI(x_mm),
            generated: true,
        });
        node
    }

    #[test]
    fn 接続確認した元材の区間を準備し不正な取付位置では停止する() {
        let mut m = cantilever();
        let settings = AnalysisSettings::default();
        cut(&mut m, 1000.);
        let inspection = m.inspect_frame();
        let checked = check_segments(&inspection, &settings).unwrap();
        assert!(checked.seismic.is_err());
        let frame = checked.frame;
        assert_eq!(frame.mesh_counts(), (3, 2));
        let parts = frame.segments(HOST).unwrap();
        assert_eq!(parts[0].segment.nodes, [NodeId(0), NodeId(2)]);
        assert_eq!(parts[1].segment.nodes, [NodeId(2), NodeId(1)]);
        assert_eq!(parts[0].segment.range_mm, [0., 1000.]);
        assert_eq!(parts[1].segment.range_mm[0], 1000.);
        assert_eq!(frame.nodes_mm[2][0], 1000.);
        assert_ne!(parts[0].id, parts[1].id);
        assert_eq!(m.elements.len(), 1);
        m.nodes[2].coord[0] += 100.;
        let invalid = m.inspect_frame();
        let reason = invalid.topology.as_ref().unwrap_err();
        assert!(
            matches!(check_segments(&invalid, &settings), Err(JobError::InvalidInput(msg)) if msg == *reason)
        );
    }

    fn run(m: &Model, name: &str) -> SegmentAnalysis {
        analyze_segments(m, &AnalysisSettings::default(), name)
            .unwrap()
            .response
    }

    fn close(actual: f64, expected: f64, abs: f64) {
        assert!(
            (actual - expected).abs() <= abs + 1e-9 * expected.abs(),
            "{actual} ≠ {expected}"
        );
    }
    fn six(actual: [f64; 6], expected: [f64; 6], abs: f64) {
        for (a, b) in actual.into_iter().zip(expected) {
            close(a, b, abs);
        }
    }
    fn compare(before: &SegmentAnalysis, after: &SegmentAnalysis, z_n: f64, my_nmm: f64) {
        for r in [before, after] {
            let reactions = &r.support_reactions.as_ref().unwrap().nodes;
            assert_eq!(reactions.len(), 1);
            assert_eq!(reactions[0].0, NodeId(0));
            six(reactions[0].1, [0., 0., z_n, 0., my_nmm, 0.], 1e-5);
            let spans = &r.members[&HOST];
            six(spans[0].forces[0].1, [0., z_n, 0., 0., 0., my_nmm], 1e-5);
            six(
                spans.last().unwrap().forces.last().unwrap().1,
                before.members[&HOST][0].forces.last().unwrap().1,
                1e-5,
            );
        }
        for i in 0..2 {
            six(after.disp[i], before.disp[i], 1e-11);
        }
    }

    #[test]
    fn 取付点で集中部材荷重と節点力が重なっても全長の検定用応力に一度だけ反映する() {
        use sepika_solver::common::member_response::StaticMemberLoads;
        let mut m = cantilever();
        let node = cut(&mut m, 2400.);
        cut(&mut m, 4800.);
        m.load_cases[0].member.push(MemberLoad::manual(
            HOST,
            DOWN,
            MemberLoadKind::Point {
                a: 2400.,
                p: 10000.,
            },
        ));
        m.load_cases[0]
            .nodal
            .push(NodalLoad::manual(node, [1500., 0., -2000., 0., 0., 0.]));
        m.load_cases[0]
            .nodal
            .push(NodalLoad::manual(NodeId(1), [0., 0., -3000., 0., 0., 0.]));
        let (mut work, _) = prepare_segments(&m, &AnalysisSettings::default()).unwrap();
        let points = sepika_design_jp::design_position::girder_attachments(&work).unwrap();
        let (_, case) = SegmentSolver::girder_cases(&work, &points)
            .unwrap()
            .into_iter()
            .find(|(id, _)| *id == LoadCaseId(0))
            .unwrap();
        let case = case.unwrap();
        assert_eq!(case.response.member_forces.len(), 1);
        let (id, forces) = &case.response.member_forces[0];
        assert_eq!(*id, HOST);
        let at = |xi| forces.at.iter().find(|(p, _)| *p == xi).unwrap().1;
        six(at(0.), [1500., 15000., 0., 0., 0., -46.8e6], 1e-4);
        six(at(0.4), [1500., 15000., 0., 0., 0., -10.8e6], 1e-4);
        six(at(0.5), [0., 3000., 0., 0., 0., -9e6], 1e-4);
        six(at(0.8), [0., 3000., 0., 0., 0., -3.6e6], 1e-4);
        work.load_cases[0].member.extend(case.transfers);
        let terms = [(LoadCaseId(0), 1.)];
        let loads = StaticMemberLoads::from_terms(&work, Some(&terms)).unwrap();
        assert!(loads
            .point_load_right_forces(&work.elements[0], 0.4, at(0.4).map(Some))
            .is_err());
        let right = loads
            .with_attachment_cuts(&points)
            .point_load_right_forces(&work.elements[0], 0.4, at(0.4).map(Some))
            .unwrap()
            .unwrap();
        six(
            right.map(Option::unwrap),
            [0., 3000., 0., 0., 0., -10.8e6],
            1e-4,
        );
    }

    #[test]
    fn 片持梁に作用する三軸の集中モーメントを取付点の左右で一度だけ伝達する() {
        use sepika_solver::common::member_response::{GirderMoments, StaticMemberLoads};
        let mut m = cantilever();
        let node = cut(&mut m, 2400.);
        m.load_cases[0]
            .nodal
            .push(NodalLoad::manual(node, [0., 0., 0., 1e6, 2e6, 3e6]));
        let (work, _) = prepare_segments(&m, &AnalysisSettings::default()).unwrap();
        let points = sepika_design_jp::design_position::girder_attachments(&work).unwrap();
        let (_, case) = SegmentSolver::girder_cases(&work, &points)
            .unwrap()
            .into_iter()
            .find(|(id, _)| *id == LoadCaseId(0))
            .unwrap();
        let case = case.unwrap();
        let (id, forces) = &case.response.member_forces[0];
        assert_eq!(*id, HOST);
        let at = |xi| forces.at.iter().find(|(p, _)| *p == xi).unwrap().1;
        let fixed_side = [0., 0., 0., 1e6, 3e6, -2e6];
        six(at(0.), fixed_side, 1e-5);
        six(at(0.4), fixed_side, 1e-5);
        six(at(0.5), [0.; 6], 1e-5);
        six(at(1.), [0.; 6], 1e-5);
        let moments = GirderMoments([(LoadCaseId(0), case.moments)].into());
        let terms = [(LoadCaseId(0), -1.)];
        let loads = StaticMemberLoads::for_girders(&work, Some(&terms), &moments, |_, _| 1.5)
            .unwrap()
            .with_attachment_cuts(&points);
        let right = loads
            .point_load_right_forces(&work.elements[0], 0.4, at(0.4).map(|v| Some(-1.5 * v)))
            .unwrap()
            .unwrap();
        six(right.map(Option::unwrap), [0.; 6], 1e-5);
    }

    #[test]
    fn 追従荷重は元材上で一度だけ位置を解決して分割点とその両側に配分する() {
        use sepika_core::model::{
            LoadPosition::{FromJ, Ratio},
            MemberLoadExtent::Following,
        };
        let mut m = cantilever();
        m.load_cases[0].member = vec![
            MemberLoad {
                extent: Following {
                    start: Ratio(0.4),
                    end: None,
                },
                ..MemberLoad::manual(HOST, DOWN, MemberLoadKind::Point { a: 0., p: 10000. })
            },
            MemberLoad {
                extent: Following {
                    start: Ratio(0.25),
                    end: Some(FromJ(1500.)),
                },
                ..MemberLoad::manual(
                    HOST,
                    DOWN,
                    MemberLoadKind::Distributed {
                        a: 0.,
                        b: 6000.,
                        w1: 0.,
                        w2: 4.,
                    },
                )
            },
        ];
        m.refresh_load_positions().unwrap();
        let before = run(&m, "P");
        cut(&mut m, 2400.);
        let after = run(&m, "P");
        // 三角形の合力は 6 kN、作用点は i 端から 3.5 m。
        compare(&before, &after, 16000., -45e6);
        let cut = after.member_cut_mm(HOST, 2400.).unwrap();
        close(cut.forces[1], 15460., 1e-5);
        close(cut.j_side.unwrap()[1], 5460., 1e-5);
    }

    #[test]
    fn 片持梁の分割点の集中荷重は一度だけ作用し同じ位置の左右でせん断力が異なる() {
        let mut m = cantilever_with_specified_shear_areas();
        m.load_cases[0].member.push(MemberLoad::manual(
            HOST,
            DOWN,
            MemberLoadKind::Point {
                a: 2400.,
                p: 10000.,
            },
        ));
        let before = run(&m, "P");
        cut(&mut m, 2400.);
        let after = run(&m, "P");
        compare(&before, &after, 10000., -24e6);
        // 曲げとせん断の合計。I=653615871.333 mm⁴、As=5200 mm²、E=205000、G=79000 N/mm²。
        close(after.disp[1][2], -1.176107483300032, 1e-11);
        close(after.disp[2][2], -0.402325634139504, 1e-11);
        assert_eq!(after.loads.member.len(), 1);
        let spans = &after.members[&HOST];
        let left = spans[0].forces.last().unwrap();
        let right = &spans[1].forces[0];
        assert_eq!((left.0, right.0), (2400., 2400.));
        six(left.1, [0., 10000., 0., 0., 0., 0.], 1e-5);
        six(right.1, [0.; 6], 1e-5);
        let (xi_i, fi) = *spans[0].samples.last().unwrap();
        let (xi_j, fj) = spans[1].samples[0];
        assert_eq!((xi_i, xi_j), (1., 0.));
        six(fi, left.1, 1e-5);
        six(fj, right.1, 1e-5);
        let jump: Vec<_> = before.members[&HOST][0]
            .samples
            .iter()
            .filter(|(t, _)| *t == 0.4)
            .collect();
        assert_eq!(jump.len(), 2);
        six(jump[0].1, fi, 1e-5);
        six(jump[1].1, fj, 1e-5);
        for result in [&before, &after] {
            let cut = result.member_cut_mm(HOST, 2400.).unwrap();
            six(cut.forces, [0., 10000., 0., 0., 0., 0.], 1e-5);
            six(cut.j_side.unwrap(), [0.; 6], 1e-5);
            for (x_mm, qy_n) in [(2399.99, 10000.), (2400.01, 0.)] {
                let side = result.member_cut_mm(HOST, x_mm).unwrap();
                close(side.forces[1], qy_n, 1e-5);
                assert!(side.j_side.is_none());
            }
        }
    }

    #[test]
    fn 材軸比を往復すると丸めが生じる集中荷重点でも両側を返す() {
        let mut m = cantilever();
        m.load_cases[0].member.push(MemberLoad::manual(
            HOST,
            DOWN,
            MemberLoadKind::Point { a: 1505., p: 3500. },
        ));
        let response = run(&m, "P");
        let at = response.member_cut_mm(HOST, 1505.).unwrap();
        close(at.forces[1], 3500., 1e-5);
        close(at.j_side.unwrap()[1], 0., 1e-5);
    }

    #[test]
    fn 等分布荷重の描画点間と連続な分割点の断面力を元材の距離で求める() {
        let mut m = cantilever();
        m.load_cases[0]
            .member
            .push(MemberLoad::full_length_uniform(HOST, DOWN, 6000., 2.));
        cut(&mut m, 2400.);
        let response = run(&m, "P");
        let probe = |x_mm| response.member_cut_mm(HOST, x_mm).unwrap();
        let middle = probe(3211.5);
        six(middle.forces, [0., 5577., 0., 0., 0., -7775732.25], 1e-5);
        assert!(middle.j_side.is_none());
        let split = probe(2400.);
        for f in [split.forces, split.j_side.unwrap()] {
            six(f, [0., 7200., 0., 0., 0., -12960000.], 1e-5);
        }
        six(probe(0.).forces, [0., 12000., 0., 0., 0., -36e6], 1e-5);
        six(probe(6000.).forces, [0.; 6], 1e-5);
        for x_mm in [f64::NAN, -0.1, 6000.1] {
            assert!(response.member_cut_mm(HOST, x_mm).is_err());
        }
    }

    fn haunched(end: sepika_core::model::GirderEnd) -> Model {
        use sepika_core::model::{GirderEndProfile, ProfileAlignment, ProfileLength};
        use sepika_core::section_shape::SectionShape;
        let mut m = cantilever();
        m.stories.push(sepika_core::model::Story::new(
            sepika_core::ids::StoryId(0),
            "梁階".into(),
            Some(3000.),
            Some(0.),
        ));
        m.stories.push(sepika_core::model::Story::new(
            sepika_core::ids::StoryId(1),
            "上階".into(),
            Some(6000.),
            Some(0.),
        ));
        m.load_cases = sepika_core::model::default_load_cases();
        m.girder_profiles.push(GirderEndProfile {
            story: m.stories[0].id,
            symbol: "S2".into(),
            end,
            splice: None,
            from_face: false,
            shape: Some(SectionShape::SteelH {
                height: 600.,
                width: 400.,
                web_thick: 13.,
                flange_thick: 21.,
                root_r: Some(0.),
            }),
            constant: ProfileLength::Mm(900.),
            haunch: ProfileLength::Mm(600.),
            alignment: ProfileAlignment::Top,
        });
        m
    }

    #[test]
    fn ハンチ自重の合力と一次モーメントを左右で照合しハンチ内の分割でも保存する() {
        use sepika_core::model::GirderEnd;
        // ウェブ増分 2,600 mm²。矩形 900 mm と三角形 600 mm の図心は端から 450・1,100 mm。
        for (end, x_mm, my_nmm) in [
            (GirderEnd::I, 1200., -30464515.5),
            (GirderEnd::J, 4800., -31634008.5),
        ] {
            let mut m = haunched(end);
            let before = run(&m, "DL");
            assert_eq!(before.loads.member.len(), 3);
            cut(&mut m, x_mm);
            let after = run(&m, "DL");
            for run in [&before, &after] {
                let reactions = &run.support_reactions.as_ref().unwrap().nodes;
                assert!(reactions.iter().any(|(id, _)| *id == NodeId(0)));
                for (id, values) in reactions {
                    let expected = if *id == NodeId(0) {
                        [0., 0., 10349.754, 0., my_nmm, 0.]
                    } else {
                        [0.; 6]
                    };
                    six(*values, expected, 1e-5);
                }
                six(
                    run.member_cut_mm(HOST, 0.).unwrap().forces,
                    [0., 10349.754, 0., 0., 0., my_nmm],
                    1e-5,
                );
            }
            six(before.disp[1], after.disp[1], 1e-10);
            assert_eq!(after.loads.member.len(), 4);
            let at = after.member_cut_mm(HOST, x_mm).unwrap();
            six(at.forces, at.j_side.unwrap(), 1e-5);
            assert_eq!(m.sections.len(), 3);
            assert!(m.member_end_sections.is_empty());
        }
    }

    #[test]
    fn 端部を増厚しても同じ先端荷重に対する弾性変位は中央断面で決まる() {
        use sepika_core::model::GirderEnd;
        let mut m = haunched(GirderEnd::I);
        m.load_cases = cantilever().load_cases;
        m.load_cases[0]
            .nodal
            .push(NodalLoad::manual(NodeId(1), [0., 0., -10000., 0., 0., 0.]));
        let (work, _) = prepare_segments(&m, &AnalysisSettings::default()).unwrap();
        let elem = &work.elements[0];
        use sepika_core::model::MemberPosition::*;
        assert_eq!(
            [I, Center, J].map(|pos| work.member_section_at(elem, pos).unwrap().depth),
            [600., 400., 400.]
        );
        let actual = run(&m, "P");
        m.girder_profiles.clear();
        let reference = run(&m, "P");
        assert!(reference.disp[1][2] < 0.);
        six(actual.disp[1], reference.disp[1], 1e-11);
    }

    #[test]
    fn 剛性倍率は自重と反力を保ち分割前後とも曲げせん断変位を半減する() {
        let mut m = cantilever();
        m.load_cases = sepika_core::model::default_load_cases();
        let base = run(&m, "DL");
        let mut a = sepika_core::model::ElasticMember::new(HOST);
        a.factors = [2., 1., 2., 1., 3., 4.];
        m.elastic_members.push(a);
        assert!(m.check_frame_analysis().is_err());
        let before = run(&m, "DL");
        assert!(base.disp[1][2] < 0.);
        close(before.disp[1][2], base.disp[1][2] / 2., 1e-10);
        cut(&mut m, 2400.);
        compare(&before, &run(&m, "DL"), 10104.834, -30314502.);
    }

    #[test]
    fn 強軸半剛接の回転による付加変位は元材の実端だけに生じる() {
        use sepika_core::model::{ElasticMember, EndCondition};
        let mut m = cantilever();
        m.load_cases[0]
            .nodal
            .push(NodalLoad::manual(NodeId(1), [0., 0., -10000., 0., 0., 0.]));
        let fixed = run(&m, "P");
        let mut a = ElasticMember::new(HOST);
        a.rotations[0][2] = Some(EndCondition::SemiRigid { k_theta: 6e10 });
        m.elastic_members.push(a);
        let before = run(&m, "P");
        // 60 kN·m で 0.001 rad 回転し、6 m 先の変位が 6 mm 増える。
        close(before.disp[1][2] - fixed.disp[1][2], -6., 1e-9);
        cut(&mut m, 2400.);
        compare(&before, &run(&m, "P"), 10000., -6e7);
    }

    #[test]
    fn j端の強軸解放でも弱軸は固定を維持し分割前後の等分布荷重応答が一致する() {
        use sepika_core::model::{ElasticMember, EndCondition};
        let mut m = cantilever();
        m.nodes[1].restraint = sepika_core::dof::Dof6Mask::FIXED;
        let mut a = ElasticMember::new(HOST);
        a.rotations[1][2] = Some(EndCondition::Pinned);
        m.elastic_members.push(a);
        for dir in [DOWN, [0., 1., 0.]] {
            m.load_cases[0]
                .member
                .push(MemberLoad::full_length_uniform(HOST, dir, 6000., 3.));
        }
        let before = run(&m, "P");
        let end = before.support_reactions.as_ref().unwrap().nodes[1].1;
        close(end[4], 0., 1e-6);
        close(end[5].abs(), 9e6, 1e-5);
        cut(&mut m, 2400.);
        let after = run(&m, "P");
        for i in 0..2 {
            six(
                before.support_reactions.as_ref().unwrap().nodes[i].1,
                after.support_reactions.as_ref().unwrap().nodes[i].1,
                1e-5,
            );
        }
    }

    #[test]
    fn 軸剛性とねじり剛性の倍率は独立し明示したねじりばねは分割後も一度だけ作用する() {
        use sepika_core::model::{ElasticMember, EndCondition};
        let mut m = cantilever();
        m.load_cases[0]
            .nodal
            .push(NodalLoad::manual(NodeId(1), [1200., 0., 0., 1e6, 0., 0.]));
        let base = run(&m, "P");
        assert!(base.disp[1][0] > 0. && base.disp[1][3] > 0.);
        let mut a = ElasticMember::new(HOST);
        a.rotations[0][0] = Some(EndCondition::SemiRigid { k_theta: 1e9 });
        a.factors = [1., 1., 1., 1., 2., 4.];
        m.elastic_members.push(a);
        cut(&mut m, 2400.);
        let after = run(&m, "P");
        close(after.disp[1][0], base.disp[1][0] / 2., 1e-12);
        close(after.disp[1][3], base.disp[1][3] / 4. + 0.001, 1e-12);
    }

    #[test]
    fn 自重を一本で生成し二重計上せず分割する() {
        let mut m = cantilever();
        m.load_cases = sepika_core::model::default_load_cases();
        let before = run(&m, "DL");
        cut(&mut m, 2400.);
        let preview = analyze_segments(&m, &AnalysisSettings::default(), "DL").unwrap();
        let entry = preview.member_weight(HOST).unwrap();
        close(entry.line_n, 10104.834, 1e-5);
        assert_eq!(entry.ends_n, [0.; 2]);
        close(preview.vertical.automatic_n, 10104.834, 1e-5);
        assert_eq!(preview.vertical.manual_n, 0.);
        let after = preview.response;
        compare(&before, &after, 10104.834, -30314502.);
        assert_eq!(after.loads.member.len(), 2);
        for (load, length) in after.loads.member.iter().zip([2400., 3600.]) {
            assert!(load.source.is_auto());
            let MemberLoadKind::Distributed { a, b, w1, w2 } = load.kind else {
                panic!()
            };
            assert_eq!((a, b), (0., length));
            close(w1, 1.684139, 1e-10);
            assert_eq!(w1, w2);
        }
        let spans = &after.members[&HOST];
        six(
            spans[0].forces.last().unwrap().1,
            [0., 6062.9004, 0., 0., 0., -10913220.72],
            1e-5,
        );
        six(
            spans[1].forces[0].1,
            spans[0].forces.last().unwrap().1,
            1e-5,
        );
        assert!(m.load_cases[0].member.is_empty());
        assert_eq!(m.elements.len(), 1);
    }

    #[test]
    fn 部分台形と全長等分布と節点荷重を二箇所で分ける() {
        let mut m = cantilever();
        let case = &mut m.load_cases[0];
        case.member.push(MemberLoad::manual(
            HOST,
            [0., 0., -3.],
            MemberLoadKind::Distributed {
                a: 1000.,
                b: 5000.,
                w1: 2.,
                w2: 10.,
            },
        ));
        case.member
            .push(MemberLoad::full_length_uniform(HOST, DOWN, 6000., 1.));
        case.nodal
            .push(NodalLoad::manual(NodeId(1), [0., 0., -3000., 0., 0., 0.]));
        let before = run(&m, "P");
        cut(&mut m, 4000.);
        cut(&mut m, 2000.);
        let preview = analyze_segments(&m, &AnalysisSettings::default(), "P").unwrap();
        assert!(preview.member_weight(HOST).is_none());
        close(preview.vertical.manual_n, 33000., 1e-5);
        assert_eq!(preview.vertical.automatic_n, 0.);
        let after = preview.response;
        compare(&before, &after, 33000., -118666666.66666667);
        assert_eq!(after.loads.nodal, before.loads.nodal);
        assert_eq!(after.loads.member.len(), 6);
        for (index, [a, b, w1, w2]) in [
            [1000., 2000., 2., 4.],
            [0., 2000., 4., 8.],
            [0., 1000., 8., 10.],
        ]
        .into_iter()
        .enumerate()
        {
            let load = &after.loads.member[index];
            assert_eq!(load.elem, after.members[&HOST][index].element);
            assert_eq!(load.kind, MemberLoadKind::Distributed { a, b, w1, w2 });
        }
        six(
            after.members[&HOST][1].forces[1].1,
            before.members[&HOST][0].forces[1].1,
            1e-5,
        );
    }

    #[test]
    fn 取付梁の荷重を共有節点で伝達し手分割した従来の線形解析に一致する() {
        use sepika_core::model::GirderTorsionMode;
        let mut m = cantilever();
        m.girder_torsion = GirderTorsionMode::Keep;
        m.stress_cfg.consider_rigid_zones = false;
        let node = cut(&mut m, 2400.);
        let mut end = m.nodes[1].clone();
        end.coord = [2400., 2000., 3000.];
        end.id = NodeId(3);
        m.nodes.push(end);
        let mut branch = m.elements[0].clone();
        branch.id = ElemId(1);
        branch.nodes = [node, NodeId(3)].into_iter().collect();
        m.elements.push(branch);
        m.load_cases[0]
            .nodal
            .push(NodalLoad::manual(NodeId(3), [0., 0., -5000., 0., 0., 0.]));
        let auto = run(&m, "P");
        m.frame_connections.clear();
        let mut tail = m.elements[0].clone();
        tail.id = ElemId(2);
        tail.nodes[0] = node;
        m.elements[0].nodes[1] = node;
        m.elements.push(tail);
        crate::prepare_model_for_analysis(&mut m, &AnalysisSettings::default(), None).unwrap();
        let manual = crate::compute::compute_linear_static(m, LoadCaseId(0)).unwrap();
        assert_eq!(manual.disp.len(), auto.disp.len());
        for (a, b) in auto.disp.iter().zip(manual.disp) {
            six(*a, b, 1e-11);
        }
        let reaction = auto.support_reactions.unwrap().nodes[0].1;
        six(reaction, [0., 0., 5000., 10e6, -12e6, 0.], 1e-5);
        six(reaction, manual.support_reactions.unwrap().nodes[0].1, 1e-5);
        for (id, f) in manual.member_forces {
            let row = match id.0 {
                0 => &auto.members[&HOST][0],
                1 => &auto.members[&ElemId(1)][0],
                2 => &auto.members[&HOST][1],
                _ => panic!(),
            };
            for xi in [0., 0.5, 1.] {
                let expected = f.at.iter().find(|(t, _)| *t == xi).unwrap().1;
                let x_mm = match id.0 {
                    0 => 2400. * xi,
                    1 => 2000. * xi,
                    _ => 2400. + 3600. * xi,
                };
                six(
                    row.forces.iter().find(|(x, _)| *x == x_mm).unwrap().1,
                    expected,
                    1e-5,
                );
            }
        }
    }

    #[test]
    fn 剛域と端部解放のある梁で分割前の中央を含めた断面力を比較する() {
        use sepika_core::model::{EndCondition, ZoneSource};
        let mut m = cantilever();
        m.girder_torsion = sepika_core::model::GirderTorsionMode::Keep;
        m.nodes[1].restraint = sepika_core::dof::Dof6Mask::FIXED;
        m.stress_cfg.consider_rigid_zones = true;
        let beam = &mut m.elements[0];
        beam.end_cond[1] = EndCondition::Pinned;
        beam.rigid_zone.length_i = 300.;
        beam.rigid_zone.source_i = ZoneSource::Manual;
        m.load_cases[0]
            .member
            .push(MemberLoad::full_length_uniform(HOST, DOWN, 6000., 3.));
        let before = run(&m, "P");
        cut(&mut m, 2400.);
        let after = run(&m, "P");
        let a = &after.support_reactions.as_ref().unwrap().nodes;
        let b = &before.support_reactions.as_ref().unwrap().nodes;
        assert_eq!((a.len(), b.len()), (2, 2));
        for (l, r) in a.iter().zip(b) {
            assert_eq!(l.0, r.0);
            six(l.1, r.1, 1e-5);
        }
        close(a[0].1[2] + a[1].1[2], 18000., 1e-5);
        close(a[1].1[4], 0., 1e-5);
        // i端ねじれ解放とj端ピンを併用すると中間点が材軸まわりに自由になる。
        m.girder_torsion = sepika_core::model::GirderTorsionMode::ReleaseIEnd;
        let reason = analyze_segments(&m, &AnalysisSettings::default(), "P")
            .unwrap_err()
            .to_string();
        assert!(reason.contains("特異"), "{reason}");
        for (x_mm, f) in &before.members[&HOST][0].forces {
            let (_, actual) = after.members[&HOST]
                .iter()
                .flat_map(|r| &r.forces)
                .find(|(x, _)| (x - x_mm).abs() < 1e-8)
                .unwrap();
            six(*actual, *f, 1e-5);
        }
    }

    #[test]
    fn 層応答は分割前後で柱脚せん断力と柱頭変位を保ち変形角には階高を使う() {
        use sepika_core::{ids::StoryId, model::Story};
        use sepika_solver::statics::analysis::SeismicDir;
        let mut m = cantilever_with_specified_shear_areas();
        m.nodes[0].coord = [0.; 3];
        m.nodes[1].coord = [0., 0., 6000.];
        m.elements[0].local_axis.ref_vector = [1., 0., 0.];
        m.sections[m.elements[0].section.unwrap().index()].frame_use =
            Some(sepika_core::model::FrameSectionUse::Column);
        m.load_cases.clear();
        m.stories = vec![
            Story::new(StoryId(0), "1F".into(), Some(0.), Some(0.)),
            Story::new(StoryId(1), "RF".into(), Some(6500.), Some(-500.)),
        ];
        m.stories[1].weight_override = Some(5000.);
        let settings = AnalysisSettings::default();
        let prep = check_segments(&m.inspect_frame(), &settings)
            .unwrap()
            .seismic
            .unwrap();
        assert!(prep.response(SeismicDir::X).is_none());
        for split in [false, true] {
            if split {
                let id = cut(&mut m, 2000.);
                m.nodes[id.index()].coord = [0., 0., 2000.];
            }
            let data = analyze_story_response(&m.inspect_frame(), &settings)
                .unwrap()
                .seismic
                .unwrap();
            for dir in [SeismicDir::X, SeismicDir::Y] {
                let rows = data.response(dir).unwrap().unwrap();
                assert_eq!(rows.len(), 1);
                let r = &rows[0];
                close(r.shear_n, 1000., 1e-6);
                let d = r.record.drift.as_ref().unwrap().as_ref().unwrap();
                assert_eq!(d.height_mm, 6500.);
                // H-400×400×13×21 の曲げとせん断の合計。As は強軸 5200、弱軸 16800 mm²。
                let (delta_mm, angle) = match dir {
                    SeismicDir::X => (0.551954154, 0.000084916024),
                    SeismicDir::Y => (1.572006390, 0.000241847137),
                };
                close(d.member.drift, delta_mm, 1e-8);
                close(d.angle, angle, 1e-10);
            }
        }
    }

    #[test]
    fn 途中に水平力と圧縮力を受ける片持柱の柱脚と柱頭を元の一本で回収する() {
        let mut m = cantilever();
        let node = cut(&mut m, 2000.);
        m.nodes[0].coord = [0.; 3];
        m.nodes[node.index()].coord = [0., 0., 2000.];
        m.nodes[1].coord = [0., 0., 6000.];
        let col = &mut m.elements[0];
        col.local_axis.ref_vector = [1., 0., 0.];
        m.sections[col.section.unwrap().index()].frame_use =
            Some(sepika_core::model::FrameSectionUse::Column);
        m.load_cases[0]
            .nodal
            .push(NodalLoad::manual(node, [1000., 0., -500., 0., 0., 0.]));
        m.load_cases[0]
            .nodal
            .push(NodalLoad::manual(NodeId(1), [200., 0., -100., 0., 0., 0.]));
        let stations = sepika_design_jp::design_position::girder_attachments(&m).unwrap();
        let mut cases = SegmentSolver::girder_cases(&m, &stations).unwrap();
        let run = cases.remove(0).1.unwrap().response;
        assert_eq!(run.member_forces.len(), 1);
        let at = &run.member_forces[0].1.at;
        let foot = at[0].1;
        close(foot[0], -600., 1e-6);
        close(foot[4].hypot(foot[5]), 3.2e6, 1e-4);
        let force = |xi| at.iter().find(|p| p.0 == xi).unwrap().1;
        close(force(1. / 3.)[0], -600., 1e-6);
        close(force(0.5)[0], -100., 1e-6);
        assert_eq!(run.column_end_axial_forces.len(), 1);
        assert_eq!(run.column_end_horizontal_forces.len(), 1);
        let axial = run.column_end_axial_forces[0].1.as_ref().unwrap();
        let shear = run.column_end_horizontal_forces[0].1.as_ref().unwrap();
        close(axial[0], 600., 1e-6);
        close(axial[1], 100., 1e-6);
        close(shear[0][0], -1200., 1e-6);
        close(shear[1][0], 200., 1e-6);
    }

    #[test]
    fn 傾いた構面のブレース交点で直交材に荷重を伝え面外の反力を作らない() {
        use sepika_core::model::{ElementKind, FrameSectionUse};
        let mut m = cantilever();
        let mut other = m.elements[0].clone();
        other.id = ElemId(1);
        other.nodes = [NodeId(2), NodeId(3)].into_iter().collect();
        m.elements.push(other);
        for e in &mut m.elements {
            e.kind = ElementKind::Brace;
            m.sections[e.section.unwrap().index()].frame_use = Some(FrameSectionUse::Brace);
        }
        let base = m.nodes[0].clone();
        m.nodes = [
            [-3000., 0., 0.],
            [3000., 0., 0.],
            [0., -1800., -2400.],
            [0., 1800., 2400.],
        ]
        .into_iter()
        .enumerate()
        .map(|(i, coord)| {
            let mut n = base.clone();
            n.id = NodeId(i as u32);
            n.coord = coord;
            n
        })
        .collect();
        m.frame_connections.push(FrameConnection::Crossing {
            members: [HOST, ElemId(1)],
            transfer: true,
            buckling_restraint: false,
        });
        m.load_cases[0].member.push(MemberLoad::manual(
            HOST,
            [0., 0.6, 0.8],
            MemberLoadKind::Point { a: 3000., p: 1000. },
        ));
        let response = run(&m, "P");
        let reactions = response.support_reactions.unwrap().nodes;
        assert_eq!(reactions.len(), 4);
        for (node, r) in reactions {
            let expected = if node.0 < 2 {
                [0.; 6]
            } else {
                [0., -300., -400., 0., 0., 0.]
            };
            six(r, expected, 1e-6);
        }
        let [x, y, z, ..] = response.disp[4];
        assert!(y > 0.);
        close(x, 0., 1e-10);
        close(z / y, 4. / 3., 1e-9);
        for row in &response.members[&ElemId(1)] {
            close(row.forces[0].1[0].abs(), 500., 1e-6);
        }
        // 交点を直交材の1/3に移す。両端固定で軸剛性比が2対1のため、左が引張、右が圧縮。
        m.nodes[2].coord = [0., -1200., -1600.];
        m.nodes[3].coord = [0., 2400., 3200.];
        let id = ElemId(1);
        let stations = sepika_design_jp::design_position::girder_attachments(&m).unwrap();
        assert_eq!(stations[&id], [1. / 3.]);
        let mut cases = SegmentSolver::girder_cases(&m, &stations).unwrap();
        let case = cases.remove(0).1.unwrap();
        assert_eq!(case.response.member_forces.len(), 2);
        let at = &case
            .response
            .member_forces
            .iter()
            .find(|(member, _)| *member == id)
            .unwrap()
            .1
            .at;
        assert_eq!(
            at.iter().map(|p| p.0).collect::<Vec<_>>(),
            [0., 1. / 3., 0.5, 1.]
        );
        close(at[1].1[0], 2000. / 3., 1e-6);
        close(at[2].1[0], -1000. / 3., 1e-6);
        m.load_cases[0].member.extend(case.transfers);
        let terms = [(LoadCaseId(0), 1.)];
        let loads =
            sepika_solver::common::member_response::StaticMemberLoads::from_terms(&m, Some(&terms))
                .unwrap()
                .with_attachment_cuts(&stations);
        let right = loads
            .point_load_right_forces(&m.elements[1], at[1].0, at[1].1.map(Some))
            .unwrap()
            .unwrap();
        close(right[0].unwrap(), -1000. / 3., 1e-6);
    }

    #[test]
    fn 交差点は接続指定時だけ二本に共有し荷重を直交材にも伝える() {
        let mut m = cantilever();
        for (i, y) in [(2, -3000.), (3, 3000.)] {
            let mut n = m.nodes[0].clone();
            n.id = NodeId(i);
            n.coord = [3000., y, 3000.];
            m.nodes.push(n);
        }
        m.nodes[1].restraint = sepika_core::dof::Dof6Mask::FIXED;
        let mut other = m.elements[0].clone();
        other.id = ElemId(1);
        other.nodes = [NodeId(2), NodeId(3)].into_iter().collect();
        m.elements.push(other);
        m.load_cases[0].member.push(MemberLoad::manual(
            HOST,
            DOWN,
            MemberLoadKind::Point { a: 3000., p: 8000. },
        ));
        for transfer in [false, true] {
            m.frame_connections = vec![FrameConnection::Crossing {
                members: [HOST, ElemId(1)],
                transfer,
                buckling_restraint: false,
            }];
            let result = run(&m, "P");
            assert_eq!(result.disp.len(), if transfer { 5 } else { 4 });
            let reactions = result.support_reactions.unwrap().nodes;
            assert_eq!(reactions.len(), 4);
            for (id, r) in reactions {
                let expected = if transfer {
                    2000.
                } else if id.0 < 2 {
                    4000.
                } else {
                    0.
                };
                close(r[2], expected, 1e-5);
            }
            if transfer {
                for rows in result.members.values() {
                    assert_eq!(rows[0].segment.nodes[1], NodeId(4));
                }
            }
            assert_eq!(m.nodes.len(), 4);
        }
    }

    #[test]
    fn 長期と正負の短期で分割点の両側と描画点間を元の一本で切り替える() {
        use sepika_core::model::LoadCombination;
        let mut m = cantilever();
        cut(&mut m, 2400.);
        let g = &mut m.load_cases[0];
        g.name = "G".into();
        g.kind = LoadCaseKind::Dead;
        g.member
            .push(MemberLoad::full_length_uniform(HOST, DOWN, 6000., 1.));
        let mut p = g.clone();
        p.id = LoadCaseId(1);
        p.kind = LoadCaseKind::Live;
        p.name = "P".into();
        p.member = vec![MemberLoad::manual(
            HOST,
            DOWN,
            MemberLoadKind::Point { a: 2400., p: 3000. },
        )];
        let mut e = p.clone();
        e.id = LoadCaseId(2);
        e.kind = LoadCaseKind::Seismic;
        e.name = "水平".into();
        e.member.clear();
        e.nodal
            .push(NodalLoad::manual(NodeId(1), [1000., 0., 0., 0., 0., 0.]));
        let mut base = LoadCombination::frame_gravity(g.id, p.id);
        base.name = "鉛直".into();
        base.terms = vec![(g.id, 0.25), (p.id, 1.), (g.id, 0.75)];
        m.combinations = vec![base.clone()];
        base.append_signed_pair(&mut m.combinations, e.id, "水平");
        m.load_cases.extend([p, e]);
        m.combinations[2].terms.reverse();
        let mut preview = analyze_segments(&m, &AnalysisSettings::default(), "鉛直").unwrap();
        let responses = preview.short_responses().unwrap();
        assert_eq!(responses.len(), 2);
        for (r, expected_n) in responses.iter().zip([1000., -1000.]) {
            close(
                r.member_cut_mm(HOST, 1234.).unwrap().forces[0],
                expected_n,
                1e-5,
            );
        }
        m.combinations.pop();
        let mut missing = analyze_segments(&m, &AnalysisSettings::default(), "鉛直").unwrap();
        assert!(missing
            .short_responses()
            .unwrap_err()
            .to_string()
            .contains("逆方向"));
        assert_eq!(missing.response.loads.name, "鉛直");
        let ux = |p: &LinearPreview| p.response.disp[1][0];
        let mut positive = 0.;
        for (name, n, term) in [
            ("鉛直", 0., LoadDuration::Long),
            ("鉛直 + 水平", 1000., LoadDuration::Short),
            ("鉛直 - 水平", -1000., LoadDuration::Short),
            ("鉛直", 0., LoadDuration::Long),
        ] {
            let index = preview.sources.iter().position(|s| s.name == name).unwrap();
            preview.select(index).unwrap();
            assert_eq!(preview.sources[preview.active].duration, Some(term));
            assert_eq!(preview.response.loads.name, name);
            let at = preview.response.member_cut_mm(HOST, 2400.).unwrap();
            six(at.forces, [n, 6600., 0., 0., 0., -6480000.], 1e-5);
            six(at.j_side.unwrap(), [n, 3600., 0., 0., 0., -6480000.], 1e-5);
            six(
                preview.response.member_cut_mm(HOST, 3211.5).unwrap().forces,
                [n, 2788.5, 0., 0., 0., -3887866.125],
                1e-5,
            );
            six(
                preview.response.support_reactions.as_ref().unwrap().nodes[0].1,
                [-n, 0., 9000., 0., -25200000., 0.],
                1e-5,
            );
            if n > 0. {
                positive = ux(&preview);
                assert!(positive > 0.);
            } else if n < 0. {
                close(ux(&preview), -positive, 1e-10);
            } else {
                close(ux(&preview), 0., 1e-10);
            }
        }
    }

    #[test]
    fn 同名組合せは識別子で選び標準外係数を長期に見せない() {
        let mut m = cantilever();
        m.load_cases[0].member.push(MemberLoad::manual(
            HOST,
            DOWN,
            MemberLoadKind::Point { a: 3000., p: 8000. },
        ));
        for (id, k) in [(1, 0.5), (0, -1.5)] {
            m.combinations.push(sepika_core::model::LoadCombination {
                id: sepika_core::ids::LoadCombinationId(id),
                name: "長期".into(),
                display_only: true,
                terms: vec![(LoadCaseId(0), k)],
            });
        }
        let mut p = analyze_segments(&m, &AnalysisSettings::default(), "長期 #0").unwrap();
        assert_eq!(p.sources[p.active].duration, None);
        let q = |p: &LinearPreview| p.response.member_cut_mm(HOST, 3000.).unwrap().forces[1];
        close(q(&p), -12000., 1e-5);
        let i = p.sources.iter().position(|s| s.name == "長期 #1").unwrap();
        p.select(i).unwrap();
        close(q(&p), 4000., 1e-5);
        assert_eq!(p.sources[i].formula, "0.5×P");
    }

    #[test]
    fn 水平力の欠落時は短期を重力だけで表示せず元の応答を保つ() {
        let mut m = cantilever();
        m.load_cases = sepika_core::model::default_load_cases();
        m.combinations = sepika_core::model::default_combinations();
        let mut p = analyze_segments(&m, &AnalysisSettings::default(), "DL").unwrap();
        let short = p
            .sources
            .iter()
            .position(|s| s.name == "DL + LL - EX")
            .unwrap();
        assert!(p.select(short).unwrap_err().to_string().contains("水平力"));
        assert!(p
            .short_responses()
            .unwrap_err()
            .to_string()
            .contains("水平力"));
        assert_eq!(p.response.loads.name, "DL");
        assert_eq!(p.sources[p.active].name, "DL");
        assert!(p.select(usize::MAX).is_err());
    }

    #[test]
    fn 範囲外の集中荷重と剛域内の接続を切り捨てずに拒否する() {
        let mut m = cantilever();
        cut(&mut m, 100.);
        m.load_cases[0].member.push(MemberLoad::manual(
            HOST,
            DOWN,
            MemberLoadKind::Point { a: 6001., p: 123. },
        ));
        let error = |m: &Model| {
            analyze_segments(m, &AnalysisSettings::default(), "P")
                .unwrap_err()
                .to_string()
        };
        assert!(error(&m).contains("6001"));
        m.load_cases[0].member[0].kind = MemberLoadKind::Point { a: 1200., p: 123. };
        m.stress_cfg.consider_rigid_zones = true;
        m.elements[0].rigid_zone.length_i = 200.;
        m.elements[0].rigid_zone.source_i = sepika_core::model::ZoneSource::Manual;
        assert!(error(&m).contains("剛域"), "{}", error(&m));
        assert_eq!(m.frame_connections.len(), 1);
    }
}
