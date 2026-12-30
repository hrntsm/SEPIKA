//! 保存済みの静的応答と検定対象の断面力を照合し、必要な長期応答を補って部材を検定する。

use crate::AnalysisSettings;
use sepika_core::ids::LoadCaseId;
use sepika_core::ids::LoadCombinationId;
use sepika_core::model::Model;
pub use sepika_design_jp::design_load::{DesignLoad, MemberDesignLoad};
use sepika_design_jp::steel_route_two::{
    apply_steel_route_two, document_ordinary_seismic_scope, ScopedReport,
};
use sepika_solver::common::member_response::{GirderMoments, StaticMemberLoads};
use sepika_solver::statics::linear::StaticOnce;

use sepika_core::ids::ElemId;
use sepika_design_jp::{
    design_batch::{group_member_checks, CheckStatus, DesignCheck, FrameChecks},
    member_design_check::PreparedMemberDesign,
    LoadTerm,
};
use sepika_solver::statics::linear::{GirderColumnFaceEnds, RcColumnFaceEnds};
use std::collections::HashMap;

/// 構成ケースと係数を照合した応答。表示中の合成応答は借用できる。
pub struct VerifiedFrame<'a> {
    pub selected: std::borrow::Cow<'a, StaticOnce>,
    pub cases: Vec<(LoadCaseId, &'a StaticOnce)>,
}

pub enum DesignTargets {
    All,
    Single(DesignLoad, LoadTerm),
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum CalculationStage {
    Preparation,
    Static,
    Frame,
    Floor,
}

pub fn needs_segments(model: &Model) -> Result<bool, String> {
    let split = !model.frame_connections.is_empty()
        && model
            .linear_frame_topology()?
            .segments
            .values()
            .any(|parts| parts.len() > 1);
    Ok(split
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
                .any(|e| e.kind == sepika_core::model::ElementKind::Wall)))
}

pub struct GirderChecks {
    pub responses: crate::static_analysis::StaticAllComputed,
    pub beams: Vec<sepika_design_jp::floor::BeamCheck>,
    pub slabs: Vec<sepika_design_jp::floor::SlabCheck>,
    pub prepared: Model,
    pub rows: Vec<DesignCheck>,
    pub notices: Vec<sepika_core::diagnostic::Diagnostic>,
    pub support_errors: Vec<String>,
    pub attachments: HashMap<ElemId, Vec<f64>>,
    pub cuts: GirderCuts,
}

pub type GirderCuts = HashMap<LoadCombinationId, HashMap<ElemId, Vec<GirderCut>>>;

/// 同じ荷重組合せ・元材の取付点の局所 N・Qy・Qz [N] と Mx・My・Mz [N·mm]。
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct GirderCut {
    pub xi: f64,
    pub force_sides_n: [[f64; 3]; 2],
    pub i_nmm: [f64; 3],
    pub j_nmm: [f64; 3],
}

/// 線形区間応答から、元材ごとに長期・短期の検定を行う。検定用の荷重・応答は保存しない。
pub fn check_girders(input: &Model, settings: &AnalysisSettings) -> Result<GirderChecks, String> {
    let (work, report) =
        crate::segment_analysis::prepare_segments(input, settings).map_err(|e| e.to_string())?;
    calculate_members(work, settings, report.notices, true, true, |_| Ok(()))
}

/// 準備済みの入力でケースを一度だけ解く。検定時だけ取付点の伝達力を応力回復に使う。
pub fn calculate_members(
    mut work: Model,
    settings: &AnalysisSettings,
    notices: Vec<sepika_core::diagnostic::Diagnostic>,
    segmented: bool,
    design: bool,
    mut advance: impl FnMut(CalculationStage) -> Result<(), String>,
) -> Result<GirderChecks, String> {
    use crate::static_analysis::{
        available_combination_terms, combination_terms, compose_response, is_empty_lateral_case,
        StaticAllComputed, StaticFailure,
    };
    use sepika_solver::statics::linear::segments::SegmentSolver;
    advance(CalculationStage::Static)?;
    let stations = if segmented {
        sepika_design_jp::design_position::girder_attachments(&work)?
    } else {
        HashMap::new()
    };
    let mut responses = StaticAllComputed::default();
    let mut failures = HashMap::new();
    let mut moments = GirderMoments::default();
    let mut cuts = HashMap::new();
    let counts: Vec<_> = work
        .load_cases
        .iter()
        .map(|case| case.member.len())
        .collect();
    if segmented {
        let results =
            SegmentSolver::girder_cases(&work, &stations).map_err(|e| format!("{e:?}"))?;
        for (case, (id, result)) in work.load_cases.iter_mut().zip(results) {
            if is_empty_lateral_case(case) {
                failures.insert(id, format!("{}　水平力がありません", case.name));
                continue;
            }
            match result {
                Ok(run) => {
                    moments.0.insert(id, run.moments);
                    case.member.extend(run.transfers);
                    responses.cases.push((id, run.response));
                }
                Err(e) => {
                    failures.insert(id, format!("{}　{e}", case.name));
                }
            }
        }
        for case in &work.load_cases {
            if let Some(e) = failures.get(&case.id) {
                responses
                    .failures
                    .push(StaticFailure::Case(case.id, e.clone()));
            }
        }
        for combo in &work.combinations {
            match available_combination_terms(&work, combo.id, |id| {
                responses.cases.iter().any(|(k, _)| *k == id)
            }) {
                Ok(terms) => responses.combos.push((combo.id, terms)),
                Err(e) => responses
                    .failures
                    .push(StaticFailure::Combination(combo.id, e)),
            }
        }
    } else {
        responses = crate::static_analysis::compute_static_all(work.clone())?;
    }
    let cases = &responses.cases;
    let rows = if design {
        advance(CalculationStage::Frame)?;
        if segmented {
            work.prepare_run_sections(
                &sepika_design_jp::design_position::GIRDER_STATIONS,
                &stations,
            )?;
        }
        check_frames_at(
            &work,
            settings,
            DesignTargets::All,
            segmented.then(|| (stations.clone(), &moments)),
            |source, terms| {
                let DesignLoad::Combination(id) = source else {
                    return Err("荷重組合せが必要です".into());
                };
                if combination_terms(&work, id)? != terms || terms.is_empty() {
                    return Err("検定用の荷重組合せを確認できません".into());
                }
                for (case, _) in terms {
                    if let Some(reason) = failures.get(case) {
                        return Err(reason.clone());
                    }
                }
                let selected =
                    compose_response(terms, cases, || Err("構成ケースがありません".into()))?;
                if !segmented {
                    return Ok(VerifiedFrame {
                        selected: std::borrow::Cow::Owned(selected),
                        cases: cases.iter().map(|(id, r)| (*id, r)).collect(),
                    });
                }
                let loads =
                    StaticMemberLoads::for_girders(&work, Some(terms), &moments, |_, _| 1.)?
                        .with_attachment_cuts(&stations);
                let mut members = HashMap::new();
                for (member, mf) in &selected.member_forces {
                    let points = loads.moment_jumps(*member);
                    if points.is_empty() {
                        continue;
                    }
                    let length_mm = work.member_length(&work.elements[member.index()]);
                    let mut pairs = Vec::new();
                    for point in points {
                        let &(xi, left) = mf
                            .at
                            .iter()
                            .find(|(xi, _)| xi * length_mm == point.x_mm)
                            .ok_or("取付点の断面力がありません")?;
                        let left = left.map(Some);
                        let right = loads
                            .point_load_right_forces(&work.elements[member.index()], xi, left)?
                            .unwrap_or(left);
                        let components = |values: [Option<f64>; 6]| -> Result<[f64; 6], String> {
                            let values = values.map(|v| v.unwrap_or(f64::NAN));
                            if !values.iter().all(|f| f.is_finite()) {
                                return Err("取付点の断面力が未確定です".into());
                            }
                            Ok(values)
                        };
                        let [ni, qyi, qzi, mi_x, mi_y, mi_z] = components(left)?;
                        let [nj, qyj, qzj, mj_x, mj_y, mj_z] = components(right)?;
                        pairs.push(GirderCut {
                            xi,
                            force_sides_n: [[ni, qyi, qzi], [nj, qyj, qzj]],
                            i_nmm: [mi_x, mi_y, mi_z],
                            j_nmm: [mj_x, mj_y, mj_z],
                        });
                    }
                    members.insert(*member, pairs);
                }
                cuts.insert(id, members);
                Ok(VerifiedFrame {
                    selected: std::borrow::Cow::Owned(selected),
                    cases: cases.iter().map(|(id, r)| (*id, r)).collect(),
                })
            },
        )
    } else {
        Vec::new()
    };
    for (case, count) in work.load_cases.iter_mut().zip(counts) {
        case.member.truncate(count);
    }
    let (beams, slabs, support_errors) = if design {
        advance(CalculationStage::Floor)?;
        check_floor(&work)?
    } else {
        Default::default()
    };
    Ok(GirderChecks {
        responses,
        beams,
        slabs,
        cuts,
        prepared: work,
        rows,
        notices,
        support_errors,
        attachments: stations,
    })
}

struct GravityResponse {
    forces: Result<Vec<(ElemId, sepika_element::frame::beam::MemberForces)>, String>,
    beam: Vec<(ElemId, GirderColumnFaceEnds)>,
    column: Vec<(ElemId, RcColumnFaceEnds)>,
}

type GravityKey = Vec<(LoadCaseId, u64, Option<*const StaticOnce>)>;

struct DesignRun<'a> {
    settings: &'a AnalysisSettings,
    wall_index: Option<&'a sepika_core::wall_expand::WallExpansionIndex>,
    prepared: Result<PreparedMemberDesign<'a>, String>,
    requirements: sepika_design_jp::design_load::GravityRequirements,
    gravity: HashMap<GravityKey, GravityResponse>,
}

/// 個別または登録順の全検定を実行し、表示専用・失敗も対象行に残す。
pub fn check_frames<'a>(
    model: &Model,
    settings: &AnalysisSettings,
    targets: DesignTargets,
    response: impl FnMut(DesignLoad, &[(LoadCaseId, f64)]) -> Result<VerifiedFrame<'a>, String>,
) -> Vec<DesignCheck> {
    check_frames_at(model, settings, targets, None, response)
}

fn check_frames_at<'a>(
    model: &Model,
    settings: &AnalysisSettings,
    targets: DesignTargets,
    attachments: Option<(HashMap<ElemId, Vec<f64>>, &GirderMoments)>,
    mut response: impl FnMut(DesignLoad, &[(LoadCaseId, f64)]) -> Result<VerifiedFrame<'a>, String>,
) -> Vec<DesignCheck> {
    let (expanded, wall_index) = sepika_core::wall_expand::with_wall_index(model);
    let mut run = DesignRun {
        settings,
        wall_index: wall_index.as_ref(),
        prepared: PreparedMemberDesign::new(&expanded).map(|p| match attachments {
            Some((stations, moments)) => p.with_attachments(stations, moments),
            None => p,
        }),
        requirements: sepika_design_jp::design_load::GravityRequirements::new(
            &expanded,
            settings.rc_damage_control,
            settings.qd_method,
            settings.rc_wall_safety,
            settings.steel_route_two,
        ),
        gravity: HashMap::new(),
    };
    let mut evaluate = |source: DesignLoad, fallback: LoadTerm| {
        let load = MemberDesignLoad::resolve(&expanded, Ok(source), fallback);
        let state = load.state().ok();
        let combo = load.combination();
        let status = if combo.is_some_and(|c| c.display_only) {
            CheckStatus::DisplayOnly
        } else {
            let result = response(source, load.terms()).and_then(|frame| {
                let wall_case = match source {
                    DesignLoad::Case(id) => format!("case:{}", id.0),
                    DesignLoad::Seismic(dir) => format!("case:Seismic({dir:?})"),
                    DesignLoad::Combination(id) => {
                        format!("combo:{}:{}", id.0, combo.map_or("", |c| c.name.as_str()))
                    }
                };
                run.check_members(load, &wall_case, frame)
            });
            match result {
                Ok(report) => CheckStatus::Checked(FrameChecks {
                    column_beam_ratios: report.column_beam_ratios,
                    route_two_stories: report.route_two_stories,
                    member_checks: group_member_checks(report.member_checks),
                    diagnostics: report.diagnostics,
                    rc_column_ductility_advisories: report.rc_column_ductility_advisories,
                    rc_section_references: report.rc_section_references,
                    joint_checks: report.joint_checks,
                    wall_checks: report.wall_checks,
                }),
                Err(reason) => CheckStatus::Failed(reason),
            }
        };
        DesignCheck {
            source,
            state,
            status,
        }
    };
    match targets {
        DesignTargets::All => model
            .combinations
            .iter()
            .map(|c| evaluate(DesignLoad::Combination(c.id), LoadTerm::Long))
            .collect(),
        DesignTargets::Single(source, fallback) => vec![evaluate(source, fallback)],
    }
}

/// 架構の入力を確認して剛域と仕口パネルを反映する。床だけを検定する場合は架構の検証を省く。
pub fn prepare_design(
    model: &mut Model,
    check_frame: bool,
) -> Result<Vec<sepika_element::springs::panel_gen::GeneratedPanel>, String> {
    if check_frame {
        model.check_frame_analysis()?;
        model.validate_local_frames()?;
        sepika_design_jp::validate_model_steel_inputs(model)?;
    }
    crate::prepare::apply_rigid_zones_and_panels(model)
}

/// 荷重組合せに依存しない床・小梁の検定。
pub fn check_floor(model: &Model) -> Result<sepika_design_jp::floor::FloorDesignChecks, String> {
    sepika_design_jp::floor::check_floor_supports(model)?.design()
}

impl DesignRun<'_> {
    fn check_members(
        &mut self,
        load: MemberDesignLoad<'_>,
        wall_case: &str,
        frame: VerifiedFrame<'_>,
    ) -> Result<ScopedReport, String> {
        let model = load.model();
        let settings = self.settings;
        let wall_index = self.wall_index;
        let VerifiedFrame {
            selected: selected_response,
            cases,
        } = frame;
        let case_response = |id| cases.iter().find(|(case, _)| *case == id).map(|(_, r)| *r);
        let member_forces = &selected_response.member_forces;
        let panel_moments = &selected_response.panel_moments;
        let requirements = self.requirements.for_load(&load);
        let load_error = &requirements.load_error;
        let sepika_design_jp::design_load::DesignRequirements {
            is_seismic_combo,
            needs_frame_gravity,
            needs_gravity,
            capture_qd1_faces,
            capture_rc_column_faces,
            ..
        } = requirements;
        let wall_safety_settings = settings.rc_wall_safety;
        let gravity_terms = if needs_gravity {
            sepika_design_jp::design_load::design_gravity_terms(model, load.terms())
        } else {
            Vec::new()
        };
        let gravity = needs_gravity
            .then(|| {
                let key = gravity_terms
                    .iter()
                    .map(|&(id, k)| (id, k.to_bits(), case_response(id).map(std::ptr::from_ref)))
                    .collect();
                self.gravity.entry(key).or_insert_with(|| {
                    let mut face_terms = Vec::new();
                    let forces = sepika_solver::statics::linear::complete_design_gravity_forces(
                        &gravity_terms,
                        |lc| {
                            let response = case_response(lc)?;
                            if capture_qd1_faces || capture_rc_column_faces {
                                face_terms.push(response);
                            }
                            Some(response.member_forces.as_slice())
                        },
                    );
                    let face_terms: Vec<_> = face_terms
                        .into_iter()
                        .zip(&gravity_terms)
                        .map(|(r, &(_, k))| (r, k))
                        .collect();
                    let beam = if capture_qd1_faces && forces.is_ok() {
                        sepika_solver::statics::linear::superpose_girder_column_faces(&face_terms)
                            .unwrap_or_default()
                    } else {
                        Vec::new()
                    };
                    let column = if capture_rc_column_faces
                        && !gravity_terms.is_empty()
                        && face_terms.len() == gravity_terms.len()
                    {
                        sepika_solver::statics::linear::superpose_rc_column_faces(&face_terms)
                    } else {
                        Vec::new()
                    };
                    GravityResponse {
                        forces,
                        beam,
                        column,
                    }
                })
            })
            .map(|g| &*g);
        let gravity_error = gravity.and_then(|g| g.forces.as_ref().err()).map(|reason| {
            let name = load.combination().map_or("", |c| c.name.as_str());
            format!("荷重組合せ「{name}」: {reason}")
        });
        let gravity_forces = gravity.and_then(|g| g.forces.as_deref().ok());
        let long_member_forces = gravity_forces.filter(|_| needs_frame_gravity);
        let rc_column_gravity_error = gravity_error
            .as_deref()
            .filter(|_| needs_frame_gravity && load_error.is_none());
        let frame_options = sepika_design_jp::MemberDesignCheckOptions {
            rc_beam_qd1_face_forces: &selected_response.girder_column_face_forces,
            rc_beam_qd1_gravity_faces: gravity.map_or(&[], |g| g.beam.as_slice()),
            steel_panel_column_face_forces: &selected_response.steel_panel_column_face_forces,
            support_reactions: selected_response.support_reactions.as_ref(),
            steel_panel_girder_face_forces: &selected_response.steel_panel_girder_face_forces,
            wall_index,
            wall_case,
            rc_column_face_forces: &selected_response.rc_column_face_forces,
            rc_column_gravity_face_forces: gravity.map_or(&[], |g| g.column.as_slice()),
            rc_column_gravity_error,
            rc_damage_control: settings.rc_damage_control,
            qd_method: settings.qd_method,
            rc_shear_amplification: settings.rc_shear_amplification,
            rc_beam_checks: settings.rc_beam_checks,
            rc_column_checks: settings.rc_column_checks,
            heavy_snow_zone: settings.heavy_snow_zone,
            rc_wall_shares: load
                .terms()
                .iter()
                .find_map(|&(id, k)| {
                    let case = model.load_case(id)?;
                    if k == 0.
                        || case.kind != sepika_core::model::LoadCaseKind::Seismic
                        || sepika_core::model::standard_seismic_case_axis(&case.name).is_none()
                    {
                        return None;
                    }
                    Some(case_response(id)?.wall_shares.as_slice())
                })
                .unwrap_or_default(),
            rc_attached_shear: settings.rc_attached_shear,
            steel_compression_method: settings.steel_compression_method,
            long_member_forces,
            gravity_load_terms: long_member_forces.map(|_| gravity_terms.as_slice()),
            q_simple_by_elem: None,
            rc_column_ductility_applicability: None,
            ..sepika_design_jp::MemberDesignCheckOptions::verified(&load)
        };
        let prepared = self.prepared.as_ref().map_err(Clone::clone)?;
        let mut report = prepared.check_saved(member_forces, panel_moments, &frame_options)?;
        if let Some(reason) = load_error {
            report.skip_for_load_state(reason);
        } else if let Some(reason) = gravity_error.as_ref().filter(|_| needs_frame_gravity) {
            report.skip_missing_frame_gravity(model, reason);
        }
        if is_seismic_combo {
            report.column_beam_ratios = sepika_design_jp::steel::column_beam::evaluate(
                &load,
                settings.column_beam,
                member_forces,
                gravity_forces,
                |id| case_response(id).map(|r| r.member_forces.as_slice()),
            );
            let wall_gravity = requirements.wall_gravity(gravity_forces, gravity_error.as_deref());
            report
                .wall_checks
                .extend(sepika_design_jp::joint_wiring::collect_wall_safety_checks(
                    model,
                    member_forces,
                    wall_index,
                    wall_case,
                    Some(load.terms()),
                    wall_safety_settings,
                    wall_gravity,
                ));
            if settings.steel_route_two {
                let response = (|| {
                    crate::steel_route_two::steel_route_two_demand(
                        &load,
                        member_forces,
                        gravity_forces.ok_or("長期の保存応答が不足しています")?,
                        case_response,
                    )
                })();
                return Ok(apply_steel_route_two(
                    report,
                    prepared,
                    &frame_options,
                    member_forces,
                    response,
                ));
            }
        }
        let mut report = ScopedReport::from(report);
        if is_seismic_combo {
            document_ordinary_seismic_scope(&mut report, model);
        }
        Ok(report)
    }
}
