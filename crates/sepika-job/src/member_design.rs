//! 保存済みの静的応答と検定対象の断面力を照合し、必要な長期応答を補って部材を検定する。

use crate::AnalysisSettings;
use sepika_core::ids::LoadCaseId;
use sepika_core::model::Model;
pub use sepika_design_jp::design_load::{DesignLoad, MemberDesignLoad, SavedSteelBeamInput};
use sepika_design_jp::steel_route_two::{
    apply_steel_route_two, document_ordinary_seismic_scope, ScopedReport,
};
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
    pub steel_beam_input: Result<SavedSteelBeamInput, String>,
}

pub enum DesignTargets {
    All,
    Single(DesignLoad, LoadTerm),
}

struct GravityResponse {
    forces: Result<Vec<(ElemId, sepika_element::frame::beam::MemberForces)>, String>,
    beam: Vec<(ElemId, GirderColumnFaceEnds)>,
    column: Vec<(ElemId, RcColumnFaceEnds)>,
}

type GravityKey = Vec<(LoadCaseId, u64, Option<*const StaticOnce>)>;

struct DesignRun<'a> {
    model: &'a Model,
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
    mut response: impl FnMut(DesignLoad, &[(LoadCaseId, f64)]) -> Result<VerifiedFrame<'a>, String>,
) -> Vec<DesignCheck> {
    let (expanded, wall_index) = sepika_core::wall_expand::with_wall_index(model);
    let mut run = DesignRun {
        model: &expanded,
        settings,
        wall_index: wall_index.as_ref(),
        prepared: PreparedMemberDesign::new(&expanded),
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
        let load = MemberDesignLoad::resolve(model, Ok(source), fallback);
        let state = load.state.as_ref().ok().copied();
        let combo = match source {
            DesignLoad::Combination(id) => sepika_core::load_combo::combination(model, id).ok(),
            _ => None,
        };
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
                    member_checks: group_member_checks(report.member_checks),
                    rc_column_ductility_advisories: report.rc_column_ductility_advisories,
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
        load: MemberDesignLoad,
        wall_case: &str,
        frame: VerifiedFrame<'_>,
    ) -> Result<ScopedReport, String> {
        let model = self.model;
        let settings = self.settings;
        let wall_index = self.wall_index;
        let VerifiedFrame {
            selected: selected_response,
            cases,
            steel_beam_input,
        } = frame;
        let case_response = |id| cases.iter().find(|(case, _)| *case == id).map(|(_, r)| *r);
        let member_forces = &selected_response.member_forces;
        let panel_moments = &selected_response.panel_moments;
        let sepika_design_jp::design_load::DesignRequirements {
            load_error,
            is_seismic_combo,
            needs_frame_gravity,
            wall_standard_seismic,
            needs_gravity,
            capture_qd1_faces,
            capture_rc_column_faces,
        } = self.requirements.for_load(model, &load);
        let wall_safety_settings = settings.rc_wall_safety;
        let MemberDesignLoad {
            term,
            terms,
            selected_combo_id,
            ..
        } = load;
        let load_terms = terms.as_deref();
        let gravity_terms = load_terms
            .filter(|_| needs_gravity)
            .map_or_else(Vec::new, |terms| {
                sepika_design_jp::design_load::design_gravity_terms(model, terms)
            });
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
            let name = selected_combo_id
                .and_then(|id| sepika_core::load_combo::combination(model, id).ok())
                .map_or("", |c| c.name.as_str());
            format!("荷重組合せ「{name}」: {reason}")
        });
        let gravity_forces = gravity.and_then(|g| g.forces.as_deref().ok());
        let long_member_forces = gravity_forces.filter(|_| needs_frame_gravity);
        let rc_column_gravity_error = gravity_error
            .as_deref()
            .filter(|_| needs_frame_gravity && load_error.is_none());
        let verified_member_load_terms = load_terms.filter(|_| load_error.is_none());
        let steel_beam_source = load_error.is_none().then_some(steel_beam_input);
        let saved_beam_input = steel_beam_source
            .as_ref()
            .and_then(|source| source.as_ref().ok());
        let beam_source_error = steel_beam_source.as_ref().map(|source| match source {
            Ok((_, errors)) => Ok(errors),
            Err(reason) => Err(reason.as_str()),
        });
        let frame_options = sepika_design_jp::MemberDesignCheckOptions {
            term,
            rc_beam_qd1_face_forces: &selected_response.girder_column_face_forces,
            rc_beam_qd1_gravity_faces: gravity.map_or(&[], |g| g.beam.as_slice()),
            steel_panel_column_face_forces: &selected_response.steel_panel_column_face_forces,
            wall_index,
            wall_case,
            load_terms,
            rc_deflection_combination: selected_combo_id,
            steel_beam_span_load_terms: verified_member_load_terms,
            saved_steel_beam_load_terms: saved_beam_input.map(|(terms, _)| terms.as_slice()),
            steel_beam_span_source_error: beam_source_error,
            rc_long_term_source_error: None,
            rc_column_face_forces: &selected_response.rc_column_face_forces,
            rc_column_gravity_face_forces: gravity.map_or(&[], |g| g.column.as_slice()),
            rc_column_gravity_error,
            rc_damage_control: settings.rc_damage_control,
            qd_method: settings.qd_method,
            steel_compression_method: settings.steel_compression_method,
            long_member_forces,
            gravity_load_terms: long_member_forces.map(|_| gravity_terms.as_slice()),
            q_simple_by_elem: None,
            rc_column_ductility_applicability: None,
        };
        let prepared = self.prepared.as_ref().map_err(Clone::clone)?;
        let mut report = prepared.check_saved(member_forces, panel_moments, &frame_options)?;
        if let Some(reason) = &load_error {
            report.skip_for_load_state(reason);
        } else if let Some(reason) = gravity_error.as_ref().filter(|_| needs_frame_gravity) {
            report.skip_missing_frame_gravity(model, reason);
        }
        if is_seismic_combo {
            use sepika_design_jp::wall_check::WallSkipKind;
            let wall_gravity = if let Some(reason) = load_error.as_deref() {
                Err((WallSkipKind::InvalidInput, reason))
            } else if verified_member_load_terms.is_none() {
                Err((
                    WallSkipKind::InvalidInput,
                    "選択した地震組合せと検定断面力が一致せず、壁の地震応答を確認できません",
                ))
            } else if !wall_standard_seismic {
                Err((
                    WallSkipKind::InvalidInput,
                    "短期安全性には自動生成した Ai 地震力 EX・EY の保存組合せが必要です",
                ))
            } else {
                gravity_forces.ok_or_else(|| {
                    (
                        WallSkipKind::MissingResponse,
                        gravity_error
                            .as_deref()
                            .unwrap_or("壁の対応する長期応答不足"),
                    )
                })
            };
            report
                .wall_checks
                .extend(sepika_design_jp::joint_wiring::collect_wall_safety_checks(
                    model,
                    member_forces,
                    wall_index,
                    wall_case,
                    verified_member_load_terms,
                    wall_safety_settings,
                    wall_gravity,
                ));
            if settings.steel_route_two {
                let response = (|| {
                    let terms =
                        verified_member_load_terms.ok_or("地震荷重組合せを確認できません")?;
                    crate::steel_route_two::steel_route_two_demand(
                        model,
                        terms,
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
