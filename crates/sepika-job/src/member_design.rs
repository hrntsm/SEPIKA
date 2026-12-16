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
        let design_model = model;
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
        let MemberDesignLoad {
            state,
            term,
            terms,
            selected_combo_id,
        } = load;
        let load_terms = terms.as_deref();
        let mut load_error = state.as_ref().err().cloned();
        if state.as_ref().is_ok_and(|s| {
            !s.combination && s.duration == sepika_core::load_combo::LoadDuration::Short
        }) {
            load_error =
                Some("単独の雪・風・地震応力です。G+Pを含む保存組合せを選択してください".into());
        }

        let is_seismic_combo = state.as_ref().is_ok_and(|s| {
            s.combination && s.action == sepika_core::load_combo::LoadAction::Seismic
        });
        let damage_control = settings.rc_damage_control;
        let needs_frame_gravity = is_seismic_combo && !damage_control;
        let wall_safety_settings = settings.rc_wall_safety;
        let wall_standard_seismic = is_seismic_combo
            && load_terms.is_some_and(|terms| {
                terms.iter().any(|(id, factor)| {
                    *factor != 0.0
                        && design_model.load_cases.iter().any(|case| {
                            case.id == *id
                                && case.kind == sepika_core::model::LoadCaseKind::Seismic
                                && case.validate_standard_seismic_loads().is_ok()
                                && sepika_core::model::standard_seismic_case_axis(&case.name)
                                    .is_some_and(|axis| {
                                        case.nodal.iter().any(|load| load.values[axis] > 0.0)
                                    })
                        })
                })
            });
        let needs_wall_gravity = wall_standard_seismic
            && load_error.is_none()
            && wall_safety_settings.confirmed().is_ok()
            && design_model.elements.iter().any(|elem| {
                elem.kind == sepika_core::model::ElementKind::Wall
                    && sepika_core::model::is_rc_wall(elem, design_model)
                    && sepika_core::model::wall_is_seismic(elem, design_model)
            });
        let needs_gravity = needs_frame_gravity
            || needs_wall_gravity
            || (is_seismic_combo && settings.steel_route_two);
        let gravity_terms = load_terms
            .filter(|_| needs_gravity)
            .map_or_else(Vec::new, |terms| crate::design_gravity_terms(model, terms));
        let capture_qd1_faces = needs_frame_gravity
            && settings.qd_method != sepika_design_jp::QdMethod::Qd2
            && design_model.elements.iter().any(|e| {
                e.end_offsets_mm != [[0.0; 3]; 2]
                    && design_model.element_section(e).is_some_and(|sec| {
                        matches!(
                            sec.shape,
                            Some(sepika_core::section_shape::SectionShape::RcBeamRect { .. })
                        )
                    })
            });
        let capture_rc_column_faces = needs_frame_gravity
            && design_model.sections.iter().any(|section| {
                matches!(
                    section.shape,
                    Some(
                        sepika_core::section_shape::SectionShape::RcColumnRect { .. }
                            | sepika_core::section_shape::SectionShape::RcColumnCircle { .. }
                    )
                )
            });
        let gravity = needs_gravity
            .then(|| {
                let key = gravity_terms
                    .iter()
                    .map(|&(id, k)| (id, k.to_bits(), case_response(id).map(std::ptr::from_ref)))
                    .collect();
                self.gravity.entry(key).or_insert_with(|| {
                    let mut face_terms = Vec::new();
                    let forces = crate::complete_design_gravity_forces(&gravity_terms, |lc| {
                        let response = case_response(lc)?;
                        if capture_qd1_faces || capture_rc_column_faces {
                            face_terms.push(response);
                        }
                        Some(response.member_forces.as_slice())
                    });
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
        let mut report = self.prepared.as_ref().map_err(Clone::clone)?.check_saved(
            member_forces,
            panel_moments,
            &frame_options,
        )?;
        if let Some(reason) = &load_error {
            report.skip_for_load_state(reason);
        } else if let Some(reason) = gravity_error.as_ref().filter(|_| needs_frame_gravity) {
            let saved_wall_damage = std::mem::take(&mut report.wall_checks);
            let affected: std::collections::HashSet<_> = design_model
                .elements
                .iter()
                .filter(|elem| {
                    design_model.element_section(elem).is_some_and(|sec| {
                    matches!(
                        sec.shape,
                        Some(
                            sepika_core::section_shape::SectionShape::RcBeamRect { .. }
                                | sepika_core::section_shape::SectionShape::RcColumnRect { .. }
                                | sepika_core::section_shape::SectionShape::RcColumnCircle { .. }
                        )
                    ) && sepika_core::structure_kind::structure_kind_of(
                        Some(sec),
                        design_model.element_material(elem).map(|mat| mat.category),
                    ) == sepika_core::structure_kind::StructureKind::Rc
                })
                })
                .map(|elem| elem.id)
                .collect();
            report.skip_except_members(reason, |id| affected.contains(&id), true);
            report.wall_checks = saved_wall_damage;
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
                    design_model,
                    member_forces,
                    wall_index,
                    wall_case,
                    verified_member_load_terms,
                    wall_safety_settings,
                    wall_gravity,
                ));
            if settings.steel_route_two {
                let response = (|| {
                    let id = selected_combo_id.ok_or("地震荷重組合せを確認できません")?;
                    let combo = sepika_core::load_combo::combination(design_model, id)?;
                    crate::steel_route_two::steel_route_two_demand(
                        design_model,
                        combo,
                        member_forces,
                        gravity_forces.ok_or("長期の保存応答が不足しています")?,
                        case_response,
                    )
                })();
                return Ok(apply_steel_route_two(
                    report,
                    design_model,
                    &frame_options,
                    member_forces,
                    response,
                ));
            }
        }
        let mut report = ScopedReport::from(report);
        if is_seismic_combo {
            document_ordinary_seismic_scope(&mut report, design_model);
        }
        Ok(report)
    }
}
