//! 保存済みの静的応答と検定対象の断面力を照合し、必要な長期応答を補って部材を検定する。

use crate::AnalysisSettings;
use sepika_core::ids::{ElemId, LoadCaseId, NodeId};
use sepika_core::load_combo::DesignLoadState;
use sepika_core::model::Model;
use sepika_design_jp::{LoadTerm, MemberDesignCheckReport};
use sepika_element::frame::beam::MemberForces;
use sepika_solver::statics::linear::StaticOnce;
use std::collections::HashMap;

/// 保存時の有効荷重項と、断面力の出所を確認できなかった鋼梁ごとの理由。
pub type SavedSteelBeamInput = (Vec<(LoadCaseId, f64)>, HashMap<ElemId, &'static str>);

// NaNを含む同じ保存応答のコピーは、PartialEqだけでは出所の一致を確認できない。
pub fn same_saved_member_forces(
    expected: &[(ElemId, MemberForces)],
    observed: &[(ElemId, MemberForces)],
) -> bool {
    let same_value = |a: &f64, b: &f64| a == b || a.to_bits() == b.to_bits();
    expected.len() == observed.len()
        && expected.iter().zip(observed).all(
            |((expected_id, expected), (observed_id, observed))| {
                expected_id == observed_id
                    && expected.at.len() == observed.at.len()
                    && expected.at.iter().zip(&observed.at).all(
                        |((expected_pos, expected), (observed_pos, observed))| {
                            same_value(expected_pos, observed_pos)
                                && expected.iter().zip(observed).all(|(a, b)| same_value(a, b))
                        },
                    )
            },
        )
}

/// 同じ荷重状態の保存応答と検定対象。保存応答と一致しない断面力に対応する検定は未検定とする。
pub struct MemberDesignInput<'a> {
    pub state: Result<DesignLoadState, String>,
    pub term: LoadTerm,
    pub selected_combo_name: Option<&'a str>,
    pub load_terms: Option<&'a [(LoadCaseId, f64)]>,
    pub wall_case: &'a str,
    pub selected_response: Option<&'a StaticOnce>,
    pub member_forces: &'a [(ElemId, MemberForces)],
    pub panel_moments: &'a [(NodeId, [f64; 2])],
    pub steel_beam_input: Result<SavedSteelBeamInput, String>,
}

/// 必要な重力ケースだけを求解し、荷重状態と応答の不足は検定ごとに報告する。
pub fn check_members(
    model: &Model,
    settings: &AnalysisSettings,
    input: MemberDesignInput<'_>,
    mut solve_gravity: impl FnMut(&Model, LoadCaseId) -> Option<StaticOnce>,
) -> Result<MemberDesignCheckReport, String> {
    let MemberDesignInput {
        state,
        term,
        selected_combo_name,
        load_terms,
        wall_case,
        selected_response,
        member_forces,
        panel_moments,
        steel_beam_input,
    } = input;
    let mut load_error = state.as_ref().err().cloned();
    if state
        .as_ref()
        .is_ok_and(|s| !s.combination && s.duration == sepika_core::load_combo::LoadDuration::Short)
    {
        load_error =
            Some("単独の雪・風・地震応力です。G+Pを含む保存組合せを選択してください".into());
    }
    if state.as_ref().is_ok_and(|s| s.combination)
        && model.stress_cfg.tension_only_iteration
        && model.elements.iter().any(|e| {
            matches!(
                e.kind,
                sepika_core::model::ElementKind::Brace { tension_only: true }
            )
        })
    {
        load_error =
            Some("引張専用ブレースの別ケース合成は同一解を保証できないため未検定です".into());
    }
    let expanded_storage;
    let wall_index;
    let design_model: &sepika_core::model::Model =
        if sepika_core::wall_expand::model_has_wall_plates_to_expand(model) {
            let (expanded, index, _wall_report) =
                sepika_core::wall_expand::expand_wall_elements(model);
            wall_index = Some(index);
            expanded_storage = expanded;
            &expanded_storage
        } else {
            wall_index = None;
            model
        };
    let is_seismic_combo = state
        .as_ref()
        .is_ok_and(|s| s.combination && s.action == sepika_core::load_combo::LoadAction::Seismic);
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
    let needs_gravity = needs_frame_gravity || needs_wall_gravity;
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
    let mut gravity_face_responses = Vec::new();
    let mut gravity_error = None;
    let gravity_long_owned = if needs_gravity {
        match crate::complete_design_gravity_forces(&gravity_terms, |lc| {
            solve_gravity(model, lc).map(|r| {
                if capture_qd1_faces || capture_rc_column_faces {
                    let rows = r.member_forces.clone();
                    gravity_face_responses.push(r);
                    rows
                } else {
                    r.member_forces
                }
            })
        }) {
            Ok(forces) => Some(forces),
            Err(reason) => {
                let name = selected_combo_name.unwrap_or_default();
                gravity_error = Some(format!("荷重組合せ「{name}」: {reason}"));
                None
            }
        }
    } else {
        None
    };
    let face_terms: Vec<_> = gravity_face_responses
        .iter()
        .zip(&gravity_terms)
        .map(|(response, &(_, factor))| (response, factor))
        .collect();
    let gravity_faces = if capture_qd1_faces && gravity_long_owned.is_some() {
        sepika_solver::statics::linear::superpose_girder_column_faces(&face_terms)
            .unwrap_or_default()
    } else {
        Vec::new()
    };
    let rc_column_gravity_faces = if capture_rc_column_faces
        && !gravity_terms.is_empty()
        && face_terms.len() == gravity_terms.len()
    {
        sepika_solver::statics::linear::superpose_rc_column_faces(&face_terms)
    } else {
        Vec::new()
    };
    let long_member_forces = gravity_long_owned
        .as_deref()
        .filter(|_| needs_frame_gravity);
    let matches_saved_member_forces = selected_response
        .is_some_and(|response| same_saved_member_forces(&response.member_forces, member_forces));
    let long_member_forces = long_member_forces.filter(|_| matches_saved_member_forces);
    let rc_column_gravity_error = if needs_frame_gravity && load_error.is_none() {
        if matches_saved_member_forces {
            gravity_error.as_deref()
        } else {
            Some("検定断面力と選択した地震組合せの保存応答が一致せず、対応するせん断力を確認できません。組合せを選択し直してください")
        }
    } else {
        None
    };
    if damage_control && is_seismic_combo && load_error.is_none() && !matches_saved_member_forces {
        load_error = Some(
            "検定断面力と選択した地震組合せの保存応答が一致しません。組合せを選択し直してください"
                .into(),
        );
    }
    let rc_long_term_source_error = (term == LoadTerm::Long && !matches_saved_member_forces)
        .then_some("長期検定の断面力と選択したケース・組合せの保存応答が一致しません");
    let verified_member_load_terms = if load_error.is_none() && matches_saved_member_forces {
        load_terms
    } else {
        None
    };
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
        rc_beam_qd1_face_forces: selected_response
            .filter(|_| matches_saved_member_forces)
            .map_or(&[], |response| &response.girder_column_face_forces),
        rc_beam_qd1_gravity_faces: &gravity_faces,
        steel_panel_column_face_forces: selected_response
            .filter(|response| {
                response.panel_moments == panel_moments
                    && (response.member_forces == member_forces
                        || selected_combo_name.is_some() && matches_saved_member_forces)
            })
            .map_or(&[], |response| &response.steel_panel_column_face_forces),
        wall_index: wall_index.as_ref(),
        wall_case,
        load_terms,
        rc_deflection_combination: selected_combo_name,
        steel_beam_span_load_terms: verified_member_load_terms,
        saved_steel_beam_load_terms: saved_beam_input.map(|(terms, _)| terms.as_slice()),
        steel_beam_span_source_error: beam_source_error,
        rc_long_term_source_error,
        rc_column_face_forces: selected_response
            .filter(|_| matches_saved_member_forces)
            .map_or(&[], |response| &response.rc_column_face_forces),
        rc_column_gravity_face_forces: &rc_column_gravity_faces,
        rc_column_gravity_error,
        rc_damage_control: settings.rc_damage_control,
        qd_method: settings.qd_method,
        steel_compression_method: settings.steel_compression_method,
        long_member_forces,
        gravity_load_terms: long_member_forces.map(|_| gravity_terms.as_slice()),
        q_simple_by_elem: None,
        rc_column_ductility_applicability: None,
    };
    let mut report = sepika_design_jp::run_member_design_checks_from_saved_response(
        design_model,
        member_forces,
        panel_moments,
        &frame_options,
    )?;
    if let Some(reason) = &load_error {
        report.skip_for_load_state(reason);
    } else if let Some(reason) = gravity_error.as_ref().filter(|_| needs_frame_gravity) {
        let saved_wall_damage =
            matches_saved_member_forces.then(|| std::mem::take(&mut report.wall_checks));
        if matches_saved_member_forces && rc_column_gravity_error.is_some() {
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
        } else {
            report.skip_for_load_state(reason);
        }
        if let Some(wall_damage) = saved_wall_damage {
            report.wall_checks = wall_damage;
        }
    }
    if is_seismic_combo {
        let wall_gravity = if let Some(reason) = load_error.as_deref() {
            Err(reason)
        } else if !matches_saved_member_forces || verified_member_load_terms.is_none() {
            Err("選択した地震組合せと検定断面力が一致せず、壁の地震応答を確認できません")
        } else if !wall_standard_seismic {
            Err("短期安全性には自動生成した Ai 地震力 EX・EY の保存組合せが必要です")
        } else {
            gravity_long_owned.as_deref().ok_or_else(|| {
                gravity_error
                    .as_deref()
                    .unwrap_or("壁の対応する長期応答不足")
            })
        };
        report
            .wall_checks
            .extend(sepika_design_jp::joint_wiring::collect_wall_safety_checks(
                design_model,
                member_forces,
                wall_index.as_ref(),
                wall_case,
                verified_member_load_terms,
                wall_safety_settings,
                wall_gravity,
            ));
        if settings.steel_route_two {
            let response = (|| {
                if !matches_saved_member_forces {
                    return Err("表示断面力と選択した組合せの保存結果を照合できません".into());
                }
                let name = selected_combo_name.ok_or("地震荷重組合せを確認できません")?;
                let combo = design_model
                    .combinations
                    .iter()
                    .find(|combo| combo.name == name)
                    .ok_or("地震荷重組合せを確認できません")?;
                crate::steel_route_two::steel_route_two_demand(design_model, combo)
            })();
            crate::steel_route_two::apply_steel_route_two(
                &mut report,
                design_model,
                &frame_options,
                response,
            );
        } else {
            crate::steel_route_two::document_ordinary_seismic_scope(&mut report, design_model);
        }
    }
    Ok(report)
}
