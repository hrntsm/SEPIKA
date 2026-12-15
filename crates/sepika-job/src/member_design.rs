//! 保存済みの静的応答と検定対象の断面力を照合し、必要な長期応答を補って部材を検定する。

use crate::AnalysisSettings;
use sepika_core::ids::{ElemId, LoadCaseId, NodeId};
use sepika_core::load_combo::{
    case_design_state, combination_design_state, effective_combination_terms, DesignLoadState,
};
use sepika_core::model::Model;
use sepika_design_jp::steel_route_two::{
    apply_steel_route_two, document_ordinary_seismic_scope, ScopedReport,
};
use sepika_design_jp::LoadTerm;
use sepika_element::frame::beam::MemberForces;
use sepika_solver::statics::analysis::SeismicDir;
use sepika_solver::statics::linear::StaticOnce;
use std::collections::HashMap;

/// 保存時の有効荷重項と、断面力の出所を確認できなかった鋼梁ごとの理由。
pub type SavedSteelBeamInput = (Vec<(LoadCaseId, f64)>, HashMap<ElemId, &'static str>);

/// 選択した荷重ケースまたは保存結果の組合せ名。組合せの添字は保存時と現在で異なり得る。
#[derive(Clone, Copy)]
pub enum DesignLoad<'a> {
    Case(LoadCaseId),
    Seismic(SeismicDir),
    Combination(&'a str),
}

impl DesignLoad<'_> {
    /// 現在の荷重条件で判定する。同名の組合せが複数ある場合は判定できない。
    pub fn state(self, model: &Model) -> Result<DesignLoadState, String> {
        let id = match self {
            Self::Case(id) => id,
            Self::Seismic(dir) => {
                standard_cases(model, dir)
                    .next()
                    .ok_or("荷重ケースの検定用途が未判定です")?
                    .id
            }
            Self::Combination(name) => {
                let mut combos = model.combinations.iter().filter(|c| c.name == name);
                let combo = combos.next().ok_or("保存組合せがありません")?;
                if combos.next().is_some() {
                    return Err("同名組合せが複数あり対象が未判定です".into());
                }
                return combination_design_state(combo, &model.load_cases);
            }
        };
        let case = model
            .load_cases
            .iter()
            .find(|c| c.id == id)
            .ok_or("荷重ケースがありません")?;
        case_design_state(case.kind)
    }

    fn terms(self, model: &Model) -> Option<Vec<(LoadCaseId, f64)>> {
        match self {
            Self::Case(id) => Some(vec![(id, 1.0)]),
            Self::Seismic(dir) => standard_cases(model, dir)
                .next()
                .map(|case| vec![(case.id, 1.0)]),
            Self::Combination(name) => {
                let combo = model.combinations.iter().find(|c| c.name == name)?;
                effective_combination_terms(combo, &model.load_cases).ok()
            }
        }
    }

    /// 保存応答の生成入力から荷重項を復元する。対応する地震ケースや組合せが一意でない場合はエラー。
    pub fn saved_steel_beam_input(
        self,
        model: &Model,
        recorded: &Model,
        response: &StaticOnce,
        member_forces: &[(ElemId, MemberForces)],
    ) -> Result<SavedSteelBeamInput, String> {
        let terms = match self {
            Self::Case(id) => vec![(id, 1.0)],
            Self::Seismic(dir) => {
                let mut cases = standard_cases(recorded, dir);
                let case = cases.next().ok_or("生成入力に地震荷重ケースがありません")?;
                if cases.next().is_some() {
                    return Err("生成入力の地震荷重ケースが重複しています".into());
                }
                vec![(case.id, 1.0)]
            }
            Self::Combination(name) => {
                let mut combos = recorded.combinations.iter().filter(|c| c.name == name);
                let combo = combos.next().ok_or("生成入力に荷重組合せがありません")?;
                if combos.next().is_some() {
                    return Err("生成入力の荷重組合せが重複しています".into());
                }
                effective_combination_terms(combo, &recorded.load_cases)?
            }
        };
        let saved = index_member_rows(&response.member_forces);
        let displayed = index_member_rows(member_forces);
        let row_error = |id| match (saved.get(&id), displayed.get(&id)) {
            (None, _) => Some("保存結果に鋼梁の解析断面力がありません"),
            (_, None) => Some("表示側に鋼梁の解析断面力がありません"),
            (Some(None), _) | (_, Some(None)) => {
                Some("鋼梁の解析断面力が重複し、一意の解析応答を確認できません")
            }
            (Some(Some(saved)), Some(Some(displayed))) => (!same_saved_member_forces(
                std::slice::from_ref(*saved),
                std::slice::from_ref(*displayed),
            ))
            .then_some(
                "表示断面力が選択した荷重状態の保存解析結果と一致しません。選び直してください",
            ),
        };
        let errors = model
            .elements
            .iter()
            .map(|elem| elem.id)
            .filter(|&id| sepika_design_jp::steel::is_saved_steel_beam_target(model, id))
            .filter_map(|id| row_error(id).map(|reason| (id, reason)))
            .collect();
        Ok((terms, errors))
    }
}

fn standard_cases(
    model: &Model,
    dir: SeismicDir,
) -> impl Iterator<Item = &sepika_core::model::LoadCase> {
    model
        .load_cases
        .iter()
        .filter(move |case| crate::static_analysis::standard_seismic_direction(case) == Some(dir))
}

fn index_member_rows(
    forces: &[(ElemId, MemberForces)],
) -> HashMap<ElemId, Option<&(ElemId, MemberForces)>> {
    let mut rows = HashMap::with_capacity(forces.len());
    for row in forces {
        rows.entry(row.0)
            .and_modify(|r| *r = None)
            .or_insert(Some(row));
    }
    rows
}

// NaNを含む同じ保存応答のコピーは、PartialEqだけでは出所の一致を確認できない。
fn same_saved_member_forces(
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

/// 同じ検定対象から特定した荷重状態と有効荷重項。
pub struct MemberDesignLoad<'a> {
    state: Result<DesignLoadState, String>,
    selected_combo_name: Option<&'a str>,
    terms: Option<Vec<(LoadCaseId, f64)>>,
    pub term: LoadTerm,
}

impl<'a> MemberDesignLoad<'a> {
    /// 継続時間が未判定なら指定した期間を維持し、未判定理由を検定に引き継ぐ。
    pub fn resolve(
        model: &Model,
        load: Result<DesignLoad<'a>, String>,
        fallback: LoadTerm,
    ) -> Self {
        let selected_combo_name = match &load {
            Ok(DesignLoad::Combination(name)) => Some(*name),
            _ => None,
        };
        let terms = load.as_ref().ok().and_then(|l| l.terms(model));
        let state = load.and_then(|l| l.state(model));
        let term = match state.as_ref().map(|s| s.duration) {
            Ok(sepika_core::load_combo::LoadDuration::Long) => LoadTerm::Long,
            Ok(sepika_core::load_combo::LoadDuration::Short) => LoadTerm::Short,
            Err(_) => fallback,
        };
        Self {
            state,
            selected_combo_name,
            terms,
            term,
        }
    }
}

/// 同じ荷重状態の保存応答と検定対象。保存応答と一致しない断面力に対応する検定は未検定とする。
pub struct MemberDesignInput<'a> {
    pub load: MemberDesignLoad<'a>,
    pub wall_case: &'a str,
    pub selected_response: Option<&'a StaticOnce>,
    pub member_forces: &'a [(ElemId, MemberForces)],
    pub panel_moments: &'a [(NodeId, [f64; 2])],
    pub steel_beam_input: Result<SavedSteelBeamInput, String>,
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

/// 架構と床の検定結果。床の個別の未検定理由は床の結果に含む。
pub struct DesignChecks {
    pub frame: ScopedReport,
    pub floor: sepika_design_jp::floor::FloorDesignChecks,
}

/// 選択した応答の架構と床を検定する。架構の入力がなければ床だけを検定する。
pub fn check_design(
    model: &Model,
    settings: &AnalysisSettings,
    frame: Option<MemberDesignInput<'_>>,
) -> Result<DesignChecks, String> {
    check_design_with_gravity(model, settings, frame, |model, lc| {
        crate::compute::compute_linear_static(model.clone(), lc).ok()
    })
}

/// 補足の重力応答が得られない場合も、独立に評価できる検定結果を返す。
pub fn check_design_with_gravity(
    model: &Model,
    settings: &AnalysisSettings,
    frame: Option<MemberDesignInput<'_>>,
    solve_gravity: impl FnMut(&Model, LoadCaseId) -> Option<StaticOnce>,
) -> Result<DesignChecks, String> {
    let supports = sepika_design_jp::floor::check_floor_supports(model)?;
    let frame = match frame {
        Some(input) => check_members(model, settings, input, solve_gravity)?,
        None => ScopedReport::default(),
    };
    Ok(DesignChecks {
        frame,
        floor: supports.design()?,
    })
}

fn check_members(
    model: &Model,
    settings: &AnalysisSettings,
    input: MemberDesignInput<'_>,
    mut solve_gravity: impl FnMut(&Model, LoadCaseId) -> Option<StaticOnce>,
) -> Result<ScopedReport, String> {
    let MemberDesignInput {
        load,
        wall_case,
        selected_response,
        member_forces,
        panel_moments,
        steel_beam_input,
    } = input;
    let MemberDesignLoad {
        state,
        term,
        terms,
        selected_combo_name,
    } = load;
    let load_terms = terms.as_deref();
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
    let (expanded, wall_index) = sepika_core::wall_expand::with_wall_index(model);
    let design_model = expanded.as_ref();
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
        use sepika_design_jp::wall_check::WallSkipKind;
        let wall_gravity = if let Some(reason) = load_error.as_deref() {
            Err((WallSkipKind::InvalidInput, reason))
        } else if !matches_saved_member_forces || verified_member_load_terms.is_none() {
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
            gravity_long_owned.as_deref().ok_or_else(|| {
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
            return Ok(apply_steel_route_two(
                report,
                design_model,
                &frame_options,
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
