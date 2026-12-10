use super::super::*;

use std::collections::{HashMap, HashSet};

use crate::app::result_validity::{decode_recorded_input, same_saved_member_forces};
use sepika_core::model::ElementKind;
use sepika_element::frame::beam::MemberForces;
use sepika_solver::statics::linear::StaticOnce;

type SavedSteelBeamInput = (Vec<(LoadCaseId, f64)>, HashMap<ElemId, &'static str>);
type FloorDesignChecks = (Vec<BeamCheck>, Vec<SlabCheck>, Vec<String>);

fn unique_static_result<'a>(
    mut responses: impl Iterator<Item = &'a StaticOnce>,
) -> Result<&'a StaticOnce, &'static str> {
    let response = responses
        .next()
        .ok_or("選択した荷重状態の保存解析結果がありません")?;
    if responses.next().is_some() {
        return Err("選択した荷重状態の保存解析結果が重複しています");
    }
    Ok(response)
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

impl App {
    pub(in crate::app) fn is_saved_steel_beam_target(
        model: &sepika_core::model::Model,
        id: ElemId,
    ) -> bool {
        model.element(id).is_some_and(|elem| {
            matches!(elem.kind, ElementKind::Beam | ElementKind::Brace { .. })
                && sepika_design_jp::MemberKind::try_of_element(elem, model)
                    == Ok(sepika_design_jp::MemberKind::Girder)
                && model.element_section(elem).is_some_and(|sec| {
                    sepika_design_jp::steel::is_symmetric_h_section(sec)
                        && sepika_core::structure_kind::structure_kind_of(
                            Some(sec),
                            model.element_material(elem).map(|mat| mat.category),
                        ) == sepika_core::structure_kind::StructureKind::S
                })
        })
    }

    pub(in crate::app) fn saved_steel_beam_input(&self) -> Result<SavedSteelBeamInput, String> {
        let bundle = self
            .core
            .scoped
            .results
            .as_ref()
            .ok_or("鋼梁の保存解析結果がありません")?;
        let key = self
            .selected_design_source()
            .ok_or("鋼梁の解析結果の選択がありません")?;
        let response = match &key {
            ResultInputKey::Static(key) => unique_static_result(
                bundle
                    .statics
                    .iter()
                    .filter(move |(stored, _)| stored == key)
                    .map(|(_, r)| r),
            ),
            ResultInputKey::Combo(name) => unique_static_result(
                bundle
                    .combos
                    .iter()
                    .filter(move |(stored, _)| stored == name)
                    .map(|(_, r)| r),
            ),
            _ => unreachable!("静的荷重ケースまたは組合せのみ"),
        }?;
        let mut records = bundle
            .input_records
            .iter()
            .filter(|(stored, _)| *stored == key);
        let (_, bytes) = records
            .next()
            .ok_or("選択した解析結果の生成入力がありません")?;
        if records.next().is_some() {
            return Err("選択した解析結果の生成入力が重複しています".into());
        }
        self.require_result_input(key.clone())?;
        let recorded = decode_recorded_input(&key, bytes, None)?.model;
        let terms = match key {
            ResultInputKey::Static(StaticCaseKey::User(id)) => vec![(id, 1.0)],
            ResultInputKey::Static(StaticCaseKey::Seismic(dir)) => {
                use sepika_core::model::{LoadCaseKind, EX_CASE_NAME, EY_CASE_NAME};
                let name = match dir {
                    SeismicDir::X => EX_CASE_NAME,
                    SeismicDir::Y => EY_CASE_NAME,
                };
                let mut cases = recorded
                    .load_cases
                    .iter()
                    .filter(|case| case.name == name && case.kind == LoadCaseKind::Seismic);
                let case = cases.next().ok_or("生成入力に地震荷重ケースがありません")?;
                if cases.next().is_some() {
                    return Err("生成入力の地震荷重ケースが重複しています".into());
                }
                vec![(case.id, 1.0)]
            }
            ResultInputKey::Combo(name) => {
                let mut combos = recorded
                    .combinations
                    .iter()
                    .filter(|combo| combo.name == name);
                let combo = combos.next().ok_or("生成入力に荷重組合せがありません")?;
                if combos.next().is_some() {
                    return Err("生成入力の荷重組合せが重複しています".into());
                }
                sepika_core::load_combo::effective_combination_terms(combo, &recorded.load_cases)?
            }
            _ => unreachable!("静的荷重ケースまたは組合せのみ"),
        };
        let saved = index_member_rows(&response.member_forces);
        let displayed = index_member_rows(&bundle.member_forces);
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
        let model = &self.core.model;
        let errors = model
            .elements
            .iter()
            .map(|elem| elem.id)
            .filter(|&id| Self::is_saved_steel_beam_target(model, id))
            .filter_map(|id| row_error(id).map(|reason| (id, reason)))
            .collect();
        Ok((terms, errors))
    }

    /// 選択対象の保存係数・種別による状態。単独ケースと組合せを区別する。
    pub fn selected_design_load_state(
        &self,
    ) -> Result<sepika_core::load_combo::DesignLoadState, String> {
        use sepika_core::load_combo::{case_design_state, combination_design_state};
        match self.core.scoped.last_static {
            Some(StaticKey::Combo(index)) => {
                let name = self
                    .core
                    .scoped
                    .results
                    .as_ref()
                    .and_then(|r| r.combos.get(index))
                    .map(|(name, _)| name)
                    .ok_or("選択組合せの解析結果がありません")?;
                let mut combos = self
                    .core
                    .model
                    .combinations
                    .iter()
                    .filter(|c| &c.name == name);
                let combo = combos.next().ok_or("保存組合せがありません")?;
                if combos.next().is_some() {
                    return Err("同名組合せが複数あり対象が未判定です".into());
                }
                combination_design_state(combo, &self.core.model.load_cases)
            }
            Some(StaticKey::Case(key)) => {
                let id = match key {
                    StaticCaseKey::User(id) => Some(id),
                    StaticCaseKey::Seismic(dir) => self.seismic_case_id(dir),
                }
                .ok_or("荷重ケースの検定用途が未判定です")?;
                let case = self
                    .core
                    .model
                    .load_cases
                    .iter()
                    .find(|c| c.id == id)
                    .ok_or("荷重ケースがありません")?;
                case_design_state(case.kind)
            }
            None => Err("検定対象が選択されていません".into()),
        }
    }

    /// 解析結果の member_forces から検定結果を生成する。
    /// 危険断面位置（既定は柱フェイスと中央）の内力に対し、
    /// 材種・部材種別に応じた検定を適用する（令82条・各構造設計規準準拠）。
    /// 節点芯は剛域が有る場合は検定対象外。
    ///
    /// - 部材種別は断面用途と解析結果に基づいて扱う。
    /// - せん断スパン比 M/(Q·d) 用の代表値は、モーメントが最大となる
    ///   検定位置の値を採用する方針で部材単位に求める。
    /// - 柱は軸力＋二軸曲げ（n, my, mz）を検定に渡す。
    /// - 検定器は構造種別（`sepika_core::structure_kind`）で選択する。
    /// - 床板の設計自重が計算不可の場合は理由を通知し、既存の検定結果を消去する。
    pub fn run_design_check(&mut self) {
        self.run_design_check_with_gravity(|model, lc| {
            sepika_job::compute::compute_linear_static(model.clone(), lc).ok()
        });
    }

    pub(in crate::app) fn run_design_check_with_gravity(
        &mut self,
        mut solve_gravity: impl FnMut(
            &sepika_core::model::Model,
            sepika_core::ids::LoadCaseId,
        ) -> Option<sepika_solver::statics::linear::StaticOnce>,
    ) {
        self.retain_study_view_references();
        if self.core.scoped.staleness.results_stale && self.reject_unsupported_panel_results(false)
        {
            return;
        }
        let frame_design_requested = self.core.scoped.last_static.is_some()
            || self.core.scoped.results.as_ref().is_some_and(|r| {
                !r.member_forces.is_empty()
                    || !r.panel_moments.is_empty()
                    || !r.joint_checks.is_empty()
            });
        self.core.scoped.staleness.design_stale = true;
        if let Some(bundle) = self.core.scoped.results.as_mut() {
            bundle.clear_design_results();
        }
        if frame_design_requested {
            if let Err(reason) = self.core.model.validate_local_frames() {
                self.report_error(reason);
                return;
            }
        }
        if frame_design_requested {
            if let Err(reason) = sepika_design_jp::validate_model_steel_inputs(&self.core.model) {
                self.report_error(reason);
                return;
            }
        }
        if let Err(reason) = self.apply_rigid_zones_for_analysis() {
            self.report_error(reason);
            return;
        }
        let has_frame_forces = self
            .core
            .scoped
            .results
            .as_ref()
            .is_some_and(|r| !r.member_forces.is_empty() || !r.panel_moments.is_empty());
        if has_frame_forces || self.core.scoped.last_static.is_some() {
            if let Err(reason) = self.require_selected_static_input() {
                self.report_error(reason);
                return;
            }
        }
        if let Err(error) = sepika_load::floor::validate_one_way_directions(&self.core.model) {
            self.report_error(error.to_string());
            return;
        }
        let mut blocked_slabs = HashSet::new();
        let mut support_errors = Vec::new();
        for slab in &self.core.model.slabs {
            let model = &self.core.model;
            let distribution = sepika_load::floor::distribute_slab(model, slab).and_then(|loads| {
                let w = model.slab_intensity(slab, sepika_core::model::LoadPurpose::Floor);
                if w == model.slab_dead_intensity(slab) {
                    Ok(loads)
                } else {
                    sepika_load::floor::distribute_slab_w(model, slab, w)
                }
            });
            match distribution {
                Ok(_) => {}
                Err(sepika_load::floor::FloorDistributionError::Support(reason)) => {
                    blocked_slabs.insert(slab.id);
                    support_errors.push(reason);
                }
                Err(error) => {
                    self.report_error(format!("床板・小梁検定: {error}"));
                    return;
                }
            }
        }
        let state = self.selected_design_load_state();
        if let Ok(state) = state {
            self.core.design_term = match state.duration {
                sepika_core::load_combo::LoadDuration::Long => LoadTerm::Long,
                sepika_core::load_combo::LoadDuration::Short => LoadTerm::Short,
            };
        }
        let mut load_error = state.as_ref().err().cloned();
        if state.as_ref().is_ok_and(|s| {
            !s.combination && s.duration == sepika_core::load_combo::LoadDuration::Short
        }) {
            load_error =
                Some("単独の雪・風・地震応力です。G+Pを含む保存組合せを選択してください".into());
        }
        if state.as_ref().is_ok_and(|s| s.combination)
            && self.core.model.stress_cfg.tension_only_iteration
            && self.core.model.elements.iter().any(|e| {
                matches!(
                    e.kind,
                    sepika_core::model::ElementKind::Brace { tension_only: true }
                )
            })
        {
            load_error =
                Some("引張専用ブレースの別ケース合成は同一解を保証できないため未検定です".into());
        }
        self.core
            .scoped
            .results
            .get_or_insert_with(ResultsBundle::default);
        let results = self.core.scoped.results.as_ref().unwrap();
        let expanded_storage;
        let wall_index;
        let design_model: &sepika_core::model::Model =
            if sepika_core::wall_expand::model_has_wall_plates_to_expand(&self.core.model) {
                let (expanded, index, _wall_report) =
                    sepika_core::wall_expand::expand_wall_elements(&self.core.model);
                wall_index = Some(index);
                expanded_storage = expanded;
                &expanded_storage
            } else {
                wall_index = None;
                &self.core.model
            };
        let is_seismic_combo = state.as_ref().is_ok_and(|s| {
            s.combination && s.action == sepika_core::load_combo::LoadAction::Seismic
        });
        let damage_control = self.core.analysis_cfg.rc_damage_control;
        let needs_frame_gravity = is_seismic_combo && !damage_control;
        let wall_safety_settings = self.core.analysis_cfg.rc_wall_safety;
        let selected_combo_name = match self.core.scoped.last_static {
            Some(StaticKey::Combo(index)) => {
                results.combos.get(index).map(|(name, _)| name.as_str())
            }
            _ => None,
        };
        let load_terms = match self.core.scoped.last_static {
            Some(StaticKey::Case(key)) => match key {
                StaticCaseKey::User(id) => Some(vec![(id, 1.0)]),
                StaticCaseKey::Seismic(dir) => self.seismic_case_id(dir).map(|id| vec![(id, 1.0)]),
            },
            Some(StaticKey::Combo(_)) => selected_combo_name.and_then(|name| {
                let combo = self
                    .core
                    .model
                    .combinations
                    .iter()
                    .find(|c| c.name == name)?;
                sepika_core::load_combo::effective_combination_terms(
                    combo,
                    &self.core.model.load_cases,
                )
                .ok()
            }),
            None => None,
        };
        let wall_standard_seismic = is_seismic_combo
            && load_terms.as_ref().is_some_and(|terms| {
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
            .as_deref()
            .filter(|_| needs_gravity)
            .map_or_else(Vec::new, |terms| {
                sepika_job::design_gravity_terms(&self.core.model, terms)
            });
        let capture_qd1_faces = is_seismic_combo
            && !damage_control
            && self.core.analysis_cfg.qd_method != sepika_design_jp::QdMethod::Qd2
            && design_model.elements.iter().any(|e| {
                e.end_offsets_mm != [[0.0; 3]; 2]
                    && design_model.element_section(e).is_some_and(|sec| {
                        matches!(
                            sec.shape,
                            Some(sepika_core::section_shape::SectionShape::RcBeamRect { .. })
                        )
                    })
            });
        let capture_rc_column_faces = is_seismic_combo
            && !damage_control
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
        let mut gravity_index = 0;
        let mut gravity_error = None;
        let gravity_long_owned = if needs_gravity {
            match sepika_job::complete_design_gravity_forces(&gravity_terms, |lc| {
                let factor = gravity_terms[gravity_index].1;
                gravity_index += 1;
                solve_gravity(&self.core.model, lc).map(|r| {
                    if capture_qd1_faces || capture_rc_column_faces {
                        let rows = r.member_forces.clone();
                        gravity_face_responses.push((r, factor));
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
        let gravity_faces = if capture_qd1_faces && gravity_long_owned.is_some() {
            let terms: Vec<_> = gravity_face_responses
                .iter()
                .map(|(r, factor)| (r, *factor))
                .collect();
            sepika_solver::statics::linear::superpose_girder_column_faces(&terms)
                .unwrap_or_default()
        } else {
            Vec::new()
        };
        let rc_column_gravity_faces = if capture_rc_column_faces
            && !gravity_terms.is_empty()
            && gravity_face_responses.len() == gravity_terms.len()
        {
            let terms: Vec<_> = gravity_face_responses
                .iter()
                .map(|(r, factor)| (r, *factor))
                .collect();
            sepika_solver::statics::linear::superpose_rc_column_faces(&terms)
        } else {
            Vec::new()
        };
        let long_member_forces = gravity_long_owned
            .as_deref()
            .filter(|_| needs_frame_gravity);
        let wall_case = match self.core.scoped.last_static {
            Some(StaticKey::Case(StaticCaseKey::User(id))) => format!("case:{}", id.0),
            Some(StaticKey::Case(key)) => format!("case:{key:?}"),
            Some(StaticKey::Combo(idx)) => results
                .combos
                .get(idx)
                .map(|(name, _)| format!("combo:{idx}:{name}"))
                .unwrap_or_else(|| format!("combo:{idx}")),
            None => "未選択".into(),
        };
        let selected_response = match self.core.scoped.last_static {
            Some(StaticKey::Case(key)) => results
                .statics
                .iter()
                .find(|(stored_key, _)| *stored_key == key)
                .map(|(_, response)| response),
            Some(StaticKey::Combo(index)) => {
                results.combos.get(index).map(|(_, response)| response)
            }
            None => None,
        };
        let matches_saved_member_forces = selected_response.is_some_and(|response| {
            same_saved_member_forces(&response.member_forces, &results.member_forces)
        });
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
        if damage_control
            && is_seismic_combo
            && load_error.is_none()
            && !matches_saved_member_forces
        {
            load_error = Some("検定断面力と選択した地震組合せの保存応答が一致しません。組合せを選択し直してください".into());
        }
        let rc_long_term_source_error = (self.core.design_term == LoadTerm::Long
            && !matches_saved_member_forces)
            .then_some("長期検定の断面力と選択したケース・組合せの保存応答が一致しません");
        let verified_member_load_terms = if load_error.is_none() && matches_saved_member_forces {
            load_terms.as_deref()
        } else {
            None
        };
        let steel_beam_source =
            (frame_design_requested && load_error.is_none()).then(|| self.saved_steel_beam_input());
        let saved_beam_input = steel_beam_source
            .as_ref()
            .and_then(|source| source.as_ref().ok());
        let beam_source_error = steel_beam_source.as_ref().map(|source| match source {
            Ok((_, errors)) => Ok(errors),
            Err(reason) => Err(reason.as_str()),
        });
        let frame_options = sepika_design_jp::MemberDesignCheckOptions {
            term: self.core.design_term,
            rc_beam_qd1_face_forces: selected_response
                .filter(|_| matches_saved_member_forces)
                .map_or(&[], |response| &response.girder_column_face_forces),
            rc_beam_qd1_gravity_faces: &gravity_faces,
            steel_panel_column_face_forces: selected_response
                .filter(|response| {
                    response.panel_moments == results.panel_moments
                        && (response.member_forces == results.member_forces
                            || selected_combo_name.is_some()
                                && same_saved_member_forces(
                                    &response.member_forces,
                                    &results.member_forces,
                                ))
                })
                .map_or(&[], |response| &response.steel_panel_column_face_forces),
            wall_index: wall_index.as_ref(),
            wall_case: &wall_case,
            load_terms: load_terms.as_deref(),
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
            rc_damage_control: self.core.analysis_cfg.rc_damage_control,
            qd_method: self.core.analysis_cfg.qd_method,
            steel_compression_method: self.core.analysis_cfg.steel_compression_method,
            long_member_forces,
            gravity_load_terms: long_member_forces.map(|_| gravity_terms.as_slice()),
            q_simple_by_elem: None,
            rc_column_ductility_applicability: None,
        };
        let frame_report = if frame_design_requested {
            sepika_design_jp::run_member_design_checks_from_saved_response(
                design_model,
                &results.member_forces,
                &results.panel_moments,
                &frame_options,
            )
        } else {
            Ok(sepika_design_jp::MemberDesignCheckReport::default())
        };
        let mut report = match frame_report {
            Ok(report) => report,
            Err(reason) => {
                self.report_error(reason);
                return;
            }
        };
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
            } else if damage_control && self.core.design_term == sepika_design_jp::LoadTerm::Short {
                use sepika_core::section_shape::SectionShape;
                use sepika_core::structure_kind::{structure_kind_of, StructureKind};
                let rc_members: std::collections::HashSet<_> = design_model
                    .elements
                    .iter()
                    .filter(|elem| {
                        let sec = elem
                            .section
                            .and_then(|id| design_model.sections.get(id.index()));
                        let category = design_model.element_material(elem).map(|m| m.category);
                        structure_kind_of(sec, category) == StructureKind::Rc
                            && matches!(
                                sec.and_then(|s| s.shape.as_ref()),
                                Some(
                                    SectionShape::RcBeamRect { .. }
                                        | SectionShape::RcColumnRect { .. }
                                        | SectionShape::RcColumnCircle { .. }
                                )
                            )
                    })
                    .map(|elem| elem.id)
                    .collect();
                report.skip_except_members(reason, |elem| rc_members.contains(&elem), false);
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
                    &results.member_forces,
                    wall_index.as_ref(),
                    &wall_case,
                    verified_member_load_terms,
                    wall_safety_settings,
                    wall_gravity,
                ));
        }
        if is_seismic_combo {
            if self.core.analysis_cfg.steel_route_two {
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
                    sepika_job::steel_route_two::steel_route_two_demand(design_model, combo)
                })();
                super::steel_route_two::apply_steel_route_two(
                    &mut report,
                    design_model,
                    &frame_options,
                    response,
                );
            } else {
                super::steel_route_two::document_ordinary_seismic_scope(&mut report, design_model);
            }
        }
        let joint_checks = report
            .joint_checks
            .into_iter()
            .map(|(node, label, outcome)| JointCheck {
                node,
                label,
                outcome,
            })
            .collect();
        let (beam_checks, mut slab_checks, transfer_errors) = match self.floor_design_checks() {
            Ok(checks) => checks,
            Err(reason) => {
                self.report_error(reason);
                return;
            }
        };
        slab_checks.retain(|(id, _)| !blocked_slabs.contains(id));
        support_errors.extend(transfer_errors);

        let member_checks = group_member_checks(report.member_checks);

        if let Some(bundle) = self.core.scoped.results.as_mut() {
            bundle.member_checks = member_checks;
            bundle.rc_column_ductility_advisories = report.rc_column_ductility_advisories;
            bundle.joint_checks = joint_checks;
            bundle.wall_checks = report.wall_checks;
            bundle.beam_checks = beam_checks;
            bundle.slab_checks = slab_checks;
            bundle.design_contract_version =
                Some(sepika_core::result_contract::DESIGN_CONTRACT_VERSION);
            self.core.scoped.staleness.design_stale = false;
            self.clear_result_contract_notice();
        }
        self.record_design_input();
        if !support_errors.is_empty() {
            support_errors.sort();
            support_errors.dedup();
            self.report_error(format!("床板・小梁検定: {}", support_errors.join(" / ")));
        }
    }

    /// 床の中での小梁・スラブ設計を算定する（`run_design_check` から呼ぶ）。
    ///
    /// - 二次部材小梁: 二次部材の反力の逐次伝達（[`sepika_load::cascade`]）が求めた荷重
    ///   （床板分配の辺荷重・自重・架け側から渡された集中荷重）を単純梁または片持ち梁と
    ///   して検定する。
    /// - 主架構と両端の実位置が完全に重複する小梁は、理由付きで検定を止める。
    /// - 鋼小梁の材料・必要板厚・Fの不備はエラーを返す。対象外の二次部材や分配荷重不足は「未」とする。
    /// - スラブ: 矩形スラブの短辺を設計スパンとし、一方向版として設計曲げモーメントと
    ///   必要鉄筋量を算定する（鋼小梁・SD295 鉄筋の既定値を用いる）。
    pub(crate) fn floor_design_checks(&self) -> Result<FloorDesignChecks, String> {
        use sepika_core::model::LoadPurpose;
        use sepika_design_jp::floor as fd;

        for beam in self.core.model.beams() {
            if beam.section.is_none() || self.core.model.secondary_primary_overlap(beam).is_some() {
                continue;
            }
            if let Some((sec, _, _)) = fd::secondary_beam_steel_e_and_ft(&self.core.model, beam)? {
                for (name, value) in [
                    ("断面せい [mm]", sec.depth),
                    ("断面二次モーメント [mm⁴]", sec.iy),
                ] {
                    if !value.is_finite() || value <= 0.0 {
                        return Err(format!("小梁 {}: {name}は正の有限値が必要です", beam.id.0));
                    }
                }
            }
        }
        let mut beam_checks = Vec::new();
        let mut slab_checks = Vec::new();

        for slab in &self.core.model.slabs {
            let Some(thickness) = self.core.model.slab_plate_thickness(slab) else {
                continue;
            };
            let w = self.core.model.slab_intensity(slab, LoadPurpose::Floor);
            if let Some((lx, ly)) = sepika_load::floor::slab_dimensions(&self.core.model, slab) {
                use sepika_core::model::OneWayDir;
                let span = match slab.one_way() {
                    Some(OneWayDir::X) => lx,
                    Some(OneWayDir::Y) => ly,
                    Some(OneWayDir::Short) if (lx - ly).abs() >= 1e-6 => lx.min(ly),
                    Some(OneWayDir::Short) => continue,
                    None => lx.min(ly),
                };
                if span > 1e-9 {
                    let r = fd::design_slab_oneway(
                        span,
                        w,
                        8.0,
                        thickness,
                        fd::SLAB_DEFAULT_COVER,
                        fd::REBAR_FT_LONG_SD295,
                        fd::SLAB_J_RATIO,
                    );
                    slab_checks.push((slab.id, r));
                }
            }
        }

        let mut support_errors = Vec::new();
        self.design_secondary_beam_checks(&mut beam_checks, &mut support_errors)?;

        Ok((beam_checks, slab_checks, support_errors))
    }

    /// 二次部材の独立検定。小梁は長期略算、間柱は保存した検定専用の条件を使う。
    fn design_secondary_beam_checks(
        &self,
        beam_checks: &mut Vec<crate::app::BeamCheck>,
        support_errors: &mut Vec<String>,
    ) -> Result<(), String> {
        use sepika_core::model::BeamSupport;
        use sepika_core::model::{LoadPurpose, SecondaryMemberKind};
        use sepika_design_jp::floor as fd;
        use sepika_load::floor::joist_extremes;

        let w_of =
            |s: &sepika_core::model::Slab| self.core.model.slab_intensity(s, LoadPurpose::Beam);
        let transfer = match sepika_load::cascade::solve_for_design(&self.core.model, w_of, true) {
            Ok(transfer) => transfer,
            Err(sepika_load::floor::FloorDistributionError::SelfWeight(reason)) => {
                return Err(format!("床板・小梁検定: {reason}"));
            }
            Err(_) => return Ok(()),
        };
        support_errors.extend_from_slice(transfer.support_errors());

        for sm in self.core.model.posts() {
            let Some((_, _, span)) = self.core.model.secondary_member_axis(sm) else {
                continue;
            };
            let post = sepika_design_jp::post::design_post(&self.core.model, sm);
            let mut row = fd::beam_unchecked(span);
            row.ratio = post.ratio();
            row.unchecked = !post.complete();
            row.ok = !row.unchecked && row.ratio <= 1.0;
            for c in &post.combinations {
                if let Some(delta_mm) = c.displacement.as_ref().and_then(|d| d.resultant_mm) {
                    row.deflection = row.deflection.max(delta_mm);
                }
                for p in &c.positions {
                    row.m_max = row.m_max.max(p.forces.mz.abs().max(p.forces.my.abs()));
                    row.q_max = row.q_max.max(p.forces.qy.abs().max(p.forces.qz.abs()));
                }
            }
            let span_ratio = row.deflection / span;
            if span_ratio.is_finite() {
                row.deflection_span_ratio = span_ratio;
            }
            row.post = Some(post);
            beam_checks.push((
                None,
                crate::app::BeamCheckTarget::SecondaryPost { member: sm.id },
                row,
            ));
        }

        for sm in self.core.model.beams() {
            if sm.kind != SecondaryMemberKind::Beam {
                continue;
            }
            let Some((_, _, span)) = self.core.model.secondary_member_axis(sm) else {
                continue;
            };

            let target = crate::app::BeamCheckTarget::SecondaryBeam { member: sm.id };
            let entry = transfer.members.get(&sm.id);
            let region = self.core.model.floor_region_of_beam(sm.id);
            let region_slab = region.and_then(|r| r.slab_ids.first().copied());
            let slab_id = region_slab.or_else(|| entry.and_then(|e| e.rep_slab_id));
            if let Some(reason) = sm
                .section
                .and_then(|id| self.core.model.section(id))
                .zip(self.core.model.secondary_material(sm))
                .and_then(|(sec, mat)| {
                    sepika_core::material_grade::steel_design_scope_issue(sec, mat)
                })
            {
                support_errors.push(format!("小梁 {} の検定未算定: {reason}", sm.id.0));
                beam_checks.push((slab_id, target, fd::beam_unchecked(span)));
                continue;
            }

            let on_single_diaphragm = match region {
                Some(r) => self.core.model.floor_region_on_single_diaphragm(r),
                None => sm.is_cantilever(),
            };
            if !on_single_diaphragm || sm.section.is_none() {
                beam_checks.push((slab_id, target, fd::beam_unchecked(span)));
                continue;
            }
            if let Some(reason) = transfer.member_support_error(sm.id) {
                support_errors.push(format!("小梁 {} の荷重伝達が未確定: {reason}", sm.id.0));
                beam_checks.push((slab_id, target, fd::beam_unchecked(span)));
                continue;
            }

            let Some(entry) = entry.filter(|e| e.distribution_ready) else {
                beam_checks.push((slab_id, target, fd::beam_unchecked(span)));
                continue;
            };

            let Some((sec, e, ft)) = fd::secondary_beam_steel_e_and_ft(&self.core.model, sm)?
            else {
                beam_checks.push((slab_id, target, fd::beam_unchecked(span)));
                continue;
            };
            let z = sec.iy / (sec.depth / 2.0);
            let cantilever = sm.is_cantilever();
            let support = if cantilever {
                BeamSupport::FixedStart
            } else {
                BeamSupport::Pinned
            };
            let ex = joist_extremes(&entry.member_loads, span, e, sec.iy, support)
                .map_err(|reason| format!("小梁 {}: {reason}", sm.id.0))?;
            if ex.w_equiv.abs() <= 1e-9
                && ex.m_max <= 1e-9
                && ex.deflection <= 1e-9
                && ex.q_max <= 1e-9
                && entry.reactions.iter().all(|r| r.abs() <= 1e-9)
            {
                beam_checks.push((slab_id, target, fd::beam_unchecked(span)));
                continue;
            }

            let mut r = fd::design_beam_from_forces(
                span,
                ex.w_equiv,
                ex.m_max,
                ex.q_max,
                ex.deflection,
                z,
                ft,
                fd::joist_deflection_limit_denom(support),
            )
            .map_err(|reason| format!("小梁 {}: {reason}", sm.id.0))?;
            let bolts = sepika_design_jp::floor_bolt::design_beam_bolts(
                &sec.name,
                self.core.model.secondary_beam_bolts.get(&sec.name),
                entry.reactions,
                [true, !cantilever],
                cantilever,
            );
            if let Some(ratio) = bolts.max_ratio() {
                r.ratio = r.ratio.max(ratio);
            }
            r.ok = r.ok && bolts.complete() && r.ratio <= 1.0;
            r.unchecked = !bolts.complete();
            r.bolts = Some(bolts);
            beam_checks.push((slab_id, target, r));
        }
        Ok(())
    }
}
