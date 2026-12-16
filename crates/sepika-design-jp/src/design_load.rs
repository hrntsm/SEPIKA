//! 断面検定の対象と荷重状態。
use crate::LoadTerm;
use sepika_core::ids::{ElemId, LoadCaseId};
use sepika_core::load_combo::{
    case_design_state, effective_combination_terms, effective_design_state, DesignLoadState,
};
use sepika_core::model::Model;
use sepika_element::frame::beam::MemberForces;
use sepika_solver::statics::analysis::SeismicDir;
use sepika_solver::statics::linear::StaticOnce;
use std::collections::HashMap;

/// 保存時の有効荷重項と、断面力の出所を確認できなかった鋼梁ごとの理由。
pub type SavedSteelBeamInput = (Vec<(LoadCaseId, f64)>, HashMap<ElemId, &'static str>);

/// 選択した荷重ケース、地震方向または組合せID。
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum DesignLoad {
    Case(LoadCaseId),
    Seismic(SeismicDir),
    Combination(sepika_core::ids::LoadCombinationId),
}

impl DesignLoad {
    /// 現在の荷重条件で判定する。
    pub fn state(self, model: &Model) -> Result<DesignLoadState, String> {
        MemberDesignLoad::resolve(model, Ok(self), LoadTerm::Long).state
    }

    /// 保存応答の生成入力から荷重項を復元する。対応する地震ケースや組合せが一意でない場合はエラー。
    pub fn saved_steel_beam_input(
        self,
        model: &Model,
        recorded: &Model,
        response: &StaticOnce,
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
            Self::Combination(id) => {
                let combo = sepika_core::load_combo::combination(recorded, id)
                    .map_err(|e| format!("生成入力の{e}"))?;
                effective_combination_terms(combo, &recorded.load_cases)?
            }
        };
        let saved = index_member_rows(&response.member_forces);
        let row_error = |id| match saved.get(&id) {
            None => Some("保存結果に鋼梁の解析断面力がありません"),
            Some(None) => Some("鋼梁の解析断面力が重複し、一意の解析応答を確認できません"),
            Some(Some(_)) => None,
        };
        let errors = model
            .elements
            .iter()
            .map(|elem| elem.id)
            .filter(|&id| crate::steel::is_saved_steel_beam_target(model, id))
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
        .filter(move |case| SeismicDir::from_standard_case(case) == Some(dir))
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

/// 同じ検定対象から特定した荷重状態と有効荷重項。
pub struct MemberDesignLoad {
    pub state: Result<DesignLoadState, String>,
    pub selected_combo_id: Option<sepika_core::ids::LoadCombinationId>,
    pub terms: Option<Vec<(LoadCaseId, f64)>>,
    pub term: LoadTerm,
}

impl MemberDesignLoad {
    pub fn terms(&self) -> &[(LoadCaseId, f64)] {
        self.terms.as_deref().unwrap_or_default()
    }

    /// 継続時間が未判定なら指定した期間を維持し、未判定理由を検定に引き継ぐ。
    pub fn resolve(model: &Model, load: Result<DesignLoad, String>, fallback: LoadTerm) -> Self {
        let mut terms = None;
        let mut selected_combo_id = None;
        let state = load.and_then(|load| {
            let id = match load {
                DesignLoad::Case(id) => id,
                DesignLoad::Seismic(dir) => {
                    let mut cases = standard_cases(model, dir);
                    let id = cases.next().ok_or("荷重ケースの検定用途が未判定です")?.id;
                    if cases.next().is_some() {
                        return Err("地震荷重ケースが重複しています".into());
                    }
                    id
                }
                DesignLoad::Combination(id) => {
                    let combo = sepika_core::load_combo::combination(model, id)?;
                    selected_combo_id = Some(id);
                    let name = &combo.name;
                    let effective = effective_combination_terms(combo, &model.load_cases)
                        .map_err(|reason| format!("荷重組合せ「{name}」: {reason}"))?;
                    let state = effective_design_state(&effective, &model.load_cases);
                    terms = Some(effective);
                    return state;
                }
            };
            terms = Some(vec![(id, 1.0)]);
            case_design_state(model.load_case(id).ok_or("荷重ケースがありません")?.kind)
        });
        let term = match state.as_ref().map(|s| s.duration) {
            Ok(sepika_core::load_combo::LoadDuration::Long) => LoadTerm::Long,
            Ok(sepika_core::load_combo::LoadDuration::Short) => LoadTerm::Short,
            Err(_) => fallback,
        };
        Self {
            state,
            selected_combo_id,
            terms,
            term,
        }
    }
}

/// 選択組合せの有効係数から非ゼロのG/P/S項を返す。地震・風は対象外。
pub fn design_gravity_terms(model: &Model, terms: &[(LoadCaseId, f64)]) -> Vec<(LoadCaseId, f64)> {
    terms
        .iter()
        .copied()
        .filter(|(id, factor)| {
            *factor != 0.0
                && model.load_cases.iter().any(|c| {
                    c.id == *id
                        && matches!(
                            c.kind,
                            sepika_core::model::LoadCaseKind::Dead
                                | sepika_core::model::LoadCaseKind::Live
                                | sepika_core::model::LoadCaseKind::Snow
                        )
                })
        })
        .collect()
}

/// モデルと設定を固定した一回の検定で必要になる重力応答。
pub struct GravityRequirements {
    frame: bool,
    wall: bool,
    steel: bool,
    beam_faces: bool,
    column_faces: bool,
}

pub struct DesignRequirements {
    pub load_error: Option<String>,
    pub is_seismic_combo: bool,
    pub wall_standard_seismic: bool,
    pub needs_frame_gravity: bool,
    pub needs_gravity: bool,
    pub capture_qd1_faces: bool,
    pub capture_rc_column_faces: bool,
}

impl GravityRequirements {
    pub fn new(
        design_model: &Model,
        damage_control: bool,
        qd_method: crate::QdMethod,
        wall_safety_settings: crate::wall_check::WallSafetySettings,
        steel_route_two: bool,
    ) -> Self {
        let needs_wall_gravity = wall_safety_settings.confirmed().is_ok()
            && design_model.elements.iter().any(|elem| {
                elem.kind == sepika_core::model::ElementKind::Wall
                    && sepika_core::model::is_rc_wall(elem, design_model)
                    && sepika_core::model::wall_is_seismic(elem, design_model)
            });
        let capture_qd1_faces = qd_method != crate::QdMethod::Qd2
            && design_model.elements.iter().any(|e| {
                e.end_offsets_mm != [[0.0; 3]; 2]
                    && design_model.element_section(e).is_some_and(|sec| {
                        matches!(
                            sec.shape,
                            Some(sepika_core::section_shape::SectionShape::RcBeamRect { .. })
                        )
                    })
            });
        let capture_rc_column_faces = design_model.sections.iter().any(|section| {
            matches!(
                section.shape,
                Some(
                    sepika_core::section_shape::SectionShape::RcColumnRect { .. }
                        | sepika_core::section_shape::SectionShape::RcColumnCircle { .. }
                )
            )
        });

        Self {
            frame: !damage_control,
            wall: needs_wall_gravity,
            steel: steel_route_two,
            beam_faces: capture_qd1_faces,
            column_faces: capture_rc_column_faces,
        }
    }

    pub fn for_load(&self, design_model: &Model, load: &MemberDesignLoad) -> DesignRequirements {
        let state = &load.state;
        let load_terms = load.terms.as_deref();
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

        let needs_frame_gravity = is_seismic_combo && self.frame;
        DesignRequirements {
            load_error,
            is_seismic_combo,
            wall_standard_seismic,
            needs_frame_gravity,
            needs_gravity: needs_frame_gravity
                || wall_standard_seismic && self.wall
                || is_seismic_combo && self.steel,
            capture_qd1_faces: needs_frame_gravity && self.beam_faces,
            capture_rc_column_faces: needs_frame_gravity && self.column_faces,
        }
    }
}
