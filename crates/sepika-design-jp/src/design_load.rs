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
