//! 断面検定の対象と荷重状態。
use crate::LoadTerm;
use sepika_core::ids::{ElemId, LoadCaseId};
mod combination;
mod standard;
pub use combination::*;
use sepika_core::load_combo::effective_combination_terms;
use sepika_core::model::{
    standard_seismic_case_axis, LoadCase, LoadCaseKind, LoadCombination, Model,
};
use sepika_element::frame::beam::MemberForces;
use sepika_solver::statics::analysis::SeismicDir;
use sepika_solver::statics::linear::StaticOnce;
pub use standard::*;
use std::collections::HashMap;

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
}

pub fn saved_steel_beam_errors(
    model: &Model,
    response: &StaticOnce,
) -> HashMap<ElemId, &'static str> {
    let saved = index_member_rows(&response.member_forces);
    let row_error = |id| match saved.get(&id) {
        None => Some("保存結果に鋼梁の解析断面力がありません"),
        Some(None) => Some("鋼梁の解析断面力が重複し、一意の解析応答を確認できません"),
        Some(Some(_)) => None,
    };
    model
        .elements
        .iter()
        .map(|elem| elem.id)
        .filter(|&id| crate::steel::is_saved_steel_beam_target(model, id))
        .filter_map(|id| row_error(id).map(|reason| (id, reason)))
        .collect()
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

pub(crate) fn index_member_rows(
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

/// 保存した組合せと成分の評価位置・断面力を照合し、地震成分だけに倍率を適用する。
pub(crate) fn amplified_member_forces(
    total: &MemberForces,
    gravity: &MemberForces,
    seismic: &MemberForces,
    factor: f64,
    sign: f64,
) -> Result<MemberForces, String> {
    if total.at.len() != gravity.at.len() || total.at.len() != seismic.at.len() {
        return Err("組合せと成分の評価位置数が一致しません".into());
    }
    let mut at = Vec::with_capacity(total.at.len());
    for (((pos, total), (g_pos, g)), (e_pos, e)) in
        total.at.iter().zip(&gravity.at).zip(&seismic.at)
    {
        if pos != g_pos
            || pos != e_pos
            || (0..6).any(|d| {
                let scale = total[d].abs().max(g[d].abs()).max(e[d].abs()).max(1.0);
                let residual = (total[d] - g[d] - sign * e[d]).abs();
                !residual.is_finite() || residual > scale * 1e-7
            })
        {
            return Err("組合せ応力と保存した長期・地震応力の和が一致しません".into());
        }
        let forces = std::array::from_fn(|d| g[d] + factor * sign * e[d]);
        if forces.iter().any(|value| !value.is_finite()) {
            return Err("割増し後の応力が非有限です".into());
        }
        at.push((*pos, forces));
    }
    Ok(MemberForces { at })
}

/// 部材検定の荷重項と照合範囲。保存入力だけではRC梁の断面力との一致を保証しない。
#[derive(Clone, Copy, Debug, Default)]
pub enum MemberLoadSource<'a> {
    #[default]
    Unknown,
    /// 選択した荷重項。断面力との一致は未確認。
    Selected(&'a [(LoadCaseId, f64)]),
    /// 解析断面力と一致した荷重項。保存入力は未確認。
    Response(&'a [(LoadCaseId, f64)]),
    /// 鋼梁だけで保存断面力と生成入力を照合済み。
    RecordedSteelBeam(&'a [(LoadCaseId, f64)]),
    /// 断面力と生成入力の両方を照合済み。荷重状態は別途判定する。
    Saved(&'a [(LoadCaseId, f64)]),
    /// 構成ケースの保存応答・実効係数を照合した荷重状態。
    Verified(&'a MemberDesignLoad<'a>),
}

impl<'a> MemberLoadSource<'a> {
    pub(crate) fn response_terms(self) -> Option<&'a [(LoadCaseId, f64)]> {
        match self {
            Self::Verified(load) => load.terms.as_deref(),
            Self::Response(terms) | Self::Saved(terms) => Some(terms),
            _ => None,
        }
    }

    pub(crate) fn selected_terms(self) -> Option<&'a [(LoadCaseId, f64)]> {
        match self {
            Self::Selected(terms) => Some(terms),
            _ => self.response_terms(),
        }
    }
}

/// 同じ検定対象から特定した荷重状態と有効荷重項。
#[derive(Debug)]
pub struct MemberDesignLoad<'a> {
    model: &'a Model,
    combination: Option<&'a LoadCombination>,
    state: Result<DesignLoadState, String>,
    pub(crate) terms: Option<Vec<(LoadCaseId, f64)>>,
    pub term: LoadTerm,
}

impl<'a> MemberDesignLoad<'a> {
    pub fn model(&self) -> &'a Model {
        self.model
    }

    pub fn combination(&self) -> Option<&'a LoadCombination> {
        self.combination
    }

    pub fn state(&self) -> Result<DesignLoadState, &str> {
        self.state.as_ref().copied().map_err(String::as_str)
    }

    pub fn terms(&self) -> &[(LoadCaseId, f64)] {
        self.terms.as_deref().unwrap_or_default()
    }

    /// 標準地震組合せの単独地震ケース、方向（X=0、Y=1）、加力符号。
    pub(crate) fn standard_earthquake(&self) -> Result<(&'a LoadCase, usize, f64), String> {
        self.model.validate_load_case_ids()?;
        let state = self.state()?;
        if !state.combination || state.action != LoadAction::Seismic {
            return Err("長期を含む標準 EX・EY の地震組合せが必要です".into());
        }
        let (case, sign) = self
            .terms()
            .iter()
            .find_map(|&(id, factor)| {
                let case = self.model.load_case(id)?;
                (case.kind == LoadCaseKind::Seismic && factor != 0.0).then_some((case, factor))
            })
            .ok_or("組合せの地震荷重を確認できません")?;
        let axis = standard_seismic_case_axis(&case.name)
            .ok_or("自動生成した Ai 地震力 EX・EY が必要です")?;
        case.validate_standard_seismic_loads()?;
        Ok((case, axis, sign))
    }

    /// 継続時間が未判定なら指定した期間を維持し、未判定理由を検定に引き継ぐ。
    pub fn resolve(model: &'a Model, load: Result<DesignLoad, String>, fallback: LoadTerm) -> Self {
        let mut terms = None;
        let mut combination = None;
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
                    combination = Some(combo);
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
            Ok(crate::design_load::LoadDuration::Long) => LoadTerm::Long,
            Ok(crate::design_load::LoadDuration::Short) => LoadTerm::Short,
            Err(_) => fallback,
        };
        Self {
            model,
            state,
            combination,
            terms,
            term,
        }
    }
}

pub(crate) fn is_design_gravity(kind: LoadCaseKind) -> bool {
    matches!(
        kind,
        LoadCaseKind::Dead | LoadCaseKind::Live | LoadCaseKind::Snow
    )
}

/// 選択組合せの有効係数から非ゼロのG/P/S項を返す。地震・風は対象外。
pub fn design_gravity_terms(model: &Model, terms: &[(LoadCaseId, f64)]) -> Vec<(LoadCaseId, f64)> {
    terms
        .iter()
        .copied()
        .filter(|(id, factor)| {
            *factor != 0.0
                && model
                    .load_cases
                    .iter()
                    .any(|c| c.id == *id && is_design_gravity(c.kind))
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
    wall_standard_seismic: bool,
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
        let mixed_beam_positions = design_model.stress_cfg.full_span_girder_loads
            && design_model
                .elements
                .iter()
                .any(|e| design_model.is_rc_rect_girder(e.id));
        let capture_qd1_faces = mixed_beam_positions
            || qd_method != crate::QdMethod::Qd2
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
            frame: !damage_control || mixed_beam_positions || capture_rc_column_faces,
            wall: needs_wall_gravity,
            steel: steel_route_two || crate::steel::column_beam::has_target(design_model),
            beam_faces: capture_qd1_faces,
            column_faces: capture_rc_column_faces,
        }
    }

    pub fn for_load(&self, load: &MemberDesignLoad<'_>) -> DesignRequirements {
        let design_model = load.model;
        let state = &load.state;
        let load_terms = load.terms.as_deref();
        let mut load_error = state.as_ref().err().cloned();
        if state
            .as_ref()
            .is_ok_and(|s| !s.combination && s.duration == crate::design_load::LoadDuration::Short)
        {
            load_error =
                Some("単独の雪・風・地震応力です。G+Pを含む保存組合せを選択してください".into());
        }

        let is_seismic_combo = state
            .as_ref()
            .is_ok_and(|s| s.combination && s.action == crate::design_load::LoadAction::Seismic);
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

impl DesignRequirements {
    pub fn wall_gravity<'a>(
        &'a self,
        gravity_forces: Option<&'a [(ElemId, MemberForces)]>,
        gravity_error: Option<&'a str>,
    ) -> Result<&'a [(ElemId, MemberForces)], (crate::wall_check::WallSkipKind, &'a str)> {
        use crate::wall_check::WallSkipKind;
        if let Some(reason) = self.load_error.as_deref() {
            Err((WallSkipKind::InvalidInput, reason))
        } else if !self.wall_standard_seismic {
            Err((
                WallSkipKind::InvalidInput,
                "短期安全性には自動生成した Ai 地震力 EX・EY の保存組合せが必要です",
            ))
        } else {
            gravity_forces.ok_or_else(|| {
                (
                    WallSkipKind::MissingResponse,
                    gravity_error.unwrap_or("壁の対応する長期応答不足"),
                )
            })
        }
    }
}
