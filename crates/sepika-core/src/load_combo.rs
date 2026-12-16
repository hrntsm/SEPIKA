use num_rational::BigRational;
use num_traits::ToPrimitive;
use smallvec::SmallVec;

use crate::ids::LoadCaseId;
use crate::model::{LoadCase, LoadCombination};

/// 多雪区域組合せの積雪係数。標準外の直接入力は検定継続時間を自動確認しない。
///
/// - `delta1`: 長期積雪 `DL+LL+δ1・SL` の低減係数（既定 0.7）
/// - `delta3`: 地震時 `DL+LL+δ3・SL±EX/EY` の低減係数（既定 0.35）
///
/// 本実装では直接入力が可能（デフォルト δ1=0.7、δ3=0.35）。
/// 暴風時の δ2 は、風荷重の組合せを生成しないため持たない。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SnowFactors {
    pub delta1: f64,
    pub delta3: f64,
}

impl Default for SnowFactors {
    fn default() -> Self {
        SnowFactors {
            delta1: 0.7,
            delta3: 0.35,
        }
    }
}

/// [`standard_combinations`] への入力ケース指定。
pub struct ComboInput {
    pub dl: LoadCaseId,
    pub ll: LoadCaseId,
    pub seismic_x: Option<LoadCaseId>,
    pub seismic_y: Option<LoadCaseId>,
    pub snow: Option<LoadCaseId>,
    /// 多雪区域か否か（建築基準法施行令86条・同82条）。
    /// `true` の場合、長期に `δ1・S` を加算し、短期地震に `δ3・S` を
    /// 加算した組合せも追加で生成する。
    pub heavy_snow_zone: bool,
    /// 多雪区域の積雪荷重低減係数。`None` は既定値（δ1=0.7、δ3=0.35）。
    pub snow_factors: Option<SnowFactors>,
}

/// 建築基準法施行令82条の標準荷重組合せを生成する。
///
/// 組合せ名は荷重ケースの直接的な名前（DL：固定・LL：積載・EX/EY：地震 X/Y・
/// SL：積雪）で表す。算定式との対応は
/// G→DL・P→LL・K→EX/EY・S→SL（積雪は単一ケースのため方向なし）。
///
/// - 長期: `DL+LL`。多雪区域はさらに `DL+LL+0.7SL`。
/// - 短期積雪: `DL+LL+SL`（`snow` が指定されている場合）。
/// - 短期地震: `DL+LL±EX`・`DL+LL±EY`（±両方向）。多雪区域はさらに
///   `DL+LL+0.35SL±EX`（X・Y 各方向）。
///
/// 各ケースは `seismic_x`/`seismic_y`/`snow` が `Some` の場合のみ生成される。
///
/// 風荷重は算定・生成の対象外のため、暴風の組合せは作らない。風荷重ケースを
/// 定義しても、そのケースを含む組合せは自動生成されない。
pub fn standard_combinations(input: &ComboInput) -> Vec<LoadCombination> {
    let dl = input.dl;
    let ll = input.ll;
    let sf = input.snow_factors.unwrap_or_default();
    let mut combos = vec![LoadCombination {
        id: crate::ids::LoadCombinationId(0),
        display_only: false,
        name: "DL + LL".into(),
        terms: vec![(dl, 1.0), (ll, 1.0)],
    }];

    if input.heavy_snow_zone {
        if let Some(snow) = input.snow {
            combos.push(LoadCombination {
                id: crate::ids::LoadCombinationId(combos.len() as u32),
                display_only: false,
                name: format!("DL + LL + {}SL", trim_f64(sf.delta1)),
                terms: vec![(dl, 1.0), (ll, 1.0), (snow, sf.delta1)],
            });
        }
    }

    if let Some(snow) = input.snow {
        combos.push(LoadCombination {
            id: crate::ids::LoadCombinationId(combos.len() as u32),
            display_only: false,
            name: "DL + LL + SL".into(),
            terms: vec![(dl, 1.0), (ll, 1.0), (snow, 1.0)],
        });
    }

    push_directional(&mut combos, input, input.seismic_x, "EX", sf.delta3);
    push_directional(&mut combos, input, input.seismic_y, "EY", sf.delta3);

    combos
}

/// 係数を組合せ名向けに整形する（末尾の 0 を落とす。例: 0.70 → "0.7"）。
fn trim_f64(v: f64) -> String {
    let s = format!("{v:.3}");
    s.trim_end_matches('0').trim_end_matches('.').to_string()
}

/// 片方向の地震組合せを正・負の順に追加する。多雪区域は積雪込みも追加する。
fn push_directional(
    combos: &mut Vec<LoadCombination>,
    input: &ComboInput,
    case: Option<LoadCaseId>,
    label: &str,
    delta: f64,
) {
    let Some(case) = case else {
        return;
    };
    let dl = input.dl;
    let ll = input.ll;
    combos.push(LoadCombination {
        id: crate::ids::LoadCombinationId(combos.len() as u32),
        display_only: false,
        name: format!("DL + LL + {label}"),
        terms: vec![(dl, 1.0), (ll, 1.0), (case, 1.0)],
    });
    combos.push(LoadCombination {
        id: crate::ids::LoadCombinationId(combos.len() as u32),
        display_only: false,
        name: format!("DL + LL - {label}"),
        terms: vec![(dl, 1.0), (ll, 1.0), (case, -1.0)],
    });
    if input.heavy_snow_zone {
        if let Some(snow) = input.snow {
            let d = trim_f64(delta);
            combos.push(LoadCombination {
                id: crate::ids::LoadCombinationId(combos.len() as u32),
                display_only: false,
                name: format!("DL + LL + {d}SL + {label}"),
                terms: vec![(dl, 1.0), (ll, 1.0), (snow, delta), (case, 1.0)],
            });
            combos.push(LoadCombination {
                id: crate::ids::LoadCombinationId(combos.len() as u32),
                display_only: false,
                name: format!("DL + LL + {d}SL - {label}"),
                terms: vec![(dl, 1.0), (ll, 1.0), (snow, delta), (case, -1.0)],
            });
        }
    }
}

/// 断面検定などから使う単純版
/// （長期 DL+LL / 短期積雪 DL+LL+SL / 短期地震 DL+LL±EX/EY の正負両加力）。
/// 内部では [`standard_combinations`] に委譲する。多雪区域の係数付き組合せが
/// 必要な場合は [`standard_combinations`] を直接使う。
pub fn auto_combinations(
    dl_case: LoadCaseId,
    ll_case: LoadCaseId,
    seismic_x: Option<LoadCaseId>,
    seismic_y: Option<LoadCaseId>,
    snow_case: Option<LoadCaseId>,
) -> Vec<LoadCombination> {
    let input = ComboInput {
        dl: dl_case,
        ll: ll_case,
        seismic_x,
        seismic_y,
        snow: snow_case,
        heavy_snow_zone: false,
        snow_factors: None,
    };
    standard_combinations(&input)
}

/// 許容応力度に用いる荷重継続時間。名称とは独立に判定する。
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum LoadDuration {
    Long,
    Short,
}

/// 検定対象の作用。地震用重量の積載ケースは検定用重力荷重に含めない。
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum LoadAction {
    Gravity,
    Snow,
    Wind,
    Seismic,
}

/// 荷重状態の継続時間と作用。単独ケースは法令の組合せ検定を表さない。
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct DesignLoadState {
    pub duration: LoadDuration,
    pub action: LoadAction,
    pub combination: bool,
}

/// 保存種別から単独ケースの荷重状態を判定する。不明種別・地震重量用は未判定。
pub fn case_design_state(kind: crate::model::LoadCaseKind) -> Result<DesignLoadState, String> {
    use crate::model::LoadCaseKind as K;
    let (duration, action) = match kind {
        K::Dead | K::Live => (LoadDuration::Long, LoadAction::Gravity),
        K::Snow => (LoadDuration::Short, LoadAction::Snow),
        K::Wind => (LoadDuration::Short, LoadAction::Wind),
        K::Seismic => (LoadDuration::Short, LoadAction::Seismic),
        K::LiveSeismic => return Err("地震重量用積載は検定用の重力荷重ではありません".into()),
        K::Other => return Err("荷重種別が未指定のため継続時間を判定できません".into()),
    };
    Ok(DesignLoadState {
        duration,
        action,
        combination: false,
    })
}

/// 同一ケースの係数を正確に合計し、最後に最近接の f64（中間値は偶数側）に丸める。
/// 係数がゼロのケースも含めて初出順で返し、参照欠落や非有限の入力・結果はエラーにする。
pub fn effective_combination_terms(
    combo: &LoadCombination,
    cases: &[LoadCase],
) -> Result<Vec<(LoadCaseId, f64)>, String> {
    let mut coefficients: Vec<(&LoadCase, SmallVec<[f64; 1]>)> = Vec::new();
    for (id, factor) in &combo.terms {
        let case = cases
            .iter()
            .find(|case| case.id == *id)
            .ok_or_else(|| format!("荷重ケース {} がありません", id.0))?;
        if !factor.is_finite() {
            return Err(format!(
                "荷重ケース「{}」（ID {}）の荷重組合せ係数が非有限です",
                case.name, id.0
            ));
        }
        if let Some((_, factors)) = coefficients.iter_mut().find(|(case, _)| case.id == *id) {
            factors.push(*factor);
        } else {
            coefficients.push((case, SmallVec::from_buf([*factor])));
        }
    }
    coefficients
        .into_iter()
        .map(|(case, factors)| {
            if let [factor] = factors.as_slice() {
                return Ok((case.id, *factor));
            }
            let coefficient: BigRational = factors
                .into_iter()
                .map(|factor| BigRational::from_float(factor).expect("検証済みの有限な係数"))
                .sum();
            coefficient
                .to_f64()
                .filter(|factor| factor.is_finite())
                .map(|factor| (case.id, factor))
                .ok_or_else(|| {
                    format!(
                        "荷重ケース「{}」（ID {}）の荷重組合せ係数の合計が非有限です",
                        case.name, case.id.0
                    )
                })
        })
        .collect()
}

/// 保存係数・荷重種別から検定状態を判定する。標準外係数・不足・混合作用は理由付き未判定。
/// 状態の判定は、多雪区域指定や風時の実況等の法的適用条件の確認を代替しない。
pub fn combination_design_state(
    combo: &LoadCombination,
    cases: &[crate::model::LoadCase],
) -> Result<DesignLoadState, String> {
    let terms = effective_combination_terms(combo, cases)
        .map_err(|reason| format!("荷重組合せ「{}」: {reason}", combo.name))?;
    effective_design_state(&terms, cases)
}

/// 集約済みの実効係数を荷重ケース ID 順に照合し、検定状態を判定する。
pub fn effective_design_state(
    terms: &[(LoadCaseId, f64)],
    cases: &[crate::model::LoadCase],
) -> Result<DesignLoadState, String> {
    use crate::model::LoadCaseKind as K;
    let mut sorted;
    let terms = if terms.is_sorted_by_key(|(id, _)| *id) {
        terms
    } else {
        sorted = terms.to_vec();
        sorted.sort_unstable_by_key(|(id, _)| *id);
        &sorted
    };
    let mut dead = false;
    let mut live = false;
    let mut snow = 0.0;
    let mut snow_cases = 0;
    let mut lateral = None;
    for &(id, factor) in terms {
        if factor == 0.0 {
            continue;
        }
        let case = cases
            .iter()
            .find(|c| c.id == id)
            .ok_or_else(|| format!("荷重ケース {} がありません", id.0))?;
        match case.kind {
            K::Dead | K::Live if factor == 1.0 => {
                dead |= case.kind == K::Dead;
                live |= case.kind == K::Live;
            }
            K::Snow if factor > 0.0 => {
                snow = factor;
                snow_cases += 1;
            }
            K::Wind | K::Seismic if factor.abs() == 1.0 && lateral.is_none() => {
                lateral = Some(if case.kind == K::Wind {
                    LoadAction::Wind
                } else {
                    LoadAction::Seismic
                });
            }
            _ => {
                return Err(format!(
                    "荷重ケース {} の種別・係数から検定状態を一意に判定できません",
                    id.0
                ))
            }
        }
    }
    if !dead || !live {
        return Err("固定荷重Gと架構用積載Pを含む組合せが必要です（P=0もケースで明示）".into());
    }
    if snow_cases > 1 {
        return Err("複数の積雪ケースの適用条件が未判定です".into());
    }
    let (duration, action) = match lateral {
        Some(action) if snow == 0.0 || snow == 0.35 => (LoadDuration::Short, action),
        Some(_) => return Err("水平作用時の積雪係数が標準0.35と異なり適用条件が未判定です".into()),
        None if snow == 0.0 => (LoadDuration::Long, LoadAction::Gravity),
        None if snow == 0.7 => (LoadDuration::Long, LoadAction::Snow),
        None if snow == 1.0 => (LoadDuration::Short, LoadAction::Snow),
        None => return Err("積雪係数が標準0.7/1.0と異なり継続時間が未判定です".into()),
    };
    Ok(DesignLoadState {
        duration,
        action,
        combination: true,
    })
}

/// 保存組合せを一意に特定する。登録位置や表示名は照合に使わない。
pub fn combination(
    model: &crate::model::Model,
    id: crate::ids::LoadCombinationId,
) -> Result<&LoadCombination, String> {
    let mut rows = model.combinations.iter().filter(|c| c.id == id);
    let combo = rows
        .next()
        .ok_or_else(|| format!("荷重組合せ ID {} がありません", id.0))?;
    if rows.next().is_some() {
        return Err(format!("荷重組合せ ID {} が重複しています", id.0));
    }
    Ok(combo)
}

/// 保存組合せの常時G+Pを判定する。
pub fn is_gravity_combination(
    id: crate::ids::LoadCombinationId,
    model: &crate::model::Model,
) -> bool {
    combination(model, id).is_ok_and(|combo| {
        combination_design_state(combo, &model.load_cases)
            .is_ok_and(|s| s.duration == LoadDuration::Long && s.action == LoadAction::Gravity)
    })
}

/// 保存した長期架構用組合せを検証し、ケース別の非ゼロ係数へ正規化する。
pub fn ultimate_gravity_terms(
    model: &crate::model::Model,
) -> Result<Vec<(LoadCaseId, f64)>, String> {
    let index = model
        .ultimate_gravity_combination
        .ok_or("gravity_combination_missing: 長期架構用組合せが未指定です")?;
    let combo = model
        .combinations
        .get(index)
        .ok_or("gravity_combination_missing: 選択組合せがありません")?;
    let mut terms = effective_combination_terms(combo, &model.load_cases).map_err(|reason| {
        format!(
            "gravity_combination_unsupported: 荷重組合せ「{}」: {reason}",
            combo.name
        )
    })?;
    terms.sort_unstable_by_key(|(id, _)| *id);
    let state = effective_design_state(&terms, &model.load_cases)
        .map_err(|reason| format!("gravity_combination_unsupported: {reason}"))?;
    if state.duration != LoadDuration::Long
        || !matches!(state.action, LoadAction::Gravity | LoadAction::Snow)
    {
        return Err("gravity_combination_unsupported: 長期架構用G+P（明示した長期Sを含む）を選択してください".into());
    }
    terms.retain(|(_, factor)| *factor != 0.0);
    Ok(terms)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_auto_combos() {
        let combos = auto_combinations(
            LoadCaseId(1),
            LoadCaseId(2),
            Some(LoadCaseId(3)),
            Some(LoadCaseId(4)),
            None,
        );
        assert_eq!(combos.len(), 5);
        assert_eq!(combos[0].name, "DL + LL");
        assert_eq!(combos[1].name, "DL + LL + EX");
        assert_eq!(combos[2].name, "DL + LL - EX");
        assert_eq!(combos[3].name, "DL + LL + EY");
        assert_eq!(combos[4].name, "DL + LL - EY");
        assert_eq!(combos[2].terms[2].1, -1.0);
        assert_eq!(combos[4].terms[2].1, -1.0);
    }

    #[test]
    fn test_standard_combinations_all_cases_heavy_snow() {
        let input = ComboInput {
            dl: LoadCaseId(1),
            ll: LoadCaseId(2),
            seismic_x: Some(LoadCaseId(3)),
            seismic_y: Some(LoadCaseId(4)),
            snow: Some(LoadCaseId(7)),
            heavy_snow_zone: true,
            snow_factors: None,
        };
        let combos = standard_combinations(&input);
        // DL+LL(1) + DL+LL+0.7SL(1) + DL+LL+SL(1) + EX系4 + EY系4 = 3 + 8 = 11
        assert_eq!(combos.len(), 11);

        let by_name = |n: &str| {
            combos
                .iter()
                .find(|c| c.name == n)
                .unwrap_or_else(|| panic!("missing combo {n}"))
        };

        assert_eq!(
            by_name("DL + LL").terms,
            vec![(LoadCaseId(1), 1.0), (LoadCaseId(2), 1.0)]
        );
        assert_eq!(
            by_name("DL + LL + 0.7SL").terms,
            vec![
                (LoadCaseId(1), 1.0),
                (LoadCaseId(2), 1.0),
                (LoadCaseId(7), 0.7)
            ]
        );
        assert_eq!(
            by_name("DL + LL + SL").terms,
            vec![
                (LoadCaseId(1), 1.0),
                (LoadCaseId(2), 1.0),
                (LoadCaseId(7), 1.0)
            ]
        );
        assert_eq!(
            by_name("DL + LL + EX").terms,
            vec![
                (LoadCaseId(1), 1.0),
                (LoadCaseId(2), 1.0),
                (LoadCaseId(3), 1.0)
            ]
        );
        assert_eq!(
            by_name("DL + LL - EX").terms,
            vec![
                (LoadCaseId(1), 1.0),
                (LoadCaseId(2), 1.0),
                (LoadCaseId(3), -1.0)
            ]
        );
        assert_eq!(
            by_name("DL + LL + 0.35SL + EX").terms,
            vec![
                (LoadCaseId(1), 1.0),
                (LoadCaseId(2), 1.0),
                (LoadCaseId(7), 0.35),
                (LoadCaseId(3), 1.0)
            ]
        );
        assert_eq!(
            by_name("DL + LL + 0.35SL - EY").terms,
            vec![
                (LoadCaseId(1), 1.0),
                (LoadCaseId(2), 1.0),
                (LoadCaseId(7), 0.35),
                (LoadCaseId(4), -1.0)
            ]
        );
        assert!(combos.iter().all(|c| !c.name.contains('W')));
    }

    #[test]
    fn test_snow_factors_direct_input() {
        let input = ComboInput {
            dl: LoadCaseId(1),
            ll: LoadCaseId(2),
            seismic_x: Some(LoadCaseId(3)),
            seismic_y: None,
            snow: Some(LoadCaseId(7)),
            heavy_snow_zone: true,
            snow_factors: Some(SnowFactors {
                delta1: 0.65,
                delta3: 0.4,
            }),
        };
        let combos = standard_combinations(&input);
        let by_name = |n: &str| {
            combos
                .iter()
                .find(|c| c.name == n)
                .unwrap_or_else(|| panic!("missing combo {n}"))
        };
        assert_eq!(by_name("DL + LL + 0.65SL").terms[2], (LoadCaseId(7), 0.65));
        assert_eq!(
            by_name("DL + LL + 0.4SL + EX").terms[2],
            (LoadCaseId(7), 0.4)
        );
    }

    #[test]
    fn test_standard_combinations_no_heavy_snow() {
        let input = ComboInput {
            dl: LoadCaseId(1),
            ll: LoadCaseId(2),
            seismic_x: Some(LoadCaseId(3)),
            seismic_y: Some(LoadCaseId(4)),
            snow: Some(LoadCaseId(5)),
            heavy_snow_zone: false,
            snow_factors: None,
        };
        let combos = standard_combinations(&input);
        // DL+LL(1) + DL+LL+SL(1) + EX系2 + EY系2 = 6（多雪でないので 0.7SL・0.35SL 系は無し）
        assert_eq!(combos.len(), 6);
        assert!(combos.iter().all(|c| !c.name.contains("0.35SL")));
        assert!(combos.iter().all(|c| !c.name.contains("0.7SL")));
        assert!(combos.iter().all(|c| !c.name.contains('W')));
    }

    #[test]
    fn test_standard_combinations_empty_optional_cases() {
        let input = ComboInput {
            dl: LoadCaseId(1),
            ll: LoadCaseId(2),
            seismic_x: None,
            seismic_y: None,
            snow: None,
            heavy_snow_zone: false,
            snow_factors: None,
        };
        let combos = standard_combinations(&input);
        assert_eq!(combos.len(), 1);
        assert_eq!(combos[0].name, "DL + LL");
    }
}

#[cfg(test)]
mod state_tests {
    use super::*;
    use crate::model::{LoadCase, LoadCaseKind as K};

    fn cases() -> Vec<LoadCase> {
        [
            K::Dead,
            K::Live,
            K::Snow,
            K::Seismic,
            K::Wind,
            K::LiveSeismic,
            K::Other,
        ]
        .into_iter()
        .enumerate()
        .map(|(i, kind)| LoadCase {
            origin: Default::default(),
            id: LoadCaseId(i as u32),
            name: "任意名称".into(),
            nodal: vec![],
            member: vec![],
            kind,
        })
        .collect()
    }
    #[test]
    fn effective_terms_preserve_case_order_zero_references_and_round_once() {
        let cases = cases();
        let tiny = f64::from_bits(1);
        let half_ulp = f64::EPSILON / 2.0;
        let max = f64::MAX;
        let combo = LoadCombination {
            id: crate::ids::LoadCombinationId(0),
            display_only: false,
            name: "係数集約".into(),
            terms: vec![
                (LoadCaseId(3), 0.0),
                (LoadCaseId(2), max),
                (LoadCaseId(1), 1.0),
                (LoadCaseId(0), 1.0 + f64::EPSILON),
                (LoadCaseId(2), tiny),
                (LoadCaseId(1), half_ulp),
                (LoadCaseId(0), half_ulp),
                (LoadCaseId(2), -max),
            ],
        };
        assert_eq!(
            effective_combination_terms(&combo, &cases).unwrap(),
            [
                (LoadCaseId(3), 0.0),
                (LoadCaseId(2), tiny),
                (LoadCaseId(1), 1.0),
                (LoadCaseId(0), 1.0 + 2.0 * f64::EPSILON),
            ]
        );
    }

    #[test]
    fn ultimate_gravity_keeps_residual_coefficient_in_any_saved_order() {
        let dead = LoadCaseId(0);
        let live = LoadCaseId(1);
        let max = f64::MAX;
        let mut model = crate::model::Model {
            load_cases: cases(),
            ultimate_gravity_combination: Some(0),
            ..Default::default()
        };
        for factors in [
            [max, 1.0, -max],
            [max, -max, 1.0],
            [1.0, max, -max],
            [1.0, -max, max],
            [-max, 1.0, max],
            [-max, max, 1.0],
        ] {
            model.combinations = vec![LoadCombination {
                id: crate::ids::LoadCombinationId(0),
                display_only: false,
                name: "長期架構用".into(),
                terms: factors
                    .map(|factor| (dead, factor))
                    .into_iter()
                    .chain([(live, 1.0)])
                    .collect(),
            }];
            assert_eq!(
                ultimate_gravity_terms(&model).unwrap(),
                [(dead, 1.0), (live, 1.0)]
            );
        }
    }

    #[test]
    fn load_state_uses_saved_terms_and_kind_after_named_roundtrip() {
        let cases = cases();
        for (extra, duration, action) in [
            (vec![], LoadDuration::Long, LoadAction::Gravity),
            (
                vec![(LoadCaseId(2), 0.7)],
                LoadDuration::Long,
                LoadAction::Snow,
            ),
            (
                vec![(LoadCaseId(2), 1.0)],
                LoadDuration::Short,
                LoadAction::Snow,
            ),
            (
                vec![(LoadCaseId(4), -1.0)],
                LoadDuration::Short,
                LoadAction::Wind,
            ),
            (
                vec![(LoadCaseId(2), 0.35), (LoadCaseId(4), 1.0)],
                LoadDuration::Short,
                LoadAction::Wind,
            ),
            (
                vec![(LoadCaseId(2), 0.35), (LoadCaseId(3), -1.0)],
                LoadDuration::Short,
                LoadAction::Seismic,
            ),
        ] {
            for name in ["常時", "LOADCASE", "DL + LL", "任意に改名したケース"] {
                let mut terms = vec![(LoadCaseId(0), 1.0), (LoadCaseId(1), 1.0)];
                terms.extend(extra.clone());
                let combo = LoadCombination {
                    id: crate::ids::LoadCombinationId(0),
                    display_only: false,
                    name: name.into(),
                    terms,
                };
                let bytes = rmp_serde::to_vec_named(&combo).unwrap();
                let saved: LoadCombination = rmp_serde::from_slice(&bytes).unwrap();
                assert_eq!(
                    combination_design_state(&saved, &cases).unwrap(),
                    DesignLoadState {
                        duration,
                        action,
                        combination: true
                    }
                );
            }
        }
        for extra in [
            vec![(LoadCaseId(2), 0.65)],
            vec![(LoadCaseId(5), 1.0)],
            vec![(LoadCaseId(6), 1.0)],
            vec![(LoadCaseId(3), 1.0), (LoadCaseId(4), 1.0)],
            vec![(LoadCaseId(99), 1.0)],
        ] {
            let mut terms = vec![(LoadCaseId(0), 1.0), (LoadCaseId(1), 1.0)];
            terms.extend(extra);
            assert!(combination_design_state(
                &LoadCombination {
                    id: crate::ids::LoadCombinationId(1),
                    display_only: false,
                    name: "DL + LL".into(),
                    terms
                },
                &cases
            )
            .is_err());
        }
        for (kind, duration) in [
            (K::Dead, LoadDuration::Long),
            (K::Snow, LoadDuration::Short),
            (K::Wind, LoadDuration::Short),
            (K::Seismic, LoadDuration::Short),
        ] {
            let state = case_design_state(kind).unwrap();
            assert_eq!(state.duration, duration);
            assert!(!state.combination);
        }
        assert!(case_design_state(K::Other).is_err());
        assert!(case_design_state(K::LiveSeismic).is_err());
    }
}
