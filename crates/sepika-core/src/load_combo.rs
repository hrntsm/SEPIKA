use num_rational::BigRational;
use num_traits::ToPrimitive;
use smallvec::SmallVec;

use crate::ids::LoadCaseId;
use crate::model::{LoadCase, LoadCombination};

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
}
