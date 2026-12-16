//! 荷重組合せの解析（荷重ケース単体の結果の線形和）。
//!
//! 解析の最小単位は荷重ケース単体とし、荷重組合せは解き直さずに
//! 単体結果の係数和として組み立てる。

use sepika_core::ids::LoadCaseId;
use sepika_core::load_combo::effective_combination_terms;
use sepika_core::model::LoadCombination;
use sepika_math::solver::SolveError;

use super::{Analysis, ConfirmedStaticResult, ConfirmedStaticSource};
use crate::statics::linear::{superpose_static, StaticOnce};

/// 荷重組合せ群が参照する荷重ケースを、重複を除いて初出順に並べる。
fn referenced_case_ids(combos: &[LoadCombination]) -> Vec<LoadCaseId> {
    let mut ids: Vec<LoadCaseId> = Vec::new();
    for combo in combos {
        for (id, _) in &combo.terms {
            if !ids.contains(id) {
                ids.push(*id);
            }
        }
    }
    ids
}

impl<'m> Analysis<'m> {
    /// 荷重組合せを解く。
    ///
    /// 求解は参照する荷重ケース単体（[`Self::linear_static`]）のみで行い、
    /// 組合せの結果はその線形和として組み立てる（モジュールの説明を参照）。
    /// 同じ荷重ケースを 2 回以上参照する組合せでも、その荷重ケースは 1 回だけ解く。
    pub fn linear_combination(&self, combo: &LoadCombination) -> Result<StaticOnce, SolveError> {
        self.solve_combination(combo).map(|(result, _)| result)
    }

    /// 組合せを構成する既存の解析経路で求解し、線形和に実際に使った係数と結果を一体に返す。
    pub fn confirmed_linear_combination(
        &self,
        combo: &LoadCombination,
    ) -> Result<ConfirmedStaticResult<'m>, SolveError> {
        let (result, terms) = self.solve_combination(combo)?;
        Ok(ConfirmedStaticResult {
            model: self.model,
            source: ConfirmedStaticSource::Combination(combo.id),
            terms,
            result,
        })
    }

    fn solve_combination(
        &self,
        combo: &LoadCombination,
    ) -> Result<(StaticOnce, Vec<(LoadCaseId, f64)>), SolveError> {
        let ids = referenced_case_ids(std::slice::from_ref(combo));
        let cases = self.linear_static_batch(&ids);
        self.combine_case_results(combo, &ids, &cases)
    }

    /// 複数の荷重組合せを一括で解く（分解済み K を共有）。
    ///
    /// 参照されている荷重ケースを重複なく 1 回ずつ解き
    /// （[`Self::linear_static_batch`] によるケース並列）、各組合せはその結果の
    /// 線形和として組み立てる。
    pub fn linear_combination_batch(
        &self,
        combos: &[LoadCombination],
    ) -> Vec<Result<StaticOnce, SolveError>> {
        let ids = referenced_case_ids(combos);
        let cases = self.linear_static_batch(&ids);
        combos
            .iter()
            .map(|combo| {
                self.combine_case_results(combo, &ids, &cases)
                    .map(|(result, _)| result)
            })
            .collect()
    }

    /// 荷重ケース単体の結果（`ids` と同順の `cases`）から、1 つの荷重組合せの
    /// 結果を線形和で組み立て、実効係数とともに返す。
    ///
    /// 参照する荷重ケースの結果がない（`ids` に含まれない）、またはその荷重ケースの
    /// 解析が失敗している場合は、水平力の項が黙って 0 になるのを避けるため
    /// `Err` を返す。項を持たない組合せは零の結果とする（節点数・評価断面の
    /// 構成を保つため、解けている荷重ケースの結果を 0 倍して作る）。
    fn combine_case_results(
        &self,
        combo: &LoadCombination,
        ids: &[LoadCaseId],
        cases: &[Result<StaticOnce, SolveError>],
    ) -> Result<(StaticOnce, Vec<(LoadCaseId, f64)>), SolveError> {
        let invalid =
            |reason| SolveError::InvalidInput(format!("荷重組合せ「{}」: {reason}", combo.name));
        let effective =
            effective_combination_terms(combo, &self.model.load_cases).map_err(invalid)?;
        let mut terms: Vec<(&StaticOnce, f64)> = Vec::with_capacity(effective.len());
        for &(id, factor) in &effective {
            let case = ids
                .iter()
                .zip(cases)
                .find_map(|(case_id, result)| (*case_id == id).then_some(result))
                .ok_or_else(|| invalid(format!("荷重ケース {} の解析結果がありません", id.0)))?;
            let res = case.as_ref().map_err(|e| {
                let message = format!(
                    "荷重ケース {} の解析が失敗したため荷重組合せ「{}」を組み立てられません: {}",
                    id.0, combo.name, e
                );
                match e {
                    SolveError::NonConvergence(_) => SolveError::NonConvergence(message),
                    _ => SolveError::InvalidInput(message),
                }
            })?;
            terms.push((res, factor));
        }
        if terms.is_empty() {
            let Some(res) = cases.iter().find_map(|res| res.as_ref().ok()) else {
                return Ok((StaticOnce::zero_for_model(self.model), effective));
            };
            terms.push((res, 0.0));
        }
        let result = superpose_static(&terms).map_err(|error| invalid(error.to_string()))?;
        Ok((result, effective))
    }
}
