//! 準備計算済みモデルの荷重組合せと一括解析。

use crate::compute::{expand_walls, missing_seismic_horizontal_load};
use crate::steel_route_two::unamplified_response;
use sepika_core::ids::LoadCaseId;
use sepika_core::model::{
    LoadCase, LoadCaseKind, LoadCombination, Model, EX_CASE_NAME, EY_CASE_NAME,
};
use sepika_solver::statics::analysis::{Analysis, SeismicDir};
use sepika_solver::statics::linear::StaticOnce;

/// 地震種別の標準 EX/EY に限り、対応する加力方向を返す。
pub fn standard_seismic_direction(case: &LoadCase) -> Option<SeismicDir> {
    match (case.name.as_str(), case.kind) {
        (EX_CASE_NAME, LoadCaseKind::Seismic) => Some(SeismicDir::X),
        (EY_CASE_NAME, LoadCaseKind::Seismic) => Some(SeismicDir::Y),
        _ => None,
    }
}

/// 地震・風で荷重が空、または標準 EX/EY の自動水平力が欠けているか。
pub fn is_empty_lateral_case(case: &LoadCase) -> bool {
    (matches!(case.kind, LoadCaseKind::Seismic | LoadCaseKind::Wind)
        && case.nodal.is_empty()
        && case.member.is_empty())
        || missing_seismic_horizontal_load(case)
}

/// 組合せの項順で、最初に水平力が欠けているケース名を返す。
pub fn empty_lateral_case_in_combo<'a>(
    model: &'a Model,
    combo: &LoadCombination,
) -> Option<&'a str> {
    combo.terms.iter().find_map(|(id, _)| {
        model
            .load_case(*id)
            .filter(|case| is_empty_lateral_case(case))
            .map(|case| case.name.as_str())
    })
}

const MISSING_FORCE: &str = "水平力がありません。標準 EX/EY は Ai 地震力の再生成が必要です。それ以外は水平力を設定してください。";

/// 参照する水平力を確認した単体実行用の荷重組合せ。
pub struct CombinationJob {
    model: Model,
    index: usize,
    steel_route_two: bool,
}

impl CombinationJob {
    /// 指定位置の組合せとモデルを一緒に保持する。水平力の欠落は実行前に返す。
    pub fn new(model: &Model, index: usize, steel_route_two: bool) -> Result<Self, String> {
        let combo = model
            .combinations
            .get(index)
            .ok_or_else(|| format!("荷重組合せ #{index} が存在しません"))?;
        if let Some(name) = empty_lateral_case_in_combo(model, combo) {
            return Err(format!(
                "荷重組合せ「{}」が参照する荷重ケース「{name}」に{MISSING_FORCE}",
                combo.name
            ));
        }
        Ok(Self {
            model: model.clone(),
            index,
            steel_route_two,
        })
    }

    pub fn name(&self) -> &str {
        &self.model.combinations[self.index].name
    }

    pub fn run(self) -> Result<StaticOnce, String> {
        let (model, _) = expand_walls(self.model).map_err(|e| e.to_string())?;
        let combo = &model.combinations[self.index];
        let analysis = Analysis::prepare(&model).map_err(|e| format!("解析準備エラー: {e:?}"))?;
        if self.steel_route_two {
            if let Some(result) = unamplified_response(&model, combo, &analysis) {
                return result;
            }
        }
        analysis
            .linear_combination(combo)
            .map_err(|e| format!("荷重組合せ解析エラー: {e:?}"))
    }
}

#[derive(Debug)]
pub enum StaticFailure {
    Case(LoadCaseId, String),
    Combination(String, String),
}

/// 成功したケースと組合せはモデル順。失敗には水平力不足による除外も含む。
#[derive(Default)]
pub struct StaticAllComputed {
    pub cases: Vec<(LoadCaseId, StaticOnce)>,
    pub combos: Vec<(String, StaticOnce)>,
    pub failures: Vec<StaticFailure>,
}

/// 全ケースと組合せを解析する。共通の解析準備に失敗した場合は全体を中止する。
pub fn compute_static_all(
    model: Model,
    steel_route_two: bool,
) -> Result<StaticAllComputed, String> {
    let (model, _) = expand_walls(model).map_err(|e| e.to_string())?;
    let analysis = Analysis::prepare(&model).map_err(|e| format!("解析準備エラー: {e:?}"))?;
    let mut out = StaticAllComputed::default();
    let mut cases = Vec::new();
    for case in &model.load_cases {
        if is_empty_lateral_case(case) {
            out.failures.push(StaticFailure::Case(
                case.id,
                format!("[{}] {MISSING_FORCE}", case.name),
            ));
        } else {
            cases.push(case);
        }
    }
    let mut combos = Vec::new();
    for combo in &model.combinations {
        if let Some(name) = empty_lateral_case_in_combo(&model, combo) {
            out.failures.push(StaticFailure::Combination(
                combo.name.clone(),
                format!("[{}] 荷重ケース「{name}」に{MISSING_FORCE}", combo.name),
            ));
        } else {
            combos.push(combo.clone());
        }
    }
    let ids: Vec<_> = cases.iter().map(|case| case.id).collect();
    let batch = analysis.linear_static_with_combinations(&ids, &combos);
    for (case, result) in cases.into_iter().zip(batch.cases) {
        match result {
            Ok(response) => out.cases.push((case.id, response)),
            Err(error) => {
                out.failures.push(StaticFailure::Case(
                    case.id,
                    format!("[{}] {error:?}", case.name),
                ));
            }
        }
    }
    crate::parallel_seismic::add_seismic_responses(
        &model,
        &analysis,
        out.cases.iter_mut().filter_map(|(id, result)| {
            let case = model.load_case(*id)?;
            standard_seismic_direction(case).map(|_| (case, result))
        }),
    );
    for (combo, result) in combos.into_iter().zip(batch.combos) {
        let direct = steel_route_two
            .then(|| unamplified_response(&model, &combo, &analysis))
            .flatten();
        match direct.unwrap_or_else(|| result.map_err(|e| format!("{e:?}"))) {
            Ok(response) => out.combos.push((combo.name, response)),
            Err(error) => out.failures.push(StaticFailure::Combination(
                combo.name.clone(),
                format!("[{}] {error}", combo.name),
            )),
        }
    }
    Ok(out)
}
