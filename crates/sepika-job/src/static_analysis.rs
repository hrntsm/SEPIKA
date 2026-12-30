//! 準備計算済みモデルの荷重組合せと一括解析。

use crate::compute::expand_walls;
use sepika_core::ids::{LoadCaseId, LoadCombinationId};
use sepika_core::model::{LoadCombination, Model};
use sepika_solver::statics::analysis::{Analysis, SeismicDir};
use sepika_solver::statics::linear::StaticOnce;

pub use sepika_solver::statics::analysis::is_empty_lateral_case;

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
}

impl CombinationJob {
    /// 指定位置の組合せとモデルを一緒に保持する。水平力の欠落は実行前に返す。
    pub fn new(model: &Model, index: usize) -> Result<Self, String> {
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
        })
    }

    pub fn id(&self) -> LoadCombinationId {
        self.model.combinations[self.index].id
    }

    pub fn run(self) -> Result<StaticAllComputed, String> {
        compute_static(self.model, Some(self.index))
    }
}

#[derive(Debug, serde::Serialize, serde::Deserialize)]
pub enum StaticFailure {
    Case(LoadCaseId, String),
    Combination(LoadCombinationId, String),
}

/// 成功したケースと組合せはモデル順。失敗には水平力不足による除外も含む。
#[derive(Default, serde::Serialize, serde::Deserialize)]
pub struct StaticAllComputed {
    pub cases: Vec<(LoadCaseId, StaticOnce)>,
    pub combos: Vec<(LoadCombinationId, Vec<(LoadCaseId, f64)>)>,
    pub failures: Vec<StaticFailure>,
}

/// 全ケースと組合せを解析する。共通の解析準備に失敗した場合は全体を中止する。
pub fn compute_static_all(model: Model) -> Result<StaticAllComputed, String> {
    compute_static(model, None)
}

/// IDが一意で水平力と全構成ケースの応答が揃う組合せの実効係数を返す。
pub fn available_combination_terms(
    model: &Model,
    id: LoadCombinationId,
    has_response: impl Fn(LoadCaseId) -> bool,
) -> Result<Vec<(LoadCaseId, f64)>, String> {
    let terms = combination_terms(model, id)?;
    if let Some((case_id, _)) = terms.iter().find(|(id, _)| !has_response(*id)) {
        let combo = sepika_core::load_combo::combination(model, id)?;
        return Err(format!(
            "[{}] 荷重ケース {} の解析結果がありません",
            combo.name, case_id.0
        ));
    }
    Ok(terms)
}

pub(crate) fn combination_terms(
    model: &Model,
    id: LoadCombinationId,
) -> Result<Vec<(LoadCaseId, f64)>, String> {
    let combo = sepika_core::load_combo::combination(model, id)?;
    if let Some(name) = empty_lateral_case_in_combo(model, combo) {
        return Err(format!(
            "[{}] 荷重ケース「{name}」に{MISSING_FORCE}",
            combo.name
        ));
    }
    sepika_core::load_combo::effective_combination_terms(combo, &model.load_cases)
        .map_err(|reason| format!("[{}] {reason}", combo.name))
}

fn compute_static(model: Model, selected: Option<usize>) -> Result<StaticAllComputed, String> {
    let (model, _) = expand_walls(model).map_err(|e| e.to_string())?;
    let analysis = Analysis::prepare(&model).map_err(|e| format!("解析準備エラー: {e:?}"))?;
    let mut out = StaticAllComputed::default();
    let mut cases = Vec::new();
    let selected = selected.map(|i| &model.combinations[i]);
    for case in &model.load_cases {
        if selected.is_some_and(|combo| !combo.terms.iter().any(|(id, _)| *id == case.id)) {
            continue;
        }
        if is_empty_lateral_case(case) {
            out.failures.push(StaticFailure::Case(
                case.id,
                format!("[{}] {MISSING_FORCE}", case.name),
            ));
        } else {
            cases.push(case);
        }
    }
    let ids: Vec<_> = cases.iter().map(|case| case.id).collect();
    let responses = analysis.linear_static_batch(&ids);
    for (case, result) in cases.into_iter().zip(responses) {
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
            SeismicDir::from_standard_case(case).map(|_| (case, result))
        }),
    );
    for combo in selected.map_or(model.combinations.as_slice(), std::slice::from_ref) {
        match available_combination_terms(&model, combo.id, |id| {
            out.cases.iter().any(|(key, _)| *key == id)
        }) {
            Ok(terms) => out.combos.push((combo.id, terms)),
            Err(reason) => out
                .failures
                .push(StaticFailure::Combination(combo.id, reason)),
        }
    }
    Ok(out)
}

/// 構成ケースを一意に特定して保存応答を合成する。空の組合せでもモデルに対応するゼロ応答を返す。
pub fn compose_response<K: Copy + PartialEq + std::fmt::Debug>(
    terms: &[(K, f64)],
    cases: &[(K, StaticOnce)],
    empty_model: impl FnOnce() -> Result<Model, String>,
) -> Result<StaticOnce, String> {
    let mut sources = Vec::with_capacity(terms.len());
    for &(key, factor) in terms {
        let mut matches = cases.iter().filter(|(id, _)| *id == key);
        let (_, case) = matches
            .next()
            .ok_or_else(|| format!("構成ケース {key:?} の保存応答がありません"))?;
        if matches.next().is_some() {
            return Err(format!("構成ケース {key:?} の保存応答が重複しています"));
        }
        sources.push((case, factor));
    }
    if sources.is_empty() {
        if let Some((_, first)) = cases.first() {
            sources.push((first, 0.0));
        }
    }
    if sources.is_empty() {
        let model = empty_model()?;
        let (expanded, _) = sepika_core::wall_expand::with_wall_index(&model);
        Ok(StaticOnce::zero_for_model(&expanded))
    } else {
        compose_verified_response(&sources)
    }
}

/// 照合済みの応答と実効係数を合成する。部材力の欠落は各検定で判別できるように残す。
pub fn compose_verified_response(sources: &[(&StaticOnce, f64)]) -> Result<StaticOnce, String> {
    sepika_solver::statics::linear::superpose_recorded_responses(sources)
        .map_err(|err| err.to_string())
}
