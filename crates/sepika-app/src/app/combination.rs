use super::{ResultsBundle, StaticCaseKey};
use sepika_solver::statics::linear::{
    superpose_recorded_responses, validate_combined_forces, StaticOnce,
};
use std::sync::{Arc, OnceLock};

/// 同名の荷重組合せを解析・検定・帳票で見分けるための表示名。
pub fn combination_label<'a>(
    model: &sepika_core::model::Model,
    combo: &'a sepika_core::model::LoadCombination,
) -> std::borrow::Cow<'a, str> {
    if model
        .combinations
        .iter()
        .any(|c| c.id != combo.id && c.name == combo.name)
    {
        format!("{}（ID {}）", combo.name, combo.id.0).into()
    } else {
        combo.name.as_str().into()
    }
}

type CaseRow = (StaticCaseKey, StaticOnce);

/// ケース応答の参照用一覧。更新は ResultsBundle::statics_mut を使用する。
#[derive(Clone, Debug, Default, serde::Serialize, serde::Deserialize)]
#[serde(transparent)]
pub struct StaticCases(Vec<CaseRow>);

impl From<Vec<CaseRow>> for StaticCases {
    fn from(rows: Vec<CaseRow>) -> Self {
        Self(rows)
    }
}
impl std::ops::Deref for StaticCases {
    type Target = [CaseRow];
    fn deref(&self) -> &[CaseRow] {
        &self.0
    }
}

#[derive(Debug)]
struct Combined {
    response: StaticOnce,
    display_error: Option<String>,
}

/// 組合せの構成ケースと実効係数。合成した応答は保存対象外。
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct StoredCombination {
    pub id: sepika_core::ids::LoadCombinationId,
    pub(super) terms: Vec<(StaticCaseKey, f64)>,
    #[serde(skip)]
    response: OnceLock<Result<Arc<Combined>, String>>,
}

impl StoredCombination {
    pub fn new(id: sepika_core::ids::LoadCombinationId, terms: Vec<(StaticCaseKey, f64)>) -> Self {
        Self {
            id,
            terms,
            response: OnceLock::new(),
        }
    }

    pub(super) fn clear(&mut self) {
        self.response.take();
    }

    fn get(&self, bundle: &ResultsBundle) -> Result<&Combined, String> {
        self.response
            .get_or_init(|| {
                let response = self.compose(bundle)?;
                let display_error = validate_combined_forces(&response)
                    .err()
                    .map(|err| err.to_string());
                Ok(Arc::new(Combined {
                    response,
                    display_error,
                }))
            })
            .as_deref()
            .map_err(Clone::clone)
    }
    pub(super) fn compose(&self, bundle: &ResultsBundle) -> Result<StaticOnce, String> {
        let mut sources = Vec::with_capacity(self.terms.len());
        for &(key, factor) in &self.terms {
            let mut matches = bundle.statics.iter().filter(|(id, _)| *id == key);
            let (_, case) = matches
                .next()
                .ok_or_else(|| format!("構成ケース {key:?} の保存応答がありません"))?;
            if matches.next().is_some() {
                return Err(format!("構成ケース {key:?} の保存応答が重複しています"));
            }
            sources.push((case, factor));
        }
        if sources.is_empty() {
            if let Some((_, first)) = bundle.statics.first() {
                sources.push((first, 0.0));
            }
        }
        let response = if sources.is_empty() {
            let key = super::ResultInputKey::Combo(self.id);
            let model = super::result_validity::decode_recorded_input(
                &key,
                bundle.unique_input(&key)?,
                None,
            )?
            .model;
            let (expanded, _) = sepika_core::wall_expand::with_wall_index(&model);
            StaticOnce::zero_for_model(&expanded)
        } else {
            superpose_recorded_responses(&sources).map_err(|err| err.to_string())?
        };

        Ok(response)
    }
}

impl ResultsBundle {
    pub(super) fn combined(&self, index: usize) -> Result<&StaticOnce, String> {
        let (name, combo) = self
            .combos
            .get(index)
            .ok_or("選択組合せの解析結果がありません")?;
        combo
            .get(self)
            .map(|c| &c.response)
            .map_err(|err| format!("荷重組合せ「{name}」: {err}"))
    }
    pub(super) fn display_combination(&self, index: usize) -> Result<&StaticOnce, String> {
        let (name, combo) = self
            .combos
            .get(index)
            .ok_or("選択組合せの解析結果がありません")?;
        let result = combo
            .get(self)
            .map_err(|err| format!("荷重組合せ「{name}」: {err}"))?;
        if let Some(reason) = &result.display_error {
            return Err(format!("荷重組合せ「{name}」: {reason}"));
        }
        Ok(&result.response)
    }
    /// 表示対象の組合せの応答。構成ケース不足・合成不能・非有限の部材力は表示しない。
    pub fn combo_response(&self, index: usize) -> Option<&StaticOnce> {
        self.display_combination(index).ok()
    }

    /// ケース応答への書き込み前に、合成済みの全応答を無効化する。
    pub fn statics_mut(&mut self) -> &mut Vec<CaseRow> {
        for (_, combo) in &mut self.combos {
            combo.clear();
        }
        &mut self.statics.0
    }
}
