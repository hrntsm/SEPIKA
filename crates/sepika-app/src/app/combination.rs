use super::{ResultsBundle, StaticCaseKey};
use sepika_solver::statics::linear::{validate_combined_forces, StaticOnce};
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

impl Combined {
    fn for_display(&self) -> Result<&StaticOnce, String> {
        if let Some(reason) = &self.display_error {
            return Err(reason.clone());
        }
        Ok(&self.response)
    }
}

/// 組合せの構成ケースと実効係数。合成した応答は保存対象外。
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct StoredCombination {
    pub id: sepika_core::ids::LoadCombinationId,
    pub(super) terms: Vec<(StaticCaseKey, f64)>,
    // 同名の識別用IDや改名後の表示名からは計算時の名称を復元できない。
    #[serde(default, skip_serializing_if = "Option::is_none")]
    original_name: Option<String>,
    #[serde(skip)]
    response: OnceLock<Result<Arc<Combined>, String>>,
}

impl StoredCombination {
    pub fn new(id: sepika_core::ids::LoadCombinationId, terms: Vec<(StaticCaseKey, f64)>) -> Self {
        Self {
            id,
            terms,
            original_name: None,
            response: OnceLock::new(),
        }
    }

    pub(super) fn update_label(&mut self, current: &mut String, next: std::borrow::Cow<'_, str>) {
        if *current != next {
            let previous = std::mem::replace(current, next.into_owned());
            let original = self.original_name.take().unwrap_or(previous);
            self.original_name = (original != *current).then_some(original);
        }
    }

    pub(super) fn clear(&mut self) {
        self.response.take();
    }

    fn get(&self, bundle: &ResultsBundle) -> Result<&Combined, String> {
        self.response
            .get_or_init(|| {
                let response = self.compose(bundle)?;
                let active = self.terms.iter().filter_map(|(key, k)| {
                    if *k == 0.0 {
                        return None;
                    }
                    bundle
                        .statics
                        .iter()
                        .find(|(id, _)| id == key)
                        .map(|(_, case)| case)
                });
                let display_error = validate_combined_forces(&response, active)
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
    pub(super) fn prepare_response(&self, bundle: &ResultsBundle) -> Option<&StaticOnce> {
        self.get(bundle).ok().map(|c| &c.response)
    }

    pub(super) fn recorded_response(&self) -> Result<&StaticOnce, String> {
        let combined = self
            .response
            .get()
            .ok_or("組合せ応答の記録なし")?
            .as_deref()
            .map_err(Clone::clone)?;
        combined.for_display()
    }

    pub(super) fn cached_response(&self) -> Option<&StaticOnce> {
        Some(&self.response.get()?.as_ref().ok()?.response)
    }

    pub(super) fn compose(&self, bundle: &ResultsBundle) -> Result<StaticOnce, String> {
        sepika_job::static_analysis::compose_response(&self.terms, &bundle.statics, || {
            let key = super::ResultInputKey::Combo(self.id);
            Ok(super::result_validity::decode_recorded_input(
                &key,
                bundle.unique_input(&key)?,
                None,
            )?
            .model)
        })
    }
}

impl ResultsBundle {
    pub(super) fn prepare_combination_responses(&self) {
        // 表示待ちの組合せも計算書の対象。未合成・失敗の別は既存のキャッシュに残す。
        for (_, combo) in &self.combos {
            let _ = combo.get(self);
        }
    }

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
        combo
            .get(self)
            .and_then(Combined::for_display)
            .map_err(|err| format!("荷重組合せ「{name}」: {err}"))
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

impl StaticCaseKey {
    pub(super) fn recorded_id(
        self,
        model: &sepika_core::model::Model,
    ) -> Option<sepika_core::ids::LoadCaseId> {
        match self {
            Self::User(id) => model.load_case(id).map(|c| c.id),
            Self::Seismic(dir) => {
                let mut rows = model.load_cases.iter().filter(|case| {
                    sepika_solver::statics::analysis::SeismicDir::from_standard_case(case)
                        == Some(dir)
                });
                let case = rows.next()?;
                rows.next().is_none().then_some(case.id)
            }
        }
    }
}
impl ResultsBundle {
    pub(super) fn recorded_combination(
        &self,
        id: sepika_core::ids::LoadCombinationId,
    ) -> Result<(&str, &StoredCombination), String> {
        let (label, combo) = &self.combos[self.recorded_combination_index(id)?];
        Ok((combo.original_name.as_deref().unwrap_or(label), combo))
    }

    pub(super) fn recorded_combination_index(
        &self,
        id: sepika_core::ids::LoadCombinationId,
    ) -> Result<usize, String> {
        let mut rows = self
            .combos
            .iter()
            .enumerate()
            .filter_map(|(i, (_, c))| (c.id == id).then_some(i));
        let row = rows.next().ok_or("選択組合せの解析結果がありません")?;
        if rows.next().is_some() {
            return Err("選択した荷重状態の保存解析結果が重複しています".into());
        }
        Ok(row)
    }
}
