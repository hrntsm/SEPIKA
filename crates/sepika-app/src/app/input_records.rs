use super::ResultInputKey;
use serde::{Deserialize, Deserializer, Serialize, Serializer};
use std::sync::Arc;

type Record = (ResultInputKey, Arc<Vec<u8>>);

/// 結果の生成入力。同じ内容のバイト列をメモリ上と保存時に共有する。
#[derive(Default, Clone, Debug, PartialEq, Eq)]
pub struct InputRecords(Vec<Record>);

impl std::ops::Deref for InputRecords {
    type Target = Vec<Record>;
    fn deref(&self) -> &Self::Target {
        &self.0
    }
}
impl std::ops::DerefMut for InputRecords {
    fn deref_mut(&mut self) -> &mut Self::Target {
        &mut self.0
    }
}
impl FromIterator<Record> for InputRecords {
    fn from_iter<I: IntoIterator<Item = Record>>(iter: I) -> Self {
        Self(iter.into_iter().collect())
    }
}
impl InputRecords {
    pub(super) fn replace(&mut self, key: ResultInputKey, bytes: Arc<Vec<u8>>) {
        self.0.retain(|(k, _)| *k != key);
        let bytes = self
            .0
            .iter()
            .find(|(_, b)| Arc::ptr_eq(b, &bytes) || **b == *bytes)
            .map(|(_, b)| b.clone())
            .unwrap_or(bytes);
        self.0.push((key, bytes));
    }
}
impl Serialize for InputRecords {
    fn serialize<S: Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        let mut unique: Vec<&[u8]> = Vec::new();
        let rows: Vec<_> = self
            .0
            .iter()
            .map(|(key, bytes)| {
                let index = unique
                    .iter()
                    .position(|b| std::ptr::eq(*b, bytes.as_slice()))
                    .unwrap_or_else(|| {
                        unique.push(bytes);
                        unique.len() - 1
                    });
                (key, index)
            })
            .collect();
        (unique, rows).serialize(serializer)
    }
}
impl<'de> Deserialize<'de> for InputRecords {
    fn deserialize<D: Deserializer<'de>>(d: D) -> Result<Self, D::Error> {
        let (unique, rows) = <(Vec<Vec<u8>>, Vec<(ResultInputKey, usize)>)>::deserialize(d)?;
        let inputs: Vec<_> = unique.into_iter().map(Arc::new).collect();
        rows.into_iter()
            .map(|(key, index)| {
                let input = inputs
                    .get(index)
                    .ok_or_else(|| serde::de::Error::custom("生成入力の参照先がありません"))?;
                Ok((key, input.clone()))
            })
            .collect()
    }
}
