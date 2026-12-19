//! テーブル共通のグリッド編集。範囲選択、TSV変換、タイル展開、貼り付けの検証を扱う。
//! テーブル固有の操作はアダプタで指定する。

mod core;
mod widget;

pub use self::core::*;
pub use self::widget::*;

#[cfg(test)]
mod tests;

pub(crate) use widget::retain_editing_for_layout;
