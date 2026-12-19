//! 設計関連アクション（許容応力度検定・終局検定・保有水平耐力・床内検定）。

mod check;
mod holding;
pub use holding::{ColumnConfirmationView, HoldingInputs, HoldingPointDraft, HoldingReview};
mod holding_adoption;
mod period;
#[cfg(test)]
mod steel_route_two;
mod ultimate;
