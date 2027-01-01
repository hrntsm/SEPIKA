#![allow(clippy::needless_range_loop)]
#![allow(clippy::single_match)]
#![allow(clippy::identity_op)]

//! 解析ソルバークレート。
//!
//! 解析の種類ごとにモジュールを階層化している:
//!
//! - [`common`] —    解析共通の基盤（組み立て・拘束・接線剛性・状態スナップショット）
//! - [`statics`] —   静的解析（線形静的・地震/風荷重）
//! - [`nonlinear`] — 非線形（漸増）静的解析（プッシュオーバー）
//! - [`dynamic`] —   動的解析（時刻歴・減衰・固有値）
//!
//! モジュールパスは階層をそのまま辿る（例: `sepika_solver::nonlinear::pushover`）。
//! 再エクスポートによる平坦なパスは設けない。

pub mod common;
pub mod dynamic;
pub mod nonlinear;
pub mod statics;

#[cfg(test)]
extern crate self as sepika_solver;
#[cfg(test)]
#[path = "../../sepika-core/tests/support/frame_members.rs"]
mod frame_members;
#[cfg(test)]
#[path = "../tests/support/mechanics.rs"]
mod mechanics;
#[cfg(test)]
#[path = "../tests/support/pushover_column_model.rs"]
mod pushover_column_model;
#[cfg(test)]
#[path = "../../sepika-core/tests/support/rc_rebar_model.rs"]
mod rc_rebar_model;
