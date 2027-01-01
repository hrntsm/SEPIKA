#![allow(clippy::needless_range_loop)]

//! 要素（エレメント）クレート。
//!
//! - [`behavior`] —  要素の振る舞いトレイトと局所行列・ベクトル・状態の型
//! - [`transform`] — 要素ローカル座標系（`LocalFrame`）
//! - [`frame`] —     線材要素（梁・トラス・材端集中ばね梁・ファイバー・部材荷重）
//! - [`springs`] —   ばね・パネル要素
//! - [`wall`] —      壁要素
//! - [`factory`] —   要素データから振る舞いを生成するディスパッチャ

#[cfg(test)]
#[path = "../../sepika-core/tests/support/frame_members.rs"]
mod frame_members;
#[cfg(test)]
#[path = "../../sepika-core/tests/support/panel_joint_model.rs"]
mod panel_joint_model;
#[cfg(test)]
#[path = "../../sepika-core/tests/support/rc_rebar_model.rs"]
mod rc_rebar_model;

pub mod behavior;
pub mod factory;
pub mod frame;
pub mod rc_beam_backbone;
pub mod springs;
pub mod transform;
pub mod wall;
