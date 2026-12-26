//! 時刻歴応答解析。
//!
//! Newmark-β 法による線形・非線形時刻歴応答解析。
//! 基盤一様加振（相対変位形式）: `M·ü + C·u̇ + K·u = −M·r·ẍg(t)`。
//!
//! 責務ごとにサブモジュールへ分割している:
//! - `config` — 入力設定（NewmarkCfg / GroundMotion）
//! - `result` — 結果型（ResponseResult / ResponseHistory）
//! - `common` — 積分スキーム共通の下位ルーチン
//! - `history` — 代表応答記録・層間変形角集計
//! - `recording` — 詳細記録（[`ThRecording`]）の組立（層別集計・部材内力包絡・間引き）
//! - `linear` — 線形時刻歴（Newmark-β 法）
//! - `nonlinear` — 非線形時刻歴（Newton 反復 + commit/rollback）

mod common;
mod config;
pub(super) mod gap;
mod history;
mod interpolation;
mod linear;
mod member;
mod nonlinear;
mod recording;
mod result;

pub(crate) use common::NewmarkCoeffs;
pub use config::{GroundMotion, NewmarkCfg, NewmarkMethod};
pub use interpolation::integration_accel;
pub use linear::{linear_time_history_analysis, linear_time_history_with_force_observer};
pub use member::{member_axis_endpoints, MemberAxisEndpoints};
pub use nonlinear::{
    nonlinear_time_history_analysis, nonlinear_time_history_with_force_observer,
    nonlinear_time_history_with_prepared_elements, NonlinearThCfg,
};
pub use result::{
    AxialForcePeakSnapshot, AxialForcePeaks, ForcePeakSnapshot, HistoryChannel, ResponseHistory,
    ResponseResult, StoryResponse, ThRecording,
};

#[cfg(test)]
pub(crate) use crate::common::assemble::{assemble_global_k, assemble_global_m};
#[cfg(test)]
pub(crate) use sepika_element::behavior::MassOption;

use crate::common::member_response::ConfirmedTimeHistoryStep;
use crate::dynamic::damping::Damping;

/// 表示記録の間引き前に各確定時刻の部材応答を受け取る。
pub type CommittedMemberForcesObserver<'a> = dyn FnMut(&ConfirmedTimeHistoryStep<'_>) + 'a;

/// Rayleigh 減衰の係数 (α_m, β_k) を、2つの振動数と目標減衰比から計算する。
pub fn rayleigh_coeffs(omega1: f64, omega2: f64, h1: f64, h2: f64) -> (f64, f64) {
    Damping::rayleigh_coeffs(omega1, omega2, h1, h2)
}

/// Newmark 設定のビット一致確認。
#[cfg(test)]
mod tests;
