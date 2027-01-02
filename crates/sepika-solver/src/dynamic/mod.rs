//! 動的解析。
//!
//! - [`timehistory`] — 時刻歴応答解析（Newmark-β 法）
//! - [`damping`] —     減衰モデル
//! - [`eigen`] —       固有値（モーダル）解析
//! - [`lumped_mass`] — 質点系（串団子）モデルの生成
pub mod damping;
pub mod eigen;
pub mod lumped_mass;
pub mod story_ductility;
pub mod timehistory;

#[cfg(test)]
#[path = "../../tests/support/axial_springs.rs"]
mod axial_springs;

fn period_s(omega2: f64) -> Option<f64> {
    (omega2.is_finite() && omega2 > 0.0).then(|| std::f64::consts::TAU / omega2.sqrt())
}
