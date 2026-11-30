//! 断面性能算定に用いる材料・換算定数。

/// RC 断面のせん断変形用断面積の形状係数 κ（As = A/κ）。
pub const KAPPA_RC: f64 = 1.2;

/// 鋼材のヤング係数 [N/mm²]。
pub const E_STEEL: f64 = 205000.0;

/// コンクリートの単位体積重量 γ [kN/m³]。
pub(crate) const GAMMA_CONCRETE: f64 = 23.0;
