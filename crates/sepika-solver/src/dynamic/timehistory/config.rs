//! 時刻歴応答解析の入力設定。
//!
//! - [`NewmarkCfg`] — Newmark-β 法のパラメータ
//! - [`GroundMotion`] — 地動加速度入力（基盤一様加振）

/// 立体架構・質点系の時刻歴で共通の積分法。既定は平均加速度法。
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
// 既定値を省略する減衰方式と、位置形式の入力識別でも区別する。
#[serde(tag = "newmark")]
pub enum NewmarkMethod {
    #[default]
    Average,
    Linear,
}

impl NewmarkMethod {
    pub fn config(self) -> NewmarkCfg {
        match self {
            Self::Average => NewmarkCfg::average_accel(),
            Self::Linear => NewmarkCfg::linear_accel(),
        }
    }

    pub fn is_average(&self) -> bool {
        *self == Self::Average
    }

    pub fn label(self) -> &'static str {
        match self {
            Self::Average => "平均加速度法",
            Self::Linear => "線形加速度法",
        }
    }
}

/// Newmark-β 法のパラメータ。
pub struct NewmarkCfg {
    pub beta: f64,
    pub gamma: f64,
    /// 積分刻み \[s\]。0 は入力間隔を使用。正値は入力間隔を整数等分する値に限る。
    pub dt: f64,
}

impl NewmarkCfg {
    /// 平均加速度法（無条件安定）。dt は後で設定する。
    pub fn average_accel() -> Self {
        Self {
            beta: 0.25,
            gamma: 0.5,
            dt: 0.0,
        }
    }
    /// 線形加速度法（条件付安定）。dt は後で設定する。
    pub fn linear_accel() -> Self {
        Self {
            beta: 1.0 / 6.0,
            gamma: 0.5,
            dt: 0.0,
        }
    }
}

/// 地動加速度入力（基盤一様加振）。水平1〜2方向。
/// `dt` はサンプリング間隔 `[s]`。N 点は時刻 0..(N−1)dt の瞬時値 [mm/s²]。
/// `accel_x`/`accel_y` は同長さとし、空入力は拒否、1 点は初期状態のみを返す。
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct GroundMotion {
    pub dt: f64,
    pub accel_x: Vec<f64>,
    pub accel_y: Option<Vec<f64>>,
}
