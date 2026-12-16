//! 地震・風の静的解析の設定型。

#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub enum SeismicDir {
    #[default]
    X,
    Y,
}

impl SeismicDir {
    /// 地震種別の標準 EX/EY に限り、対応する加力方向を返す。
    pub fn from_standard_case(case: &sepika_core::model::LoadCase) -> Option<Self> {
        if case.kind != sepika_core::model::LoadCaseKind::Seismic {
            return None;
        }
        match sepika_core::model::standard_seismic_case_axis(&case.name)? {
            0 => Some(Self::X),
            1 => Some(Self::Y),
            _ => None,
        }
    }

    pub(crate) fn horizontal_index(self) -> usize {
        match self {
            Self::X => 0,
            Self::Y => 1,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum AiMode {
    Approx,
    SemiPrecise,
}

/// 地震静的解析(Ai分布)の設定。
#[derive(Debug, Clone, Copy)]
pub struct SeismicCfg {
    pub dir: SeismicDir,
    pub mode: AiMode,
    /// 地域係数 Z（令88条）。
    pub z: f64,
    /// 地盤種別（Tc の決定に使用）。
    pub soil: sepika_load::ai::SoilClass,
    /// 標準せん断力係数 C0。
    pub c0: f64,
}

impl Default for SeismicCfg {
    /// 既定の Ai 算定法は略算（`AiMode::Approx`）。略算周期 T = h(0.02+0.01α)
    /// （令88条・昭55建告1793号、h: 建築物の高さ、α: 鉄骨造比）で求め、
    /// 固有値解析を要しない。`SemiPrecise` は参考周期の取得に用い、標準地震力の
    /// 適用証拠と採用Rt下限の検証が未対応のため地震荷重生成ではエラーとなる。
    fn default() -> Self {
        Self {
            dir: SeismicDir::X,
            mode: AiMode::Approx,
            z: 1.0,
            soil: sepika_load::ai::SoilClass::II,
            c0: 0.2,
        }
    }
}
