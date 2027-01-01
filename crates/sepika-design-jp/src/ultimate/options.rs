//! 終局検定の入力・算定オプション。
//!
//! - [`MemberDemand`] — 部材の設計用需要（軸力・二軸曲げ・せん断・Rp 等）。
//! - [`UltimateShearOptions`] — 終局検定の算定オプション。

/// 終局需要の評価方式。
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum UltimateDemandMode {
    #[default]
    StaticHinge,
    ConfirmedTotal,
}

impl UltimateDemandMode {
    /// 比較に用いる強軸せん断需要の表示記号。
    pub fn strong_shear_demand_symbol(self) -> &'static str {
        match self {
            Self::StaticHinge => "Qmu",
            Self::ConfirmedTotal => "|Qtotal|",
        }
    }

    /// 強軸せん断余裕度の表示式。静的・両端ヒンジ略算では「未算定」。
    pub fn strong_shear_margin_formula(self, capacity: &str) -> String {
        let demand = self.strong_shear_demand_symbol();
        match self {
            Self::StaticHinge => "未算定".into(),
            Self::ConfirmedTotal => format!("{capacity}/{demand}"),
        }
    }
}

/// 静的RC梁の強軸曲げ符号の確認結果。
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum StaticBeamBending {
    /// `MemberDemand::mz` の符号で引張側を指定する。
    #[default]
    Signed,
    /// 部材の評価位置に正と負の強軸曲げがある。
    Mixed,
    /// 符号を集約前の評価位置から確認できない。
    Unverified,
}

/// 設計者が対象の載荷方向で確認した、RC梁両端の強軸曲げ降伏時の引張側。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum StaticBeamHingeMechanism {
    /// i端が上端引張、j端が下端引張。
    ITopJBottom,
    /// i端が下端引張、j端が上端引張。
    IBottomJTop,
}

/// 圧縮正の軸力 `[N]`、曲げ `[N·mm]` と方式を持つ終局需要。
/// 静的ヒンジ需要は強軸の QL を要する。荒川mean式には確定総応答が必要。
#[derive(Clone, Copy, Debug, Default)]
pub struct MemberDemand {
    /// 端部断面指定のあるRC柱・梁のi端・中央・j端における [N, Qy, Qz, Mx, My, Mz] [N, N·mm]。引張正。
    pub member_section_forces: Option<[[f64; 6]; 3]>,
    pub mode: UltimateDemandMode,
    /// 設計軸力 `[N]`（**圧縮正**）。柱の Mu 等に用いる。
    pub n_axial: f64,
    /// 強軸曲げ [N·mm]。符号を確認した静的RC梁は、最大絶対値をとる評価位置の符号を保つ（負が上端引張）。
    pub mz: f64,
    /// 静的RC梁の強軸曲げ符号。直接の需要入力では既定で符号付きの値を指定する。
    pub static_beam_bending: StaticBeamBending,
    /// 静的RC梁で、伝達・定着と他の破壊の先行を照査し、両端の逆符号降伏を確認した場合に指定する。
    /// 既定の `None` では、長期応力や端部拘束だけから降伏機構を推定しない。
    pub static_beam_hinge_mechanism: Option<StaticBeamHingeMechanism>,
    /// 弱軸（幅方向）まわりの設計用曲げモーメント Mmy [N·mm]（符号は内部で abs）。
    pub my: f64,
    /// 部材応答の強軸せん断力 `[N]`。確定総応答モードでは専用内力の有無にかかわらず必須。
    /// RC終局せん断では専用内力の強軸 `Q`、確認済みの直接入力ではこの値の絶対値を採用する。
    pub shear: Option<f64>,
    /// 部材応答の弱軸せん断力 `[N]`。確定総応答モードでは専用内力の有無にかかわらず必須。
    /// RC終局せん断では専用内力の弱軸 `Q`、確認済みの直接入力ではこの値の絶対値を採用する。
    pub shear_weak: Option<f64>,
    /// 検討区間で確認した最小軸力 \[N\]（圧縮正）。未確認は None。
    /// 部材荷重がなく、両フェースを含む区間の確定総応答として曲げとせん断を確認し、最小軸力を得た場合にだけ指定できる。
    pub min_axial_for_shear_n: Option<f64>,
    /// 個別部材の終局せん断用内力。直接指定する場合も、同一ステップの実フェース間に正の内法が成立し、範囲を確認済みであること。
    pub rc_ultimate_shear: Option<sepika_section::rc_capacity::RcUltimateShearActions>,
    /// 同じ確定ステップのRC柱の実フェース間全体で確認した軸力 `[N]`。圧縮正で最小、最大の順。
    pub rc_column_axial_range_n: Option<[f64; 2]>,
    /// 実フェース間の梁全体の同一確定ステップの内力または不成立理由。分割梁では各区間で同じ結果が必要。
    pub rc_beam_ultimate_shear: Option<sepika_section::rc_capacity::RcBeamUltimateShearResponse>,
    /// 大地震時の付着照査の配筋組。非降伏RC梁は `beam_bond` に方向別の入力を指定する。
    pub bond: Option<super::rc_bond::RcUltimateBondDemand>,
    /// 非降伏RC梁の方向別付着照査。確認できない方向は None。梁では `bond` と併用しない。
    pub beam_bond: Option<super::rc_bond::RcUltimateBeamBondDemand>,
    /// 確認済みの方向別RC梁両端降伏せん断需要。既定の None では独立結果を求めない。
    pub beam_hinge_shear: Option<super::rc_beam_hinge_shear::RcUltimateBeamHingeShearDemand>,
    /// 確定応答の部材変形角 `[rad]`。RC終局検定への直接入力では、これを用いない照査に限り `None` を指定できる。
    /// `None` はゼロを意味しない。指定する場合は有限値を要する。
    pub rp: Option<f64>,
    /// 強軸の長期せん断力 QL `[N]`。静的ヒンジでは必須、確定総応答では `None`（追加なし）。
    pub q_long: Option<f64>,
    /// 弱軸の長期せん断力 QL `[N]`。確定総応答では `None`。
    pub q_long_weak: Option<f64>,
}

impl MemberDemand {
    /// 軸力のみ（曲げ・せん断需要 0）の需要を作る。
    pub fn axial(n_axial: f64) -> Self {
        Self {
            mode: UltimateDemandMode::StaticHinge,
            n_axial,
            ..Self::default()
        }
    }

    /// 軸力 `[N]`（圧縮正）、軸別の曲げ `[N·mm]` とせん断 `[N]`、部材変形角 Rp `[rad]` を指定して確定総応答の需要を作る。
    /// 解析記録からは両軸のせん断力と Rp を渡す。RC終局せん断には別途確認した専用内力の同軸 `Q` が優先される。
    /// 専用内力を指定しない直接入力では、検討区間の最小軸力も別途確認して指定する。
    /// RC柱の軸終局照査には `rc_column_axial_range_n` に確認済みの最小・最大軸力を指定する。
    #[allow(clippy::too_many_arguments)]
    pub fn from_pushover(
        n_axial: f64,
        mz: f64,
        my: f64,
        shear: f64,
        shear_weak: f64,
        rp: f64,
    ) -> Self {
        Self {
            mode: UltimateDemandMode::ConfirmedTotal,
            n_axial,
            mz,
            my,
            shear: Some(shear),
            shear_weak: Some(shear_weak),
            rp: Some(rp),
            ..Self::default()
        }
    }
}

/// 終局検定の算定オプション。
#[derive(Clone, Debug)]
pub struct UltimateShearOptions {
    /// RC柱の静的・両端ヒンジ略算の参考せん断需要に掛ける倍率（無次元、既定 1.0）。
    /// 静的・両端ヒンジ略算は有限の正値、確定総応答は 1.0 を指定する。
    pub upper_strength_factor: f64,
    /// 大地震時の付着照査を有効にする場合 true。カットオフ筋の必要延長は応力度と独立に判定する。
    pub include_bond: bool,
    /// RC柱の弱軸も独立に検定する場合 true。二軸同時作用の余裕度は算定しない。
    pub biaxial_shear: bool,
    /// 柱の曲げを 2 軸曲げとして検定する場合 true（採用応力）。
    /// 両軸の設計用曲げ Mm と終局曲げ強度 Mu を相互作用式
    /// `1/((Mmx/Mux)^αx+(Mmy/Muy)^αy)^(1/α)`（RC は α=2.0）で合成する。
    /// 設計用曲げ需要 Mmx/Mmy は [`MemberDemand`] の mz/my を用いる。
    pub biaxial_bending: bool,
}

impl Default for UltimateShearOptions {
    fn default() -> Self {
        Self {
            upper_strength_factor: 1.0,
            include_bond: true,
            biaxial_shear: false,
            biaxial_bending: false,
        }
    }
}
