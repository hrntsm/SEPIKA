//! RC 矩形断面の簡易終局耐力算定（部材ランク判定・プッシュオーバーせん断降伏判定用）。

/// 圧縮縁が強度時、最遠の引張主筋が降伏時の平面保持断面。距離 \[mm\] は圧縮縁から。
pub struct BalancedSection {
    envelope: sepika_material::newrc::NewRcEnvelope,
    gradient: f64,
}

impl BalancedSection {
    /// コンクリート強度・初期剛性 [N/mm²]、有効せい \[mm\] と引張降伏ひずみ（正値）。
    pub fn new(fc_mpa: f64, ec_mpa: f64, depth_mm: f64, yield_strain: f64) -> Option<Self> {
        if [fc_mpa, ec_mpa, depth_mm, yield_strain]
            .iter()
            .any(|&x| !x.is_finite() || x <= 0.)
        {
            return None;
        }
        let mut envelope = sepika_material::newrc::NewRcEnvelope::new(fc_mpa);
        envelope.set_initial_tangent(ec_mpa);
        envelope.has_valid_compression_branch().then_some(Self {
            gradient: (envelope.eps_c0 + yield_strain) / depth_mm,
            envelope,
        })
    }

    /// コンクリートと置換した鉄筋の寄与 [N/mm²]。圧縮正。
    pub fn steel_mpa(&self, x_mm: f64, young_mpa: f64, fy_mpa: f64) -> f64 {
        let strain = self.envelope.eps_c0 - self.gradient * x_mm;
        (young_mpa * strain).clamp(-fy_mpa, fy_mpa) - self.envelope.compression(strain).0
    }

    /// 等厚区間の軸力 \[N\]。縦筋は鉄筋比、ヤング係数・降伏強度 [N/mm²] の順。
    pub fn strip_n(
        &self,
        start_mm: f64,
        length_mm: f64,
        width_mm: f64,
        steel: Option<(f64, f64, f64)>,
    ) -> f64 {
        // 単調な圧縮上昇域で各帯の低応力側を使い、釣合軸力を過大にしない。
        let dx = length_mm / 256.;
        (1..=256)
            .map(|i| {
                let strain = self.envelope.eps_c0 - self.gradient * (start_mm + dx * f64::from(i));
                let concrete = self.envelope.compression(strain).0;
                steel.map_or(concrete, |(ratio, e, fy)| {
                    (1. - ratio) * concrete + ratio * (e * strain).clamp(-fy, fy)
                })
            })
            .sum::<f64>()
            * width_mm
            * dx
    }
}

/// 同一ステップの RC 終局せん断検定用の内力範囲。
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct RcUltimateShearActions {
    /// 内法区間の最小・最大軸力 `[N]`、圧縮正。
    pub axial_range_n: [f64; 2],
    /// 内法区間の最大絶対値 `(M [N·mm], Q [N])`、強軸・弱軸の順。
    pub max_mq: [(f64, f64); 2],
}

/// 実フェース間の梁全体から同一確定ステップで求めた終局せん断用内力、または確認できない理由。
pub type RcBeamUltimateShearResponse = Result<RcUltimateShearActions, RcBeamUltimateShearIssue>;

/// 梁全体の終局せん断に用いる内力を確認できない理由。
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum RcBeamUltimateShearIssue {
    Geometry,
    Section,
    LocalAxis,
    FacePosition,
    MissingResponse,
    Recovery,
    Equilibrium,
    Slab,
    Cutoff,
}

impl RcBeamUltimateShearIssue {
    /// 未算定の理由（表示用）。
    pub fn reason(self) -> &'static str {
        match self {
            Self::Geometry => "RC梁の実材軸を確認できません",
            Self::Section => "RC梁の矩形断面と材料を確認できません",
            Self::LocalAxis => "RC梁の局所軸と回復応答の局所軸の一致を確認できません",
            Self::FacePosition => "RC梁の実フェースと正の評価区間を確認できません",
            Self::MissingResponse => "RC梁の同一確定ステップの内力を確認できません",
            Self::Recovery => "評価区間・部材荷重の位置または荷重の局所軸成分を確認できず、断面力の範囲を回復できません",
            Self::Equilibrium => "作用荷重・支持条件と確定総応答から軸力または弱軸の釣合いを確認できません",
            Self::Slab => "スラブ付きRC梁の終局せん断の適用条件を確認できません",
            Self::Cutoff => "カットオフ筋があるため内法区間で一様な配筋を確認できません",
        }
    }
}

/// RC 矩形断面の簡易終局耐力算定用の入力一式。
#[derive(Clone, Copy, Debug)]
pub struct RcCapacityInput {
    /// 断面幅 b \[mm\]
    pub b: f64,
    /// 全せい D \[mm\]（有効せいではない）
    pub d: f64,
    /// 引張側主筋の総断面積 at \[mm²\]（片側）
    pub at: f64,
    /// 有効せい d_e \[mm\]（= D − dt。dt は [`sepika_core::rc_rebar_geom::SteelSide::centroid_from_edge_mm`] と同規約）
    pub d_eff: f64,
    /// 主筋降伏強度 σy \[N/mm²\]
    pub sigma_y: f64,
    /// コンクリート強度 Fc \[N/mm²\]
    pub fc: f64,
    /// せん断補強筋比 pw（小数、0.2% は 0.002。= aw・組数/(b・ピッチ)）
    pub pw: f64,
    /// せん断補強筋降伏強度 σwy \[N/mm²\]
    pub sigma_wy: f64,
    /// 内法スパン h0 \[mm\]（反曲点中央を仮定し Qmu = 2Mu/h0）
    pub clear_span: f64,
    /// 軸方向圧縮応力度 σ0 \[N/mm²\]（既定 0）。`rc_qsu_simple` の軸力項
    /// `0.1・σ0・b・j` に用いる。荒川式の適用範囲である 0〜0.4Fc に
    /// `rc_qsu_simple` 内でクランプされる（要・原典照合）。
    pub sigma_0: f64,
}

/// αy 用の断面・引張方向。T形では有効幅 B `[mm]` と協力スラブ筋面積 `[mm²]` を明示する。
#[derive(Clone, Copy, Debug)]
pub enum RcAlphaSection {
    Rectangular,
    TBottomTension {
        effective_width_mm: f64,
    },
    TTopTension {
        effective_width_mm: f64,
        slab_tension_area_mm2: f64,
    },
}

/// 幾何・配筋から αy 用の小数とせん断用の百分率を別々に生成した鉄筋比。
#[derive(Clone, Copy, Debug)]
pub struct RcRebarRatios {
    pub pt_alpha_ratio: f64,
    /// 降伏モーメント用の引張鉄筋比（小数）。
    pub pt_yield_ratio: f64,
    pub pt_shear_percent: f64,
}

/// b・D・d `[mm]`、片側主筋 at `[mm²]`から方向別鉄筋比を生成する。
/// 非有限・非正値、d>D、不正なT形入力は入力エラー。I0/IT補正は適用しない。
pub fn rc_rebar_ratios(
    b_mm: f64,
    full_depth_mm: f64,
    effective_depth_mm: f64,
    tension_area_mm2: f64,
    section: RcAlphaSection,
) -> Result<RcRebarRatios, sepika_core::error::CoreError> {
    use sepika_core::error::CoreError;
    for (name, value) in [
        ("b", b_mm),
        ("D", full_depth_mm),
        ("d", effective_depth_mm),
        ("at", tension_area_mm2),
    ] {
        if !value.is_finite() || value <= 0.0 {
            return Err(CoreError::InvalidInput(format!(
                "{name} は正の有限値が必要です"
            )));
        }
    }
    if effective_depth_mm > full_depth_mm {
        return Err(CoreError::InvalidInput(
            "有効せい d は全せい D 以下が必要です".into(),
        ));
    }
    let (alpha_width_mm, alpha_tension_area_mm2) = match section {
        RcAlphaSection::Rectangular => (b_mm, tension_area_mm2),
        RcAlphaSection::TBottomTension { effective_width_mm } => {
            (effective_width_mm, tension_area_mm2)
        }
        RcAlphaSection::TTopTension {
            effective_width_mm,
            slab_tension_area_mm2,
        } => {
            if !slab_tension_area_mm2.is_finite() || slab_tension_area_mm2 < 0.0 {
                return Err(CoreError::InvalidInput(
                    "スラブ引張筋面積は非負の有限値が必要です".into(),
                ));
            }
            if !effective_width_mm.is_finite() || effective_width_mm < b_mm {
                return Err(CoreError::InvalidInput(
                    "T形有効幅 B は梁幅 b 以上の有限値が必要です".into(),
                ));
            }
            (b_mm, tension_area_mm2 + slab_tension_area_mm2)
        }
    };
    if !alpha_width_mm.is_finite() || alpha_width_mm < b_mm {
        return Err(CoreError::InvalidInput(
            "T形有効幅 B は梁幅 b 以上の有限値が必要です".into(),
        ));
    }
    let ratios = RcRebarRatios {
        pt_yield_ratio: alpha_tension_area_mm2 / (b_mm * full_depth_mm),
        pt_alpha_ratio: alpha_tension_area_mm2 / (alpha_width_mm * full_depth_mm),
        pt_shear_percent: 100.0 * tension_area_mm2 / (b_mm * effective_depth_mm),
    };
    if !ratios.pt_yield_ratio.is_finite()
        || ratios.pt_yield_ratio <= 0.0
        || !ratios.pt_alpha_ratio.is_finite()
        || !ratios.pt_shear_percent.is_finite()
        || ratios.pt_alpha_ratio <= 0.0
        || ratios.pt_shear_percent <= 0.0
    {
        return Err(CoreError::InvalidInput(
            "鉄筋比を有限の正値として算定できません".into(),
        ));
    }
    Ok(ratios)
}

/// 曲げ終局モーメント Mu = 0.9・at・σy・d（引張鉄筋降伏型の略算式）。
/// 不正入力（at, d_eff, σy のいずれかが 0 以下）は 0.0 を返す。
pub fn rc_mu_simple(inp: &RcCapacityInput) -> f64 {
    if inp.at <= 0.0 || inp.d_eff <= 0.0 || inp.sigma_y <= 0.0 {
        return 0.0;
    }
    rc_beam_yield_moment_nmm(inp.at * inp.sigma_y, inp.d_eff)
}

/// 曲げ終局時せん断力 Qmu = 2・Mu / h0（両端曲げ降伏・反曲点中央を仮定）。
///
/// `clear_span`（h0）が 0 以下の場合は 0.0 を返す。
pub fn rc_qmu_simple(inp: &RcCapacityInput) -> f64 {
    if inp.clear_span <= 0.0 {
        return 0.0;
    }
    2.0 * rc_mu_simple(inp) / inp.clear_span
}

/// RC 柱の曲げ終局モーメント Mu \[N·mm\]（軸力を考慮した略算式。要・原典照合）。
///
/// ```text
/// Nmax = b・D・Fc + ag・σy
/// Nmin = −ag・σy
/// N > 0.4・b・D・Fc:
///   Mu = {0.8・at・σy・D + 0.12・b・D²・Fc}・(Nmax − N)/(Nmax − 0.4・b・D・Fc)
/// 0 ≤ N ≤ 0.4・b・D・Fc:
///   Mu = 0.8・at・σy・D + 0.5・N・D・(1 − N/(b・D・Fc))
/// Nmin ≤ N < 0:
///   Mu = 0.8・at・σy・D + 0.4・N・D
/// ```
///
/// - `ag`: 全主筋断面積 \[mm²\]、`n_axial`: 設計軸力 \[N\]（**圧縮を正**）。
/// - `N` は適用範囲 \[Nmin, Nmax\] にクランプし、結果が負となる場合は 0 を返す
///   （N=Nmax（全断面圧縮）・N=Nmin（全主筋引張降伏）で曲げ余力なし）。
/// - `inp.b`, `inp.d`(=D), `inp.at`, `inp.sigma_y`, `inp.fc` を用いる。
///   不正入力（b, d, at, σy, Fc のいずれかが 0 以下）は 0.0 を返す。
///
/// RC 規準の柱設計用せん断力 QD1 = ΣcMy/h′
/// における柱の終局曲げ（cMy）の算定に用いる。
pub fn rc_column_mu_simple(inp: &RcCapacityInput, ag: f64, n_axial: f64) -> f64 {
    if inp.b <= 0.0 || inp.d <= 0.0 || inp.at <= 0.0 || inp.sigma_y <= 0.0 || inp.fc <= 0.0 {
        return 0.0;
    }
    let (b, d, at, sy, fc) = (inp.b, inp.d, inp.at, inp.sigma_y, inp.fc);
    let ag = ag.max(at);
    let n_max = b * d * fc + ag * sy;
    let n_min = -ag * sy;
    let n = n_axial.clamp(n_min, n_max);
    let n_bal = 0.4 * b * d * fc;

    let mu = if n > n_bal {
        let m_bal = 0.8 * at * sy * d + 0.12 * b * d * d * fc;
        m_bal * (n_max - n) / (n_max - n_bal)
    } else if n >= 0.0 {
        0.8 * at * sy * d + 0.5 * n * d * (1.0 - n / (b * d * fc))
    } else {
        0.8 * at * sy * d + 0.4 * n * d
    };
    mu.max(0.0)
}

/// せん断終局耐力 Qsu \[N\]（荒川mean式系の略算式、要・原典照合）。
///
/// ```text
/// Qsu = { 0.068・pt^0.23・(Fc+18) / (M/(Q・d_e)+0.12) + 0.85・√(pw・σwy) + 0.1・σ0 }・b・j
/// ```
/// - `pt = 100・at/(b・d_e)` \[%\]（引張鉄筋比）
/// - `j = 7・d_e/8`
/// - せん断スパン比 `M/(Q・d_e) = h0/(2・d_e)` は反曲点中央（等曲げ勾配）の仮定から
///   導く略算のため、式の適用範囲である 1.0〜3.0 にクランプする。
/// - `pw` は式の適用範囲の上限 0.012 でクランプする（下限は 0）。
/// - 軸方向圧縮応力度 σ0 は 0〜0.4Fc にクランプする。
///   引張は 0 として Qsu を低減しない。引張域の適用・安全性は未確認。
///
/// 全係数は要・原典照合。
/// 不正入力（b, d_eff, at, Fc, clear_span のいずれかが 0 以下）は 0.0 を返す。
pub fn rc_qsu_simple(inp: &RcCapacityInput) -> f64 {
    if inp.b <= 0.0 || inp.d_eff <= 0.0 || inp.at <= 0.0 || inp.fc <= 0.0 || inp.clear_span <= 0.0 {
        return 0.0;
    }
    rc_qsu_arakawa_mean(inp, inp.clear_span / (2.0 * inp.d_eff))
}

/// 終局せん断耐力 `[N]`。正の幾何・配筋と強度および非負のせん断スパン比を要する。
/// スパン比、せん断補強筋比、圧縮応力度の上限を適用する。
pub fn rc_qsu_arakawa_mean(inp: &RcCapacityInput, shear_span_ratio: f64) -> f64 {
    let [concrete_n, other_n] = arakawa_mean_coefficients(inp, inp.sigma_0.max(0.0));
    arakawa_strength_n(concrete_n, other_n, shear_span_ratio)
}

const MIN_SPAN_RATIO: f64 = 1.0;
const MAX_SPAN_RATIO: f64 = 3.0;
const SPAN_OFFSET: f64 = 0.12;

/// 荒川mean式の矩形梁・柱に用いるせん断スパン比。非負の値を適用範囲に収める。
pub fn arakawa_mean_span_ratio(raw_ratio: f64) -> f64 {
    raw_ratio.clamp(MIN_SPAN_RATIO, MAX_SPAN_RATIO)
}

fn arakawa_strength_n(concrete_n: f64, other_n: f64, span_ratio: f64) -> f64 {
    concrete_n / (arakawa_mean_span_ratio(span_ratio) + SPAN_OFFSET) + other_n
}

fn arakawa_mean_coefficients(inp: &RcCapacityInput, sigma_0: f64) -> [f64; 2] {
    let pt_shear_percent = 100.0 * inp.at / (inp.b * inp.d_eff);
    let pw_ratio = inp.pw.clamp(0.0, 0.012);
    let concrete_term = 0.068 * pt_shear_percent.powf(0.23) * (inp.fc + 18.0);
    let hoop_term = 0.85 * (pw_ratio * inp.sigma_wy).max(0.0).sqrt();
    let sigma_0 = sigma_0.min(0.4 * inp.fc);
    let axial_term = 0.1 * sigma_0;
    let b_j_mm2 = inp.b * (7.0 * inp.d_eff / 8.0);
    [concrete_term * b_j_mm2, (hoop_term + axial_term) * b_j_mm2]
}

/// 曲げモーメントを固定した荒川mean式のせん断耐力評価。
pub struct ArakawaDemand {
    concrete_n: f64,
    reinforcement_and_axial_n: f64,
    moment_over_depth_n: f64,
}

impl ArakawaDemand {
    /// 断面と曲げモーメント [N·mm] から作る。引張軸応力度は負。補強筋と軸力の合計項が負ならエラー。
    pub fn new(input: &RcCapacityInput, moment_nmm: f64) -> Result<Self, String> {
        let [concrete_n, reinforcement_and_axial_n] =
            arakawa_mean_coefficients(input, input.sigma_0);
        let moment_over_depth_n = moment_nmm.abs() / input.d_eff;
        if !input.sigma_0.is_finite()
            || !concrete_n.is_finite()
            || concrete_n <= 0.0
            || !reinforcement_and_axial_n.is_finite()
            || reinforcement_and_axial_n < 0.0
            || !moment_over_depth_n.is_finite()
            || !arakawa_strength_n(concrete_n, reinforcement_and_axial_n, MIN_SPAN_RATIO)
                .is_finite()
        {
            return Err("荒川mean式の終局せん断耐力の入力を確認できません".into());
        }
        Ok(Self {
            concrete_n,
            reinforcement_and_axial_n,
            moment_over_depth_n,
        })
    }

    /// せん断力 \[N\] に対する耐力 \[N\] と、耐力を掛けた検定比の絶対せん断力による微分値を返す。
    pub fn resistance(&self, shear_n: f64) -> (f64, f64) {
        let span_ratio = if self.moment_over_depth_n == 0.0 {
            0.0
        } else {
            self.moment_over_depth_n / shear_n.abs()
        };
        let strength_n =
            arakawa_strength_n(self.concrete_n, self.reinforcement_and_axial_n, span_ratio);
        let ratio_gradient = if span_ratio > MIN_SPAN_RATIO && span_ratio < MAX_SPAN_RATIO {
            let denominator = span_ratio + SPAN_OFFSET;
            (self.concrete_n * (SPAN_OFFSET / denominator) / denominator
                + self.reinforcement_and_axial_n)
                / strength_n
        } else {
            1.0
        };
        (strength_n, ratio_gradient)
    }

    /// 作用せん断力と耐力が一致する正の値 \[N\]。算定不能時は None。
    pub fn limit_n(&self) -> Option<f64> {
        let Self {
            concrete_n: concrete,
            reinforcement_and_axial_n: reinforcement_and_axial,
            moment_over_depth_n,
        } = *self;
        let upper_limit_n = arakawa_strength_n(concrete, reinforcement_and_axial, MIN_SPAN_RATIO);
        let lower_limit_n = arakawa_strength_n(concrete, reinforcement_and_axial, MAX_SPAN_RATIO);
        let limit_n = if moment_over_depth_n <= MIN_SPAN_RATIO * upper_limit_n {
            upper_limit_n
        } else if moment_over_depth_n >= MAX_SPAN_RATIO * lower_limit_n {
            lower_limit_n
        } else {
            let b = moment_over_depth_n - SPAN_OFFSET * reinforcement_and_axial - concrete;
            let c = moment_over_depth_n.sqrt() * reinforcement_and_axial.sqrt();
            let discriminant = b.hypot((4.0 * SPAN_OFFSET).sqrt() * c);
            if b > 0.0 {
                2.0 * c * (c / (discriminant + b))
            } else {
                (discriminant - b) / (2.0 * SPAN_OFFSET)
            }
        };
        (limit_n.is_finite() && limit_n > 0.0).then_some(limit_n)
    }
}

/// 幾何・配筋の入力診断後にせん断終局耐力 `[N]` を算定する。
/// b・D・d・at の不正値はゼロへ置換せず入力エラー。pt は幾何から内部生成する。
pub fn rc_qsu_simple_checked(inp: &RcCapacityInput) -> Result<f64, sepika_core::error::CoreError> {
    rc_rebar_ratios(inp.b, inp.d, inp.d_eff, inp.at, RcAlphaSection::Rectangular)?;
    Ok(rc_qsu_simple(inp))
}

fn alpha_y_with_axial(
    pt_alpha_ratio: f64,
    a_over_d: f64,
    d_over_full: f64,
    n: f64,
    axial_ratio: f64,
) -> f64 {
    let base = if a_over_d < 2.0 {
        -0.0836 + 0.159 * a_over_d + 0.169 * axial_ratio
    } else {
        0.043 + 1.64 * n * pt_alpha_ratio + 0.043 * a_over_d + 0.33 * axial_ratio
    };
    base * d_over_full * d_over_full
}

/// RC梁の降伏モーメントと降伏時剛性低下率の基本式で比較された実験資料の引張鉄筋比（小数）。
pub const RC_BEAM_TEST_PT: std::ops::RangeInclusive<f64> = 0.004..=0.028;

impl RcRebarRatios {
    /// 短スパン式には基本式の実験範囲を適用しない。
    pub fn alpha_outside_test_range(&self, a_over_d: f64) -> bool {
        a_over_d >= 2.0 && !RC_BEAM_TEST_PT.contains(&self.pt_alpha_ratio)
    }
}

/// RC材端ばねの降伏時部材角を評価するせん断スパン比 a/D。
pub const RC_SHEAR_SPAN_RATIO: std::ops::RangeInclusive<f64> = 1.0..=5.0;

/// 軸力ゼロのRC梁のαy。正の鉄筋比は実験資料の範囲外でも補正せず、せん断スパン比は1～5に限る。
pub fn rc_alpha_y_sugano_checked(
    pt_alpha_ratio: f64,
    a_over_d: f64,
    d_over_full: f64,
    n: f64,
) -> Result<f64, sepika_core::error::CoreError> {
    rc_member_alpha_y_checked(pt_alpha_ratio, a_over_d, d_over_full, n, 0.)
}

/// 矩形断面の降伏時剛性低下率。軸力比は圧縮正、せん断スパン比は1～5。
pub fn rc_member_alpha_y_checked(
    pt_alpha_ratio: f64,
    a_over_d: f64,
    d_over_full: f64,
    n: f64,
    axial_ratio: f64,
) -> Result<f64, sepika_core::error::CoreError> {
    for (name, value) in [
        ("pt_alpha_ratio", pt_alpha_ratio),
        ("a/D", a_over_d),
        ("d/D", d_over_full),
        ("n", n),
    ] {
        if !value.is_finite() || value <= 0.0 {
            return Err(sepika_core::error::CoreError::InvalidInput(format!(
                "{name} は正の有限値が必要です"
            )));
        }
    }
    if d_over_full > 1.0 {
        return Err(sepika_core::error::CoreError::InvalidInput(
            "有効せい d は全せい D 以下が必要です".into(),
        ));
    }
    if !RC_SHEAR_SPAN_RATIO.contains(&a_over_d) {
        return Err(sepika_core::error::CoreError::InvalidInput(
            "降伏時剛性低下率に用いるせん断スパン比 a/D は1.0〜5.0に限ります".into(),
        ));
    }
    let alpha = alpha_y_with_axial(pt_alpha_ratio, a_over_d, d_over_full, n, axial_ratio);
    if !alpha.is_finite() || alpha <= 0.0 {
        return Err(sepika_core::error::CoreError::InvalidInput(
            "αyを正の有限値として算定できません".into(),
        ));
    }
    Ok(alpha)
}

/// ひび割れ強度の係数 κ。
///
/// 曲げひび割れ `Mc = κ·√Fc·Ze`、引張ひび割れ `Nct = κ·√Fc·Ac` の双方に用いる。
pub const RC_CRACK_COEF: f64 = 0.56;

/// RC 断面の曲げひび割れモーメント Mc \[N·mm\]。
///
/// `Mc = κ·√Fc·Ze`（κ=[`RC_CRACK_COEF`]、Fc \[N/mm²\]、Ze=引張側断面係数 \[mm³\]）。
/// 不正入力（Fc・Ze のいずれかが 0 以下）は 0.0 を返す。
///
/// Mc を降伏モーメント My との
/// 関係でクランプするかどうかは用途ごとに異なるため、**呼び出し側**で行う。
pub fn rc_crack_moment(fc: f64, ze: f64) -> f64 {
    if fc <= 0.0 || ze <= 0.0 {
        return 0.0;
    }
    RC_CRACK_COEF * fc.sqrt() * ze
}

/// 引張鉄筋の降伏力 \[N\] と有効せい \[mm\] から梁の降伏曲げモーメント [N·mm] を返します。
pub fn rc_beam_yield_moment_nmm(tension_n: f64, effective_depth_mm: f64) -> f64 {
    0.9 * tension_n * effective_depth_mm
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rebar_ratios_use_distinct_denominators_and_tension_directions() {
        let rect =
            rc_rebar_ratios(300.0, 600.0, 540.0, 1800.0, RcAlphaSection::Rectangular).unwrap();
        assert!((rect.pt_alpha_ratio - 0.010).abs() < 1e-15);
        assert!((rect.pt_shear_percent - 1.111_111_111_111_111).abs() < 1e-14);
        assert!((rect.pt_shear_percent - 1.0).abs() > 0.1);
        let bottom = rc_rebar_ratios(
            300.0,
            600.0,
            540.0,
            1800.0,
            RcAlphaSection::TBottomTension {
                effective_width_mm: 1500.0,
            },
        )
        .unwrap();
        assert!((bottom.pt_alpha_ratio - 0.002).abs() < 1e-15);
        let top = rc_rebar_ratios(
            300.0,
            600.0,
            540.0,
            1800.0,
            RcAlphaSection::TTopTension {
                effective_width_mm: 1500.0,
                slab_tension_area_mm2: 600.0,
            },
        )
        .unwrap();
        assert!((top.pt_alpha_ratio - 0.013_333_333_333_333_3).abs() < 1e-15);
        assert_eq!(bottom.pt_shear_percent, rect.pt_shear_percent);
        assert_eq!(top.pt_shear_percent, rect.pt_shear_percent);
        assert!(
            (alpha_y_with_axial(rect.pt_alpha_ratio, 3.0, 0.9, 10.0, 0.) - 0.272_16).abs() < 1e-12
        );
        assert!(
            (alpha_y_with_axial(rect.pt_alpha_ratio * 100.0, 3.0, 0.9, 10.0, 0.) - 0.272_16).abs()
                > 1.0
        );
        let input = RcCapacityInput {
            b: 300.0,
            d: 600.0,
            d_eff: 540.0,
            at: 1800.0,
            ..sample_input()
        };
        assert!((rc_qsu_simple(&input) - 235_681.416_383_415_87).abs() < 1e-8);
        assert!((input.pw * 100.0 - 0.2).abs() < 1e-15);
        let percent_pw = RcCapacityInput { pw: 0.2, ..input };
        assert!((rc_qsu_simple(&percent_pw) - rc_qsu_simple(&input)).abs() > 100_000.0);
    }

    #[test]
    fn rebar_ratios_diagnose_invalid_geometry_and_t_section_inputs() {
        for bad in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY, 0.0, -1.0] {
            for i in 0..4 {
                let mut values = [300.0, 600.0, 540.0, 1800.0];
                values[i] = bad;
                assert!(rc_rebar_ratios(
                    values[0],
                    values[1],
                    values[2],
                    values[3],
                    RcAlphaSection::Rectangular
                )
                .is_err());
            }
            assert!(rc_rebar_ratios(
                300.0,
                600.0,
                540.0,
                1800.0,
                RcAlphaSection::TBottomTension {
                    effective_width_mm: bad
                }
            )
            .is_err());
        }
        assert!(rc_rebar_ratios(300.0, 600.0, 601.0, 1800.0, RcAlphaSection::Rectangular).is_err());
        assert!(rc_rebar_ratios(
            300.0,
            600.0,
            540.0,
            1800.0,
            RcAlphaSection::TBottomTension {
                effective_width_mm: 299.0
            }
        )
        .is_err());
        for bad in [f64::NAN, f64::INFINITY, -1.0] {
            assert!(rc_rebar_ratios(
                300.0,
                600.0,
                540.0,
                1800.0,
                RcAlphaSection::TTopTension {
                    effective_width_mm: 1500.0,
                    slab_tension_area_mm2: bad
                }
            )
            .is_err());
        }
    }

    #[test]
    fn checked_shear_rejects_invalid_geometry_without_zero_capacity() {
        let base = RcCapacityInput {
            b: 300.0,
            d: 600.0,
            d_eff: 540.0,
            at: 1800.0,
            ..sample_input()
        };
        assert!((rc_qsu_simple_checked(&base).unwrap() - 235_681.416_383_415_87).abs() < 1e-8);
        for bad in [f64::NAN, f64::INFINITY, 0.0, -1.0] {
            for input in [
                RcCapacityInput { b: bad, ..base },
                RcCapacityInput { d: bad, ..base },
                RcCapacityInput { d_eff: bad, ..base },
                RcCapacityInput { at: bad, ..base },
            ] {
                assert!(rc_qsu_simple_checked(&input).is_err());
            }
        }
        assert!(rc_qsu_simple_checked(&RcCapacityInput {
            d_eff: 601.0,
            ..base
        })
        .is_err());
    }

    /// 代表断面: b=400, D=600, at=1935(D25×3程度), d_eff=530, σy=345, Fc=24,
    /// pw=0.002, σwy=295, h0=3000。
    fn sample_input() -> RcCapacityInput {
        RcCapacityInput {
            b: 400.0,
            d: 600.0,
            at: 1935.0,
            d_eff: 530.0,
            sigma_y: 345.0,
            fc: 24.0,
            pw: 0.002,
            sigma_wy: 295.0,
            clear_span: 3000.0,
            sigma_0: 0.0,
        }
    }

    #[test]
    fn arakawa_gradient_uses_the_constant_branches_at_both_limits() {
        let input = sample_input();
        let demand = ArakawaDemand::new(&input, 159_000_000.0).unwrap();
        for (shear_n, expected_n) in [
            (0.0, 287_387.443_170_048),
            (100_000.0, 287_387.443_170_048),
            (300_000.0, 584_307.046_010_279_6),
        ] {
            let (strength_n, gradient) = demand.resistance(shear_n);
            assert!((strength_n - expected_n).abs() < 1e-7);
            assert_eq!(gradient, 1.0);
        }
    }

    #[test]
    fn 柱の軸力比は短スパンと基本式で別の係数を使う() {
        for (a, expected) in [(1.5, 0.139158), (2., 0.26406)] {
            let actual = rc_member_alpha_y_checked(0.01, a, 0.9, 10., 0.1).unwrap();
            assert!((actual - expected).abs() < 1e-10, "{actual}");
        }
    }

    #[test]
    fn arakawa_limit_matches_the_shear_demand_at_each_span_ratio_branch() {
        let input = sample_input();
        for (moment_nmm, limit_n, expected_gradient) in [
            (0.0, 584_307.046_010_279_6, 1.0),
            (
                387_768_178.555_515_7,
                365_819.036_373_128,
                0.368_935_914_996_502,
            ),
            (800_000_000.0, 287_387.443_170_048, 1.0),
        ] {
            let demand = ArakawaDemand::new(&input, moment_nmm).unwrap();
            let actual = demand.limit_n().unwrap();
            let (resistance_n, gradient) = demand.resistance(-limit_n);
            assert!((resistance_n - limit_n).abs() < 1e-7);
            assert!((gradient - expected_gradient).abs() < 1e-12);
            assert!((actual - limit_n).abs() < 1e-7, "{actual} at {moment_nmm}");
        }
        let compressed = RcCapacityInput {
            sigma_0: 5.0,
            ..input
        };
        let actual = ArakawaDemand::new(&compressed, 486_083_178.555_515_7)
            .unwrap()
            .limit_n()
            .unwrap();
        assert!((actual - 458_569.036_373_128).abs() < 1e-7);
    }

    #[test]
    fn test_rc_mu_simple_matches_handcalc() {
        let inp = sample_input();
        // 独立期待値は曲げ耐力略算式の 0.9×1935×345×530 N·mm。
        let mu_handcalc = 0.9 * 1935.0 * 345.0 * 530.0;
        let mu = rc_mu_simple(&inp);
        assert!(
            (mu - mu_handcalc).abs() < 1e-6,
            "Mu={} vs handcalc={}",
            mu,
            mu_handcalc
        );
    }

    #[test]
    fn test_rc_crack_moment_matches_handcalc() {
        let ze = 300.0 * 600.0_f64.powi(2) / 6.0;
        let mc = rc_crack_moment(24.0, ze);
        assert!((mc - 49_381_713.214_508_87).abs() < 1e-3, "Mc={mc}");
        assert_eq!(rc_crack_moment(0.0, ze), 0.0);
        assert_eq!(rc_crack_moment(24.0, 0.0), 0.0);
        assert_eq!(rc_crack_moment(24.0, -1.0), 0.0);
    }

    #[test]
    fn test_rc_column_mu_simple_branches() {
        let inp = sample_input();
        let (b, d, at, sy, fc) = (400.0_f64, 600.0, 1935.0, 345.0, 24.0);
        let ag = 2.0 * at;
        let n_bal = 0.4 * b * d * fc;
        let n_max = b * d * fc + ag * sy;

        let mu0 = rc_column_mu_simple(&inp, ag, 0.0);
        assert!((mu0 - 0.8 * at * sy * d).abs() < 1e-6);

        let n1 = 0.2 * b * d * fc;
        let mu1 = rc_column_mu_simple(&inp, ag, n1);
        let expect1 = 0.8 * at * sy * d + 0.5 * n1 * d * (1.0 - n1 / (b * d * fc));
        assert!((mu1 - expect1).abs() < 1e-6);
        assert!(mu1 > mu0);

        let mu_at_nmax = rc_column_mu_simple(&inp, ag, n_max);
        assert!(mu_at_nmax.abs() < 1e-6);
        let n2 = 0.7 * n_max + 0.3 * n_bal;
        let mu2 = rc_column_mu_simple(&inp, ag, n2);
        let m_bal = 0.8 * at * sy * d + 0.12 * b * d * d * fc;
        let expect2 = m_bal * (n_max - n2) / (n_max - n_bal);
        assert!((mu2 - expect2).abs() < 1e-6);

        let n3 = -0.5 * ag * sy;
        let mu3 = rc_column_mu_simple(&inp, ag, n3);
        assert!((mu3 - (0.8 * at * sy * d + 0.4 * n3 * d)).abs() < 1e-6);
        assert!(mu3 < mu0);
        let lo = rc_column_mu_simple(&inp, ag, n_bal - 1e-6);
        let hi = rc_column_mu_simple(&inp, ag, n_bal + 1e-6);
        assert!(
            (lo - hi).abs() / lo < 1e-6,
            "branch continuity: {lo} vs {hi}"
        );
    }

    #[test]
    fn test_rc_qmu_simple_matches_handcalc() {
        let inp = sample_input();
        let mu_handcalc = 0.9 * 1935.0 * 345.0 * 530.0;
        let qmu_handcalc = 2.0 * mu_handcalc / 3000.0;
        let qmu = rc_qmu_simple(&inp);
        assert!(
            (qmu - qmu_handcalc).abs() < 1e-6,
            "Qmu={} vs handcalc={}",
            qmu,
            qmu_handcalc
        );
    }

    #[test]
    fn rc_beam_alpha_uses_short_span_below_two_and_basic_from_two() {
        for (r, expected) in [
            (1.0, 0.061074),
            (1.5, 0.125469),
            (2.0, 0.23733),
            (5.0, 0.34182),
        ] {
            let alpha = rc_alpha_y_sugano_checked(0.01, r, 0.9, 10.0).unwrap();
            assert!((alpha - expected).abs() < 1e-12, "a/D={r}: {alpha}");
        }
        let epsilon = 1e-8;
        assert!((alpha_y_with_axial(0.01, 2.0 - epsilon, 0.9, 10.0, 0.) - 0.189864).abs() < 2e-9);
        assert!((alpha_y_with_axial(0.01, 2.0 + epsilon, 0.9, 10.0, 0.) - 0.23733).abs() < 1e-9);
        for (pt, expected) in [(0.001, 0.152604), (0.03, 0.53784)] {
            assert!(
                (rc_alpha_y_sugano_checked(pt, 3.0, 0.9, 10.0).unwrap() - expected).abs() < 1e-12
            );
        }
        assert!(rc_alpha_y_sugano_checked(0.01, 0.5, 0.9, 10.0).is_err());
        assert!(rc_alpha_y_sugano_checked(0.01, 8.0, 0.9, 10.0).is_err());
        for bad in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            assert!(rc_alpha_y_sugano_checked(bad, 3.0, 0.9, 10.0).is_err());
            assert!(rc_alpha_y_sugano_checked(0.01, bad, 0.9, 10.0).is_err());
            assert!(rc_alpha_y_sugano_checked(0.01, 3.0, bad, 10.0).is_err());
            assert!(rc_alpha_y_sugano_checked(0.01, 3.0, 0.9, bad).is_err());
        }
        assert!(rc_alpha_y_sugano_checked(0.01, 3.0, 1.01, 10.0).is_err());
    }

    #[test]
    fn test_rc_qsu_simple_matches_handcalc() {
        for (clear_span, expected_n) in [
            (3000.0, 296_958.144_105_803_75),
            (200.0, 584_307.046_010_279_7),
            (6000.0, 287_387.443_170_048),
        ] {
            let input = RcCapacityInput {
                clear_span,
                ..sample_input()
            };
            let qsu = rc_qsu_simple(&input);
            assert!(
                (qsu - expected_n).abs() < 1e-6,
                "h0={clear_span}: {qsu} vs {expected_n}"
            );
        }
    }

    #[test]
    fn test_rc_qsu_simple_clamps_pw_upper_bound() {
        let mut inp_over = sample_input();
        inp_over.pw = 0.05;
        let mut inp_clamped = sample_input();
        inp_clamped.pw = 0.012;

        let qsu_over = rc_qsu_simple(&inp_over);
        let qsu_clamped = rc_qsu_simple(&inp_clamped);
        assert!(
            (qsu_over - qsu_clamped).abs() < 1e-9,
            "qsu_over={} vs qsu_clamped={}",
            qsu_over,
            qsu_clamped
        );
        assert!(qsu_clamped > rc_qsu_simple(&sample_input()));
    }

    #[test]
    fn test_rc_mu_simple_invalid_inputs_are_zero() {
        let base = sample_input();

        let mut at_zero = sample_input();
        at_zero.at = 0.0;
        assert_eq!(rc_mu_simple(&at_zero), 0.0);

        let mut d_eff_zero = sample_input();
        d_eff_zero.d_eff = 0.0;
        assert_eq!(rc_mu_simple(&d_eff_zero), 0.0);

        let mut sigma_y_zero = sample_input();
        sigma_y_zero.sigma_y = 0.0;
        assert_eq!(rc_mu_simple(&sigma_y_zero), 0.0);

        assert!(rc_mu_simple(&base) > 0.0);
    }

    #[test]
    fn test_rc_qmu_simple_zero_clear_span_is_zero() {
        let mut inp = sample_input();
        inp.clear_span = 0.0;
        assert_eq!(rc_qmu_simple(&inp), 0.0);

        let mut inp_neg = sample_input();
        inp_neg.clear_span = -100.0;
        assert_eq!(rc_qmu_simple(&inp_neg), 0.0);
    }

    #[test]
    fn test_rc_qsu_simple_invalid_inputs_are_zero() {
        let mut b_zero = sample_input();
        b_zero.b = 0.0;
        assert_eq!(rc_qsu_simple(&b_zero), 0.0);

        let mut d_eff_zero = sample_input();
        d_eff_zero.d_eff = 0.0;
        assert_eq!(rc_qsu_simple(&d_eff_zero), 0.0);

        let mut at_zero = sample_input();
        at_zero.at = 0.0;
        assert_eq!(rc_qsu_simple(&at_zero), 0.0);

        let mut fc_zero = sample_input();
        fc_zero.fc = 0.0;
        assert_eq!(rc_qsu_simple(&fc_zero), 0.0);

        let mut span_zero = sample_input();
        span_zero.clear_span = 0.0;
        assert_eq!(rc_qsu_simple(&span_zero), 0.0);
    }

    #[test]
    fn test_rc_qsu_simple_axial_term_adds_01_sigma0_b_j() {
        let mut inp = sample_input();
        let qsu_base = rc_qsu_simple(&inp);
        inp.sigma_0 = 5.0;
        let qsu_with_axial = rc_qsu_simple(&inp);
        let j = 7.0 * 530.0 / 8.0;
        let expected_delta = 0.1 * 5.0 * 400.0 * j;
        assert!(
            (qsu_with_axial - qsu_base - expected_delta).abs() < 1e-6,
            "delta={} expected={}",
            qsu_with_axial - qsu_base,
            expected_delta
        );
    }

    #[test]
    fn test_rc_qsu_simple_sigma_0_clamped_to_upper_bound_04fc() {
        let mut inp_over = sample_input();
        inp_over.sigma_0 = 20.0;
        let mut inp_clamped = sample_input();
        inp_clamped.sigma_0 = 0.4 * 24.0;
        assert!((rc_qsu_simple(&inp_over) - rc_qsu_simple(&inp_clamped)).abs() < 1e-9);
        assert!(rc_qsu_simple(&inp_clamped) > rc_qsu_simple(&sample_input()));
    }

    #[test]
    fn test_rc_qsu_simple_sigma_0_negative_is_clamped_to_zero() {
        let mut inp_neg = sample_input();
        inp_neg.sigma_0 = -10.0;
        let qsu_neg = rc_qsu_simple(&inp_neg);
        let qsu_zero = rc_qsu_simple(&sample_input());
        assert!((qsu_neg - qsu_zero).abs() < 1e-9);
    }
}
