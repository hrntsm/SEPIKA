//! NewRC コンクリート構成則（NewRC 式）。
use crate::state_serde::impl_material_serde;
use crate::uniaxial::UniaxialMaterial;

/// N/mm² → kgf/cm² の換算係数。
const NMM2_TO_KGFCM2: f64 = 1.0 / 0.0980665;

/// NewRC 式の圧縮包絡線（有理式）。単位: fc [N/mm²]。圧縮を正の大きさで評価する。
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct NewRcEnvelope {
    /// コンクリート強度 Fc [N/mm²]。
    pub fc: f64,
    /// 初期接線 Ec [N/mm²]。
    pub ec: f64,
    /// 圧縮強度時ひずみ εc0（正）。
    pub eps_c0: f64,
    /// NewRC 係数 A（無次元）。
    a: f64,
    /// NewRC 係数 D（無次元）。
    d_coef: f64,
}

impl NewRcEnvelope {
    /// `fc` [N/mm²]、気乾単位体積重量 γ=2.4 [t/m³] で評価する。
    pub fn new(fc: f64) -> Self {
        Self::with_gamma(fc, 2.4)
    }

    /// `fc` [N/mm²]、`gamma` は気乾単位体積重量 [t/m³]。
    pub fn with_gamma(fc: f64, gamma: f64) -> Self {
        let sigma_b = fc.max(1e-6) * NMM2_TO_KGFCM2;
        let eps_c0 = 0.5243 * sigma_b.powf(0.25) * 1e-3;
        let ec_kgf = 4.0 * 1.0 * (sigma_b / 1000.0).powf(1.0 / 3.0) * 1e5 * (gamma / 2.4).powi(2);
        let sigma_cb = sigma_b;
        let a = ec_kgf * eps_c0 / sigma_cb;
        let d_coef = 1.50 - 1.71e-2 * fc;
        let ec = ec_kgf * 0.0980665;
        Self {
            fc,
            ec,
            eps_c0,
            a,
            d_coef,
        }
    }

    pub fn set_initial_tangent(&mut self, ec: f64) {
        self.ec = ec;
        self.a = ec * self.eps_c0 / self.fc;
    }

    /// 圧縮強度まで連続で単調な包絡線を評価できる材料定数か。
    pub fn has_valid_compression_branch(&self) -> bool {
        self.fc.is_finite()
            && self.fc > 0.0
            && self.ec.is_finite()
            && self.ec > 0.0
            && self.a.is_finite()
            && self.a > 0.0
            && self.a + (self.d_coef - 1.0) > 0.0
    }

    /// `x` は圧縮ひずみの大きさ。戻り値は (応力の大きさ, 計算用接線) [N/mm²]。
    /// 圧縮強度時ひずみを超える場合、または不正入力では (NaN, NaN) を返す。
    pub fn compression(&self, x: f64) -> (f64, f64) {
        if !self.has_valid_compression_branch() || !x.is_finite() || x > self.eps_c0 {
            return (f64::NAN, f64::NAN);
        }
        if x <= 0.0 {
            return (0.0, self.ec);
        }
        if x == self.eps_c0 {
            return (self.fc, 0.0);
        }
        let ratio = x / self.eps_c0;
        let remaining = 1.0 - ratio;
        let strength_term = (self.d_coef - 1.0) * ratio;
        let numerator = ratio * (self.a + strength_term);
        let denominator = numerator + remaining * remaining;
        let stress = self.fc * (numerator / denominator);
        let slope = ((self.a + strength_term) + ratio * (self.a + (self.d_coef - 1.0)))
            * (remaining / denominator)
            / denominator;
        (stress, self.fc / self.eps_c0 * slope)
    }
}

/// コンクリート履歴の除荷則（静的=逆行型／動的=原点指向型）。
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub enum ConcreteHysteresis {
    /// 原点指向型。既定。
    #[default]
    OriginOriented,
    /// 逆行型。
    Retrace,
}

#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
struct NewRcState {
    stress: f64,
    tangent: f64,
    max_comp_strain: f64,
    max_tens_strain: f64,
    is_cracked: bool,
}

/// NewRC コンクリート構成則。
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct ConcreteNewRc {
    /// コンクリート強度 Fc [N/mm²]。
    pub fc: f64,
    /// 引張強度 ft [N/mm²]。
    pub ft: f64,
    /// 初期接線 Ec [N/mm²]。
    pub ec: f64,
    /// 圧縮強度時ひずみ εc0（正）。
    eps_c0: f64,
    /// 圧縮包絡線。
    envelope: NewRcEnvelope,
    /// 除荷則。
    #[serde(default)]
    hysteresis: ConcreteHysteresis,
    committed: NewRcState,
    trial: NewRcState,
}

impl ConcreteNewRc {
    /// `fc`,`ft` [N/mm²]。
    pub fn new(fc: f64, ft: f64) -> Self {
        Self::with_gamma(fc, ft, 2.4)
    }

    pub fn with_gamma(fc: f64, ft: f64, gamma: f64) -> Self {
        let envelope = NewRcEnvelope::with_gamma(fc, gamma);
        let ec = envelope.ec;
        let eps_c0 = envelope.eps_c0;
        let init = NewRcState {
            stress: 0.0,
            tangent: ec,
            max_comp_strain: 0.0,
            max_tens_strain: 0.0,
            is_cracked: false,
        };
        Self {
            fc,
            ft,
            ec,
            eps_c0,
            envelope,
            hysteresis: ConcreteHysteresis::default(),
            committed: init.clone(),
            trial: init,
        }
    }

    pub fn set_initial_tangent(&mut self, ec: f64) {
        self.ec = ec;
        self.envelope.set_initial_tangent(ec);
        self.committed.tangent = ec;
        self.trial.tangent = ec;
    }

    /// 圧縮包絡線。
    fn envelope_compression(&self, strain: f64) -> (f64, f64) {
        let (smag, tmag) = self.envelope.compression(-strain);
        (-smag, tmag)
    }

    fn eps_cr(&self) -> f64 {
        if self.ec > 0.0 {
            self.ft / self.ec
        } else {
            0.0
        }
    }

    fn eval_state(&self, strain: f64) -> NewRcState {
        let c = &self.committed;
        if !strain.is_finite() {
            return NewRcState {
                stress: f64::NAN,
                tangent: f64::NAN,
                ..c.clone()
            };
        }
        let (stress, tangent, max_comp, max_tens, cracked) = if strain <= 0.0 {
            let mut max_comp = c.max_comp_strain;
            let (s, t) = if self.hysteresis == ConcreteHysteresis::Retrace {
                if strain < max_comp {
                    max_comp = strain;
                }
                self.envelope_compression(strain)
            } else if strain < c.max_comp_strain {
                max_comp = strain;
                self.envelope_compression(strain)
            } else if c.max_comp_strain < 0.0 {
                let (sig_m, _) = self.envelope_compression(c.max_comp_strain);
                let ku = sig_m / c.max_comp_strain;
                (ku * strain, ku)
            } else {
                (self.ec * strain, self.ec)
            };
            (s, t, max_comp, c.max_tens_strain, c.is_cracked)
        } else {
            let eps_cr = self.eps_cr();
            let mut cracked = c.is_cracked;
            let mut max_tens = c.max_tens_strain;
            let (s, t) = if !cracked && strain <= eps_cr {
                (self.ec * strain, self.ec)
            } else {
                cracked = true;
                max_tens = max_tens.max(strain);
                (0.0, 0.0)
            };
            (s, t, c.max_comp_strain, max_tens, cracked)
        };
        NewRcState {
            stress,
            tangent,
            max_comp_strain: max_comp,
            max_tens_strain: max_tens,
            is_cracked: cracked,
        }
    }
}

impl UniaxialMaterial for ConcreteNewRc {
    fn trial(&mut self, strain: f64) -> (f64, f64) {
        let state = self.eval_state(strain);
        let response = (state.stress, state.tangent);
        if response.0.is_finite() && response.1.is_finite() {
            self.trial = state;
        }
        response
    }

    fn probe(&self, strain: f64) -> (f64, f64) {
        let s = self.eval_state(strain);
        (s.stress, s.tangent)
    }

    fn commit(&mut self) {
        self.committed = self.trial.clone();
    }

    fn revert(&mut self) {
        self.trial = self.committed.clone();
    }

    impl_material_serde!();

    fn reference_stress(&self) -> f64 {
        self.fc
    }

    fn reference_strain(&self) -> f64 {
        self.eps_c0
    }

    fn compression_strain_limit(&self) -> Option<f64> {
        Some(self.eps_c0)
    }

    fn set_concrete_hysteresis(&mut self, dynamic: bool) {
        self.hysteresis = if dynamic {
            ConcreteHysteresis::OriginOriented
        } else {
            ConcreteHysteresis::Retrace
        };
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_relative_eq;

    /// **ひずみちょうど 0** の接線が Ec であること（逆行型・原点指向型とも）。
    ///
    /// ひずみ 0 の接線はファイバー断面の初期弾性剛性としてそのまま使われる
    /// （ファイバー梁は生成時に `trial(0.0)` を呼んで初期接線をキャッシュする）。
    /// ここが 0 になると RC 断面の弾性曲げ剛性が主筋分だけに縮み、塑性化域考慮
    /// ファイバー梁の「弾性状態ではヒンジ回転 γ=0」という整合が破れて接線剛性が
    /// 負になる（増分解析が長期載荷の時点で解けなくなる）。ε≒0（-1e-9）ではなく
    /// **厳密な 0** で確かめる（有理式は x=0 で σ=0 となり、終局域の
    /// 「σ≤0 なら接線 0」クランプに掛かり得るため）。
    #[test]
    fn test_newrc_tangent_at_exactly_zero_strain_is_ec() {
        for dynamic in [false, true] {
            let mut c = ConcreteNewRc::new(21.0, 2.0);
            c.set_concrete_hysteresis(dynamic);
            let (s, t) = c.trial(0.0);
            assert_relative_eq!(s, 0.0, epsilon = 1e-12);
            assert_relative_eq!(t, c.ec, max_relative = 1e-12);
            let (ps, pt) = c.probe(0.0);
            assert_relative_eq!(ps, 0.0, epsilon = 1e-12);
            assert_relative_eq!(pt, c.ec, max_relative = 1e-12);
        }
    }

    /// 圧縮包絡線の原点は σ=0・接線 Ec（終局域クランプの巻き添えにしない）。
    #[test]
    fn test_newrc_envelope_compression_at_origin() {
        let e = NewRcEnvelope::new(21.0);
        let (s, t) = e.compression(0.0);
        assert_relative_eq!(s, 0.0, epsilon = 1e-12);
        assert_relative_eq!(t, e.ec, max_relative = 1e-12);
    }

    #[test]
    fn test_newrc_tension_cracks() {
        let mut c = ConcreteNewRc::new(30.0, 2.0);
        let eps_cr = c.eps_cr();
        let (s_el, _) = c.trial(eps_cr * 0.5);
        assert!(s_el > 0.0);
        c.commit();
        let (s_cr, _) = c.trial(eps_cr * 2.0);
        assert_relative_eq!(s_cr, 0.0, epsilon = 1e-9);
    }

    #[test]
    fn test_probe_matches_trial_without_mutating_state() {
        let mut c = ConcreteNewRc::new(30.0, 2.0);
        c.trial(-c.eps_c0 * 0.9);
        c.commit();

        let probe_strain = -0.0008;
        let before = c.probe(probe_strain);
        assert_eq!(before, c.probe(probe_strain));

        let mut clone_for_trial = c.clone();
        let via_trial = clone_for_trial.trial(probe_strain);
        assert_eq!(before, via_trial, "probe は trial と完全一致すること");

        let after_probe = c.trial(probe_strain);
        assert_eq!(after_probe, via_trial);
    }

    #[test]
    fn test_newrc_reference_values() {
        let c = ConcreteNewRc::new(30.0, 2.0);
        assert_eq!(c.reference_stress(), 30.0);
        assert_relative_eq!(c.reference_strain(), c.eps_c0);
    }

    #[test]
    fn test_newrc_envelope_peak_at_ec0() {
        let env = NewRcEnvelope::new(30.0);
        let (stress, tangent) = env.compression(env.eps_c0);
        assert_relative_eq!(stress, 30.0, max_relative = 1e-6);
        assert_relative_eq!(tangent, 0.0, epsilon = 1e-6);
    }

    #[test]
    fn test_newrc_envelope_initial_tangent_is_ec() {
        let env = NewRcEnvelope::new(30.0);
        let (_, tangent) = env.compression(1e-9);
        assert_relative_eq!(tangent, env.ec, max_relative = 1e-3);
        assert!(env.ec > 2.0e4 && env.ec < 3.5e4, "Ec={}", env.ec);
    }

    #[test]
    fn test_newrc_explicit_initial_tangent_changes_envelope_coefficients() {
        let mut env = NewRcEnvelope::new(30.0);
        env.set_initial_tangent(18_000.0);
        let (_, tangent) = env.compression(1e-9);
        assert_relative_eq!(tangent, 18_000.0, max_relative = 1e-3);
    }

    #[test]
    fn test_newrc_explicit_initial_tangent_applies_to_compression_envelope() {
        for dynamic in [false, true] {
            let mut concrete = ConcreteNewRc::new(30.0, 2.0);
            concrete.set_concrete_hysteresis(dynamic);
            concrete.set_initial_tangent(18_000.0);
            let (_, tangent) = concrete.trial(-1e-9);
            assert_relative_eq!(tangent, 18_000.0, max_relative = 1e-3);
        }
    }

    #[test]
    fn newrc_compression_uses_negative_strength_term_and_rejects_strain_after_peak() {
        let mut concrete = ConcreteNewRc::new(60.0, 2.0);
        concrete.set_initial_tangent(33_500.0);
        assert_relative_eq!(concrete.envelope.d_coef, 0.474, epsilon = 1e-15);
        let peak = concrete.compression_strain_limit().unwrap();
        assert_relative_eq!(peak, 0.002607579159715781, epsilon = 1e-15);
        let (stress, tangent) = concrete.trial(-peak / 2.0);
        assert_relative_eq!(stress, -42.2789125237142, epsilon = 1e-10);
        let h = 1e-8;
        let slope =
            (concrete.probe(-peak / 2.0 + h).0 - concrete.probe(-peak / 2.0 - h).0) / (2.0 * h);
        assert_relative_eq!(tangent, slope, max_relative = 1e-8);
        assert_eq!(concrete.trial(-peak), (-60.0, 0.0));
        let before = concrete.serialize_state();
        let (stress, tangent) = concrete.trial(-peak * 1.001);
        assert!(stress.is_nan() && tangent.is_nan());
        assert_eq!(concrete.serialize_state(), before);
    }
}
