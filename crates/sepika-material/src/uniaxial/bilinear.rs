//! バイリニア鋼材（弾性＋線形硬化＝kinematic hardening）。

use crate::state_serde::impl_material_serde;
use crate::uniaxial::UniaxialMaterial;

const ELASTIC_DUMMY_FY: f64 = 1e18;

/// バイリニア鋼材（弾性＋線形硬化）。
/// 降伏点 fy [N/mm²]、ヤング率 e [N/mm²]、降伏後接線 = hardening·e。
/// 降伏関数が非有限なら trial/probe は応力・接線に NaN を返す。
/// 降伏面上の同一点再評価は、確定時または次の載荷方向の接線を保証しない。
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct Bilinear {
    pub e: f64,
    pub fy: f64,
    /// 硬化率（0以上1未満）。範囲外では trial/probe が panic する。
    pub hardening: f64,
    committed: BilinearState,
    trial: BilinearState,
}

#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
struct BilinearState {
    stress: f64,
    tangent: f64,
    plastic_strain: f64,
}

impl Bilinear {
    /// 確定状態からの試行予測応力の載荷方向。耐力変化に対する塑性接線の算定に用いる。
    pub fn trial_loading_sign(&self, strain: f64) -> f64 {
        let ep = self.committed.plastic_strain;
        (self.e * (strain - ep) - self.back_stress(self.hp(), ep)).signum()
    }

    /// 硬化率は0以上1未満。範囲外（非有限値を含む）では panic する。
    pub fn new(e: f64, fy: f64, hardening: f64) -> Self {
        assert!(
            (0.0..1.0).contains(&hardening),
            "硬化率は0以上1未満であること"
        );
        let init = BilinearState {
            stress: 0.0,
            tangent: e,
            plastic_strain: 0.0,
        };
        Self {
            e,
            fy,
            hardening,
            committed: init.clone(),
            trial: init,
        }
    }

    /// 1D 線形 kinematic hardening の塑性係数 Hp。
    fn hp(&self) -> f64 {
        assert!(
            (0.0..1.0).contains(&self.hardening),
            "硬化率は0以上1未満であること"
        );
        self.hardening * self.e / (1.0 - self.hardening)
    }

    fn back_stress(&self, hp: f64, ep: f64) -> f64 {
        if hp.is_finite() {
            hp * ep
        } else {
            self.hardening * self.e * ep / (1.0 - self.hardening)
        }
    }

    /// 塑性ひずみ ep と strain から状態を評価する。
    fn eval_state(&self, ep: f64, strain: f64) -> BilinearState {
        let hp = self.hp();
        let sigma_tr = self.e * (strain - ep);
        let alpha = self.back_stress(hp, ep);
        let f_tr = (sigma_tr - alpha).abs() - self.fy;
        if !f_tr.is_finite() {
            return BilinearState {
                stress: f64::NAN,
                tangent: f64::NAN,
                plastic_strain: f64::NAN,
            };
        }
        if f_tr <= 0.0 {
            BilinearState {
                stress: sigma_tr,
                tangent: self.e,
                plastic_strain: ep,
            }
        } else {
            let sgn = (sigma_tr - alpha).signum();
            let modulus = self.e + hp;
            let dep = if modulus.is_finite() {
                f_tr / modulus
            } else {
                f_tr / self.e * (1.0 - self.hardening)
            };
            let ep_new = ep + sgn * dep;
            let stress = self.e * (strain - ep_new);
            let tangent = self.e * self.hardening;
            BilinearState {
                stress,
                tangent,
                plastic_strain: ep_new,
            }
        }
    }
}

impl UniaxialMaterial for Bilinear {
    fn set_yield(&mut self, fy: f64) {
        self.fy = if fy.is_finite() { fy.max(1e-9) } else { fy };
    }

    fn plastic_strain(&self) -> Option<f64> {
        Some(self.trial.plastic_strain)
    }

    fn reference_stress(&self) -> f64 {
        if self.fy >= ELASTIC_DUMMY_FY {
            0.0
        } else {
            self.fy
        }
    }

    fn reference_strain(&self) -> f64 {
        if self.fy >= ELASTIC_DUMMY_FY || self.e <= 0.0 {
            0.0
        } else {
            self.fy / self.e
        }
    }

    fn trial(&mut self, strain: f64) -> (f64, f64) {
        let ep = self.committed.plastic_strain;
        self.trial = self.eval_state(ep, strain);
        (self.trial.stress, self.trial.tangent)
    }

    fn probe(&self, strain: f64) -> (f64, f64) {
        let ep = self.committed.plastic_strain;
        let s = self.eval_state(ep, strain);
        (s.stress, s.tangent)
    }

    fn commit(&mut self) {
        self.committed = self.trial.clone();
    }

    fn revert(&mut self) {
        self.trial = self.committed.clone();
    }

    impl_material_serde!();
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_relative_eq;

    #[test]
    fn 完全塑性ばねの塑性回転は除荷と試行破棄で維持される() {
        let mut spring = Bilinear::new(1024., 16., 0.);
        spring.set_yield(8.);
        spring.trial(1. / 128.);
        assert_eq!(spring.plastic_strain(), Some(0.));
        spring.trial(1. / 64.);
        assert_eq!(spring.plastic_strain(), Some(1. / 128.));
        spring.commit();
        spring.trial(1. / 128.);
        assert_eq!(spring.plastic_strain(), Some(1. / 128.));
        spring.trial(-1. / 64.);
        assert_eq!(spring.plastic_strain(), Some(-1. / 128.));
        spring.revert();
        assert_eq!(spring.plastic_strain(), Some(1. / 128.));
    }

    #[test]
    fn test_bilinear_elastic_yield_and_unloading_response() {
        let mut s = Bilinear::new(205000.0, 235.0, 0.01);
        let (stress, t) = s.trial(0.001);
        assert_relative_eq!(stress, 205.0, epsilon = 1.0);
        assert_relative_eq!(t, 205000.0, epsilon = 1.0);

        let eps_y = 235.0 / 205000.0;
        let (stress, t) = s.trial(eps_y * 5.0);
        // 5εyでは235 + 0.01×235×4 = 244.4、4εyへ除荷すると244.4 − 235 = 9.4。
        assert_relative_eq!(stress, 244.4, epsilon = 1.0);
        assert_relative_eq!(t, 2050.0, epsilon = 1.0);
        s.commit();

        let (stress, t) = s.trial(eps_y * 4.0);
        assert_relative_eq!(t, 205000.0, epsilon = 1.0);
        assert_relative_eq!(stress, 9.4, epsilon = 1.0);
    }

    #[test]
    fn test_bilinear_kinematic_bauschinger() {
        let mut s = Bilinear::new(205000.0, 235.0, 0.01);
        let eps_y = 235.0 / 205000.0;
        s.trial(eps_y * 5.0);
        s.commit();
        s.trial(-eps_y * 0.5);
        s.commit();
        let (stress, _) = s.trial(-eps_y * 5.0);
        assert!(stress.abs() > 235.0 * 0.9, "kinematic shift expected");
    }

    #[test]
    fn test_probe_matches_trial_without_mutating_state() {
        let mut m = Bilinear::new(205000.0, 235.0, 0.01);
        let eps_y = 235.0 / 205000.0;
        m.trial(eps_y * 3.0);
        m.commit();

        let probe_strain = eps_y * 10.0;
        let before = m.probe(probe_strain);
        assert_eq!(before, m.probe(probe_strain));

        let mut clone_for_trial = m.clone();
        let via_trial = clone_for_trial.trial(probe_strain);
        assert_eq!(before, via_trial, "probe は trial と完全一致すること");

        let after_probe = m.trial(probe_strain);
        assert_eq!(after_probe, via_trial);
    }
}
