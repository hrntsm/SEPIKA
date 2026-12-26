//! 集中ばね用の履歴状態機械 [`HysteresisMaterial`]。

use crate::state_serde::impl_material_serde;
use crate::uniaxial::UniaxialMaterial;

use super::rule::HysteresisRule;

mod takeda;
#[cfg(test)]
mod takeda_energy;

/// 履歴則の内部状態。
#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
struct HystState {
    theta: f64,
    m: f64,
    kt: f64,
    /// 直前の移動方向 (+1/-1/0)
    dir: f64,
    /// 最大経験変形とその時の力（正側・負側）
    max_pos: (f64, f64),
    max_neg: (f64, f64),
    /// 現在の分岐
    branch: Branch,
    /// 反転点
    reversal: (f64, f64),
}

#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
enum Branch {
    #[default]
    Skeleton,
    Takeda(Box<takeda::History>),
    /// 拡張 Masing 則の未完了の反転点。外側から順に変形と力を保持する。
    Masing {
        reversals: Vec<(f64, f64)>,
    },
    /// 最大点指向型のピーク指向枝。
    PeakOriented {
        origin: (f64, f64),
        target: (f64, f64),
    },
}

/// 履歴則パラメータ + 状態を持つ `UniaxialMaterial`。
/// `theta` は M-θ では回転角`[rad]`、Q-δ では変位`[mm]`。
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct HysteresisMaterial {
    pub rule: HysteresisRule,
    negative_rule: Option<HysteresisRule>,
    committed: HystState,
    trial: HystState,
}

impl HysteresisMaterial {
    pub fn new(rule: HysteresisRule) -> Self {
        let (m, kt) = rule.skeleton(0.0);
        let initial = HystState {
            m,
            kt,
            ..Default::default()
        };
        Self {
            rule,
            negative_rule: None,
            committed: initial.clone(),
            trial: initial,
        }
    }

    /// 負側の包絡線を指定する。履歴則の種類と初期剛性は正側と一致させること。
    pub fn with_negative_rule(mut self, rule: HysteresisRule) -> Self {
        assert_eq!(
            std::mem::discriminant(&self.rule),
            std::mem::discriminant(&rule)
        );
        let kp = self.rule.skeleton(0.0).1;
        let kn = rule.skeleton(0.0).1;
        assert!((kp - kn).abs() <= 1e-10 * kp.abs());
        self.negative_rule = Some(rule);
        self
    }

    /// 確定した履歴を保ったまま、正負共通の試行用包絡線へ更新する。
    /// 履歴則の種類を変更する用途には使わない。
    pub fn replace_symmetric_rule(&mut self, rule: HysteresisRule) {
        self.rule = rule;
        self.negative_rule = None;
    }

    fn rule_for(&self, direction: f64) -> &HysteresisRule {
        if direction < 0.0 {
            self.negative_rule.as_ref().unwrap_or(&self.rule)
        } else {
            &self.rule
        }
    }

    fn opposite_target(&self, state: &HystState, dir: f64) -> (f64, f64) {
        let peak = if dir > 0.0 {
            state.max_pos
        } else {
            state.max_neg
        };
        let rule = self.rule_for(dir);
        let (fy, dy) = rule.yield_point();
        let (_, dx) = rule.crack_point().expect("最大点指向型の第1折点");
        let target = peak.0.abs().max(dx);
        if target < dy && self.has_yielded(state) {
            // 第2勾配上の候補と降伏点は同一直線上にある。降伏点で比較すると、
            // 補正後に候補変位を通り過ぎて再反転しても、候補までの距離で割らずに済む。
            let k2 = rule.skeleton(dy).1;
            if fy - dir * state.m < k2 * (dy - dir * state.theta) {
                return (dir * dy, dir * fy);
            }
        }
        (dir * target, rule.skeleton(dir * target).0)
    }

    /// 降伏したか。
    fn has_yielded(&self, state: &HystState) -> bool {
        let ty = self.rule.yield_deformation();
        state.max_pos.0.abs() >= ty
            || state.max_neg.0.abs() >= self.rule_for(-1.0).yield_deformation()
    }

    /// 最大点指向型の試行点の力と、除荷で初めて力がゼロになる変形（入力と同単位）。
    /// 他の履歴則、または除荷直線上でゼロに達しないときは None。履歴は進めない。
    pub fn trial_peak_unloading(&self) -> Option<(f64, f64)> {
        if !self.rule.is_max_point_oriented() {
            return None;
        }
        let s = &self.trial;
        if s.m == 0.0 {
            return Some((0.0, s.theta));
        }
        if s.max_pos.0 == 0.0 && s.max_neg.0 == 0.0 {
            return Some((s.m, 0.0));
        }
        let dir = -s.m.signum();
        // 既に除荷中なら枝を引き直さず、現在の目標点までの直線を使う。
        let (u, f) = match &s.branch {
            Branch::PeakOriented { target, .. } if dir == s.dir => *target,
            _ => self.opposite_target(s, dir),
        };
        if dir * (u - s.theta) <= 0.0 || dir * f < 0.0 {
            return None;
        }
        let zero = s.theta + (u - s.theta) * (s.m / (s.m - f));
        zero.is_finite().then_some((s.m, zero))
    }

    fn origin_response(&self, theta: f64, dir: f64) -> (f64, f64) {
        let side = if theta == 0. { dir } else { theta };
        let peak = if side > 0. {
            self.committed.max_pos
        } else {
            self.committed.max_neg
        };
        let rule = self.rule_for(side);
        if theta.abs() < peak.0.abs() {
            let k = rule.skeleton(peak.0).0 / peak.0;
            (theta * k, k)
        } else {
            rule.skeleton(theta)
        }
    }

    /// 与えた θ での trial 状態を計算する。
    fn evaluate(&self, theta: f64) -> HystState {
        let c = &self.committed;
        let delta = theta - c.theta;
        if delta == 0.0 {
            return c.clone();
        }
        let dir_new = delta.signum();
        let mut s = c.clone();

        if self.rule.is_retrograde() {
            let (m, kt) = self.rule_for(theta).skeleton(theta);
            s.theta = theta;
            s.m = m;
            s.kt = kt;
            s.dir = dir_new;
            s.branch = Branch::Skeleton;
            if theta > s.max_pos.0 {
                s.max_pos = (theta, m);
            }
            if theta < s.max_neg.0 {
                s.max_neg = (theta, m);
            }
            return s;
        }

        let reversed = c.dir != 0.0 && dir_new != c.dir;
        if reversed {
            s.reversal = (c.theta, c.m);
            if self.rule.is_standard() {
                if let Branch::Masing { reversals } = &mut s.branch {
                    reversals.push(s.reversal);
                } else {
                    s.branch = Branch::Masing {
                        reversals: vec![s.reversal],
                    };
                }
            } else if self.rule.is_max_point_oriented() {
                s.branch = if c.max_pos.0 > 0.0 || c.max_neg.0 < 0.0 {
                    Branch::PeakOriented {
                        origin: (c.theta, c.m),
                        target: self.opposite_target(c, dir_new),
                    }
                } else {
                    Branch::Skeleton
                };
            } else if self.rule.is_takeda()
                && matches!(s.branch, Branch::Skeleton)
                && (c.max_pos.0 > 0. || c.max_neg.0 < 0.)
            {
                s.branch = Branch::Takeda(Box::default());
            }
        }
        s.dir = dir_new;

        let (m, kt, branch_out) = self.eval_on_branch(theta, &mut s);
        s.theta = theta;
        s.m = m;
        s.kt = kt;
        s.branch = branch_out;

        if matches!(s.branch, Branch::Skeleton)
            || matches!(&s.branch, Branch::Takeda(h) if h.on_skeleton())
        {
            let threshold = match self.rule_for(theta) {
                HysteresisRule::MaxPointOriented { crack, .. }
                | HysteresisRule::Takeda { crack, .. } => crack.1,
                rule => rule.yield_deformation(),
            };
            if theta > c.max_pos.0 && theta > threshold {
                s.max_pos = (theta, m);
            }
            if theta < c.max_neg.0 && theta < -threshold {
                s.max_neg = (theta, m);
            }
        }

        s
    }

    /// 現在の branch 上で θ を評価する。
    fn eval_on_branch(&self, theta: f64, s: &mut HystState) -> (f64, f64, Branch) {
        match std::mem::take(&mut s.branch) {
            Branch::Skeleton => {
                let (m, k) = if matches!(self.rule, HysteresisRule::OriginOriented { .. }) {
                    self.origin_response(theta, s.dir)
                } else {
                    self.rule_for(theta).skeleton(theta)
                };
                (m, k, Branch::Skeleton)
            }
            Branch::Takeda(mut history) => {
                let (m, k) = history.advance(self, theta, s.dir);
                (m, k, Branch::Takeda(history))
            }
            Branch::Masing { reversals } => self.masing_response(theta, s.dir, reversals),
            Branch::PeakOriented {
                mut origin,
                mut target,
            } => {
                let reached = if target.0 >= origin.0 {
                    theta >= target.0
                } else {
                    theta <= target.0
                };
                if reached {
                    let (m, k) = self.rule_for(theta).skeleton(theta);
                    (m, k, Branch::Skeleton)
                } else {
                    let force = self.rule_for(target.0).skeleton(target.0).0;
                    if force != target.1 {
                        // 反転点から引き直すと、骨格更新の直前に確定した力から跳ぶ。
                        origin = (self.committed.theta, self.committed.m);
                        target.1 = force;
                    }
                    let (m, k) = reload_line(origin, target, theta);
                    (m, k, Branch::PeakOriented { origin, target })
                }
            }
        }
    }

    fn masing_response(
        &self,
        theta: f64,
        dir: f64,
        mut reversals: Vec<(f64, f64)>,
    ) -> (f64, f64, Branch) {
        let rule = self.rule_for(dir);
        // 一増分で複数のループを閉じる場合も、残った外側の枝で接線を求める。
        while let [.., (target, _), _] = reversals.as_slice() {
            if dir * (theta - target) < 0.0 {
                break;
            }
            reversals.truncate(reversals.len() - 2);
        }
        if let [(tr, _)] = reversals.as_slice() {
            let ratio = rule.yield_deformation() / self.rule_for(*tr).yield_deformation();
            if dir * theta >= tr.abs() * ratio {
                reversals.clear();
            }
        }
        let Some(&(tr, qr)) = reversals.last() else {
            let (m, k) = self.rule_for(theta).skeleton(theta);
            return (m, k, Branch::Skeleton);
        };
        let scale = (self.rule.yield_strength() + self.rule_for(-1.0).yield_strength())
            / rule.yield_strength();
        let (g, tangent) = rule.skeleton((theta - tr).abs() / scale);
        (
            qr + dir * scale * g,
            tangent.max(1e-9),
            Branch::Masing { reversals },
        )
    }
}

/// 再載荷直線。
fn reload_line(origin: (f64, f64), target: (f64, f64), theta: f64) -> (f64, f64) {
    let dt = target.0 - origin.0;
    if dt.abs() < 1e-15 {
        return (origin.1, 0.0);
    }
    let k = (target.1 - origin.1) / dt;
    (origin.1 + k * (theta - origin.0), k)
}

impl UniaxialMaterial for HysteresisMaterial {
    fn trial(&mut self, theta: f64) -> (f64, f64) {
        let s = self.evaluate(theta);
        self.trial = s;
        (self.trial.m, self.trial.kt)
    }
    fn probe(&self, theta: f64) -> (f64, f64) {
        let s = self.evaluate(theta);
        (s.m, s.kt)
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
    use crate::hysteresis::rule::{max_point, retrograde, standard, takeda};
    use approx::assert_relative_eq;

    #[test]
    fn 最大点指向の反転時と除荷途中で同じゼロ点を保つ() {
        let mut m = HysteresisMaterial::new(HysteresisRule::MaxPointOriented {
            crack: (10., 1.),
            yield_point: (20., 3.),
            ultimate: (30., 7.),
        });
        assert_eq!(m.trial_peak_unloading(), Some((0., 0.)));
        m.trial(1.);
        assert_eq!(m.trial_peak_unloading(), Some((10., 0.)));
        m.commit();
        m.trial(3.);
        // (3,20) と (−1,−10) を結ぶ直線のゼロ点は 1/3。
        assert_relative_eq!(
            m.trial_peak_unloading().unwrap().1,
            1. / 3.,
            epsilon = 1e-12
        );
        m.commit();
        assert_relative_eq!(m.trial(1.).0, 5.);
        assert_relative_eq!(
            m.trial_peak_unloading().unwrap().1,
            1. / 3.,
            epsilon = 1e-12
        );
        m.commit();
        assert_relative_eq!(m.probe(1. / 3.).0, 0., epsilon = 1e-12);
        assert!(HysteresisMaterial::new(standard())
            .trial_peak_unloading()
            .is_none());
    }

    fn zero_increment_rule() -> HysteresisRule {
        HysteresisRule::Takeda {
            crack: (10.0, 0.01),
            yield_point: (20.0, 0.02),
            ultimate: (30.0, 0.04),
            alpha: 0.0,
        }
    }

    #[test]
    fn 降伏前にゼロ力付近で反転しても降伏点への再載荷枝に移らない() {
        for sign in [-1., 1.] {
            let mut spring = HysteresisMaterial::new(HysteresisRule::Takeda {
                crack: (10., 0.01),
                yield_point: (15., 0.02),
                ultimate: (15., 0.04),
                alpha: 0.4,
            });
            for theta in [0.005, 0., 0.005, 1e-18, 0.005] {
                let (moment, tangent) = spring.trial(sign * theta);
                assert_relative_eq!(moment, sign * theta * 1000.);
                assert_eq!(tangent, 1000.);
                spring.commit();
            }
        }
    }

    #[test]
    fn zero_increment_preserves_initial_tangent_and_finite_tiny_motion() {
        for zero in [0.0, -0.0] {
            let mut m = HysteresisMaterial::new(zero_increment_rule());
            assert_eq!(m.probe(zero), (0.0, 1000.0));
            assert_eq!(m.trial(zero), (0.0, 1000.0));
            m.commit();
            m.trial(0.03);
            m.revert();
            assert_eq!(m.trial, m.committed);
            assert_eq!(m.probe(zero), (0.0, 1000.0));
        }
        for theta in [1e-20, -1e-20] {
            let mut m = HysteresisMaterial::new(zero_increment_rule());
            assert_eq!(m.trial(theta), (1000.0 * theta, 1000.0));
            assert_eq!(m.trial.theta, theta);
            assert_eq!(m.trial.dir, theta.signum());
        }
    }

    #[test]
    fn zero_increment_signed_elastic_and_post_yield_response_is_independent() {
        for (theta, force, tangent) in [
            (-0.005, -5.0, 1000.0),
            (0.005, 5.0, 1000.0),
            (-0.03, -25.0, 500.0),
            (0.03, 25.0, 500.0),
        ] {
            let mut material = HysteresisMaterial::new(zero_increment_rule());
            assert_eq!(material.trial(theta), (force, tangent));
            material.commit();
            let before = material.serialize_state();
            assert_eq!(material.probe(theta), (force, tangent));
            assert_eq!(material.trial(theta), (force, tangent));
            material.commit();
            assert_eq!(before, material.serialize_state());
        }
    }

    #[test]
    fn zero_increment_negative_peak_has_independent_response_and_entire_history() {
        let mut direct = HysteresisMaterial::new(zero_increment_rule());
        assert_relative_eq!(direct.trial(-0.03).0, -25.0, epsilon = 1e-12);
        assert_eq!(direct.trial.kt, 500.0);
        direct.commit();
        assert_eq!(direct.committed.dir, -1.0);
        assert_eq!(direct.committed.branch, Branch::Skeleton);
        assert_eq!(direct.committed.max_neg, (-0.03, -25.0));
        assert_eq!(
            direct.committed,
            HystState {
                theta: -0.03,
                m: -25.0,
                kt: 500.0,
                dir: -1.0,
                max_neg: (-0.03, -25.0),
                ..Default::default()
            }
        );
        let mut reversal = direct.clone();
        assert_relative_eq!(reversal.trial(-0.029).0, -24.0, epsilon = 1e-12);
        assert_eq!(reversal.trial.kt, 1000.0);
        assert_eq!(reversal.trial.dir, 1.0);
        assert!(matches!(&reversal.trial.branch, Branch::Takeda(h) if !h.on_skeleton()));
        assert_eq!(reversal.trial.reversal, (-0.03, -25.0));
        assert_eq!(reversal.trial.max_neg, (-0.03, -25.0));
        assert_eq!(reversal.trial.max_pos, (0.0, 0.0));
        let before_failed_restore = direct.serialize_state();
        assert!(direct.deserialize_state(&[0xff, 0x00, 0x01]).is_err());
        assert_eq!(before_failed_restore, direct.serialize_state());
        let mut repeated = direct.clone();
        assert_eq!(repeated.trial(-0.03), (-25.0, 500.0));
        repeated.commit();
        assert_eq!(direct.committed, repeated.committed);
        assert_eq!(direct.trial(-0.04), (-30.0, 500.0));
        assert_eq!(repeated.trial(-0.04), (-30.0, 500.0));
        for theta in [-0.04, -0.039, 0.0, 0.03, 0.02, -0.01, -0.05] {
            assert_eq!(direct.trial(theta), repeated.trial(theta));
            direct.commit();
            repeated.commit();
            assert_eq!(direct.committed, repeated.committed);
        }
    }

    #[test]
    fn zero_increment_probe_keeps_outstanding_trial_and_trial_replaces_it() {
        let mut base = HysteresisMaterial::new(zero_increment_rule());
        for theta in [-0.005, -0.03, -0.029, 0.025, 0.015, -0.02] {
            base.trial(theta);
            base.commit();
            let mut probe = base.clone();
            probe.trial(theta + 0.001);
            let outstanding = probe.trial.clone();
            let committed = probe.committed.clone();
            let before = probe.serialize_state();
            assert_eq!(probe.probe(theta), (committed.m, committed.kt));
            assert_eq!(before, probe.serialize_state());
            probe.commit();
            assert_eq!(probe.committed, outstanding);
            let mut trial = base.clone();
            trial.trial(theta + 0.001);
            assert_eq!(trial.trial(theta), (committed.m, committed.kt));
            trial.commit();
            assert_eq!(trial.committed, committed);
            trial.trial(theta - 0.001);
            trial.revert();
            assert_eq!(trial.trial, committed);
            assert_eq!(trial.trial(theta + 0.001), base.trial(theta + 0.001));
            base.revert();
        }
    }

    #[test]
    fn zero_increment_asymmetric_cycles_preserve_history_and_branches() {
        let negative = HysteresisRule::Takeda {
            crack: (10.0, 0.01),
            yield_point: (30.0, 0.03),
            ultimate: (40.0, 0.05),
            alpha: 0.0,
        };
        let mut direct =
            HysteresisMaterial::new(zero_increment_rule()).with_negative_rule(negative);
        let mut repeated = direct.clone();
        for theta in [
            -0.005, -0.04, -0.039, 0.0, 0.03, 0.029, -0.04, -0.02, 0.01, 0.04,
        ] {
            assert_eq!(direct.trial(theta), repeated.trial(theta));
            direct.commit();
            repeated.commit();
            assert_eq!(direct.committed, repeated.committed);
            let before = repeated.serialize_state();
            assert_eq!(
                repeated.probe(theta),
                (direct.committed.m, direct.committed.kt)
            );
            assert_eq!(before, repeated.serialize_state());
            repeated.trial(theta);
            repeated.commit();
            assert_eq!(direct.committed, repeated.committed);
        }
    }

    #[test]
    fn reversal_across_zero_and_opposite_yield_rejoins_the_skeleton_in_one_step() {
        for rule in [
            zero_increment_rule(),
            HysteresisRule::OriginOriented {
                yield_point: (20., 0.02),
                ultimate: (30., 0.04),
            },
        ] {
            for sign in [-1., 1.] {
                let mut material = HysteresisMaterial::new(rule.clone());
                material.trial(sign * 0.03);
                material.commit();
                let (force, tangent) = material.trial(-sign * 0.03);
                assert_relative_eq!(force, -sign * 25., epsilon = 1e-10);
                assert_relative_eq!(tangent, 500., epsilon = 1e-10);
                material.commit();
                assert_eq!(material.probe(-sign * 0.05), (-sign * 30., 0.));
            }
        }
    }

    #[test]
    fn asymmetric_envelopes_preserve_initial_stiffness_and_cyclic_limits() {
        for kind in 0..5 {
            let rule = |q: f64| {
                let crack = (q / 3.0, q / 3000.0);
                let yield_point = (q, q / 1000.0);
                let ultimate = (q, q * 10.0);
                match kind {
                    0 => HysteresisRule::MaxPointOriented {
                        crack,
                        yield_point,
                        ultimate,
                    },
                    1 => HysteresisRule::Retrograde {
                        crack,
                        yield_point,
                        ultimate,
                    },
                    2 => HysteresisRule::Standard {
                        crack,
                        yield_point,
                        ultimate,
                    },
                    3 => HysteresisRule::OriginOriented {
                        yield_point,
                        ultimate,
                    },
                    _ => HysteresisRule::Takeda {
                        crack,
                        yield_point,
                        ultimate,
                        alpha: 0.4,
                    },
                }
            };
            let mut m = HysteresisMaterial::new(rule(100.0)).with_negative_rule(rule(200.0));
            assert_relative_eq!(m.probe(0.001).0, 1.0, epsilon = 1e-10);
            assert_relative_eq!(m.probe(-0.001).0, -1.0, epsilon = 1e-10);
            let mut previous = 0.0;
            for target in [0.5, -0.8, 0.7, -0.6, 0.03, -0.02, 0.9] {
                let start = previous;
                for step in 1..=100 {
                    let u = start + (target - start) * step as f64 / 100.0;
                    let (q, k) = m.trial(u);
                    assert!(
                        (-200.0 - 1e-7..=100.0 + 1e-7).contains(&q),
                        "履歴則{kind}, u={u}, q={q}"
                    );
                    assert!(q.is_finite() && k.is_finite());
                    let (_, tangent) = m.probe(u);
                    let forward = (m.probe(u + 1e-8).0 - q) / 1e-8;
                    let backward = (q - m.probe(u - 1e-8).0) / 1e-8;
                    // 折点では中央差分が両側接線の平均になるため、片側接線と照合する。
                    assert!(
                        (tangent - forward).abs().min((tangent - backward).abs()) < 1e-3,
                        "履歴則{kind}, u={u}, 接線{tangent}, 片側差分({forward}, {backward})"
                    );
                    m.commit();
                    previous = u;
                }
            }
            assert_relative_eq!(m.probe(1.0).0, 100.0, epsilon = 1e-7);
            let before = m.probe(-1.0);
            m.trial(0.0);
            m.revert();
            assert_eq!(before, m.probe(-1.0));
            let snapshot = m.serialize_state();
            let mut restored = HysteresisMaterial::new(rule(100.0));
            restored.deserialize_state(&snapshot).unwrap();
            assert_eq!(m.probe(-1.0), restored.probe(-1.0));
        }
    }

    #[test]
    fn test_hysteresis_monotonic_follows_skeleton() {
        let mut mat = HysteresisMaterial::new(takeda());
        for &theta in &[0.001, 0.002, 0.005, 0.01, 0.03] {
            let (m, _) = mat.trial(theta);
            let (ms, _) = takeda().skeleton(theta);
            assert_relative_eq!(m, ms, epsilon = 1e-6);
            mat.commit();
        }
    }

    #[test]
    fn test_takeda_unloading_stiffness_degraded() {
        let mut mat = HysteresisMaterial::new(takeda());
        mat.trial(0.03);
        mat.commit();
        let (m_r, tangent) = mat.trial(0.029);
        let (m2, _) = mat.trial(0.028);
        let ku = (m_r - m2) / (0.029 - 0.028);
        // 降伏点 (0.01, 100) と反対側のひび割れ点 (−0.002, −40) を結ぶ。
        let expected_ku = 7517.930175;
        assert_relative_eq!(ku, expected_ku, epsilon = 1e-6);
        assert_relative_eq!(tangent, expected_ku, epsilon = 1e-6);
    }

    #[test]
    fn test_takeda_cyclic_returns_near_peak() {
        let mut mat = HysteresisMaterial::new(takeda());
        for &theta in &[0.03, 0.0, -0.03, 0.0, 0.03] {
            mat.trial(theta);
            mat.commit();
        }
        let (m, _) = mat.trial(0.03);
        assert!(
            m > 100.0,
            "cyclic reload should return near positive peak, got M={}",
            m
        );
    }

    #[test]
    fn 同じ二折線でも移動硬化と原点指向型では除荷時の残留変形が異なる() {
        let mut moving = crate::Bilinear::new(10_000., 300_000., 0.01);
        let mut origin = HysteresisMaterial::new(HysteresisRule::OriginOriented {
            yield_point: (300_000., 30.),
            ultimate: (327_000., 300.),
        });
        // 60 mm で 303 kN。移動硬化のゼロ力点は 29.7 mm、原点指向型は 0 mm。
        for (drift_mm, moving_n, origin_n) in [
            (30., 300_000., 300_000.),
            (60., 303_000., 303_000.),
            (30., 3_000., 151_500.),
            (29.7, 0., 149_985.),
            (0., -297_000., 0.),
            (-30., -300_000., -300_000.),
        ] {
            assert_relative_eq!(moving.trial(drift_mm).0, moving_n, epsilon = 1e-7);
            assert_relative_eq!(origin.trial(drift_mm).0, origin_n, epsilon = 1e-7);
            moving.commit();
            origin.commit();
        }
    }

    fn standard_story_spring() -> HysteresisMaterial {
        HysteresisMaterial::new(HysteresisRule::Standard {
            crack: (100_000., 10.),
            yield_point: (300_000., 50.),
            ultimate: (325_000., 300.),
        })
    }

    #[test]
    fn 標準型は再反転後も力が連続しループが閉じると外側の接線に戻る() {
        let mut standard = standard_story_spring();
        // 同じ単調骨格を持つ独立な二つの移動硬化ばねは、各々の塑性変形を保持する。
        let mut first = crate::Bilinear::new(5_000., 50_000., 0.);
        let mut second = crate::Bilinear::new(5_000., 250_000., 0.02);
        for (drift_mm, expected_n, expected_n_per_mm) in [
            (-12., -110_000., 5_000.),
            (6., 70_000., 10_000.),
            (-5.999, -49_990., 10_000.),
            (-6., -50_000., 10_000.),
            (-6.001, -50_010., 10_000.),
            (-11.999, -109_990., 10_000.),
            (-12., -110_000., 5_000.),
            (-12.001, -110_005., 5_000.),
        ] {
            let sum_n = first.trial(drift_mm).0 + second.trial(drift_mm).0;
            let (force_n, tangent_n_per_mm) = standard.trial(drift_mm);
            assert_relative_eq!(force_n, expected_n, epsilon = 1e-7);
            assert_relative_eq!(tangent_n_per_mm, expected_n_per_mm, epsilon = 1e-7);
            assert_relative_eq!(sum_n, expected_n, epsilon = 1e-7);
            standard.commit();
            first.commit();
            second.commit();
        }
    }

    #[test]
    fn 標準型は一度に複数のループを越えても途中の反転点を順に通る場合と一致する() {
        for sign in [-1., 1.] {
            let mut spring = standard_story_spring();
            for (drift_mm, force_n) in [
                (80., 303_000.),
                (0., -197_000.),
                (60., 203_000.),
                (20., -97_000.),
                (45., 128_000.),
                (30., -22_000.),
            ] {
                assert_eq!(spring.trial(sign * drift_mm).0, sign * force_n);
                spring.commit();
            }
            let snapshot = spring.serialize_state();
            assert_eq!(spring.probe(-sign * 90.), (-sign * 304_000., 100.));
            assert_eq!(spring.trial(sign * 90.), (sign * 304_000., 100.));
            spring.revert();
            assert_eq!(spring.serialize_state(), snapshot);
            let mut restored = standard_story_spring();
            restored.deserialize_state(&snapshot).unwrap();
            for (drift_mm, force_n, tangent_n_per_mm) in [
                (45., 128_000., 5_000.),
                (60., 203_000., 5_000.),
                (70., 253_000., 5_000.),
                (80., 303_000., 100.),
                (90., 304_000., 100.),
            ] {
                let expected = (sign * force_n, tangent_n_per_mm);
                assert_eq!(spring.probe(sign * drift_mm), expected);
                assert_eq!(restored.trial(sign * drift_mm), expected);
                restored.commit();
            }
        }
    }

    #[test]
    fn 標準型は正負の降伏変位が異なっても内側では実際の反転点に戻る() {
        let wall = |yield_n: f64| HysteresisRule::Standard {
            crack: (yield_n / 2., yield_n / 20.),
            yield_point: (yield_n, yield_n / 10.),
            ultimate: (yield_n, 300.),
        };
        let mut spring = HysteresisMaterial::new(wall(100.)).with_negative_rule(wall(200.));
        // 初期剛性 10 N/mm、正負の耐力は +100 N と −200 N。逆降伏までの移動量は 30 mm。
        for (drift_mm, force_n) in [
            (15., 100.),
            (-3., -80.),
            (4., -10.),
            (-3., -80.),
            (-14., -190.),
            (-15., -200.),
            (-30., -200.),
            (15., 100.),
        ] {
            assert_relative_eq!(spring.trial(drift_mm).0, force_n, epsilon = 1e-10);
            spring.commit();
        }
    }

    #[test]
    fn 再反転で元のピークを通過したら両モデルとも骨格へ戻る() {
        for sign in [-1., 1.] {
            for (rule, peak_mm, peak_n, next_n) in [
                (origin_story(), 60., 303_000., 304_000.),
                (takeda_story(), 100., 305_000., 306_000.),
            ] {
                let mut spring = HysteresisMaterial::new(rule);
                spring.trial(sign * peak_mm);
                spring.commit();
                spring.trial(sign * (peak_mm - 10.));
                spring.commit();
                assert_relative_eq!(
                    spring.probe(sign * peak_mm).0,
                    sign * peak_n,
                    epsilon = 1e-7
                );
                let (force, tangent) = spring.trial(sign * (peak_mm + 10.));
                assert_relative_eq!(force, sign * next_n, epsilon = 1e-7);
                assert_eq!(tangent, 100.);
            }
        }
    }

    fn origin_story() -> HysteresisRule {
        HysteresisRule::OriginOriented {
            yield_point: (300_000., 30.),
            ultimate: (327_000., 300.),
        }
    }

    fn takeda_story() -> HysteresisRule {
        HysteresisRule::Takeda {
            crack: (100_000., 10.),
            yield_point: (300_000., 50.),
            ultimate: (325_000., 300.),
            alpha: 0.4,
        }
    }

    #[test]
    fn 原点指向型は内側で何度反転しても原点と正負別の既往点を結ぶ() {
        for sign in [-1., 1.] {
            let mut spring = HysteresisMaterial::new(origin_story());
            for (drift_mm, force_n) in [
                (60., 303_000.),
                (-40., -301_000.),
                (30., 151_500.),
                (15., 75_750.),
                (35., 176_750.),
                (0., 0.),
                (-1., -7_525.),
                (-45., -301_500.),
            ] {
                assert_relative_eq!(
                    spring.trial(sign * drift_mm).0,
                    sign * force_n,
                    epsilon = 1e-7
                );
                spring.commit();
            }
        }
    }

    #[test]
    fn 武田型は初ひび割れ後の反転から未経験側のひび割れ点を指向する() {
        let mut spring = HysteresisMaterial::new(takeda_story());
        spring.trial(20.);
        spring.commit();
        assert_relative_eq!(spring.probe(15.).0, 108_333.333_333, epsilon = 1e-6);
        assert_relative_eq!(spring.probe(0.).0, -16_666.666_667, epsilon = 1e-6);
        assert_eq!(spring.probe(-11.), (-105_000., 5_000.));
    }

    #[test]
    fn 武田型は降伏後の初回除荷を反対側のひび割れ荷重まで延長して降伏点へ向かう() {
        let mut spring = HysteresisMaterial::new(takeda_story());
        for (drift_mm, force_n, stiffness_n_per_mm) in [
            (100., 305_000., 100.),
            (90., 254_476.114_450, 5_052.388_555),
            (30., -48_667.198_852, 5_052.388_555),
            (0., -156815.362008, 2863.692760),
            (-60., -301_000., 100.),
        ] {
            let (force, tangent) = spring.trial(drift_mm);
            assert_relative_eq!(force, force_n, epsilon = 1e-6);
            assert_relative_eq!(tangent, stiffness_n_per_mm, epsilon = 1e-6);
            spring.commit();
        }
    }

    #[test]
    fn 武田型は直前の反対側より小さい荷重で反転すると平行に戻り大きいと割線を更新する() {
        for (turn_mm, force_n, stiffness) in [
            (-15., -116_666.666_667, 8_333.333_333),
            (-30., -192_500., 7_500.),
        ] {
            let mut spring = HysteresisMaterial::new(takeda_story());
            for x in [20., turn_mm] {
                spring.trial(x);
                spring.commit();
            }
            let (force, tangent) = spring.trial(turn_mm + 1.);
            assert_relative_eq!(force, force_n, epsilon = 1e-6);
            assert_relative_eq!(tangent, stiffness, epsilon = 1e-6);
        }
    }

    fn flat_takeda() -> HysteresisRule {
        HysteresisRule::Takeda {
            crack: (10., 1.),
            yield_point: (30., 5.),
            ultimate: (30., 30.),
            alpha: 0.,
        }
    }

    #[test]
    fn 武田型は降伏前の目標への勾配だけを降伏点への勾配と比較する() {
        for (previous_mm, expected_n) in [(2., 22.142_857_142_857), (10., 15.)] {
            let mut spring = HysteresisMaterial::new(flat_takeda());
            for x in [previous_mm, -10.] {
                spring.trial(x);
                spring.commit();
            }
            // −5.5 mm から +5 mm または +10 mm へ向かう。
            assert_relative_eq!(spring.probe(2.25).0, expected_n, epsilon = 1e-9);
        }
    }

    #[test]
    fn 武田型は内側で除荷剛性を七割にし既往点を経て外側の枝に復帰する() {
        let mut spring = HysteresisMaterial::new(flat_takeda());
        for x in [10., -10., 2.25] {
            spring.trial(x);
            spring.commit();
        }
        // (2.25, 15) から勾配 14/3 で戻る。載荷中の勾配は 60/31。
        let (force, tangent) = spring.trial(0.75);
        assert_relative_eq!(force, 8., epsilon = 1e-10);
        assert_relative_eq!(tangent, 14. / 3., epsilon = 1e-10);
        spring.commit();
        assert_relative_eq!(spring.probe(3.8).0, 18., epsilon = 1e-10);
        spring.trial(-5.);
        spring.commit();
        let saved = spring.serialize_state();
        let mut restored = HysteresisMaterial::new(flat_takeda());
        restored.deserialize_state(&saved).unwrap();
        for (x, q) in [(2.25, 15.), (3.8, 18.), (10., 30.)] {
            assert_relative_eq!(spring.probe(x).0, q, epsilon = 1e-10);
            assert_relative_eq!(restored.trial(x).0, q, epsilon = 1e-10);
            restored.commit();
        }
    }

    #[test]
    fn 武田型は未経験側へ向かう途中の除荷を直前の載荷勾配より緩くしない() {
        let mut spring = HysteresisMaterial::new(flat_takeda());
        for x in [2., -0.4] {
            spring.trial(x);
            spring.commit();
        }
        assert_relative_eq!(spring.probe(-0.2).1, 25. / 3., epsilon = 1e-10);
    }

    #[test]
    fn 武田型は反対側のひび割れ点と除荷側だけの塑性率を使う() {
        let negative = HysteresisRule::Takeda {
            crack: (50_000., 5.),
            yield_point: (200_000., 40.),
            ultimate: (200_000., 300.),
            alpha: 0.4,
        };
        let mut spring = HysteresisMaterial::new(takeda_story()).with_negative_rule(negative);
        for x in [-200., 100.] {
            spring.trial(x);
            spring.commit();
        }
        assert_relative_eq!(spring.probe(99.).1, 4822.734530, epsilon = 1e-6);
    }

    #[test]
    fn 原点指向型の並列ばねは原点通過後に未経験側の降伏点へ向かう() {
        let mut first = HysteresisMaterial::new(HysteresisRule::OriginOriented {
            yield_point: (50_000., 10.),
            ultimate: (50_000., 300.),
        });
        let mut second = HysteresisMaterial::new(HysteresisRule::OriginOriented {
            yield_point: (250_000., 50.),
            ultimate: (275_000., 300.),
        });
        // 20 mm では第1ばねだけが降伏。除荷時は 2.5 + 5、負側は 5 + 5 kN/mm。
        for (drift_mm, force_n, stiffness_n_per_mm) in [
            (20., 150_000., 5_000.),
            (10., 75_000., 7_500.),
            (-5., -50_000., 10_000.),
        ] {
            let (q1_n, k1_n_per_mm) = first.trial(drift_mm);
            let (q2_n, k2_n_per_mm) = second.trial(drift_mm);
            assert_relative_eq!(q1_n + q2_n, force_n, epsilon = 1e-7);
            assert_relative_eq!(
                k1_n_per_mm + k2_n_per_mm,
                stiffness_n_per_mm,
                epsilon = 1e-7
            );
            first.commit();
            second.commit();
        }
    }

    #[test]
    fn test_origin_oriented_unloads_to_origin() {
        let rule = HysteresisRule::OriginOriented {
            yield_point: (100.0, 0.01),
            ultimate: (120.0, 0.05),
        };
        let mut mat = HysteresisMaterial::new(rule);
        mat.trial(0.03);
        mat.commit();
        mat.trial(0.0);
        mat.commit();
        let (m, _) = mat.trial(0.0);
        assert_relative_eq!(m, 0.0, epsilon = 1e-6);
    }

    #[test]
    fn test_takeda_inner_loop_polygon_and_probe_preserve_response() {
        let mut mat = HysteresisMaterial::new(takeda());
        mat.trial(0.03);
        mat.commit();
        mat.trial(0.01);
        mat.commit();
        let probe_theta = -0.005;
        let before = mat.probe(probe_theta);
        assert_eq!(before, mat.probe(probe_theta));

        let mut clone_for_trial = mat.clone();
        let via_trial = clone_for_trial.trial(probe_theta);
        assert_eq!(before, via_trial, "probe は trial と完全一致すること");

        let after_probe = mat.trial(probe_theta);
        assert_eq!(after_probe, via_trial);
        let (m_inner, _) = after_probe;
        mat.commit();
        let (m_back, _) = mat.trial(0.008);
        assert!(
            m_back > m_inner,
            "inner loop should return toward previous reversal point: inner={}, back={}",
            m_inner,
            m_back
        );
    }

    #[test]
    fn test_retrograde_traces_skeleton_both_ways() {
        let mut mat = HysteresisMaterial::new(retrograde());
        mat.trial(0.03);
        mat.commit();
        let (m, _) = mat.trial(0.02);
        let (ms, _) = retrograde().skeleton(0.02);
        assert_relative_eq!(m, ms, epsilon = 1e-6);
        mat.commit();
        let (m0, _) = mat.trial(0.0);
        assert_relative_eq!(m0, 0.0, epsilon = 1e-6);
    }

    #[test]
    fn test_standard_masing_unload_starts_at_initial_stiffness() {
        let mut mat = HysteresisMaterial::new(standard());
        let (peak, _) = mat.trial(0.03);
        assert_relative_eq!(peak, 110.0, epsilon = 1e-9);
        mat.commit();
        let (m1, k1) = mat.trial(0.0299);
        let k1_expected = 20_000.0;
        let slope = (peak - m1) / (0.03 - 0.0299);
        assert_relative_eq!(slope, k1_expected, epsilon = k1_expected * 0.05);
        assert_relative_eq!(k1, k1_expected, epsilon = k1_expected * 0.1);
    }

    #[test]
    fn test_standard_masing_reaches_opposite_skeleton() {
        let mut mat = HysteresisMaterial::new(standard());
        mat.trial(0.03);
        mat.commit();
        for &t in &[0.02, 0.0, -0.02, -0.03] {
            mat.trial(t);
            mat.commit();
        }
        let (m, _) = mat.trial(-0.03);
        let (ms, _) = standard().skeleton(-0.03);
        assert_relative_eq!(m, ms, epsilon = 2.0);
        let mut mat2 = HysteresisMaterial::new(standard());
        mat2.trial(0.03);
        mat2.commit();
        let (m_zero, _) = mat2.trial(0.0);
        assert!(
            m_zero < -1.0,
            "Masing loop should carry negative force at θ=0, got {}",
            m_zero
        );
    }

    #[test]
    fn 最大点指向型は第1折点を超えてから反対側のひび割れ点と経験点を指向する() {
        for sign in [-1., 1.] {
            let mut mat = HysteresisMaterial::new(max_point());
            mat.trial(sign * 0.002);
            mat.commit();
            assert_eq!(mat.probe(0.), (0., 20000.));
            mat.trial(sign * 0.006);
            mat.commit();
            mat.trial(-sign * 0.03);
            mat.revert();
            for (x, force, stiffness) in [
                (0., -12.5, 13750.),
                (-0.001, -26.25, 13750.),
                (0.002, 15., 13750.),
                (-0.004, -55., 7500.),
                (0., -5., 12500.),
                (0.006, 70., 7500.),
                (0.008, 85., 7500.),
            ] {
                let (q, k) = mat.trial(sign * x);
                assert_relative_eq!(q, sign * force, epsilon = 1e-9);
                assert_relative_eq!(k, stiffness, epsilon = 1e-9);
                mat.commit();
            }
        }
    }

    #[test]
    fn 最大点指向型は目標力が確定力を下回るときも再載荷直線の接線を返す() {
        let rule = |yield_point| HysteresisRule::MaxPointOriented {
            crack: (10., 1.),
            yield_point,
            ultimate: (20., 15.),
        };
        let mut spring = HysteresisMaterial::new(rule((18., 9.)));
        for x in [4., 0., 3.9] {
            spring.trial(x);
            spring.commit();
        }
        assert_relative_eq!(spring.probe(3.9).0, 12.54, epsilon = 1e-12);
        spring.replace_symmetric_rule(rule((14., 7.)));
        // (3.9, 12.54) と新しい骨格の (4, 12) の中点。
        let (q, k) = spring.trial(3.95);
        assert_relative_eq!(q, 12.27, epsilon = 1e-12);
        assert_relative_eq!(k, -5.4, epsilon = 1e-12);
        spring.revert();
        spring.replace_symmetric_rule(rule((18., 9.)));
        assert_relative_eq!(spring.probe(3.95).0, 12.77, epsilon = 1e-12);
    }

    #[test]
    fn 最大点指向型は非対称骨格で降伏後も反対側の降伏前の経験点を指向する() {
        let mut mat = HysteresisMaterial::new(max_point()).with_negative_rule(
            HysteresisRule::MaxPointOriented {
                crack: (80., 0.004),
                yield_point: (110., 0.01),
                ultimate: (130., 0.05),
            },
        );
        mat.trial(0.006);
        mat.commit();
        let (q, k) = mat.probe(0.);
        assert_relative_eq!(q, -20., epsilon = 1e-9);
        assert_relative_eq!(k, 15000., epsilon = 1e-9);
        mat.trial(-0.006);
        mat.commit();
        assert_relative_eq!(mat.probe(0.).0, -10., epsilon = 1e-9);
        mat.trial(0.03);
        mat.commit();
        // (0.03, 110) から (−0.006, −90) への直線。
        let (q, k) = mat.trial(0.);
        assert_relative_eq!(q, -170. / 3., epsilon = 1e-9);
        assert_relative_eq!(k, 50_000. / 9., epsilon = 1e-9);
        mat.commit();
        assert_relative_eq!(mat.probe(-0.006).0, -90., epsilon = 1e-9);
        assert_relative_eq!(mat.probe(-0.008).0, -100., epsilon = 1e-9);
    }

    #[test]
    fn 最大点指向型は未経験側の第1折点への勾配が第2勾配を下回ると降伏点を指向する() {
        for sign in [-1., 1.] {
            for (peak_rad, zero_nmm, stiffness_nmm_per_rad, at_crack_nmm) in [
                (0.01, -50. / 3., 35_000. / 3., -40.),
                (0.03, -47.5, 5250., -58.),
            ] {
                let mut mat = HysteresisMaterial::new(max_point());
                mat.trial(sign * peak_rad);
                mat.commit();
                let (q, k) = mat.probe(0.);
                assert_relative_eq!(q, sign * zero_nmm, epsilon = 1e-9);
                assert_relative_eq!(k, stiffness_nmm_per_rad, epsilon = 1e-9);
                assert_relative_eq!(
                    mat.probe(-sign * 0.002).0,
                    sign * at_crack_nmm,
                    epsilon = 1e-9
                );
            }
        }
    }

    #[test]
    fn 最大点指向型は第2勾配と等しければ経験点で骨格に戻り降伏済みの経験点を縮めない() {
        let rule = HysteresisRule::MaxPointOriented {
            crack: (8., 1.),
            yield_point: (12., 3.),
            ultimate: (12., 20.),
        };
        for sign in [-1., 1.] {
            for (prior_mm, peak_mm, zero_n, k_n_per_mm, target_mm) in [
                (-2., 8., -5.6, 2.2, -2.),
                (-2., 9., -6., 2., -2.),
                (-2., 10., -84. / 13., 24. / 13., -3.),
                (-5., 10., -4., 1.6, -5.),
            ] {
                let mut mat = HysteresisMaterial::new(rule.clone());
                for d_mm in [prior_mm, peak_mm] {
                    mat.trial(sign * d_mm);
                    mat.commit();
                }
                let (q_n, k) = mat.trial(0.);
                assert_relative_eq!(q_n, sign * zero_n, epsilon = 1e-10);
                assert_relative_eq!(k, k_n_per_mm, epsilon = 1e-10);
                mat.commit();
                let at_n = mat.trial(sign * target_mm).0;
                assert_eq!(mat.trial.branch, Branch::Skeleton);
                assert!((mat.probe(sign * (target_mm + 1e-8)).0 - at_n).abs() < 3e-8);
            }
        }
    }

    #[test]
    fn test_max_point_oriented_targets_opposite_peak() {
        let mut mat = HysteresisMaterial::new(max_point());
        let (peak, _) = mat.trial(0.03);
        assert_relative_eq!(peak, 110.0, epsilon = 1e-9);
        mat.commit();
        for &t in &[0.0, -0.01, -0.025] {
            mat.trial(t);
            mat.commit();
        }
        mat.trial(-0.02);
        mat.commit();
        let (m_mid, _) = mat.trial(0.0);
        let (m_end, _) = mat.trial(0.03);
        assert!(m_end > 100.0, "should reach positive peak, got {}", m_end);
        assert!(
            m_mid > -110.0 && m_mid < m_end,
            "peak-oriented interpolation mid={}",
            m_mid
        );
    }
}
