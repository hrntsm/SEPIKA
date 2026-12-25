use super::{Ctx, ElementBehavior, HysteresisRule, LocalVec, UniaxialMaterial, WallElement};
use crate::behavior::ElementUpdateError;

#[derive(Clone, Copy)]
pub(super) struct CoupledShear {
    crack_n: f64,
    beta_s: f64,
}

impl WallElement {
    pub(super) fn slip_tangent_n_per_mm(&self, wall_n_per_mm: f64, spring_n_per_mm: f64) -> f64 {
        wall_n_per_mm + spring_n_per_mm * (1.0 - wall_n_per_mm / self.shear_k0)
    }

    pub(super) fn enable_coupled_shear(&mut self, crack_n: f64, beta_s: f64) -> Result<(), String> {
        let stiffness = self.column.g * self.column.as_y / self.column.length;
        if self.fiber_column.is_none()
            || self.shear_spring.is_none()
            || !stiffness.is_finite()
            || stiffness <= 0.0
            || !crack_n.is_finite()
            || crack_n <= 0.0
            || !(0.0..1.0).contains(&beta_s)
        {
            return Err("RC壁のせん断復元力の連成に必要な骨格・壁柱が不成立です".into());
        }
        self.shear_k0 = stiffness;
        self.coupled_shear = Some(CoupledShear { crack_n, beta_s });
        Ok(())
    }

    pub(super) fn update_coupled_shear(
        &mut self,
        ctx: &Ctx,
        capacity: &mut dyn FnMut([f64; 6]) -> Result<f64, String>,
    ) -> Result<(), ElementUpdateError> {
        let previous = self.snapshot_state();
        let result = self.solve_coupled_shear(ctx, capacity);
        if result.is_err() {
            self.restore_state(previous.as_ref());
        }
        result
    }

    fn solve_coupled_shear(
        &mut self,
        ctx: &Ctx,
        capacity: &mut dyn FnMut([f64; 6]) -> Result<f64, String>,
    ) -> Result<(), ElementUpdateError> {
        let other = |text: &str| ElementUpdateError::Other(text.into());
        let parameters = self
            .coupled_shear
            .ok_or_else(|| other("RC壁のせん断連成は未設定です"))?;
        let mut slip = self.trial_slip;
        let mut lower_mm = f64::NEG_INFINITY;
        let mut upper_mm = f64::INFINITY;
        let mut previous: Option<(f64, f64)> = None;
        for _ in 0..40 {
            let u_effective: [f64; 24] =
                std::array::from_fn(|i| self.trial_disp[i] - slip * self.shear_mode[i]);
            let u_column = self.to_column_disp(&u_effective);
            let increment: [f64; 12] =
                std::array::from_fn(|i| u_column[i] - self.fiber_u12_trial[i]);
            let fiber = self
                .fiber_column
                .as_mut()
                .ok_or_else(|| other("連成壁柱がありません"))?;
            fiber.update_state(
                &LocalVec {
                    data: increment.as_slice().into(),
                },
                false,
                ctx,
            )?;
            self.fiber_u12_trial = u_column;
            let center = fiber
                .state_member_forces(ctx)
                .and_then(|forces| forces.at.into_iter().find(|(position, _)| *position == 0.0))
                .map(|(_, force)| force)
                .ok_or_else(|| other("RC壁柱の梁心試行応答が取得できません"))?;
            let ultimate_n = capacity(center).map_err(ElementUpdateError::Other)?;
            let q = self
                .inplane_shear_fiber(ctx)
                .ok_or_else(|| other("RC壁の試行せん断力が取得できません"))?;
            let d = slip + q / self.shear_k0;
            let spring = self
                .shear_spring
                .as_mut()
                .ok_or_else(|| other("連成壁せん断ばねがありません"))?;
            let rule = trial_rule(&spring.rule, parameters, self.shear_k0, ultimate_n, d)
                .map_err(ElementUpdateError::Other)?;
            spring.replace_symmetric_rule(rule);
            let (target_n, tangent_n_per_mm) = spring.trial(d);
            let residual = q - target_n;
            let (_, k_s) = self.shear_mode_stiffness(&self.stiffness_24(ctx));
            let tangent = self.slip_tangent_n_per_mm(k_s, tangent_n_per_mm);
            if !tangent.is_finite() || !residual.is_finite() {
                break;
            }
            if tangent <= 0.0 {
                return Err(other(
                    "RC壁のせん断すべりに対する釣合いの接線が正でありません",
                ));
            }
            if residual.abs() <= 1e-9 * ultimate_n.max(1.0) {
                self.trial_slip = slip;
                return Ok(());
            }
            // せん断力がゼロに近いと、耐力を固定した接線だけでは同じ区間を往復する。
            if residual > 0.0 {
                lower_mm = slip;
            } else {
                upper_mm = slip;
            }
            let slope_n_per_mm = previous
                .map(|(previous_mm, previous_n)| (previous_n - residual) / (slip - previous_mm))
                .filter(|v| v.is_finite() && *v > 0.)
                .unwrap_or(tangent);
            previous = Some((slip, residual));
            let next_mm = slip + residual / slope_n_per_mm;
            slip = if lower_mm.is_finite()
                && upper_mm.is_finite()
                && (next_mm <= lower_mm || next_mm >= upper_mm)
            {
                lower_mm.midpoint(upper_mm)
            } else {
                next_mm
            };
            if !slip.is_finite() {
                break;
            }
        }
        Err(other("RC壁の試行せん断力と復元力の釣合いが収束しません"))
    }
}

fn trial_rule(
    previous: &HysteresisRule,
    parameters: CoupledShear,
    k0_n_per_mm: f64,
    ultimate_n: f64,
    displacement_mm: f64,
) -> Result<HysteresisRule, String> {
    let CoupledShear { crack_n, beta_s } = parameters;
    let crack_mm = crack_n / k0_n_per_mm;
    let ultimate_mm = ultimate_n / (beta_s * k0_n_per_mm);
    if !ultimate_n.is_finite() || ultimate_n <= crack_n || !ultimate_mm.is_finite() {
        return Err("RC壁の試行せん断終局耐力がひび割れ強度を上回る適用域にありません".into());
    }
    let crack = (crack_n, crack_mm);
    let yield_point = (ultimate_n, ultimate_mm);
    // 耐力で切り詰めると超過試行が釣り合わず、最初の到達点を挟めない。
    let extension_mm = displacement_mm.abs().max(ultimate_mm);
    let slope = (ultimate_n - crack_n) / (ultimate_mm - crack_mm);
    let extension = (
        ultimate_n + slope * extension_mm,
        ultimate_mm + extension_mm,
    );
    if extension.0.is_finite() && extension.1.is_finite() {
        Ok(match previous {
            HysteresisRule::Takeda { alpha, .. } => HysteresisRule::Takeda {
                crack,
                yield_point,
                ultimate: extension,
                alpha: *alpha,
            },
            HysteresisRule::Retrograde { .. } => HysteresisRule::Retrograde {
                crack,
                yield_point,
                ultimate: extension,
            },
            HysteresisRule::Standard { .. } => HysteresisRule::Standard {
                crack,
                yield_point,
                ultimate: extension,
            },
            HysteresisRule::OriginOriented { .. } => HysteresisRule::OriginOriented {
                yield_point: crack,
                ultimate: extension,
            },
            HysteresisRule::MaxPointOriented { .. } => HysteresisRule::MaxPointOriented {
                crack,
                yield_point,
                ultimate: extension,
            },
        })
    } else {
        Err("RC壁の試行せん断骨格が非有限です".into())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sepika_material::HysteresisMaterial;

    #[test]
    fn 連成壁の最大点指向型は耐力更新後も正負の最大経験変位で骨格に連続して戻る() {
        let parameters = CoupledShear {
            crack_n: 10.,
            beta_s: 0.2,
        };
        let initial = HysteresisRule::MaxPointOriented {
            crack: (10., 1.),
            yield_point: (14., 7.),
            ultimate: (14., 14.),
        };
        let envelope = |capacity_n| trial_rule(&initial, parameters, 10., capacity_n, 4.).unwrap();
        // (1 mm, 10 N) から (7 mm, 14 N) または (9 mm, 18 N) へ向かう骨格。
        for (old_n, new_n, old_peak_n, new_peak_n) in [(14., 18., 12., 13.), (18., 14., 13., 12.)] {
            for sign in [-1., 1.] {
                for update_during_reload in [false, true] {
                    let mut spring = HysteresisMaterial::new(envelope(old_n));
                    assert_eq!(spring.trial(sign * 4.).0, sign * old_peak_n);
                    spring.commit();
                    let mut start_n = spring.trial(0.).0;
                    spring.commit();
                    if update_during_reload {
                        start_n = spring.trial(sign * 2.).0;
                        spring.commit();
                    }
                    spring.replace_symmetric_rule(envelope(new_n));
                    let start_mm = if update_during_reload { 2. } else { 0. };
                    let near_start_n = spring.probe(sign * (start_mm + 1e-8)).0;
                    assert!((near_start_n - start_n).abs() < 1e-7);
                    let before_n = spring.probe(sign * (4. - 1e-8)).0;
                    let at_n = spring.trial(sign * 4.).0;
                    let after_n = spring.probe(sign * (4. + 1e-8)).0;
                    assert_eq!(at_n, sign * new_peak_n);
                    assert!((before_n - at_n).abs() < 1e-7, "{before_n} → {at_n}");
                    assert!((after_n - at_n).abs() < 1e-7, "{at_n} → {after_n}");
                }
            }
        }
    }

    #[test]
    fn 連成壁の終局点から耐力低下後の反対側の最大経験変位へ戻る() {
        let initial = HysteresisRule::MaxPointOriented {
            crack: (10., 1.),
            yield_point: (18., 9.),
            ultimate: (18., 18.),
        };
        let parameters = CoupledShear {
            crack_n: 10.,
            beta_s: 0.2,
        };
        let reduced = trial_rule(&initial, parameters, 10., 14., 4.).unwrap();
        for sign in [-1., 1.] {
            let mut spring = HysteresisMaterial::new(initial.clone());
            for (d_mm, q_n) in [(-4., -13.), (9., 18.)] {
                assert_eq!(spring.trial(sign * d_mm).0, sign * q_n);
                spring.commit();
            }
            spring.replace_symmetric_rule(reduced.clone());
            // (9 mm, 18 N) と更新後の (−4 mm, −12 N) の中点。
            let (q_n, k_n_per_mm) = spring.trial(sign * 2.5);
            assert!((q_n - sign * 3.).abs() < 1e-10);
            assert!((k_n_per_mm - 30. / 13.).abs() < 1e-10);
            spring.commit();
            for d_mm in [-4. + 1e-8, -4., -4. - 1e-8] {
                assert!((spring.probe(sign * d_mm).0 + sign * 12.).abs() < 1e-7);
            }
        }
    }

    #[test]
    fn 連成壁の反転では更新後の第2勾配と比較し再載荷中は目標変位を保つ() {
        let initial = HysteresisRule::MaxPointOriented {
            crack: (10., 1.),
            yield_point: (14., 7.),
            ultimate: (14., 14.),
        };
        let parameters = CoupledShear {
            crack_n: 10.,
            beta_s: 0.2,
        };
        let envelope = |capacity_n| trial_rule(&initial, parameters, 10., capacity_n, 64.).unwrap();
        for sign in [-1., 1.] {
            let mut spring = HysteresisMaterial::new(envelope(14.));
            // 終局点を超えた試行用の延長線で、骨格更新前後の第2勾配を区別する。
            for (d_mm, q_n) in [(-4., -12.), (64., 52.)] {
                assert_eq!(spring.trial(sign * d_mm).0, sign * q_n);
                spring.commit();
            }
            spring.replace_symmetric_rule(envelope(18.));
            let (q_n, k) = spring.trial(sign * 27.5);
            assert!((q_n - sign * 17.).abs() < 1e-10);
            assert!((k - 70. / 73.).abs() < 1e-10);
            spring.commit();
            spring.replace_symmetric_rule(envelope(14.));
            // 目標変位は −9 mm のまま、目標力は −46/3 N へ変わる。
            assert!((spring.probe(sign * 9.25).0 - sign * 5. / 6.).abs() < 1e-10);
            for d_mm in [-9. + 1e-8, -9., -9. - 1e-8] {
                assert!((spring.probe(sign * d_mm).0 + sign * 46. / 3.).abs() < 1e-7);
            }
        }
    }

    #[test]
    fn operating_envelope_uses_independent_crack_and_ultimate_points() {
        let initial = HysteresisRule::MaxPointOriented {
            crack: (1.0, 1.0),
            yield_point: (2.0, 2.0),
            ultimate: (2.0, 20.0),
        };
        let fc = 24.0;
        let crack_n =
            sepika_section::rc_wall_capacity::wall_shear_crack(fc, 180.0, 4000.0).unwrap();
        let beta_s = sepika_section::rc_wall_capacity::wall_shear_beta_s(fc, 295.0, 0.004).unwrap();
        let ultimate_n = 2_327_653.633504241;
        let stiffness = 1_000_000.0;
        let expected_crack_n = 788_759.1;
        let expected_beta = 0.1626166666666667;
        let rule = trial_rule(
            &initial,
            CoupledShear { crack_n, beta_s },
            stiffness,
            ultimate_n,
            16.0,
        )
        .unwrap();
        for sign in [-1.0, 1.0] {
            let crack = rule.skeleton(sign * expected_crack_n / stiffness);
            let limit = rule.skeleton(sign * ultimate_n / (expected_beta * stiffness));
            assert!((crack.0 - sign * expected_crack_n).abs() < 1e-7);
            assert!((limit.0 - sign * ultimate_n).abs() < 1e-7);
        }
    }
}
