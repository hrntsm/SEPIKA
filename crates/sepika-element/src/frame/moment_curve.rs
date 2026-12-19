//! 評価断面の曲げモーメントとせん断力から求める表示用の曲線。
use super::beam::MemberForces;

/// 応力図の張り出し面（部材局所座標のどちらの軸へ図を出すか）。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DiagramPlane {
    /// 局所 ey 面（せい方向。強軸曲げ Mz・強軸せん断 Qy・N・Mx）
    Ey,
    /// 局所 ez 面（幅方向。弱軸曲げ My・弱軸せん断 Qz）
    Ez,
}

impl DiagramPlane {
    pub fn axis(self, axes: [[f64; 3]; 3]) -> [f64; 3] {
        match self {
            Self::Ey => axes[1],
            Self::Ez => axes[2],
        }
    }

    /// 張り出し側の曲げモーメントの勾配がせん断力と一致する符号。
    pub fn moment_sign(self) -> f64 {
        match self {
            Self::Ey => 1.0,
            Self::Ez => -1.0,
        }
    }

    /// 内力 [N, N·mm] から面に対応する (Mz, Qy) または (−My, Qz) を返す。
    pub fn moment_shear(self, forces: &[f64; 6]) -> (f64, f64) {
        let (moment, shear) = match self {
            Self::Ey => (forces[5], forces[1]),
            Self::Ez => (forces[4], forces[2]),
        };
        (self.moment_sign() * moment, shear)
    }
}

/// 梁の評価断面間を少なくとも 1 分割し、(材軸比 ξ, 張り出し側曲げモーメント [N·mm]) を ξ 昇順で返す。
/// 表示用の補間であり、検定用内力の算出には使用しない。
pub fn moment_curve_samples(
    forces: &MemberForces,
    plane: DiagramPlane,
    length_mm: f64,
    div: usize,
) -> Vec<(f64, f64)> {
    let samples = forces
        .at
        .iter()
        .map(|(xi, f)| {
            let (m, q) = plane.moment_shear(f);
            (*xi, m, q)
        })
        .collect();
    interpolate(samples, length_mm, div)
}

fn interpolate(mut samples: Vec<(f64, f64, f64)>, length_mm: f64, div: usize) -> Vec<(f64, f64)> {
    let div = div.max(1);
    if samples.len() < 2 {
        return samples.iter().map(|&(xi, m, _)| (xi, m)).collect();
    }
    samples.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));

    let mut out: Vec<(f64, f64)> = Vec::with_capacity((samples.len() - 1) * div + 1);
    out.push((samples[0].0, samples[0].1));
    for w in samples.windows(2) {
        let (x0, m0, q0) = w[0];
        let (x1, m1, q1) = w[1];
        let h = x1 - x0;
        if h <= 1e-12 {
            out.push((x1, m1));
            continue;
        }
        let s1 = q1 * length_mm;
        let sc = (m1 - m0) / h;
        let s0_raw = q0 * length_mm;
        // 評価断面上に集中荷重があると左側極限のせん断力を次区間の始端勾配に使えない。
        let s0_quad = 2.0 * sc - s1;
        let s0 = if s0_raw * s0_quad < 0.0 {
            s0_quad
        } else {
            s0_raw
        };
        let (d0, d1) = (s0 * h, s1 * h);
        for k in 1..=div {
            let t = k as f64 / div as f64;
            let (t2, t3) = (t * t, t * t * t);
            let h00 = 2.0 * t3 - 3.0 * t2 + 1.0;
            let h10 = t3 - 2.0 * t2 + t;
            let h01 = -2.0 * t3 + 3.0 * t2;
            let h11 = t3 - t2;
            out.push((x0 + h * t, h00 * m0 + h10 * d0 + h01 * m1 + h11 * d1));
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn 曲げ面に応じて符号とせん断成分を選ぶ() {
        let forces = MemberForces {
            at: vec![
                (0.0, [0.0, 4.0, 2.0, 0.0, 20.0, 10.0]),
                (1.0, [0.0, -4.0, -2.0, 0.0, 20.0, 10.0]),
            ],
        };
        assert_eq!(
            moment_curve_samples(&forces, DiagramPlane::Ey, 100.0, 2),
            [(0.0, 10.0), (0.5, 110.0), (1.0, 10.0)]
        );
        assert_eq!(
            moment_curve_samples(&forces, DiagramPlane::Ez, 100.0, 2),
            [(0.0, -20.0), (0.5, 30.0), (1.0, -20.0)]
        );
    }

    #[test]
    fn moment_curve_samples_reproduces_udl_parabola() {
        let (l, w) = (1000.0_f64, 2.0_f64);
        let m = |xi: f64| w * l * l * (6.0 * xi - 6.0 * xi * xi - 1.0) / 12.0;
        let q = |xi: f64| w * l * (1.0 - 2.0 * xi) / 2.0;
        let samples: Vec<(f64, f64, f64)> = [0.0, 0.5, 1.0]
            .iter()
            .map(|&xi| (xi, m(xi), q(xi)))
            .collect();

        let curve = interpolate(samples, l, 8);
        assert_eq!(curve.len(), 2 * 8 + 1);
        for &(xi, val) in &curve {
            assert!(
                (val - m(xi)).abs() < 1e-6 * w * l * l,
                "xi={xi} val={val} expected={}",
                m(xi)
            );
        }
        // ξ=0.25 では理論値 +wL²/96 に対し、直線補間なら −wL²/48（符号が逆）。
        let at_quarter = curve
            .iter()
            .find(|(xi, _)| (xi - 0.25).abs() < 1e-9)
            .expect("ξ=0.25 のサンプルがあるはず")
            .1;
        let straight = 0.5 * (m(0.0) + m(0.5));
        assert!((at_quarter - w * l * l / 96.0).abs() < 1e-6 * w * l * l);
        assert!(at_quarter > 0.0 && straight < 0.0, "直線補間と符号が同じ");
    }

    #[test]
    fn moment_curve_samples_keeps_linear_field_straight() {
        let l = 1000.0_f64;
        let (m0, m1) = (-100.0_f64, 300.0_f64);
        let q = (m1 - m0) / l; // dM/dx = Q
        let samples = [(0.0, m0, q), (0.5, 0.5 * (m0 + m1), q), (1.0, m1, q)];

        for (xi, val) in interpolate(samples.to_vec(), l, 8) {
            let expected = m0 + (m1 - m0) * xi;
            assert!((val - expected).abs() < 1e-9, "xi={xi} val={val}");
        }
    }

    #[test]
    fn moment_curve_samples_midspan_point_load_stays_piecewise_linear() {
        let (l, p) = (1000.0_f64, 40.0_f64);
        let m_end = -p * l / 8.0;
        let m_mid = p * l / 8.0;
        // ξ=0.5 の Qy は左側極限（+P/2）。ξ=1 は右側の値（−P/2）。
        let samples = [
            (0.0, m_end, p / 2.0),
            (0.5, m_mid, p / 2.0),
            (1.0, m_end, -p / 2.0),
        ];

        for (xi, val) in interpolate(samples.to_vec(), l, 8) {
            let expected = if xi <= 0.5 {
                m_end + (m_mid - m_end) * (xi / 0.5)
            } else {
                m_mid + (m_end - m_mid) * ((xi - 0.5) / 0.5)
            };
            assert!(
                (val - expected).abs() < 1e-6 * p * l,
                "xi={xi} val={val} expected={expected}"
            );
        }
    }

    #[test]
    fn moment_curve_samples_preserves_sample_values() {
        let l = 1000.0_f64;
        let samples = [(0.0, -120.0, 0.4), (0.4, 30.0, 0.1), (1.0, -90.0, -0.5)];

        let curve = interpolate(samples.to_vec(), l, 4);
        for &(xi, m, _) in &samples {
            let hit = curve
                .iter()
                .find(|(x, _)| (x - xi).abs() < 1e-9)
                .unwrap_or_else(|| panic!("xi={xi} のサンプルが残っていない"));
            assert!((hit.1 - m).abs() < 1e-9, "xi={xi} val={}", hit.1);
        }
        assert!(curve.windows(2).all(|w| w[0].0 <= w[1].0));
    }

    #[test]
    fn moment_curve_samples_passes_through_short_input() {
        assert!(interpolate(vec![], 1000.0, 8).is_empty());
        assert_eq!(
            interpolate(vec![(0.0, 5.0, 1.0)], 1000.0, 8),
            vec![(0.0, 5.0)]
        );
    }
}
