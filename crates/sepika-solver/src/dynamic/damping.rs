use faer::sparse::SparseColMat;
use sepika_math::sparse::{assemble_csc, scale_csc, sparse_matvec, weighted_sum_csc, Triplet};

mod element;
pub(super) use element::ElementStiffness;

/// 初期と接線を同じ単位で与え、瞬間剛性比例の減衰だけに加える剛性差を返す。
pub(super) fn stiffness_delta(initial: f64, tangent: f64) -> Option<f64> {
    (tangent <= 0.0).then_some(1e-4 * initial - tangent)
}

type SparseMat = SparseColMat<usize, f64>;

/// モード別減衰の 1 モード分（モード別減衰、構造動力学）。
/// `shape` は質量正規化した固有ベクトル（φᵀMφ=1、縮約空間）。
#[derive(Clone, Debug, serde::Serialize)]
pub struct ModalDampingMode {
    /// 固有円振動数 ω [rad/s]。
    pub omega: f64,
    /// このモードの減衰比 h。
    pub ratio: f64,
    /// 質量正規化固有ベクトル φ（縮約空間、φᵀMφ=1）。
    pub shape: Vec<f64>,
}

/// 減衰モデル。
#[derive(serde::Serialize)]
pub enum Damping {
    /// 質量比例減衰 C = a0·M。a0 = 2·h·ω で対象振動数 ω に減衰比 h を与える。
    MassProportional { h: f64, omega: f64 },
    /// 剛性比例減衰 C = a1·K。a1 = 2·h/ω で対象振動数 ω に減衰比 h を与える。
    /// `basis=Tangent` は瞬間（接線）剛性比例で毎ステップ C を再構成する。
    StiffnessProportional {
        h: f64,
        omega: f64,
        basis: StiffnessKind,
    },
    /// Rayleigh 減衰 C = a0·M + a1·K。2つの振動数で目標減衰比を与える。
    Rayleigh { h1: f64, w1: f64, h2: f64, w2: f64 },
    /// モード別減衰。各モードに独立の減衰比 h_i を与える。
    /// C = Σ_i 2·h_i·ω_i·(M φ_i)(M φ_i)ᵀ（質量正規化モード）。
    Modal { modes: Vec<ModalDampingMode> },
}

/// 剛性比例減衰がどの剛性を基準にするか。
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default, serde::Serialize, serde::Deserialize)]
pub enum StiffnessKind {
    /// 初期剛性比例（`[C]`=α1`[Se]`、α1=2h/ω）。
    #[default]
    Initial,
    /// 瞬間（接線）剛性比例（α1 一定。`[C]`=α1`[S]`）。
    Tangent,
    /// 瞬間剛性比例・h1 一定。初期 1 次モードの剛性比から円振動数を近似する。
    TangentConstantH,
}

/// 剛性比例減衰の指定。減衰比だけを渡す場合は初期剛性比例。
#[derive(Clone, Copy, Debug)]
pub struct StiffnessDamping {
    pub h: f64,
    pub basis: StiffnessKind,
}

impl From<f64> for StiffnessDamping {
    fn from(h: f64) -> Self {
        Self {
            h,
            basis: StiffnessKind::Initial,
        }
    }
}

impl StiffnessDamping {
    /// 反復時の減衰に使う剛性と比例係数 [s]。二次形式は初期 1 次モードで評価する。
    pub(super) fn resolve<'a, K: ?Sized>(
        self,
        omega1e: f64,
        initial: &'a K,
        tangent: &'a K,
        modal_stiffness: impl Fn(&K) -> f64,
    ) -> (&'a K, f64) {
        let (k, omega) = match self.basis {
            StiffnessKind::Initial => (initial, omega1e),
            StiffnessKind::Tangent => (tangent, omega1e),
            StiffnessKind::TangentConstantH => {
                let num = modal_stiffness(tangent);
                let den = modal_stiffness(initial);
                let omega = if den > 0.0 && num > 0.0 {
                    omega1e * (num / den).sqrt()
                } else {
                    omega1e
                };
                (tangent, omega)
            }
        };
        (k, stiffness_proportional_coefficient(self.h, omega))
    }
}

/// 減衰力の評価方式（累積型・非累積型）。
/// C 一定なら両者は一致する。
#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub enum DampingAccumulation {
    /// 非累積型: 減衰力 = 瞬間減衰マトリクス × 速度（`{Cn}=[Cn]{ẋn}`）。
    #[default]
    NonCumulative,
    /// 累積型: 増分減衰力を積分（`{Cn}={Cn−1}+[Cn]{Δẋn}`）。C が変化する場合に
    /// 履歴依存となり、瞬間 C×速度とは異なる。
    Cumulative,
}

impl Damping {
    /// 減衰行列 C を組み立てる。`m`, `k` は縮約済みまたは自由度版の質量・剛性行列。
    pub fn assemble_c(&self, m: &SparseMat, k: &SparseMat) -> SparseMat {
        let n = m.ncols();
        match self {
            Damping::MassProportional { h, omega } => {
                let a0 = 2.0 * h * omega;
                weighted_sum_csc(n, &[(a0, m)])
            }
            Damping::StiffnessProportional { h, omega, .. } => {
                let a1 = stiffness_proportional_coefficient(*h, *omega);
                weighted_sum_csc(n, &[(a1, k)])
            }
            Damping::Rayleigh { h1, w1, h2, w2 } => {
                let (a0, a1) = Self::rayleigh_coeffs(*w1, *w2, *h1, *h2);
                weighted_sum_csc(n, &[(a0, m), (a1, k)])
            }
            Damping::Modal { modes } => modal_c(m, modes),
        }
    }

    /// 接線（瞬間）剛性に依存する減衰か（非線形解析で毎ステップ C を再構成する要否）。
    pub fn is_tangent_based(&self) -> bool {
        matches!(
            self,
            Damping::StiffnessProportional {
                basis: StiffnessKind::Tangent | StiffnessKind::TangentConstantH,
                ..
            }
        )
    }

    /// 単一の要素・部分系の減衰行列。初期と接線は同じ自由度順。剛性の分解に失敗するとエラー。
    /// 対象の行列を密行列として分解する。立体架構の時刻歴では組立前の各要素で補正する。
    pub fn assemble_c_tangent(
        &self,
        m: &SparseMat,
        k_t: &SparseMat,
        k_e: &SparseMat,
        u: &[f64],
    ) -> Result<SparseMat, sepika_math::solver::SolveError> {
        if !self.is_tangent_based() {
            return Ok(self.assemble_c(m, k_e));
        }
        let n = k_e.ncols();
        let local = |k: &SparseMat| {
            let mut a = sepika_element::behavior::LocalMat::zeros(n);
            for t in sepika_math::sparse::sparse_to_triplets(k) {
                a.set(t.row, t.col, t.val);
            }
            a
        };
        if k_e.nrows() != n || k_t.ncols() != n || k_t.nrows() != n {
            return Err(sepika_math::solver::SolveError::InvalidInput(
                "初期剛性と接線剛性の次元が一致しません".into(),
            ));
        }
        let delta = ElementStiffness::new(local(k_e))
            .delta(&local(k_t))
            .map_err(sepika_math::solver::SolveError::Backend)?
            .map(|a| assemble_csc(n, a.to_triplets(&(0..n).collect::<Vec<_>>())));
        Ok(self.assemble_c_with_delta(m, k_t, k_e, u, delta.as_ref()))
    }

    pub(super) fn assemble_c_with_delta(
        &self,
        m: &SparseMat,
        k_t: &SparseMat,
        k_e: &SparseMat,
        u: &[f64],
        delta: Option<&SparseMat>,
    ) -> SparseMat {
        match self {
            Damping::StiffnessProportional { h, omega, basis } if self.is_tangent_based() => {
                let damping = StiffnessDamping {
                    h: *h,
                    basis: *basis,
                };
                let (k, a1) = damping.resolve(*omega, k_e, k_t, |k| quad_form(k, u));
                match delta {
                    Some(dk) => weighted_sum_csc(k.ncols(), &[(a1, k), (a1, dk)]),
                    None => scale_csc(k, a1),
                }
            }
            _ => self.assemble_c(m, k_e),
        }
    }

    /// 質量正規化モード（φᵀMφ=1）とモード別減衰比からモード別減衰を構成する。
    pub fn modal(shapes: &[Vec<f64>], omegas: &[f64], ratios: &[f64]) -> Self {
        let modes = shapes
            .iter()
            .zip(omegas.iter())
            .zip(ratios.iter())
            .map(|((shape, &omega), &ratio)| ModalDampingMode {
                omega,
                ratio,
                shape: shape.clone(),
            })
            .collect();
        Damping::Modal { modes }
    }

    /// Rayleigh 減衰の係数 (α_m, β_k) を、2つの振動数と目標減衰比から計算する。
    /// モード i の減衰比: h_i = α_m/(2ω_i) + β_k·ω_i/2。
    /// ω1 で h1、ω2 で h2 を満たす (α_m, β_k) を連立方程式から解く。
    ///
    /// ω1 と ω2 が一致・近接する場合は単一振動数 ω1 で h1 を満たす分配へフォールバックする。
    pub fn rayleigh_coeffs(omega1: f64, omega2: f64, h1: f64, h2: f64) -> (f64, f64) {
        let d = omega2 * omega2 - omega1 * omega1;
        let scale = (omega1 * omega1).max(omega2 * omega2);
        if d.abs() <= scale * 1e-9 || !d.is_finite() {
            if omega1 > 0.0 {
                return (h1 * omega1, h1 / omega1);
            }
            return (0.0, 0.0);
        }
        let beta_k = 2.0 * (h2 * omega2 - h1 * omega1) / d;
        let alpha_m = 2.0 * omega1 * omega2 * (h1 * omega2 - h2 * omega1) / d;
        (alpha_m, beta_k)
    }
}

fn stiffness_proportional_coefficient(h: f64, omega: f64) -> f64 {
    if omega > 0.0 {
        2.0 * h / omega
    } else {
        0.0
    }
}

/// モード別減衰行列 C = Σ_i 2·h_i·ω_i·(Mφ_i)(Mφ_i)ᵀ（質量正規化モード φᵀMφ=1）。
fn modal_c(m: &SparseMat, modes: &[ModalDampingMode]) -> SparseMat {
    let n = m.ncols();
    let mut dense = vec![0.0f64; n * n];
    for mode in modes {
        if mode.shape.len() != n {
            continue;
        }
        let mphi = sparse_matvec(m, &mode.shape);
        let coef = 2.0 * mode.ratio * mode.omega;
        if coef == 0.0 {
            continue;
        }
        for a in 0..n {
            let va = coef * mphi[a];
            if va == 0.0 {
                continue;
            }
            for b in 0..n {
                dense[a * n + b] += va * mphi[b];
            }
        }
    }
    let mut trips = Vec::new();
    for a in 0..n {
        for b in 0..n {
            let v = dense[a * n + b];
            if v.abs() > 1e-30 {
                trips.push(Triplet {
                    row: a,
                    col: b,
                    val: v,
                });
            }
        }
    }
    assemble_csc(n, trips)
}

/// 二次形式 uᵀ·A·u。
fn quad_form(a: &SparseMat, u: &[f64]) -> f64 {
    let au = sparse_matvec(a, u);
    u.iter().zip(au.iter()).map(|(&ui, &aui)| ui * aui).sum()
}

impl StiffnessKind {
    pub fn is_initial(&self) -> bool {
        *self == Self::Initial
    }

    pub fn label(self) -> &'static str {
        match self {
            Self::Initial => "初期剛性比例",
            Self::Tangent => "瞬間剛性比例（α1一定）",
            Self::TangentConstantH => "瞬間剛性比例（h1一定）",
        }
    }

    /// 非線形解析での初期剛性比例減衰の注意。h は無次元の減衰比。
    pub fn diagnostic(
        self,
        nonlinear: bool,
        h: f64,
    ) -> Option<sepika_core::diagnostic::Diagnostic> {
        use sepika_core::diagnostic::Diagnostic;
        (nonlinear && h > 0. && self == Self::Initial).then(|| Diagnostic::warning("D06062", "塑性化後も初期剛性比例の減衰を使用しました。履歴減衰との併用で変位や応力を過小評価するおそれがあります。減衰比と減衰力を確認してください。"))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sepika_math::sparse::{assemble_csc, Triplet};

    #[test]
    fn 初期剛性比例の注意は減衰比が正の非線形解析に限る() {
        use StiffnessKind::{Initial, Tangent};
        assert_eq!(Initial.diagnostic(true, 0.02).unwrap().code, "D06062");
        assert!(Initial.diagnostic(false, 0.02).is_none());
        assert!(Initial.diagnostic(true, 0.).is_none());
        assert!(Tangent.diagnostic(true, 0.02).is_none());
    }

    fn diag_csc(n: usize, vals: &[f64]) -> SparseMat {
        let triplets: Vec<Triplet> = vals
            .iter()
            .enumerate()
            .map(|(i, &v)| Triplet {
                row: i,
                col: i,
                val: v,
            })
            .collect();
        assemble_csc(n, triplets)
    }

    #[test]
    fn test_damping_rayleigh_coeffs() {
        let (alpha_m, beta_k) = Damping::rayleigh_coeffs(10.0, 100.0, 0.05, 0.05);
        let omega1 = 10.0;
        let h_actual = (alpha_m / omega1 + beta_k * omega1) / 2.0;
        assert!((h_actual - 0.05).abs() < 1e-6);
        let omega2 = 100.0;
        let h2_actual = (alpha_m / omega2 + beta_k * omega2) / 2.0;
        assert!((h2_actual - 0.05).abs() < 1e-6);

        let (alpha_m, beta_k) = Damping::rayleigh_coeffs(10.0, 50.0, 0.03, 0.05);
        let h1_actual = (alpha_m / 10.0 + beta_k * 10.0) / 2.0;
        assert!((h1_actual - 0.03).abs() < 1e-9, "h1={h1_actual}");
        let h2_actual = (alpha_m / 50.0 + beta_k * 50.0) / 2.0;
        assert!((h2_actual - 0.05).abs() < 1e-9, "h2={h2_actual}");
    }

    #[test]
    fn test_damping_rayleigh_coeffs_degenerate_frequencies_finite() {
        let (a0, a1) = Damping::rayleigh_coeffs(10.0, 10.0, 0.05, 0.05);
        assert!(a0.is_finite() && a1.is_finite(), "a0={a0}, a1={a1}");
        let h = (a0 / 10.0 + a1 * 10.0) / 2.0;
        assert!((h - 0.05).abs() < 1e-12, "h={h}");
        let w2 = 10.0 * (1.0 + 1e-12);
        let (a0, a1) = Damping::rayleigh_coeffs(10.0, w2, 0.05, 0.05);
        assert!(a0.is_finite() && a1.is_finite(), "a0={a0}, a1={a1}");
        let (a0, a1) = Damping::rayleigh_coeffs(0.0, 0.0, 0.05, 0.05);
        assert_eq!((a0, a1), (0.0, 0.0));
    }

    #[test]
    fn test_mass_proportional_assemble_c() {
        // C = a0·M, a0 = 2·h·ω = 2·0.05·10 = 1.0
        let m = diag_csc(2, &[10.0, 20.0]);
        let damping = Damping::MassProportional {
            h: 0.05,
            omega: 10.0,
        };
        let c = damping.assemble_c(&m, &m);
        assert!((*c.get(0, 0).unwrap_or(&0.0) - 10.0).abs() < 1e-12);
        assert!((*c.get(1, 1).unwrap_or(&0.0) - 20.0).abs() < 1e-12);
    }

    #[test]
    fn test_stiffness_proportional_assemble_c() {
        // C = a1·K, a1 = 2·h/ω = 2·0.05/10 = 0.01
        let m = diag_csc(2, &[1.0, 1.0]);
        let k = diag_csc(2, &[1000.0, 2000.0]);
        let damping = Damping::StiffnessProportional {
            h: 0.05,
            omega: 10.0,
            basis: StiffnessKind::Initial,
        };
        assert!(!damping.is_tangent_based());
        let c = damping.assemble_c(&m, &k);
        assert!((*c.get(0, 0).unwrap_or(&0.0) - 10.0).abs() < 1e-12);
        assert!((*c.get(1, 1).unwrap_or(&0.0) - 20.0).abs() < 1e-12);
    }

    #[test]
    fn test_rayleigh_assemble_c() {
        let m = diag_csc(2, &[1.0, 1.0]);
        let k = diag_csc(2, &[100.0, 400.0]);
        let damping = Damping::Rayleigh {
            h1: 0.05,
            w1: 10.0,
            h2: 0.05,
            w2: 20.0,
        };
        assert!(!damping.is_tangent_based());
        let c = damping.assemble_c(&m, &k);
        assert!(
            (*c.get(0, 0).unwrap_or(&0.0) - 1.0).abs() < 1e-9,
            "c00={}",
            *c.get(0, 0).unwrap_or(&0.0)
        );
        assert!(
            (*c.get(1, 1).unwrap_or(&0.0) - 2.0).abs() < 1e-9,
            "c11={}",
            *c.get(1, 1).unwrap_or(&0.0)
        );
    }

    fn quad(c: &SparseMat, x: &[f64], y: &[f64]) -> f64 {
        let mut s = 0.0;
        for i in 0..x.len() {
            for j in 0..y.len() {
                s += x[i] * *c.get(i, j).unwrap_or(&0.0) * y[j];
            }
        }
        s
    }

    #[test]
    fn test_modal_damping_reproduces_ratios() {
        // 質量正規化モード φᵀMφ=1 → φ_iᵀCφ_i = 2h_iω_i、φ_iᵀCφ_j = 0（直交）。
        let m = diag_csc(2, &[2.0, 3.0]);
        let phi1 = vec![1.0 / 2.0f64.sqrt(), 0.0];
        let phi2 = vec![0.0, 1.0 / 3.0f64.sqrt()];
        let d = Damping::Modal {
            modes: vec![
                ModalDampingMode {
                    omega: 10.0,
                    ratio: 0.05,
                    shape: phi1.clone(),
                },
                ModalDampingMode {
                    omega: 20.0,
                    ratio: 0.03,
                    shape: phi2.clone(),
                },
            ],
        };
        let c = d.assemble_c(&m, &m);
        assert!((quad(&c, &phi1, &phi1) - 2.0 * 0.05 * 10.0).abs() < 1e-9);
        assert!((quad(&c, &phi2, &phi2) - 2.0 * 0.03 * 20.0).abs() < 1e-9);
        assert!(
            quad(&c, &phi1, &phi2).abs() < 1e-9,
            "modes must be orthogonal"
        );
    }

    #[test]
    fn test_modal_constructor_from_eigen_shapes() {
        let m = diag_csc(1, &[1.0]);
        let d = Damping::modal(&[vec![1.0]], &[5.0], &[0.02]);
        let c = d.assemble_c(&m, &m);
        // φᵀCφ = 2·0.02·5 = 0.2、φ=1。
        assert!((*c.get(0, 0).unwrap_or(&0.0) - 0.2).abs() < 1e-9);
    }

    #[test]
    fn 正の対角成分に隠れた非正勾配だけを補正し微小な正勾配を維持する() {
        // 下層 k、上層 100 N/mm。等速並進で下層のみ、上階だけの運動で上層のみが変形。
        let k = |lower| {
            assemble_csc(
                2,
                vec![
                    Triplet {
                        row: 0,
                        col: 0,
                        val: lower + 100.,
                    },
                    Triplet {
                        row: 0,
                        col: 1,
                        val: -100.,
                    },
                    Triplet {
                        row: 1,
                        col: 0,
                        val: -100.,
                    },
                    Triplet {
                        row: 1,
                        col: 1,
                        val: 100.,
                    },
                ],
            )
        };
        let m = diag_csc(2, &[1., 1.]);
        let d = Damping::StiffnessProportional {
            h: 0.05,
            omega: 10.,
            basis: StiffnessKind::Tangent,
        };
        for (lower, expected) in [(-20., 0.0002), (0., 0.0002), (0.002, 0.00002), (20., 0.2)] {
            let c = d.assemble_c_tangent(&m, &k(lower), &k(200.), &[]).unwrap();
            assert!(
                (quad_form(&c, &[1., 1.]) - expected).abs() < 1e-12,
                "{lower} {}",
                quad_form(&c, &[1., 1.])
            );
            assert!((quad_form(&c, &[0., 1.]) - 1.).abs() < 1e-12);
        }
    }

    #[test]
    fn 斜めの軸ばねのゼロ勾配を補正し解放方向を維持する() {
        let m = diag_csc(3, &[1., 1., 1.]);
        let d = Damping::StiffnessProportional {
            h: 0.05,
            omega: 10.,
            basis: StiffnessKind::Tangent,
        };
        let tiny = diag_csc(3, &[1e-16, 1., 0.]);
        let c = d
            .assemble_c_tangent(&m, &tiny, &diag_csc(3, &[1., 1., 0.]), &[])
            .unwrap();
        assert!((quad_form(&c, &[1., 0., 0.]) - 1e-18).abs() < 1e-30);
        for deg in 0..90 {
            let (x, y) = (deg as f64).to_radians().sin_cos();
            let a = [x, y, 0.];
            let b = [-y, x, 0.];
            let k = |ka| {
                let mut t = Vec::new();
                for i in 0..3 {
                    for j in 0..3 {
                        t.push(Triplet {
                            row: i,
                            col: j,
                            val: ka * a[i] * a[j] + 40. * b[i] * b[j],
                        });
                    }
                }
                assemble_csc(3, t)
            };
            let c = d.assemble_c_tangent(&m, &k(0.), &k(300.), &[]).unwrap();
            assert!(
                (quad_form(&c, &a) - 0.0003).abs() < 1e-12,
                "{x} {y} {}",
                quad_form(&c, &a)
            );
            assert!((quad_form(&c, &b) - 0.4).abs() < 1e-12);
            assert_eq!(quad_form(&c, &[0., 0., 1.]), 0.);
        }
    }

    #[test]
    fn test_tangent_stiffness_constant_alpha1() {
        let m = diag_csc(2, &[1.0, 1.0]);
        let ke = diag_csc(2, &[1000.0, 2000.0]);
        let kt = diag_csc(2, &[500.0, 1000.0]);
        let d = Damping::StiffnessProportional {
            h: 0.05,
            omega: 10.0,
            basis: StiffnessKind::Tangent,
        };
        assert!(d.is_tangent_based());
        let c = d.assemble_c_tangent(&m, &kt, &ke, &[1.0, 0.0]).unwrap();
        let a1 = 2.0 * 0.05 / 10.0;
        assert!((*c.get(0, 0).unwrap_or(&0.0) - a1 * 500.0).abs() < 1e-9);
        assert!((*c.get(1, 1).unwrap_or(&0.0) - a1 * 1000.0).abs() < 1e-9);
    }

    #[test]
    fn test_tangent_stiffness_constant_h1() {
        let m = diag_csc(2, &[1.0, 1.0]);
        let ke = diag_csc(2, &[1000.0, 2000.0]);
        let kt = diag_csc(2, &[250.0, 500.0]);
        let d = Damping::StiffnessProportional {
            basis: StiffnessKind::TangentConstantH,
            h: 0.05,
            omega: 10.0,
        };
        assert!(d.is_tangent_based());
        let u = vec![1.0, 0.0];
        // uᵀKt u=250, uᵀKe u=1000 → ω1=10·√0.25=5。C=2·0.05/5·Kt=0.02·Kt。
        let c = d.assemble_c_tangent(&m, &kt, &ke, &u).unwrap();
        assert!((*c.get(0, 0).unwrap_or(&0.0) - 0.02 * 250.0).abs() < 1e-9);
    }
}
