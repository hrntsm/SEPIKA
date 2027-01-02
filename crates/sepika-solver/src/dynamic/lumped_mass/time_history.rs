//! 質点系（串団子）時刻歴応答（せん断型多質点系、構造力学）。
//!
//! 各層トリリニアの最大点指向型履歴で、Newmark-β 法・Newton-Raphson により
//! 非線形時刻歴応答を解く。減衰は初期または瞬間剛性比例。
//!
//! - [`StickResponse`] — 質点系（せん断型）時刻歴応答解析の結果。
//! - [`StickDirPeaks`] — 層ピークの方向内訳（X / Y / 45°）。
//! - [`lumped_mass_time_history`] — 質点系モデルの非線形時刻歴応答解析。

use super::model::{LumpedMassModel, StoryTrilinear};
use crate::common::newton::NewtonCriteria;
use crate::dynamic::damping::StiffnessDamping;
use crate::dynamic::timehistory::{gap::GapCheck, NewmarkCoeffs, NewmarkMethod};
use sepika_material::{HysteresisMaterial, HysteresisRule, UniaxialMaterial};

/// 層ピークの方向内訳（下層→上層）。長さは層数。
///
/// - **X / Y**: 剛心位置の並進成分の時刻歴最大絶対値
/// - **45°**: 単位ベクトル `(1,1)/√2` と `(1,−1)/√2`（135°）への投影絶対値の大きい方
///
/// 水平合成 √(vx²+vy²) の最大は [`StickResponse::story_peak_drift`] 等に入れる。
#[derive(Clone, Debug, Default, serde::Serialize, serde::Deserialize)]
pub struct StickDirPeaks {
    #[serde(default)]
    pub x: Vec<f64>,
    #[serde(default)]
    pub y: Vec<f64>,
    #[serde(default)]
    pub deg45: Vec<f64>,
}

impl StickDirPeaks {
    pub fn zeros(n: usize) -> Self {
        Self {
            x: vec![0.0; n],
            y: vec![0.0; n],
            deg45: vec![0.0; n],
        }
    }

    /// 方向内訳があるなら真。
    pub fn has_values(&self) -> bool {
        !self.x.is_empty()
    }

    /// `(vx, vy)` の X / Y / 45° ピークを更新し、水平合成 √(vx²+vy²) を返す。
    pub(crate) fn accumulate(&mut self, i: usize, vx: f64, vy: f64) -> f64 {
        self.x[i] = self.x[i].max(vx.abs());
        self.y[i] = self.y[i].max(vy.abs());
        let s = std::f64::consts::FRAC_1_SQRT_2;
        let p45 = ((vx + vy) * s).abs();
        let p135 = ((vx - vy) * s).abs();
        self.deg45[i] = self.deg45[i].max(p45).max(p135);
        (vx * vx + vy * vy).sqrt()
    }

    /// 層ごとに X・Y の大きい方を採った代表値。
    ///
    /// 45° 成分は採らない。
    pub(crate) fn story_max(&self) -> Vec<f64> {
        self.x
            .iter()
            .zip(self.y.iter())
            .map(|(x, y)| x.max(*y))
            .collect()
    }
}

/// 層間ピークから方向別塑性率を作る。解析しない方向の等価降伏変位は `+∞` で μ=0。
/// 45° の等価降伏変位は軸平行の降伏矩形に沿う斜め距離 `√2 · min(dyx, dyy)`。
pub(crate) fn dir_ductility(drift: &StickDirPeaks, dyx: &[f64], dyy: &[f64]) -> StickDirPeaks {
    let n = drift.x.len();
    let mut out = StickDirPeaks::zeros(n);
    for i in 0..n {
        let dx_yield = dyx.get(i).copied().unwrap_or(f64::INFINITY);
        let dy_yield = dyy.get(i).copied().unwrap_or(f64::INFINITY);
        out.x[i] = drift.x[i] / dx_yield;
        out.y[i] = drift.y[i] / dy_yield;
        let dy_45 = std::f64::consts::SQRT_2 * dx_yield.min(dy_yield);
        out.deg45[i] = drift.deg45[i] / dy_45;
    }
    out
}

/// 質点系（せん断型）時刻歴応答解析の結果。
#[derive(Clone, Debug, Default, serde::Serialize, serde::Deserialize)]
pub struct StickResponse {
    /// 初期剛性に対する各次減衰比。1 次から表示次数まで、1 が 100 %。
    pub initial_modal_damping: Vec<f64>,
    /// 時刻列と同順の系全体のエネルギー。未収束ステップを含む解析は空。
    pub energy: Vec<super::EnergySample>,
    /// X・Y 順、各方向は下層から。平面では加振直交方向を空とする。
    pub directional: [Vec<super::StoryResponse>; 2],
    /// 曲げせん断型の比較用・全層間変位基準の等価層塑性率。未同定時は None。
    pub total_ductility_dir: Option<StickDirPeaks>,
    pub story_total_ductility: Option<Vec<f64>>,
    /// 時刻列 `[s]`。
    pub time: Vec<f64>,
    /// 最上階（頂部）質点の加振方向変位時刻歴 `[mm]`（質量重心）。
    pub roof_disp: Vec<f64>,
    /// 各層の最大層間変形 `[mm]`（下層→上層）。水平合成 √(δx²+δy²) の時刻歴最大。
    pub story_peak_drift: Vec<f64>,
    /// 各層の最大層せん断力 `[N]`。水平合成 √(Qx²+Qy²) の時刻歴最大。
    pub story_peak_shear: Vec<f64>,
    /// 各層の等価層塑性率。非線形ばねの最大変形を第2折点変位で除した `max(μx, μy)`。
    pub story_ductility: Vec<f64>,
    /// Newton 反復が上限（[`STICK_NEWTON`]）内に収束しなかった時刻ステップ数。
    pub non_converged_steps: usize,
    /// 減衰力の切替で釣合い残差がゼロを飛び越えた最初のステップ（初期点は 0）。
    #[serde(default)]
    pub first_damping_gap_step: Option<usize>,
    /// 各時刻の層変位 [Ux, Uy, θz]（下層→上層）。3D 再生と 2D の加力方向変位に使う。
    #[serde(default)]
    pub floor_disp: Vec<Vec<[f64; 3]>>,
    /// 層間変形の方向内訳 `[mm]`。
    #[serde(default)]
    pub drift_dir: StickDirPeaks,
    /// 層せん断の方向内訳 `[N]`。
    #[serde(default)]
    pub shear_dir: StickDirPeaks,
    /// 塑性率の方向内訳。
    #[serde(default)]
    pub ductility_dir: StickDirPeaks,
    /// 各時刻・各階の曲げ回転 [θx, θy] `[rad]`。せん断型では空。
    pub bending_rotations: Vec<Vec<[f64; 2]>>,
}

impl StickResponse {
    pub fn damping_gap_message(&self) -> Option<String> {
        let step = self.first_damping_gap_step?;
        let time_s = self.time.get(step)?;
        Some(format!(
            "step {step}・時刻 {time_s} s　{}",
            crate::dynamic::timehistory::gap::GAP_MESSAGE
        ))
    }

    pub(crate) fn empty(n: usize) -> Self {
        Self {
            story_peak_drift: vec![0.0; n],
            story_peak_shear: vec![0.0; n],
            story_ductility: vec![0.0; n],
            drift_dir: StickDirPeaks::zeros(n),
            shear_dir: StickDirPeaks::zeros(n),
            ductility_dir: StickDirPeaks::zeros(n),
            ..Self::default()
        }
    }

    pub(super) fn with_initial_frame(
        lm: &LumpedMassModel,
        sample_count: usize,
        modal: &super::LumpedMassModal,
        h: f64,
    ) -> Self {
        let n = lm.stories.len();
        let alpha =
            crate::dynamic::damping::stiffness_proportional_coefficient(h, modal.omega2[0].sqrt());
        let mut out = Self {
            initial_modal_damping: modal
                .omega2
                .iter()
                .map(|w2| 0.5 * alpha * w2.sqrt())
                .collect(),
            energy: Vec::with_capacity(sample_count),
            directional: std::array::from_fn(|axis| {
                if lm.is_spatial() || axis == lm.dir.horizontal_index() {
                    (0..n)
                        .map(|_| super::StoryResponse::initial(sample_count))
                        .collect()
                } else {
                    Vec::new()
                }
            }),
            time: Vec::with_capacity(sample_count),
            roof_disp: Vec::with_capacity(sample_count),
            floor_disp: Vec::with_capacity(sample_count),
            ..Self::empty(n)
        };
        out.time.push(0.0);
        out.energy.push(super::EnergySample {
            elastic_n_mm: Some(0.),
            ..Default::default()
        });
        out.roof_disp.push(0.0);
        out.floor_disp.push(vec![[0.0; 3]; n]);
        out
    }

    pub(super) fn record_story_peaks(&mut self, i: usize, [dx, dy]: [f64; 2], [qx, qy]: [f64; 2]) {
        for (rows, (drift, shear)) in self.directional.iter_mut().zip([(dx, qx), (dy, qy)]) {
            if let Some(row) = rows.get_mut(i) {
                row.start_sample(drift, shear);
            }
        }
        self.story_peak_drift[i] =
            self.story_peak_drift[i].max(self.drift_dir.accumulate(i, dx, dy));
        self.story_peak_shear[i] =
            self.story_peak_shear[i].max(self.shear_dir.accumulate(i, qx, qy));
    }

    pub(super) fn set_ductility(&mut self, ductility: StickDirPeaks) {
        self.story_ductility = ductility.story_max();
        self.ductility_dir = ductility;
    }

    /// 等価層塑性率の最大値（X、Y、45°、全体）。記録が空の成分は 0。
    pub fn ductility_peaks(&self) -> (f64, f64, f64, f64) {
        let peak = |values: &[f64]| values.iter().copied().fold(0.0, f64::max);
        (
            peak(&self.ductility_dir.x),
            peak(&self.ductility_dir.y),
            peak(&self.ductility_dir.deg45),
            peak(&self.story_ductility),
        )
    }

    /// 頂部（最上階質量重心）の方向別最大変位 `[mm]`。
    pub fn roof_dir_peaks(&self) -> (f64, f64, f64, f64) {
        let mut p = StickDirPeaks::zeros(1);
        let mut max = 0.0_f64;
        let mut any = false;
        for frame in &self.floor_disp {
            if let Some(u) = frame.last() {
                any = true;
                max = max.max(p.accumulate(0, u[0], u[1]));
            }
        }
        if any {
            (p.x[0], p.y[0], p.deg45[0], max)
        } else {
            let r = self.roof_disp.iter().fold(0.0f64, |m, v| m.max(v.abs()));
            (0.0, 0.0, 0.0, r)
        }
    }
}

/// 各時刻ステップの Newton 反復の収束規約。
pub const STICK_NEWTON: NewtonCriteria = NewtonCriteria::new(30, 1e-6);

/// 三重対角系 `A·x=b` を Thomas 法で解く（`a`=下副対角, `b_diag`=主対角, `c`=上副対角）。
pub(crate) fn solve_tridiagonal(a: &[f64], b_diag: &[f64], c: &[f64], d: &[f64]) -> Vec<f64> {
    let n = b_diag.len();
    if n == 0 {
        return Vec::new();
    }
    let mut cp = vec![0.0; n];
    let mut dp = vec![0.0; n];
    cp[0] = c[0] / b_diag[0];
    dp[0] = d[0] / b_diag[0];
    for i in 1..n {
        let m = b_diag[i] - a[i] * cp[i - 1];
        let m = if m.abs() < 1e-30 { 1e-30 } else { m };
        cp[i] = c[i] / m;
        dp[i] = (d[i] - a[i] * dp[i - 1]) / m;
    }
    let mut x = vec![0.0; n];
    x[n - 1] = dp[n - 1];
    for i in (0..n - 1).rev() {
        x[i] = dp[i] - cp[i] * x[i + 1];
    }
    x
}

/// 初期剛性の三重対角せん断系の 1 次固有円振動数 ω1 を逆反復で求める。
/// `m`=質量, `k`=各層初期剛性（`k[i]`=層 i の K1）。
pub(crate) fn fundamental_omega(m: &[f64], k: &[f64]) -> f64 {
    let n = m.len();
    if n == 0 {
        return 0.0;
    }
    let mut diag = vec![0.0; n];
    let mut lower = vec![0.0; n];
    let mut upper = vec![0.0; n];
    for i in 0..n {
        [lower[i], diag[i], upper[i]] = super::shear_stiffness_row(k, i);
    }
    let mut x = vec![1.0; n];
    let mut omega2 = 0.0;
    for _ in 0..50 {
        let b: Vec<f64> = (0..n).map(|i| m[i] * x[i]).collect();
        let y = solve_tridiagonal(&lower, &diag, &upper, &b);
        let ynorm: f64 = (0..n).map(|i| m[i] * y[i] * y[i]).sum::<f64>().sqrt();
        if ynorm < 1e-30 {
            break;
        }
        let xn: Vec<f64> = y.iter().map(|v| v / ynorm).collect();
        let kx_diag = tridiag_stiffness_matvec(k, &xn, 1.0);
        let num: f64 = (0..n).map(|i| xn[i] * kx_diag[i]).sum();
        let den: f64 = (0..n).map(|i| m[i] * xn[i] * xn[i]).sum();
        omega2 = if den > 0.0 { num / den } else { 0.0 };
        x = xn;
    }
    omega2.max(0.0).sqrt()
}

/// 層のトリリニア骨格から最大点指向型（Clough 系トリリニア）の履歴材料を作る。
pub(crate) fn story_spring(sk: &StoryTrilinear) -> HysteresisMaterial {
    HysteresisMaterial::new(HysteresisRule::MaxPointOriented {
        crack: (sk.q1, sk.d1),
        yield_point: (sk.q2, sk.d2),
        ultimate: (sk.q3, sk.d3),
    })
}

/// せん断型の時刻歴（平均加速度法）。地動加速度 [mm/s²]、刻み \[s\]。減衰比だけの指定は初期剛性比例。
pub fn lumped_mass_time_history(
    lm: &LumpedMassModel,
    accel: &[f64],
    dt: f64,
    damping: impl Into<StiffnessDamping>,
) -> Result<StickResponse, sepika_math::solver::SolveError> {
    if lm.model_type != super::model::LumpedMassType::EquivalentShear {
        return Err(sepika_math::solver::SolveError::InvalidInput(
            "せん断型時刻歴にはせん断型の質点系を指定してください".into(),
        ));
    }
    lumped_mass_response_with_modes(lm, 1, accel, dt, NewmarkMethod::Average, damping)
        .map(|(_, response)| response)
}

/// 地動加速度 [mm/s²] と刻み \[s\] から時刻歴と減衰算定に使う固有モード（最低1次）を返す。
pub fn lumped_mass_response_with_modes(
    lm: &LumpedMassModel,
    n_modes: usize,
    accel: &[f64],
    dt: f64,
    method: NewmarkMethod,
    damping: impl Into<StiffnessDamping>,
) -> Result<(super::LumpedMassModal, StickResponse), sepika_math::solver::SolveError> {
    let damping = damping.into();
    if !damping.h.is_finite() || damping.h < 0.0 {
        return Err(sepika_math::solver::SolveError::InvalidInput(
            "質点系の減衰比には 0 以上の有限値を指定してください".into(),
        ));
    }
    let n_modes = n_modes.max(1);
    if lm
        .stories
        .iter()
        .any(|s| !s.height.is_finite() || s.height <= 0.0)
    {
        return Err(sepika_math::solver::SolveError::InvalidInput(
            "質点系の層間変形角・転倒モーメントには正の有限な階高が必要です。".into(),
        ));
    }
    if lm.model_type == super::model::LumpedMassType::EquivalentBendingShear {
        return super::bending::response_with_modes(lm, n_modes, accel, dt, method, damping);
    }
    let n = lm.stories.len();
    if n == 0 || !dt.is_finite() || dt <= 0.0 || accel.is_empty() {
        return Ok((
            super::lumped_mass_eigen(lm, n_modes)?,
            StickResponse::empty(n),
        ));
    }
    if lm.dim == super::StickDim::Spatial {
        return super::spatial::response_with_modes(lm, n_modes, accel, dt, method, damping);
    }
    let modal = super::lumped_mass_eigen(lm, n_modes)?;
    let mass: Vec<_> = lm.stories.iter().map(|s| s.mass).collect();
    let k_init: Vec<f64> = lm.stories.iter().map(|s| s.skeleton.k1.max(1e-9)).collect();
    let mut springs: Vec<HysteresisMaterial> = lm
        .stories
        .iter()
        .map(|s| story_spring(&s.skeleton))
        .collect();

    let omega1 = super::eigen::damping_omega(lm, &modal);
    let mode = &modal.shapes[0];

    let newmark = NewmarkCoeffs::new(&method.config(), dt);
    let axis = lm.dir.horizontal_index();

    let mut u = vec![0.0; n];
    let mut v = vec![0.0; n];
    let mut a = vec![-accel[0]; n];

    let mut out = StickResponse::with_initial_frame(lm, accel.len(), &modal, damping.h);
    let mut work = super::energy::Work::new(mass.iter().map(|m| -m * accel[0]).collect());
    let drift = |u: &[f64], i: usize| if i == 0 { u[0] } else { u[i] - u[i - 1] };
    let mut peak_force_scale = 0.0_f64;
    let mut linear = if !lm.nonlinear && lm.stories.iter().all(|s| s.skeleton.is_linear_spring()) {
        Some(super::linear::Linear::<2>::new(
            n,
            |i, j| if i == j { mass[i] } else { 0. },
            |i, j| super::shear_stiffness_row(&k_init, i)[1 + j - i],
            dt,
            method,
            damping.h,
            omega1,
        )?)
    } else {
        None
    };
    let mut p = vec![0.; n];

    for (step, &ag) in accel.iter().enumerate().skip(1) {
        for (p, m) in p.iter_mut().zip(&mass) {
            *p = -m * ag;
        }
        if let Some(solver) = &mut linear {
            solver.advance(
                [&mut u, &mut v, &mut a],
                &p,
                step,
                &mut peak_force_scale,
                &mut work,
                &mut out,
            )?;
        } else {
            let u_prev = &u;
            let v_prev = &v;
            let a_prev = &a;
            let mut u_tr = u.clone();
            let mut step_converged = false;

            let mut gap: Option<GapCheck> = None;
            let mut iterations = STICK_NEWTON.iters();
            let mut saved = None;
            while iterations.next().is_some() || gap.is_some() {
                let mut q = vec![0.0; n];
                let mut kt = vec![0.0; n];
                for i in 0..n {
                    let (qi, ki) = springs[i].trial(drift(&u_tr, i));
                    q[i] = qi;
                    kt[i] = ki;
                }
                let mut f_int = vec![0.0; n];
                for i in 0..n {
                    let q_above = if i + 1 < n { q[i + 1] } else { 0.0 };
                    f_int[i] = q[i] - q_above;
                }
                let (a_tr, v_tr) = newmark.update_kinematics(u_prev, v_prev, a_prev, &u_tr);
                let (k_damp, a1) = damping.resolve(omega1, &k_init, &kt, |k| {
                    k.iter()
                        .enumerate()
                        .map(|(i, ki)| ki * drift(mode, i).powi(2))
                        .sum()
                });
                let mut k_damp = std::borrow::Cow::Borrowed(k_damp.as_slice());
                if !damping.basis.is_initial() {
                    for (i, &tangent) in kt.iter().enumerate() {
                        if let Some(delta) = crate::dynamic::damping::stiffness_delta(tangent) {
                            k_damp.to_mut()[i] += delta;
                        }
                    }
                }
                let cv = tridiag_stiffness_matvec(&k_damp, &v_tr, a1);
                let ma: Vec<_> = mass.iter().zip(&a_tr).map(|(m, a)| m * a).collect();
                let r = super::dynamic_residual(&p, &ma, &cv, &f_int);
                if let Some(check) = &mut gap {
                    if let Some(found) = check.observe(&mut u_tr, &r, &cv) {
                        if found {
                            out.first_damping_gap_step = Some(step);
                        }
                        break;
                    }
                    continue;
                }
                let (balanced, tolerance) =
                    super::check_residual(&r, &p, &ma, &cv, &mut peak_force_scale, step, dt)?;
                if balanced {
                    work.record(
                        &mut out,
                        super::energy::Step {
                            previous: u_prev,
                            displacement: &u_tr,
                            input: &p,
                            damping: &cv,
                            restoring: &f_int,
                            kinetic_n_mm: super::energy::kinetic_diagonal(&mass, &v_tr),
                        },
                        springs.iter(),
                    )?;
                    step_converged = true;
                    break;
                }
                let (low, diag, up) =
                    effective_tridiagonal(&mass, &kt, &k_damp, a1, newmark.c1, newmark.c2);
                let du = solve_tridiagonal(&low, &diag, &up, &r);
                if iterations.is_empty()
                    && !damping.basis.is_initial()
                    && out.first_damping_gap_step.is_none()
                {
                    gap = GapCheck::new(&u_tr, &du, &r, &cv, tolerance);
                }
                for i in 0..n {
                    u_tr[i] += du[i];
                }
                if gap.is_some() {
                    saved = Some((u_tr.clone(), springs.clone()));
                }
            }

            if let Some(state) = saved {
                (u_tr, springs) = state;
            }
            if !step_converged {
                out.energy.clear();
                out.non_converged_steps += 1;
            }
            for s in springs.iter_mut() {
                s.commit();
            }
            (a, v) = newmark.update_kinematics(u_prev, v_prev, a_prev, &u_tr);
            u = u_tr;
        }

        let mut frame = vec![[0.0; 3]; n];
        for (i, slot) in frame.iter_mut().enumerate() {
            let d_signed = drift(&u, i);
            let qi = if linear.is_some() {
                k_init[i] * d_signed
            } else {
                springs[i].probe(d_signed).0
            };
            let mut delta = [0.0; 2];
            let mut shear = [0.0; 2];
            delta[axis] = d_signed;
            shear[axis] = qi;
            out.record_story_peaks(i, delta, shear);
            slot[axis] = u[i];
        }
        out.record_frame(lm, step as f64 * dt, frame, &v, &a, ag)?;
    }

    let mut yield_drifts = [Vec::new(), Vec::new()];
    yield_drifts[axis] = lm.stories.iter().map(|s| s.skeleton.d2).collect();
    out.set_ductility(dir_ductility(
        &out.drift_dir,
        &yield_drifts[0],
        &yield_drifts[1],
    ));
    Ok((modal, out))
}

/// せん断型三重対角 `(scale·K)·x` を直接計算する。
fn tridiag_stiffness_matvec(kt: &[f64], x: &[f64], scale: f64) -> Vec<f64> {
    let n = kt.len();
    let mut y = vec![0.0; n];
    for i in 0..n {
        let [lower, diag, upper] = super::shear_stiffness_row(kt, i);
        let mut s = diag * x[i];
        if i > 0 {
            s += lower * x[i - 1];
        }
        if i + 1 < n {
            s += upper * x[i + 1];
        }
        y[i] = scale * s;
    }
    y
}

/// 有効接線 `Keff = c1·M + c2·C + K_t` の三重対角成分（下・主・上）。
/// 反復用の剛性下限を減衰力には適用しない。
fn effective_tridiagonal(
    mass: &[f64],
    kt: &[f64],
    k_damp: &[f64],
    a1: f64,
    c1: f64,
    c2: f64,
) -> (Vec<f64>, Vec<f64>, Vec<f64>) {
    let n = kt.len();
    let mut low = vec![0.0; n];
    let mut diag = vec![0.0; n];
    let mut up = vec![0.0; n];
    let cd = c2 * a1;
    for i in 0..n {
        let ki = kt[i].max(1e-6);
        let above = kt.get(i + 1).map_or(0.0, |k| k.max(1e-6));
        let [l, d, u] = super::shear_row(i, ki, above);
        let [dl, dd, du] = super::shear_stiffness_row(k_damp, i);
        low[i] = l + cd * dl;
        diag[i] = c1 * mass[i] + d + cd * dd;
        up[i] = u + cd * du;
    }
    (low, diag, up)
}

#[cfg(test)]
mod damping_tests {
    use super::*;

    #[test]
    fn three_story_stiffness_includes_the_base_and_ends_at_the_roof() {
        let k = [10.0, 20.0, 40.0];
        let (lower, diag, upper) =
            effective_tridiagonal(&[1.0; 3], &k, &[1.0, 2.0, 3.0], 0.5, 2.0, 2.0);
        assert_eq!(lower, [0.0, -22.0, -43.0]);
        assert_eq!(diag, [35.0, 67.0, 45.0]);
        assert_eq!(upper, [-22.0, -43.0, 0.0]);
        assert_eq!(
            tridiag_stiffness_matvec(&k, &[1.0, 3.0, 6.0], 1.0),
            [-30.0, -80.0, 120.0]
        );
    }

    #[test]
    fn test_effective_tridiagonal_damping_uses_initial_stiffness() {
        let mass = [2.0];
        let kt = [1.0];
        let k_init = [100.0];
        let (a1, c1, c2) = (0.1, 4.0, 2.0);

        let (_low, diag, _up) = effective_tridiagonal(&mass, &kt, &k_init, a1, c1, c2);
        // 慣性8・接線1・初期剛性比例減衰20の合計は29。
        assert!((diag[0] - 29.0).abs() < 1e-12, "diag={}", diag[0]);
    }

    #[test]
    fn test_damping_force_matvec_scales_stiffness() {
        let k = [1.0, 1.0];
        let v = [1.0, 0.0];
        let a1 = 0.5;
        let cv = tridiag_stiffness_matvec(&k, &v, a1);
        // 行0: a1·((1+1)·1 − 1·0) = 0.5·2 = 1.0、行1: a1·(−1·1) = −0.5。
        assert!((cv[0] - 1.0).abs() < 1e-12 && (cv[1] + 0.5).abs() < 1e-12);
    }
}

#[cfg(test)]
mod dir_peaks_tests {
    use super::{dir_ductility, StickDirPeaks};

    #[test]
    fn accumulate_splits_xy_diagonal_and_resultant() {
        let mut p = StickDirPeaks::zeros(1);
        let max = p.accumulate(0, 3.0, 4.0);
        assert!((max - 5.0).abs() < 1e-12);
        assert!((p.x[0] - 3.0).abs() < 1e-12);
        assert!((p.y[0] - 4.0).abs() < 1e-12);
        let want45 = 7.0 * std::f64::consts::FRAC_1_SQRT_2;
        assert!((p.deg45[0] - want45).abs() < 1e-12);
        let mu = dir_ductility(&p, &[1.0], &[1.0]);
        assert!((mu.x[0] - 3.0).abs() < 1e-12);
        assert!((mu.y[0] - 4.0).abs() < 1e-12);
        // δ45 / (√2 · min 等価降伏変位) = (7/√2) / √2 = 3.5。
        assert!((mu.deg45[0] - 3.5).abs() < 1e-12);
        let mut q = StickDirPeaks::zeros(1);
        q.accumulate(0, 3.0, -4.0);
        assert!((q.deg45[0] - want45).abs() < 1e-12);
    }
}
