//! 弾性初期剛性・同定上限点・単調載荷仕事を保存する等価トリリニア。

use super::StoryTrilinear;

/// C は両折点と第3剛性を同時同定。B は第3剛性を先に決定する。
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum StoryFitMethod {
    #[default]
    Joint,
    /// 割線剛性比 (0, 1) で第1折点を指定。None は両折点を探索。
    FixedThird {
        third: ThirdStiffness,
        secant_ratio: Option<f64>,
    },
}

/// B 方式の第3剛性。区間指定時は両端の割線勾配を使う。
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum ThirdStiffness {
    /// 初期剛性に対する比 [0, 1)。
    Ratio(f64),
    /// 同定上限変位に対する終端側の区間幅の比 [0.1, 1]。
    EndFraction(f64),
    /// 層・方向別の指定区間を使用。未指定なら失敗。
    StoryInterval,
}

/// 変位は mm、剛性は N/mm。曲げせん断型ではせん断ばねの変位を使う。
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct StoryFitOptions {
    pub initial_stiffness: f64,
    pub identification_limit: f64,
    pub method: StoryFitMethod,
    /// StoryInterval の第3剛性算定用 [開始変位, 終了変位]。
    pub manual_interval: Option<[f64; 2]>,
}

/// 採用した等価骨格と同定上限までの規格化誤差。
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct StoryFit {
    pub skeleton: StoryTrilinear,
    pub options: StoryFitOptions,
    pub normalized_rmse: f64,
    pub normalized_absolute_area: f64,
    /// 採用点を含む競合候補の第2折点変位範囲 [mm]。信頼区間ではない。
    pub yield_range_mm: [f64; 2],
    /// 競合候補または探索の精細化による変動が大きく、塑性率を過小評価し得る。
    pub unstable_yield: bool,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum StoryFitError {
    InvalidInput,
    InitialStiffnessMismatch,
    IdentificationLimitNotReached,
    StrengthDegradation,
    FirstBreakpointNotIdentified,
    DegenerateArea,
    InvalidThirdStiffness,
    NoEqualAreaSolution,
    PoorApproximation,
}

impl std::fmt::Display for StoryFitError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(match self {
            Self::InvalidInput => "骨格の入力・初期剛性・評価区間が不正",
            Self::InitialStiffnessMismatch => {
                "元骨格が固定初期直線を上回ります。初期状態・水平力分布・代表位置を確認してください"
            }
            Self::IdentificationLimitNotReached => "元増分解析の同定上限へ未到達",
            Self::StrengthDegradation => "耐力低下があり剛性低下型骨格の適用範囲外",
            Self::FirstBreakpointNotIdentified => "第1折点の割線交点が未同定",
            Self::DegenerateArea => "弾性または二折線相当のため独立した二つの折点を同定できません",
            Self::InvalidThirdStiffness => {
                "第3剛性または算定区間が不正です。区間幅は同定上限変位の10%以上が必要です"
            }
            Self::NoEqualAreaSolution => {
                "折点・剛性の順序と第3区間幅を満たす等面積解が探索範囲にありません"
            }
            Self::PoorApproximation => "採用候補の骨格全体の近似誤差が過大",
        })
    }
}

impl std::error::Error for StoryFitError {}

const DIVISIONS: usize = 1000;
const MIN_INTERVAL: f64 = 0.1;
const MAX_RMSE: f64 = 0.05;
const COMPETING_ERROR: f64 = 0.001;
const YIELD_STABILITY: f64 = 0.05;
const TOL: f64 = 1.0e-10;

type Point = (f64, f64);

#[derive(Clone, Copy)]
struct Candidate {
    x: f64,
    y: f64,
    q: f64,
    error: f64,
}

struct Curve {
    points: Vec<Point>,
    k: f64,
    twice_area: f64,
}

impl Curve {
    fn new(curve: &[Point], options: StoryFitOptions) -> Result<(Self, f64), StoryFitError> {
        use StoryFitError as E;
        let df = options.identification_limit;
        let k0 = options.initial_stiffness;
        if [df, k0].iter().any(|x| !x.is_finite() || *x <= 0.0) {
            return Err(E::InvalidInput);
        }
        let mut raw = vec![(0.0, 0.0)];
        for &(d, q) in curve {
            let (a, b) = *raw.last().unwrap();
            if !d.is_finite() || !q.is_finite() || q < 0.0 {
                return Err(E::InvalidInput);
            }
            if (d, q) == (a, b) {
                continue;
            }
            if d <= a {
                return Err(E::InvalidInput);
            }
            if q < b {
                return Err(E::StrengthDegradation);
            }
            if d >= df {
                raw.push((
                    df,
                    if d == df {
                        q
                    } else {
                        b + (q - b) * ((df - a) / (d - a))
                    },
                ));
                break;
            }
            raw.push((d, q));
        }
        let &(d, qref) = raw.last().unwrap();
        if d < df {
            return Err(E::IdentificationLimitNotReached);
        }
        let k = k0 * df / qref;
        if !k.is_finite() || k <= 0.0 {
            return Err(E::InvalidInput);
        }
        for (x, y) in &mut raw {
            *x /= df;
            *y /= qref;
            if *y - k * *x > TOL {
                return Err(E::InitialStiffnessMismatch);
            }
        }
        let twice_area: f64 = raw
            .windows(2)
            .map(|w| (w[1].0 - w[0].0) * (w[1].1 + w[0].1))
            .sum();
        if k - 1.0 <= TOL || k - twice_area <= TOL || twice_area - 1.0 <= TOL {
            return Err(E::DegenerateArea);
        }
        let z = (twice_area - 1.0) / (k - 1.0);
        let after = (1.0 - k * z) / (1.0 - z);
        if after >= -TOL
            && raw
                .iter()
                .all(|&(x, y)| (y - (k * x).min(1.0 - after * (1.0 - x))).abs() <= TOL)
        {
            return Err(E::DegenerateArea);
        }
        Ok((
            Self {
                points: raw,
                k,
                twice_area,
            },
            qref,
        ))
    }

    fn third(&self, third: ThirdStiffness, options: StoryFitOptions) -> Result<f64, StoryFitError> {
        let invalid = StoryFitError::InvalidThirdStiffness;
        if let ThirdStiffness::Ratio(r) = third {
            if !(0.0..1.0).contains(&r) {
                return Err(invalid);
            }
            return Ok(r * self.k);
        }
        let [a, b] = if let ThirdStiffness::EndFraction(width) = third {
            [1.0 - width, 1.0]
        } else {
            options
                .manual_interval
                .ok_or(invalid)?
                .map(|v| v / options.identification_limit)
        };
        if !(a >= 0.0 && b <= 1.0 && b - a >= MIN_INTERVAL - TOL) {
            return Err(invalid);
        }
        let ordinate = |x: f64| {
            let i = self.points.partition_point(|p| p.0 < x).max(1);
            let (u, v) = self.points[i - 1];
            let (w, z) = self.points[i];
            v + (z - v) * ((x - u) / (w - u))
        };
        let slope = (ordinate(b) - ordinate(a)) / (b - a);
        if !(0.0..self.k).contains(&slope) {
            return Err(invalid);
        }
        Ok(slope)
    }

    fn secant(&self, alpha: f64) -> Result<f64, StoryFitError> {
        if !(alpha > 0.0 && alpha < 1.0) {
            return Err(StoryFitError::InvalidInput);
        }
        for w in self.points.windows(2) {
            let [(x, q), (y, r)] = [w[0], w[1]];
            let left = q - alpha * self.k * x;
            let right = r - alpha * self.k * y;
            if x > 0.0 && left >= 0.0 && right <= 0.0 {
                return Ok(alpha
                    * if left == right {
                        x
                    } else {
                        x + (y - x) * left / (left - right)
                    });
            }
        }
        Err(StoryFitError::FirstBreakpointNotIdentified)
    }

    fn candidate(&self, x: f64, y: f64) -> Option<Candidate> {
        if !(x > TOL && y - x > TOL && y <= 1.0 - MIN_INTERVAL + TOL) {
            return None;
        }
        let q1 = self.k * x;
        let q = (self.twice_area - q1 * y - (1.0 - y)) / (1.0 - x);
        if q > 1.0 + TOL {
            return None;
        }
        let q = q.min(1.0);
        let k2 = (q - q1) / (y - x);
        let k3 = (1.0 - q) / (1.0 - y);
        (self.k > k2 + TOL && k2 > k3 + TOL).then_some(Candidate {
            x,
            y,
            q,
            error: 0.0,
        })
    }

    // 元曲線と近似骨格の節点の和集合で分割し、残差が符号反転する区間では絶対面積を分ける。
    fn errors(&self, c: Candidate) -> (f64, f64) {
        let (mut squared, mut absolute) = (0.0, 0.0);
        let (mut last, mut r) = (0.0, 0.0_f64);
        for w in self.points.windows(2) {
            let [(a, u), (b, v)] = [w[0], w[1]];
            for t in [c.x, c.y, b] {
                if t <= last || t > b {
                    continue;
                }
                let fit = if t <= c.x {
                    self.k * t
                } else if t <= c.y {
                    c.q + (self.k * c.x - c.q) * (c.y - t) / (c.y - c.x)
                } else {
                    1.0 - (1.0 - c.q) * (1.0 - t) / (1.0 - c.y)
                };
                let s = fit - (u + (v - u) * ((t - a) / (b - a)));
                let h = t - last;
                squared += h * (r * r + r * s + s * s) / 3.0;
                absolute += 0.5
                    * h
                    * if r * s < 0.0 {
                        (r * r + s * s) / (r.abs() + s.abs())
                    } else {
                        (r + s).abs()
                    };
                last = t;
                r = s;
            }
        }
        (squared.sqrt(), absolute)
    }

    // 格子上で ∫Q² と各折点より右の ∫(t-x)Q(t)dt を共有し、全候補での元曲線の再走査を避ける。
    fn grid_integrals(&self) -> (f64, Vec<f64>) {
        let mut arm = vec![0.0; DIVISIONS + 1];
        let (mut area, mut first, mut square) = (0.0, 0.0, 0.0);
        let mut j = self.points.len() - 1;
        let (mut b, mut v) = self.points[j];
        for i in (0..DIVISIONS).rev() {
            let x = i as f64 / DIVISIONS as f64;
            while b > x {
                let (d, q) = self.points[j - 1];
                let a = d.max(x);
                let u = q + (v - q) * ((a - d) / (b - d));
                let h = b - a;
                area += h * (u + v) / 2.0;
                first += h * (a * (2.0 * u + v) + b * (u + 2.0 * v)) / 6.0;
                square += h * (u * u + u * v + v * v) / 3.0;
                if a == d {
                    j -= 1;
                }
                b = a;
                v = u;
            }
            arm[i] = first - x * area;
        }
        (square, arm)
    }

    fn search(&self, third: Option<f64>) -> Result<(Candidate, [f64; 2], bool), StoryFitError> {
        let (square, arm) = self.grid_integrals();
        let mut candidates = Vec::new();
        let mut step = 1.0 / DIVISIONS as f64;
        let evaluate = |x, y| {
            let mut c = self.candidate(x, y)?;
            let (rmse, absolute) = self.errors(c);
            c.error = if third.is_some() { absolute } else { rmse };
            Some(c)
        };
        let fixed = |m: f64, y: f64| {
            let q = 1.0 - m * (1.0 - y);
            let x = (self.twice_area - q - (1.0 - y)) / (self.k * y - q);
            evaluate(x, y)
        };
        for j in 1..DIVISIONS {
            let y = j as f64 / DIVISIONS as f64;
            if y > 1.0 - MIN_INTERVAL {
                break;
            }
            if let Some(m) = third {
                candidates.extend(fixed(m, y));
                continue;
            }
            // 同じ第2折点変位では最小誤差だけが候補範囲に影響する。水平な第3勾配の境界も含める。
            let mut row = fixed(0.0, y);
            for i in 1..j {
                let x = i as f64 / DIVISIONS as f64;
                let Some(mut c) = self.candidate(x, y) else {
                    continue;
                };
                let u = self.k * x;
                let k2 = (c.q - u) / (y - x);
                let k3 = (1.0 - c.q) / (1.0 - y);
                let cross = self.k * arm[0] + (k2 - self.k) * arm[i] + (k3 - k2) * arm[j];
                let approx = (x * u * u
                    + (y - x) * (u * u + u * c.q + c.q * c.q)
                    + (1.0 - y) * (1.0 + c.q + c.q * c.q))
                    / 3.0;
                let residual = square + approx - 2.0 * cross;
                c.error = if residual < 1e-12 * self.k {
                    self.errors(c).0
                } else {
                    residual.sqrt()
                };
                if row.is_none_or(|r| c.error < r.error) {
                    row = Some(c);
                }
            }
            candidates.extend(row);
        }
        let mut best = candidates
            .iter()
            .min_by(|a, b| a.error.total_cmp(&b.error))
            .copied()
            .ok_or(StoryFitError::NoEqualAreaSolution)?;
        let coarse = best.y;
        if third.is_none() {
            best.error = self.errors(best).0;
        }
        for _ in 0..4 {
            step /= 10.0;
            let center = best;
            let mut record = |c: Candidate| {
                if c.error < best.error {
                    best = c;
                }
                candidates.push(c);
            };
            for j in -15..=15 {
                let y = center.y + step * j as f64;
                if let Some(m) = third {
                    if let Some(c) = fixed(m, y) {
                        record(c);
                    }
                } else {
                    if let Some(c) = fixed(0.0, y) {
                        record(c);
                    }
                    for i in -15..=15 {
                        if let Some(c) = evaluate(center.x + step * i as f64, y) {
                            record(c);
                        }
                    }
                }
            }
        }
        let mut range = [best.y; 2];
        for c in candidates {
            if c.error <= best.error + COMPETING_ERROR {
                range[0] = range[0].min(c.y);
                range[1] = range[1].max(c.y);
            }
        }
        let unstable = [range[0], range[1], coarse]
            .iter()
            .any(|v| (v - best.y).abs() > YIELD_STABILITY);
        Ok((best, range, unstable))
    }
}

/// 単調な Q–d 折れ線を同定上限まで近似する。原点は省略可。耐力低下・未到達・解なしは失敗。
pub fn identify_story_trilinear(
    curve: &[Point],
    options: StoryFitOptions,
) -> Result<StoryFit, StoryFitError> {
    let (source, qref) = Curve::new(curve, options)?;
    let (best, range, unstable_yield) = match options.method {
        StoryFitMethod::Joint => source.search(None)?,
        StoryFitMethod::FixedThird {
            third,
            secant_ratio,
        } => {
            let m = source.third(third, options)?;
            if let Some(alpha) = secant_ratio {
                let x = source.secant(alpha)?;
                let intercept = 1.0 - m;
                let y = (source.twice_area - 1.0 - intercept * (1.0 - x))
                    / (source.k * x + m * (1.0 - x) - 1.0);
                let c = source
                    .candidate(x, y)
                    .ok_or(StoryFitError::NoEqualAreaSolution)?;
                (c, [y; 2], false)
            } else {
                source.search(Some(m))?
            }
        }
    };
    let (normalized_rmse, normalized_absolute_area) = source.errors(best);
    if normalized_rmse > MAX_RMSE {
        return Err(StoryFitError::PoorApproximation);
    }
    let d3 = options.identification_limit;
    let k1 = options.initial_stiffness;
    let d1 = best.x * d3;
    let skeleton = StoryTrilinear {
        k1,
        d1,
        q1: k1 * d1,
        d2: best.y * d3,
        q2: best.q * qref,
        d3,
        q3: qref,
    };
    if !skeleton.is_valid_spring() {
        return Err(StoryFitError::NoEqualAreaSolution);
    }
    Ok(StoryFit {
        skeleton,
        options,
        normalized_rmse,
        normalized_absolute_area,
        yield_range_mm: range.map(|v| v * d3),
        unstable_yield,
    })
}

#[cfg(test)]
mod tests;
