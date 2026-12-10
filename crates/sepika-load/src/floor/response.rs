//! 区間線形荷重の位置応答。位置は全長で正規化する。

use sepika_core::model::{BeamSupport, MemberLoadKind};

/// 正規化位置 t の昇べき係数。演算は N-mm 系。
#[derive(Clone, Debug, Default)]
pub struct Polynomial(pub Vec<f64>);
impl Polynomial {
    pub fn constant(v: f64) -> Self {
        Self(vec![v])
    }
    pub fn value(&self, t: f64) -> f64 {
        self.0.iter().rev().fold(0.0, |v, c| v * t + c)
    }
    pub fn add(&self, rhs: &Self) -> Self {
        let mut c = vec![0.0; self.0.len().max(rhs.0.len())];
        for (i, v) in self.0.iter().enumerate() {
            c[i] += v;
        }
        for (i, v) in rhs.0.iter().enumerate() {
            c[i] += v;
        }
        Self(c)
    }
    pub fn scale(&self, s: f64) -> Self {
        Self(self.0.iter().map(|v| v * s).collect())
    }
    pub fn multiply(&self, rhs: &Self) -> Self {
        let mut c = vec![0.0; self.0.len() + rhs.0.len() - 1];
        for (i, a) in self.0.iter().enumerate() {
            for (j, b) in rhs.0.iter().enumerate() {
                c[i + j] += a * b;
            }
        }
        Self(c)
    }
    pub fn derivative(&self) -> Self {
        Self(
            self.0
                .iter()
                .enumerate()
                .skip(1)
                .map(|(i, v)| v * i as f64)
                .collect(),
        )
    }
    pub fn integral(&self) -> Self {
        let mut c = vec![0.0];
        c.extend(self.0.iter().enumerate().map(|(i, v)| v / (i + 1) as f64));
        Self(c)
    }
    /// p(start + width * t) の係数を返す。
    pub fn on_interval(&self, start: f64, width: f64) -> Self {
        let axis = Self(vec![start, width]);
        let mut coefficients = self.0.iter().rev();
        let mut result = Self::constant(*coefficients.next().unwrap_or(&0.0));
        for &coefficient in coefficients {
            result = result.multiply(&axis);
            result.0[0] += coefficient;
        }
        result
    }
    /// 両端と導関数がゼロとなる候補位置。非有限の係数を含む場合は None。
    pub fn extrema_positions(&self, a: f64, b: f64) -> Option<impl Iterator<Item = f64>> {
        let slope = self.derivative();
        self.0
            .iter()
            .chain(&slope.0)
            .all(|x| x.is_finite())
            .then(|| [a, b].into_iter().chain(slope.roots(a, b)))
    }
    /// 閉区間内の実根。導関数の根で単調区間を分割して二分する。
    pub fn roots(&self, a: f64, b: f64) -> Vec<f64> {
        let scale = self.0.iter().map(|v| v.abs()).fold(0.0, f64::max);
        if scale == 0.0 {
            return Vec::new();
        }
        let mut c = if scale < f64::MIN_POSITIVE {
            Self(self.0.iter().map(|v| v / scale).collect())
        } else {
            self.scale(1.0 / scale)
        };
        while c.0.last().is_some_and(|v| v.abs() < 1e-14) {
            c.0.pop();
        }
        if c.0.len() <= 1 {
            return Vec::new();
        }
        let mut cuts = vec![a];
        cuts.extend(c.derivative().roots(a, b));
        cuts.push(b);
        cuts.sort_by(f64::total_cmp);
        cuts.dedup_by(|x, y| (*x - *y).abs() < 1e-12);
        let mut roots = Vec::new();
        for &x in &cuts {
            if c.value(x).abs() < 1e-12 {
                roots.push(x);
            }
        }
        for w in cuts.windows(2) {
            let (mut lo, mut hi) = (w[0], w[1]);
            let mut fl = c.value(lo);
            if fl * c.value(hi) >= 0.0 {
                continue;
            }
            for _ in 0..60 {
                let m = (lo + hi) / 2.0;
                let fm = c.value(m);
                if fl * fm <= 0.0 {
                    hi = m;
                } else {
                    lo = m;
                    fl = fm;
                }
            }
            roots.push((lo + hi) / 2.0);
        }
        roots.sort_by(f64::total_cmp);
        roots.dedup_by(|x, y| (*x - *y).abs() < 1e-10);
        roots
    }
}

const NONFINITE_DEFLECTION: &str = "たわみ積分を有限値として算定できません";

/// 区間の両端は全長で正規化し、多項式の変数は区間始端0・区間終端1。
#[derive(Clone, Debug)]
pub struct ResponseInterval {
    pub range: [f64; 2],
    pub moment: Polynomial,
    pub shear: Polynomial,
    pub displacement: Polynomial,
}

impl ResponseInterval {
    fn position(&self, t: f64) -> f64 {
        (t - self.range[0]) / (self.range[1] - self.range[0])
    }

    /// 指定した全長正規化区間の始端0・終端1に変位多項式を写す。
    pub fn displacement_on(&self, range: [f64; 2]) -> Polynomial {
        let width = (range[1] - range[0]) / (self.range[1] - self.range[0]);
        self.displacement
            .on_interval(self.position(range[0]), width)
    }
}

/// 指定断面の曲げ [N·mm]・せん断力と切断側までの累積荷重 [N]。
#[derive(Clone, Copy, Debug)]
pub struct SectionForces {
    pub t: f64,
    pub moment: f64,
    pub shear: f64,
    pub cumulative_load: f64,
}

/// 単純支持・片持ちの区間応答。反力は端番号順 [N]、固定端モーメント [N·mm]。
#[derive(Clone, Debug)]
pub struct BeamResponse {
    pub intervals: Vec<ResponseInterval>,
    pub reactions: [f64; 2],
    pub support_moments: [f64; 2],
    uniform_deflection_mm: Option<f64>,
}

impl BeamResponse {
    /// t に始まる区間の応答。終端1では最後の区間を返す。
    pub fn interval_from(&self, t: f64) -> &ResponseInterval {
        let i = self.intervals.partition_point(|i| i.range[1] <= t);
        &self.intervals[i.min(self.intervals.len() - 1)]
    }

    /// t は全長で正規化した位置。曲げモーメント [N·mm] を返す。
    pub(super) fn moment_at(&self, t: f64) -> f64 {
        if t == 0.0 {
            return self.support_moments[0];
        }
        if t == 1.0 {
            return self.support_moments[1];
        }
        let i = self.interval_from(t);
        i.moment.value(i.position(t))
    }

    /// 始端内側、中央始端側、中央終端側、終端内側の順。
    pub fn design_sections(&self) -> [SectionForces; 4] {
        let center_left = self.section_forces(0.5, false);
        let mut center_right = self.section_forces(0.5, true);
        center_right.moment = center_left.moment;
        let mut start = self.section_forces(0.0, true);
        let mut end = self.section_forces(1.0, false);
        start.moment = self.support_moments[0];
        end.moment = self.support_moments[1];
        [start, center_left, center_right, end]
    }

    /// t は全長で正規化した位置。集中荷重点では終端側のせん断力 [N]。
    pub fn shear_after(&self, t: f64) -> f64 {
        if t == 1.0 {
            -self.reactions[1]
        } else {
            let i = self.interval_from(t);
            i.shear.value(i.position(t))
        }
    }

    fn section_forces(&self, t: f64, right: bool) -> SectionForces {
        let idx = if right {
            self.intervals.partition_point(|i| i.range[1] <= t)
        } else {
            self.intervals.partition_point(|i| i.range[1] < t)
        };
        let i = &self.intervals[idx];
        let u = i.position(t);
        let shear = i.shear.value(u);
        SectionForces {
            t,
            moment: i.moment.value(u),
            shear,
            cumulative_load: self.reactions[0] - shear,
        }
    }

    /// 材軸全体の最大絶対変位 [mm]。変位を有限値で評価できない場合はエラー。
    pub fn maximum_abs_displacement_mm(&self) -> Result<f64, &'static str> {
        if let Some(delta) = self.uniform_deflection_mm {
            // 方向別の最大値だけを返すと、同位置の合成に使う変位が非有限でも算定済みになる。
            return if delta.is_finite()
                && self.intervals.iter().all(|i| {
                    i.displacement
                        .0
                        .iter()
                        .all(|coefficient| coefficient.is_finite())
                }) {
                Ok(delta)
            } else {
                Err(NONFINITE_DEFLECTION)
            };
        }
        let mut max_mm = 0.0_f64;
        for i in &self.intervals {
            let v = &i.displacement;
            for t in v.extrema_positions(0.0, 1.0).ok_or(NONFINITE_DEFLECTION)? {
                let delta = v.value(t);
                if !delta.is_finite() {
                    return Err(NONFINITE_DEFLECTION);
                }
                max_mm = max_mm.max(delta.abs());
            }
        }
        Ok(max_mm)
    }
}

#[derive(Default)]
struct LoadChange {
    position: f64,
    point_n: f64,
    intensity_n: f64,
    intensity_gradient_n: f64,
}

struct LoadChanges {
    changes: Vec<LoadChange>,
    simple_reactions_n: [f64; 2],
    uniform_total_n: Option<f64>,
}

fn load_changes(loads: &[MemberLoadKind], span_mm: f64) -> Result<LoadChanges, &'static str> {
    let mut changes = Vec::with_capacity(loads.len() * 2 + 2);
    changes.extend([
        LoadChange::default(),
        LoadChange {
            position: 1.0,
            ..Default::default()
        },
    ]);
    let mut uniform_total_n = Some(0.0);
    let (mut left_n, mut right_n) = (0.0, 0.0);
    for load in loads {
        let [reaction_left_n, reaction_right_n] = match *load {
            MemberLoadKind::Point { a, p } if (0.0..=span_mm).contains(&a) && p.is_finite() => {
                let position = a / span_mm;
                uniform_total_n = None;
                changes.push(LoadChange {
                    position,
                    point_n: p,
                    ..Default::default()
                });
                let right_n = p * position;
                [p - right_n, right_n]
            }
            MemberLoadKind::Distributed { a, b, w1, w2 }
                if (0.0..b).contains(&a) && b <= span_mm && w1.is_finite() && w2.is_finite() =>
            {
                let from = a / span_mm;
                let to = b / span_mm;
                if from == to {
                    return Err("分布荷重区間をスパン上で表現できません");
                }
                let start_n = w1 * span_mm;
                let end_n = w2 * span_mm;
                let gradient_n = ((w2 - w1) / (to - from)) * span_mm;
                let reactions = super::fem::linear_load_reactions(a, b, w1, w2, span_mm);
                if a == 0.0 && b == span_mm && w1 == w2 {
                    uniform_total_n = uniform_total_n.map(|sum| sum + start_n);
                } else {
                    uniform_total_n = None;
                }
                changes.push(LoadChange {
                    position: from,
                    intensity_n: start_n,
                    intensity_gradient_n: gradient_n,
                    ..Default::default()
                });
                changes.push(LoadChange {
                    position: to,
                    intensity_n: -end_n,
                    intensity_gradient_n: -gradient_n,
                    ..Default::default()
                });
                reactions
            }
            MemberLoadKind::Point { .. } => return Err("集中荷重の位置・値が不正です"),
            MemberLoadKind::Distributed { .. } => return Err("分布荷重の区間・値が不正です"),
        };
        left_n += reaction_left_n;
        right_n += reaction_right_n;
    }
    changes.sort_by(|a, b| a.position.total_cmp(&b.position));
    Ok(LoadChanges {
        changes,
        simple_reactions_n: [left_n, right_n],
        uniform_total_n,
    })
}

/// 荷重位置は [0,L]、分布荷重は a < b、L [mm] と EI [N·mm²] は正の有限値が必要。
pub fn beam_response(
    loads: &[MemberLoadKind],
    span_mm: f64,
    ei_n_mm2: f64,
    support: BeamSupport,
) -> Result<BeamResponse, &'static str> {
    if !span_mm.is_finite() || span_mm <= 0.0 || !ei_n_mm2.is_finite() || ei_n_mm2 <= 0.0 {
        return Err("長さ・曲げ剛性は有限かつ正が必要です");
    }
    let input = load_changes(loads, span_mm)?;
    let [left_n, right_n] = input.simple_reactions_n;
    let (reactions, end_moments_per_span) = match support {
        BeamSupport::Pinned => ([left_n, right_n], [0.0, 0.0]),
        BeamSupport::FixedStart => ([left_n + right_n, 0.0], [-right_n, 0.0]),
        BeamSupport::FixedEnd => ([0.0, left_n + right_n], [0.0, -left_n]),
    };
    let mut shear_n = reactions[0];
    let mut moment_per_span_n = end_moments_per_span[0];
    let (mut intensity_n, mut gradient_n) = (0.0, 0.0);
    let (mut displacement, mut slope) = (0.0, 0.0);
    let mut intervals = Vec::with_capacity(input.changes.len() - 1);
    for pair in input.changes.windows(2) {
        let change = &pair[0];
        shear_n -= change.point_n;
        intensity_n += change.intensity_n;
        gradient_n += change.intensity_gradient_n;
        let h = pair[1].position - change.position;
        if h == 0.0 {
            continue;
        }
        let moment = [
            moment_per_span_n,
            h * shear_n,
            -h.powi(2) * intensity_n / 2.0,
            -h.powi(3) * gradient_n / 6.0,
        ];
        let shear = [shear_n, -h * intensity_n, -h.powi(2) * gradient_n / 2.0];
        let v = [
            displacement,
            h * slope,
            h.powi(2) * moment[0] / 2.0,
            h.powi(2) * moment[1] / 6.0,
            h.powi(2) * moment[2] / 12.0,
            h.powi(2) * moment[3] / 20.0,
        ];
        intervals.push(ResponseInterval {
            range: [change.position, pair[1].position],
            moment: Polynomial(moment.map(|m| m * span_mm).to_vec()),
            shear: Polynomial(shear.to_vec()),
            displacement: Polynomial(v.to_vec()),
        });
        displacement = v.into_iter().sum();
        slope += h * (moment[0] + moment[1] / 2.0 + moment[2] / 3.0 + moment[3] / 4.0);
        moment_per_span_n = moment.into_iter().sum();
        shear_n = shear.into_iter().sum();
        intensity_n += h * gradient_n;
    }
    let (intercept, gradient) = match support {
        BeamSupport::Pinned => (0.0, -displacement),
        BeamSupport::FixedStart => (0.0, 0.0),
        BeamSupport::FixedEnd => (slope - displacement, -slope),
    };
    let displacement_scale = (span_mm / ei_n_mm2) * span_mm * span_mm;
    for i in &mut intervals {
        let v = &mut i.displacement.0;
        v[0] += intercept + gradient * i.range[0];
        v[1] += gradient * (i.range[1] - i.range[0]);
        for coefficient in v {
            if *coefficient != 0.0 {
                let scaled = *coefficient * displacement_scale;
                *coefficient = if scaled != 0.0 { scaled } else { f64::NAN };
            }
        }
    }
    let uniform_deflection_mm = input.uniform_total_n.map(|load| {
        if load == 0.0 {
            return 0.0;
        }
        let factor = if support == BeamSupport::Pinned {
            5.0 / 384.0
        } else {
            1.0 / 8.0
        };
        let delta = load.abs() * factor * displacement_scale;
        if delta > 0.0 {
            delta
        } else {
            f64::NAN
        }
    });
    let support_moments = if reactions.iter().all(|r| r.is_finite()) {
        end_moments_per_span.map(|m| m * span_mm)
    } else {
        [f64::NAN; 2]
    };
    Ok(BeamResponse {
        intervals,
        reactions,
        support_moments,
        uniform_deflection_mm,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn center_sides_only_differ_by_the_load_exactly_at_center() {
        let r = beam_response(
            &[
                MemberLoadKind::Point {
                    a: 1_499.999_999_999,
                    p: 2000.0,
                },
                MemberLoadKind::Point {
                    a: 1500.0,
                    p: 6000.0,
                },
                MemberLoadKind::Point {
                    a: 1_500.000_000_001,
                    p: 1000.0,
                },
            ],
            3000.0,
            205000.0 * 8e6,
            BeamSupport::Pinned,
        )
        .unwrap();
        let [start, left, right, end] = r.design_sections();
        assert_eq!([start.t, left.t, right.t, end.t], [0.0, 0.5, 0.5, 1.0]);
        assert!((left.moment - 6.75e6).abs() < 1e-4);
        assert_eq!(left.moment, right.moment);
        assert!((left.shear - 2500.0).abs() < 1e-8);
        assert!((right.shear + 3500.0).abs() < 1e-8);
        assert!((left.cumulative_load - 2000.0).abs() < 1e-8);
        assert!((right.cumulative_load - 8000.0).abs() < 1e-8);
    }
    #[test]
    fn pinned_three_metre_two_kn_per_m() {
        let r = beam_response(
            &[MemberLoadKind::Distributed {
                a: 0.0,
                b: 3000.0,
                w1: 2.0,
                w2: 2.0,
            }],
            3000.0,
            205000.0 * 8e6,
            BeamSupport::Pinned,
        )
        .unwrap();
        assert_eq!(r.reactions, [3000.0, 3000.0]);
        let p = &r.intervals[0];
        assert!((p.moment.value(0.5) - 2.25e6).abs() < 1e-6);
        assert!((p.displacement.value(0.5).abs() - 1.286204268292683).abs() < 1e-10);
        assert_eq!(p.moment.derivative().roots(0.0, 1.0), vec![0.5]);
    }
    #[test]
    fn cantilever_tip_force_and_end_reversal() {
        let loads = [MemberLoadKind::Point {
            a: 3000.0,
            p: 2000.0,
        }];
        let r = beam_response(&loads, 3000.0, 205000.0 * 8e6, BeamSupport::FixedStart).unwrap();
        assert_eq!(r.reactions, [2000.0, 0.0]);
        assert_eq!(r.support_moments[0], -6e6);
        assert!((r.intervals[0].displacement.value(1.0).abs() - 10.975609756097562).abs() < 1e-10);
        let r = beam_response(
            &[MemberLoadKind::Point { a: 0.0, p: 2000.0 }],
            3000.0,
            205000.0 * 8e6,
            BeamSupport::FixedEnd,
        )
        .unwrap();
        assert!((r.intervals[0].displacement.value(0.0).abs() - 10.975609756097562).abs() < 1e-10);
    }
}
