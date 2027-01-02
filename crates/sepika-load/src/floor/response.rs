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
    displacement: Polynomial,
    displacement_exponent: i32,
}

impl ResponseInterval {
    fn position(&self, t: f64) -> f64 {
        (t - self.range[0]) / (self.range[1] - self.range[0])
    }

    fn displacement_on(&self, range: [f64; 2]) -> Polynomial {
        let width = (range[1] - range[0]) / (self.range[1] - self.range[0]);
        self.displacement
            .on_interval(self.position(range[0]), width)
    }

    /// 両方向に共通する区間の始端0・終端1で表した変位多項式と共通の二進指数。
    /// 各多項式の値に `2^指数` を掛けると変位 \[mm\] になる。
    pub fn paired_displacement_on(&self, other: &Self, range: [f64; 2]) -> ([Polynomial; 2], i32) {
        let exponent = [self, other]
            .iter()
            .filter(|i| i.displacement.0.iter().any(|&v| v != 0.0))
            .map(|i| i.displacement_exponent)
            .max()
            .unwrap_or(0);
        let pair = [self, other].map(|i| {
            let mut p = i.displacement_on(range);
            for v in &mut p.0 {
                *v = libm::ldexp(*v, i.displacement_exponent - exponent);
            }
            p
        });
        (pair, exponent)
    }

    fn displacement_mm(&self, t: f64) -> f64 {
        libm::ldexp(self.displacement.value(t), self.displacement_exponent)
    }
}

/// 指定断面の曲げ [N·mm]・せん断力と切断側までの累積荷重 \[N\]。
#[derive(Clone, Copy, Debug)]
pub struct SectionForces {
    pub t: f64,
    pub moment: f64,
    pub shear: f64,
    pub cumulative_load: f64,
}

/// 単純支持・片持ちの区間応答。反力は端番号順 \[N\]、固定端モーメント [N·mm]。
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

    /// 材軸全体の最大絶対変位 \[mm\]。変位を有限値で評価できない場合はエラー。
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
                let delta = i.displacement_mm(t);
                if !delta.is_finite() {
                    return Err(NONFINITE_DEFLECTION);
                }
                max_mm = max_mm.max(delta.abs());
            }
        }
        if max_mm == 0.0
            && self
                .intervals
                .iter()
                .any(|i| i.displacement.0.iter().any(|&v| v != 0.0))
        {
            return Err(NONFINITE_DEFLECTION);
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
    support_loads_n: [f64; 2],
    uniform_total_n: Option<f64>,
    load_exponent: i32,
}

fn load_changes<'a>(
    loads: impl Iterator<Item = (&'a MemberLoadKind, f64, f64)> + Clone,
    span_mm: f64,
    support: BeamSupport,
) -> Result<LoadChanges, &'static str> {
    let mut changes = Vec::with_capacity(loads.size_hint().0 * 2 + 2);
    changes.extend([
        LoadChange::default(),
        LoadChange {
            position: 1.0,
            ..Default::default()
        },
    ]);
    let mut uniform_total_n = Some(0.0);
    let (mut left_n, mut right_n) = (0.0, 0.0);
    // 支持点上の集中荷重を区間せん断力に含めてから差し引くと、他の荷重の寄与を失う。
    let support_index = |a| {
        if a == 0.0 && support != BeamSupport::FixedEnd {
            Some(0)
        } else if a == span_mm && support != BeamSupport::FixedStart {
            Some(1)
        } else {
            None
        }
    };
    // 投影や反力の分配を先に行うと、元の荷重が正規数でも積分前にゼロに丸まる。
    let projected = |value: f64, factor: f64, projection: f64| {
        let (v, ve) = libm::frexp(value);
        let (f, fe) = libm::frexp(factor);
        let (d, de) = libm::frexp(projection);
        (v * (f * d), ve + fe + de)
    };
    let load_exponent = loads
        .clone()
        .filter_map(|(load, factor, projection)| {
            let value = match *load {
                MemberLoadKind::Point { a, .. } if support_index(a).is_some() => return None,
                MemberLoadKind::Point { p, .. } => p,
                MemberLoadKind::Distributed { w1, w2, .. } => w1.abs().max(w2.abs()),
            };
            let (v, exponent) = projected(value, factor, projection);
            (v != 0.0).then_some(exponent)
        })
        .max()
        .unwrap_or(0)
        .min(0);
    let mut support_loads_n = [0.0; 2];
    for (load, factor, projection) in loads {
        let scaled = |value, scale| {
            let (v, exponent) = projected(value, factor, projection);
            libm::ldexp(v, exponent - scale)
        };
        let [reaction_left_n, reaction_right_n] = match *load {
            MemberLoadKind::Point { a, p } if (0.0..=span_mm).contains(&a) && p.is_finite() => {
                let index = support_index(a);
                let p = scaled(p, if index.is_some() { 0 } else { load_exponent });
                if !p.is_finite() {
                    return Err("集中荷重の位置・値が不正です");
                }
                if let Some(index) = index {
                    support_loads_n[index] += p;
                    continue;
                }
                let position = a / span_mm;
                uniform_total_n = None;
                changes.push(LoadChange {
                    position,
                    point_n: p,
                    ..Default::default()
                });
                crate::simple_beam::point_reactions(position, p)
            }
            MemberLoadKind::Distributed { a, b, w1, w2 }
                if (0.0..b).contains(&a) && b <= span_mm && w1.is_finite() && w2.is_finite() =>
            {
                let [w1, w2] = [w1, w2].map(|w| scaled(w, load_exponent));
                if !w1.is_finite() || !w2.is_finite() {
                    return Err("分布荷重の区間・値が不正です");
                }
                let from = a / span_mm;
                let to = b / span_mm;
                if from == to {
                    return Err("分布荷重区間をスパン上で表現できません");
                }
                let start_n = w1 * span_mm;
                let end_n = w2 * span_mm;
                let gradient_n = ((w2 - w1) / (to - from)) * span_mm;
                let reactions = crate::simple_beam::linear_load_reactions(a, b, w1, w2, span_mm);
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
        support_loads_n,
        uniform_total_n,
        load_exponent,
    })
}

/// 荷重位置は \[0,L\]、分布荷重は a < b、L \[mm\] と EI [N·mm²] は正の有限値が必要。
pub fn beam_response(
    loads: &[MemberLoadKind],
    span_mm: f64,
    ei_n_mm2: f64,
    support: BeamSupport,
) -> Result<BeamResponse, &'static str> {
    projected_beam_response(
        loads.iter().map(|load| (load, 1.0, 1.0)),
        span_mm,
        ei_n_mm2,
        support,
    )
}

/// 荷重・組合せ係数・方向余弦の順で各項を受け取り、投影後の梁応答を返す。
/// 荷重位置・長さ・曲げ剛性の条件は [`beam_response`] と同じ。
pub fn projected_beam_response<'a>(
    loads: impl Iterator<Item = (&'a MemberLoadKind, f64, f64)> + Clone,
    span_mm: f64,
    ei_n_mm2: f64,
    support: BeamSupport,
) -> Result<BeamResponse, &'static str> {
    if !span_mm.is_finite() || span_mm <= 0.0 || !ei_n_mm2.is_finite() || ei_n_mm2 <= 0.0 {
        return Err("長さ・曲げ剛性は有限かつ正が必要です");
    }
    let input = load_changes(loads, span_mm, support)?;
    let (length_mm, length_exponent) = libm::frexp(span_mm);
    let force_n = |f| libm::ldexp(f, input.load_exponent);
    let moment_n_mm = |m| {
        if input.load_exponent == 0 {
            m * span_mm
        } else {
            libm::ldexp(m * length_mm, length_exponent + input.load_exponent)
        }
    };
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
            moment: Polynomial(moment.map(moment_n_mm).to_vec()),
            shear: Polynomial(shear.map(force_n).to_vec()),
            displacement: Polynomial(v.to_vec()),
            displacement_exponent: 0,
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
    // L³/EI や変位の係数は、区間内の最大変位が有限でも表現範囲を超え得る。
    let (stiffness_n_mm2, ei_exponent) = libm::frexp(ei_n_mm2);
    // 最小正数に 0.5 を掛けるとゼロに丸まるため、仮数は (0.5, 1] に収める。
    let (scale_mm_per_n, shift) = match libm::frexp(length_mm.powi(3) / stiffness_n_mm2) {
        (0.5, shift) => (1.0, shift - 1),
        scale => scale,
    };
    let scale_exponent = 3 * length_exponent - ei_exponent + input.load_exponent + shift;
    for i in &mut intervals {
        let v = &mut i.displacement.0;
        v[0] += intercept + gradient * i.range[0];
        v[1] += gradient * (i.range[1] - i.range[0]);
        let max_n = v.iter().map(|c| c.abs()).fold(0.0, f64::max);
        // 大きな係数に合わせて縮小すると、同じ区間の小さな係数を失う。
        let exponent = libm::frexp(max_n).1.min(0);
        i.displacement_exponent = scale_exponent + exponent;
        for coefficient in v {
            *coefficient = libm::ldexp(*coefficient, -exponent) * scale_mm_per_n;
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
        let (force_n, exponent) = libm::frexp(load.abs());
        let delta = libm::ldexp(force_n * factor * scale_mm_per_n, exponent + scale_exponent);
        if delta > 0.0 {
            delta
        } else {
            f64::NAN
        }
    });
    let reactions = [0, 1].map(|k| force_n(reactions[k]) + input.support_loads_n[k]);
    let support_moments = if reactions.iter().all(|r| r.is_finite()) {
        end_moments_per_span.map(moment_n_mm)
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
    fn power_of_two_displacement_scale_keeps_the_smallest_nonzero_coefficient() {
        let loads = [
            MemberLoadKind::Point {
                a: 900.0,
                p: 1000.0,
            },
            MemberLoadKind::Distributed {
                a: 0.0,
                b: 3000.0,
                w1: f64::from_bits(1),
                w2: f64::from_bits(1),
            },
        ];
        for (ei_n_mm2, expected_mm) in [
            (27e9, 40.5),
            (27e9 * 2.0_f64.powi(-1010), 4.443_760_495_722_888e305),
        ] {
            let r = beam_response(&loads, 3000.0, ei_n_mm2, BeamSupport::FixedStart).unwrap();
            assert!((r.maximum_abs_displacement_mm().unwrap() / expected_mm - 1.0).abs() < 1e-12);
        }
    }

    #[test]
    fn support_point_loads_count_in_reactions_and_cumulative_load_but_not_inside_shear() {
        let r = beam_response(
            &[
                MemberLoadKind::Point { a: 0.0, p: 700.0 },
                MemberLoadKind::Point {
                    a: 1500.0,
                    p: 6000.0,
                },
                MemberLoadKind::Point {
                    a: 3000.0,
                    p: 900.0,
                },
            ],
            3000.0,
            205000.0 * 8e6,
            BeamSupport::Pinned,
        )
        .unwrap();
        assert_eq!(r.reactions, [3700.0, 3900.0]);
        let sections = r.design_sections();
        assert_eq!(
            sections.map(|s| s.shear),
            [3000.0, 3000.0, -3000.0, -3000.0]
        );
        assert_eq!(
            sections.map(|s| s.cumulative_load),
            [700.0, 700.0, 6700.0, 6700.0]
        );
    }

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
        assert!((p.displacement_mm(0.5).abs() - 1.286204268292683).abs() < 1e-10);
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
        assert!((r.intervals[0].displacement_mm(1.0).abs() - 10.975609756097562).abs() < 1e-10);
        let r = beam_response(
            &[MemberLoadKind::Point { a: 0.0, p: 2000.0 }],
            3000.0,
            205000.0 * 8e6,
            BeamSupport::FixedEnd,
        )
        .unwrap();
        assert!((r.intervals[0].displacement_mm(0.0).abs() - 10.975609756097562).abs() < 1e-10);
    }
}
