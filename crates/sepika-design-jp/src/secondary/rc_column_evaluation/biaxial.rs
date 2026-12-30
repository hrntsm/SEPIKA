use super::{polynomial_at, ColumnShearSections, FrameForceProfile, RcColumnDsShearInterval};
use crate::secondary::rc_column_ds::ShearResistance;
use sepika_section::rc_column_ultimate::UltimateColumn;

pub(super) struct Axis {
    pub sections: ColumnShearSections,
    pub resistance: ShearResistance,
    pub factor: f64,
    pub primary: bool,
}

pub(super) fn shear([a, b]: [&Axis; 2]) -> Option<f64> {
    if a.sections.positions_mm != b.sections.positions_mm || a.sections.intervals.is_empty() {
        return None;
    }
    let mut peak = 0_f64;
    for (i, j) in a.sections.intervals.iter().zip(&b.sections.intervals) {
        if i.axial_n != j.axial_n {
            return None;
        }
        let mut stack = vec![(0., 1., 0)];
        let mut visits = 0;
        while let Some((l, r, depth)) = stack.pop() {
            visits += 1;
            let mid = 0.5 * (l + r);
            let ratio = |axis: &Axis, interval: &RcColumnDsShearInterval, t: f64| -> Option<f64> {
                let n = polynomial_at(interval.axial_n, t);
                let q = polynomial_at(interval.total_shear_n, t);
                let g = if axis.primary {
                    0.
                } else {
                    polynomial_at(interval.gravity_shear_n, t)
                };
                let cap = axis.resistance.at(n).ok()?;
                let value = (g.abs() + axis.factor * (q - g).abs()) / cap;
                (cap > 0. && value.is_finite()).then_some(value)
            };
            for t in [l, mid, r] {
                peak = peak.max(ratio(a, i, t)?.hypot(ratio(b, j, t)?));
            }
            // 各区間の二次式の制御点で上界だけを求める。超過は同一位置で確認する。
            let bounds = |p| {
                let x = polynomial_at(p, l);
                let z = polynomial_at(p, r);
                [x, 2. * polynomial_at(p, mid) - 0.5 * (x + z), z]
            };
            let min_n = bounds(i.axial_n).into_iter().fold(f64::INFINITY, f64::min);
            let upper = |axis: &Axis, interval: &RcColumnDsShearInterval| {
                let g = if axis.primary {
                    [0.; 3]
                } else {
                    bounds(interval.gravity_shear_n)
                };
                let q = bounds(interval.total_shear_n);
                let cap = axis.resistance.at(min_n).unwrap_or(0.);
                if cap <= 0. {
                    return f64::INFINITY;
                }
                (0..3)
                    .map(|k| (g[k].abs() + axis.factor * (q[k] - g[k]).abs()) / cap)
                    .fold(0., f64::max)
            };
            let limit = upper(a, i).hypot(upper(b, j));
            if limit <= peak + 1e-5 && (limit <= 1. || peak > 1.) {
                continue;
            }
            if depth == 28 || visits > 8192 {
                if peak > 1. {
                    return Some(peak);
                }
                return None;
            }
            stack.extend([(l, mid, depth + 1), (mid, r, depth + 1)]);
        }
    }
    Some(peak)
}

// 同一の荷重区間で軸力一定、せん断一定なら、曲げベクトルは両端を結ぶ線分。
pub(in crate::secondary) fn bending(
    profile: &FrameForceProfile,
    column: &UltimateColumn,
) -> Option<f64> {
    let mut peak = 0_f64;
    for i in &profile.intervals {
        let [n, y, z] = i.coefficients_n;
        if [n, y, z].iter().any(|p| p[1] != 0. || p[2] != 0.) {
            return None;
        }
        let [mz, my] = i.start_moment_nmm?;
        let length = i.range_mm[1] - i.range_mm[0];
        for m in [[mz, my], [mz + y[0] * length, my - z[0] * length]] {
            if m != [0.; 2] {
                peak = peak.max(column.utilization(-n[0], m)?);
            }
        }
    }
    (!profile.intervals.is_empty()).then_some(peak)
}

pub(super) fn resultant(profile: &FrameForceProfile) -> Option<[f64; 2]> {
    let mut max_m = 0_f64;
    let mut max_q = 0_f64;
    for i in &profile.intervals {
        let [_, y, z] = i.coefficients_n;
        if [y, z].iter().any(|p| p[1] != 0. || p[2] != 0.) {
            return None;
        }
        let [mz, my] = i.start_moment_nmm?;
        let length = i.range_mm[1] - i.range_mm[0];
        max_m = max_m
            .max(mz.hypot(my))
            .max((mz + y[0] * length).hypot(my - z[0] * length));
        max_q = max_q.max(y[0].hypot(z[0]));
    }
    (!profile.intervals.is_empty()).then_some([max_m, max_q])
}

#[cfg(test)]
mod tests {
    use super::*;
    fn axis(q: [f64; 3]) -> Axis {
        Axis {
            sections: ColumnShearSections {
                positions_mm: vec![0., 1000.],
                intervals: vec![RcColumnDsShearInterval {
                    axial_n: [0.; 3],
                    gravity_shear_n: [0.; 3],
                    total_shear_n: q,
                }],
            },
            resistance: ShearResistance::constant_for_test(100.),
            factor: 1.,
            primary: false,
        }
    }
    #[test]
    fn 異なる端で最大となる二方向を合成しない() {
        assert_eq!(
            shear([&axis([80., -80., 0.]), &axis([0., 80., 0.])]),
            Some(0.8)
        );
    }
    #[test]
    fn 同一断面の二軸境界と区間中央の超過() {
        let y = axis([60., 0., 0.]);
        let z = axis([80., 0., 0.]);
        assert_eq!(shear([&y, &z]), Some(1.));
        assert!(shear([&y, &axis([0., 360., -360.])]).unwrap() > 1.);
    }
    #[test]
    fn 円形の合力は曲げせん断とも同一断面で求める() {
        let profile = FrameForceProfile {
            intervals: vec![sepika_element::frame::member_load::FrameForceInterval {
                range_mm: [0., 10.],
                coefficients_n: [[0.; 3], [3., 0., 0.], [4., 0., 0.]],
                start_moment_nmm: Some([-30., 0.]),
            }],
        };
        assert_eq!(resultant(&profile), Some([40., 5.]));
    }
}
