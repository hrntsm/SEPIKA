//! 平面保持断面の主筋初降伏・圧縮限界。断面の x, y はそれぞれ部材の局所 −z, y に対応する。
use sepika_core::section_shape::RcRectColumnRebar;
use sepika_material::newrc::NewRcEnvelope;

pub const QUADRANT: usize = 16;

#[derive(Clone, Copy, Debug, Default)]
pub struct Limit {
    pub moments_nmm: [f64; 2],
    pub concrete: bool,
}
struct Sample {
    n: f64,
    m: [f64; 2],
    curvature_per_mm: f64,
}
struct Meridian {
    points: Vec<Sample>,
    concrete_from_n: f64,
    concrete_to_n: f64,
}
pub struct ColumnSurface {
    curves: Vec<Meridian>,
    rotation_per_mm: [Vec<f64>; 2],
    pub area_mm2: f64,
    pub transformed_i_mm4: [f64; 2],
    pub depths_mm: [f64; 2],
    pub concrete: NewRcEnvelope,
    pub axial_range_n: [f64; 2],
}

impl ColumnSurface {
    /// 矩形柱の各曲率方向で初めて主筋降伏または圧縮強度に到達する断面力を積分する。
    pub fn new(
        b_mm: f64,
        d_mm: f64,
        rebar: &RcRectColumnRebar,
        concrete: NewRcEnvelope,
        es_mpa: f64,
        fy_mpa: f64,
    ) -> Result<Self, String> {
        Self::integrate([b_mm, d_mm], rebar, concrete, es_mpa, fy_mpa, 32)
    }
    fn integrate(
        [b, d]: [f64; 2],
        rebar: &RcRectColumnRebar,
        concrete: NewRcEnvelope,
        es: f64,
        fy: f64,
        divisions: usize,
    ) -> Result<Self, String> {
        if !concrete.has_valid_compression_branch()
            || [b, d, es, fy].iter().any(|v| !v.is_finite() || *v <= 0.)
        {
            return Err("断面寸法・材料定数が不正です".into());
        }
        let bars: Vec<_> = rebar
            .bar_positions(b, d)
            .map_err(|e| e.to_string())?
            .iter()
            .map(|p| [p.x, p.y])
            .collect();
        if bars.is_empty() {
            return Err("矩形柱の実配筋が必要です".into());
        }
        let area = rebar.main_dia.area_mm2();
        let n_ratio = es / concrete.ec;
        let depths_mm = [b, d];
        let transformed_i_mm4 = std::array::from_fn(|a| {
            b * d * depths_mm[a].powi(2) / 12.
                + (n_ratio - 1.) * area * bars.iter().map(|p| p[a].powi(2)).sum::<f64>()
        });
        let eps_y = fy / es;
        let peak = concrete.eps_c0;
        let mut curves = Vec::new();
        let count = divisions as f64;
        let cells: Vec<_> = (0..divisions)
            .flat_map(|i| {
                (0..divisions).map(move |j| {
                    [
                        b * ((i as f64 + 0.5) / count - 0.5),
                        d * ((j as f64 + 0.5) / count - 0.5),
                    ]
                })
            })
            .collect();
        let da = b * d / (count * count);
        for idx in 0..=QUADRANT {
            let angle = std::f64::consts::FRAC_PI_2 * idx as f64 / QUADRANT as f64;
            let (s, c) = angle.sin_cos();
            let arm = |p: &[f64; 2]| c * p[0] + s * p[1];
            let edge = (c * b + s * d) * 0.5;
            let far = bars.iter().map(arm).fold(0., f64::max);
            let sample = |eps: f64| {
                let phi = ((eps_y - eps.abs()) / far).min((peak - eps) / edge);
                let mut result = Sample {
                    n: 0.,
                    m: [0.; 2],
                    curvature_per_mm: phi,
                };
                let mut add = |p: &[f64; 2], force: f64| {
                    result.n += force;
                    result.m[0] += p[0] * force;
                    result.m[1] += p[1] * force;
                };
                for p in &cells {
                    let strain = eps + phi * arm(p);
                    if strain > 0. {
                        add(p, da * concrete.compression(strain).0)
                    }
                }
                for p in &bars {
                    let strain = eps + phi * arm(p);
                    add(p, area * (es * strain - concrete.compression(strain).0));
                }
                if idx == 0 {
                    result.m[1] = 0.;
                }
                if idx == QUADRANT {
                    result.m[0] = 0.;
                }
                result
            };
            // 中心ひずみを動かすと、圧縮縁と両側最外筋のどれが先に限界になるかが切り替わる。
            let top = peak.min(eps_y);
            let start = ((peak * far - eps_y * edge) / (far + edge)).min(0.);
            let end = ((eps_y * edge - peak * far) / (edge - far)).clamp(0., top);
            let mut points = vec![sample(-eps_y)];
            for [lo, hi] in [[-eps_y, start], [start, end], [end, top]] {
                if hi - lo < 1e-14 {
                    continue;
                }
                for i in 1..=64 {
                    let eps = if i == 64 {
                        hi
                    } else {
                        lo + (hi - lo) * f64::from(i) / 64.
                    };
                    let point = sample(eps);
                    if !point.n.is_finite() || point.n <= points.last().unwrap().n {
                        return Err("初降伏断面の軸力が単調に増加しません".into());
                    }
                    points.push(point);
                }
            }
            curves.push(Meridian {
                points,
                concrete_from_n: sample(start).n,
                concrete_to_n: sample(end).n,
            });
        }
        let points = &curves[0].points;
        let axial_range_n = [points[0].n, points.last().unwrap().n];
        let mut rotation_per_mm = [Vec::new(), Vec::new()];
        for axis in 0..2 {
            let section = Uniaxial {
                concrete,
                es_mpa: es,
                half_depth_mm: depths_mm[axis] / 2.,
                strips: (0..divisions)
                    .map(|i| {
                        (
                            depths_mm[axis] * ((i as f64 + 0.5) / count - 0.5),
                            b * d / count,
                        )
                    })
                    .collect(),
                bars: bars.iter().map(|p| (p[axis], area)).collect(),
            };
            let samples = &curves[axis * QUADRANT].points;
            let first = samples.partition_point(|p| p.n < 0.).saturating_sub(1);
            let last = samples
                .partition_point(|p| p.n < 10. * b * d)
                .min(samples.len() - 1);
            rotation_per_mm[axis].resize(samples.len(), 0.);
            for i in first..=last {
                rotation_per_mm[axis][i] = section.rotation_per_mm(&samples[i], axis)?;
            }
        }
        Ok(Self {
            curves,
            rotation_per_mm,
            area_mm2: b * d,
            transformed_i_mm4,
            depths_mm,
            concrete,
            axial_range_n,
        })
    }
    /// 曲げひび割れ式の軸応力度範囲で、解析用の境界をそのまま四象限に展開する。
    pub fn display_surface(&self, n_alpha: usize) -> Option<crate::mn_surface::MnSurface> {
        let n_alpha = n_alpha.max(1);
        let mut grid = Vec::with_capacity(n_alpha + 1);
        for i in 0..=n_alpha {
            let n = 10. * self.area_mm2 * (1. - i as f64 / n_alpha as f64);
            let limits = self.slice(n)?;
            let mut ring = Vec::with_capacity(4 * QUADRANT);
            for (y, z) in [(1., 1.), (-1., 1.), (-1., -1.), (1., -1.)] {
                for j in 0..QUADRANT {
                    let [my, mz] = limits[if y == z { j } else { QUADRANT - j }].moments_nmm;
                    ring.push([-n, y * my, z * mz]);
                }
            }
            grid.push(ring);
        }
        Some(crate::mn_surface::MnSurface {
            kind: crate::mn_surface::YieldModelKind::RcColumnSpring,
            n_comp: -self.axial_range_n[1],
            n_tens: -self.axial_range_n[0],
            mp_y: grid[n_alpha][0][1],
            mp_z: grid[n_alpha][QUADRANT][2],
            grid,
        })
    }

    /// 圧縮正の軸力 \[N\] における第1象限の境界。局所 My 軸から Mz 軸の順。純軸限界を含む範囲外は返さない。
    pub fn slice(&self, compression_n: f64) -> Option<[Limit; QUADRANT + 1]> {
        self.interpolate(compression_n).map(|(limits, _)| limits)
    }

    /// 圧縮軸力 \[N\] での限界面と、一軸限界時の曲げ部材角を半可撓長で除した値 [rad/mm]（My、Mz順）。
    /// 回転角の評価用に軸応力度0～10 N/mm²の範囲で使う。
    pub fn slice_with_rotation(
        &self,
        compression_n: f64,
    ) -> Option<([Limit; QUADRANT + 1], [f64; 2])> {
        if !(0.0..=10.0 * self.area_mm2).contains(&compression_n) {
            return None;
        }
        self.interpolate(compression_n)
    }
    fn interpolate(&self, compression_n: f64) -> Option<([Limit; QUADRANT + 1], [f64; 2])> {
        let mut result = [Limit::default(); QUADRANT + 1];
        let mut rotation = [0.; 2];
        for (idx, (r, line)) in result.iter_mut().zip(&self.curves).enumerate() {
            let i = line.points.partition_point(|p| p.n < compression_n);
            let a = line.points.get(i.checked_sub(1)?)?;
            let b = line.points.get(i)?;
            let t = (compression_n - a.n) / (b.n - a.n);
            if compression_n >= line.points.last()?.n {
                return None;
            }
            r.moments_nmm = std::array::from_fn(|j| a.m[j] + t * (b.m[j] - a.m[j]));
            if idx == 0 || idx == QUADRANT {
                let axis = idx / QUADRANT;
                let v = &self.rotation_per_mm[axis];
                rotation[axis] = v[i - 1] + t * (v[i] - v[i - 1]);
            }
            r.concrete = compression_n >= line.concrete_from_n
                && compression_n <= line.concrete_to_n
                && line.concrete_from_n < line.concrete_to_n;
        }
        Some((result, rotation))
    }
}

struct Uniaxial {
    concrete: NewRcEnvelope,
    es_mpa: f64,
    half_depth_mm: f64,
    strips: Vec<(f64, f64)>,
    bars: Vec<(f64, f64)>,
}

impl Uniaxial {
    fn moment_nmm(&self, axial_n: f64, phi: f64) -> Result<f64, String> {
        // 軸力ゼロを挟む補間の引張側では全断面が開くことがある。
        let steel_mm2: f64 = self.bars.iter().map(|b| b.1).sum();
        let mut lo = axial_n.min(0.) / (self.es_mpa * steel_mm2) - self.half_depth_mm * phi;
        let mut hi = self.concrete.eps_c0 - self.half_depth_mm * phi;
        let mut eps = 0.5 * (lo + hi);
        for _ in 0..48 {
            let (mut n, mut m, mut tangent) = (0., 0., 0.);
            for &(x, area) in &self.strips {
                let e = eps + phi * x;
                if e > 0. {
                    let (s, k) = self.concrete.compression(e);
                    n += area * s;
                    m += area * s * x;
                    tangent += area * k;
                }
            }
            for &(x, area) in &self.bars {
                let e = eps + phi * x;
                let (s, k) = if e > 0. {
                    self.concrete.compression(e)
                } else {
                    (0., 0.)
                };
                let f = area * (self.es_mpa * e - s);
                n += f;
                m += f * x;
                tangent += area * (self.es_mpa - k);
            }
            let residual = n - axial_n;
            if residual.abs() <= 1e-6 + axial_n.abs() * 1e-11 {
                return Ok(m);
            }
            if residual < 0. {
                lo = eps;
            } else {
                hi = eps;
            }
            let next = eps - residual / tangent;
            eps = if lo < next && next < hi {
                next
            } else {
                0.5 * (lo + hi)
            };
        }
        Err("柱の曲率積分で断面の軸力が釣り合いません".into())
    }

    fn rotation_per_mm(&self, limit: &Sample, axis: usize) -> Result<f64, String> {
        if limit.curvature_per_mm == 0. {
            return Ok(0.);
        }
        let (mut t0, mut phi0, mut integral) = (0., 0., 0.);
        for j in 1..=32 {
            let phi = limit.curvature_per_mm * f64::from(j) / 32.;
            let t = if j == 32 {
                1.
            } else {
                self.moment_nmm(limit.n, phi)? / limit.m[axis]
            };
            if !(t0 < t && t <= 1.) {
                return Err("柱の曲率積分で限界までの曲げモーメントが単調に増加しません".into());
            }
            // 三角形曲げ分布では t=M/M₁ が反曲点からの距離比。区間内で曲率を線形補間する。
            integral += (t - t0) * ((2. * t0 + t) * phi0 + (t0 + 2. * t) * phi) / 6.;
            (t0, phi0) = (t, phi);
        }
        Ok(integral)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sepika_core::section_shape::{RebarSize, RectColumnHoop};
    fn square(fy_mpa: f64, divisions: usize) -> ColumnSurface {
        column([600.; 2], 3, fy_mpa, divisions)
    }
    fn column(
        dimensions_mm: [f64; 2],
        count_y: u32,
        fy_mpa: f64,
        divisions: usize,
    ) -> ColumnSurface {
        let rebar = RcRectColumnRebar {
            main_dia: RebarSize::DiameterMm(22.),
            x: vec![3],
            y: vec![count_y],
            cover: 40.,
            hoop: RectColumnHoop {
                dia: RebarSize::DiameterMm(10.),
                pitch: 100.,
                legs_x: 2,
                legs_y: 2,
            },
        };
        let mut concrete = NewRcEnvelope::new(24.);
        concrete.set_initial_tangent(24000.);
        ColumnSurface::integrate(dimensions_mm, &rebar, concrete, 205000., fy_mpa, divisions)
            .unwrap()
    }

    #[test]
    fn 初降伏と圧縮先行の境界を中立軸深さによる独立積分と照合する() {
        // 圧縮域を8192帯に分け、中立軸深さを軸力釣合いから求めた一軸曲げ。
        for divisions in [32, 64] {
            let column = square(345., divisions);
            for (n, expected_knm) in [(0., 222.736), (600000., 352.534), (3600000., 732.422)] {
                let limits = column.slice(n).unwrap();
                for (i, a) in [(0, 0), (QUADRANT, 1)] {
                    let m = limits[i].moments_nmm[a] / 1e6;
                    assert!((m / expected_knm - 1.).abs() < 0.004, "{n} {m}");
                    assert_eq!(limits[i].moments_nmm[1 - a], 0.);
                    assert!(!limits[i].concrete);
                }
            }
            let compressed = square(490., divisions).slice(3600000.).unwrap()[0];
            assert!(compressed.concrete);
            assert!((compressed.moments_nmm[0] / 737.498e6 - 1.).abs() < 0.004);
            for n in column.axial_range_n {
                assert!(column.slice(n).is_none());
            }
        }
    }
    #[test]
    fn 一軸限界時の部材角を軸力一定の独立積分と照合する() {
        // 片側1500 mm、圧縮域384帯、曲率240分割で中立軸を二分探索した。
        for divisions in [32, 64] {
            let s = square(345., divisions);
            for (n, expected_mrad) in [(0., 2.03185), (600000., 1.92896), (3600000., 2.08399)] {
                let (_, rotations) = s.slice_with_rotation(n).unwrap();
                for r in rotations {
                    let mrad = r * 1500. * 1000.;
                    assert!(
                        (mrad / expected_mrad - 1.).abs() < 0.004,
                        "{divisions} {n} {mrad}"
                    );
                }
            }
            for n in [-1., 3600001.] {
                assert!(s.slice(n).is_some());
                assert!(s.slice_with_rotation(n).is_none());
            }
        }
    }
    #[test]
    fn 長方形柱の両軸で異なる配筋と曲げせいを反映する() {
        let s = column([500., 700.], 4, 345., 32);
        let (limits, rotation) = s.slice_with_rotation(600000.).unwrap();
        // 圧縮域384帯、曲率240分割。半可撓長1500 mm。
        for (i, moment_knm, angle_mrad) in [(0, 336.520, 2.53528), (1, 445.616, 1.69944)] {
            let m = limits[i * QUADRANT].moments_nmm[i] / 1e6;
            let r = rotation[i] * 1.5e6;
            assert!((m / moment_knm - 1.).abs() < 0.004, "{i} {m}");
            assert!((r / angle_mrad - 1.).abs() < 0.004, "{i} {r}");
        }
    }
    #[test]
    fn 対角方向は円弧補間せず実配筋で解析し表示も同じ点を通る() {
        let s = square(345., 32);
        let limit = s.slice(600000.).unwrap();
        let [y, z] = limit[QUADRANT / 2].moments_nmm;
        assert!((y - z).abs() < 1e-5);
        assert!((y.hypot(z) / limit[0].moments_nmm[0] - 1.).abs() > 0.02);
        let view = s.display_surface(6).unwrap();
        let [n, my, mz] = view.grid[5][QUADRANT * 3 / 2];
        assert!((n + 600000.).abs() < 1e-6 && (my + y).abs() < 1e-5 && (mz - z).abs() < 1e-5);
    }
}
