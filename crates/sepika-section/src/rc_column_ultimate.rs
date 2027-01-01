//! 終局照査用のRC柱断面。架構のばね履歴は変更しない。
use crate::mn_surface::{plastic_fibers, FiberRegion, PlasticFiber, StrengthParams};
use sepika_core::section_shape::SectionShape;
use sepika_material::newrc::NewRcEnvelope;

pub struct UltimateColumn {
    fibers: Vec<PlasticFiber>,
    concrete: NewRcEnvelope,
    size_mm: [f64; 2],
    circular: bool,
}

impl UltimateColumn {
    /// 普通コンクリートと主筋の規格強度 [N/mm²]。実配筋を展開できない場合は未判定。
    pub fn new(shape: &SectionShape, fc_mpa: f64, fy_mpa: f64) -> Option<Self> {
        let (size_mm, circular) = match shape {
            SectionShape::RcColumnRect { b, d, .. } => ([*b, *d], false),
            SectionShape::RcColumnCircle { d, .. } => ([*d, *d], true),
            _ => return None,
        };
        let concrete = NewRcEnvelope::new(fc_mpa);
        if !concrete.has_valid_compression_branch() || !fy_mpa.is_finite() || fy_mpa <= 0. {
            return None;
        }
        let fibers = plastic_fibers(
            shape,
            &StrengthParams {
                concrete_fc: fc_mpa,
                rebar_fy: fy_mpa,
                ..Default::default()
            },
        )
        .ok()?;
        fibers
            .iter()
            .any(|f| f.region == FiberRegion::Rebar)
            .then_some(Self {
                fibers,
                concrete,
                size_mm,
                circular,
            })
    }

    fn force_n(&self, f: &PlasticFiber, strain: f64) -> f64 {
        let concrete = if strain > 0. {
            self.concrete.compression(strain).0
        } else {
            0.
        };
        let stress = if f.region == FiberRegion::Rebar {
            (f.young * strain).clamp(-f.sigma_t, -f.sigma_c) - concrete
        } else {
            concrete
        };
        f.area * stress
    }

    fn limit(&self, axial_n: f64, angle: f64) -> Option<[f64; 2]> {
        let (s, c) = angle.sin_cos();
        let [b, d] = self.size_mm;
        let edge_mm = if self.circular {
            d / 2.
        } else {
            (c.abs() * b + s.abs() * d) / 2.
        };
        let peak = self.concrete.eps_c0;
        let mut lo = 0.;
        let mut hi = 1.;
        for _ in 0..48 {
            let t = (lo + hi) * 0.5;
            let curvature = peak * t / ((1. - t) * edge_mm);
            let mut n = 0.;
            let mut m = [0.; 2];
            for f in &self.fibers {
                let strain = peak - curvature * (edge_mm - c * f.y - s * f.z);
                let force = self.force_n(f, strain);
                n += force;
                m[0] += force * f.y;
                m[1] += force * f.z;
            }
            if (n - axial_n).abs() <= 0.01 {
                return Some(m);
            }
            if n > axial_n {
                lo = t
            } else {
                hi = t
            }
        }
        None
    }

    /// 一様圧縮時のコンクリート圧縮強度時の軸力 \[N\]。主筋位置はコンクリートを置換する。
    pub fn compression_limit_n(&self) -> f64 {
        self.fibers
            .iter()
            .map(|f| self.force_n(f, self.concrete.eps_c0))
            .sum()
    }

    /// 圧縮正の軸力 \[N\] と局所 Mz・My [N·mm]。軸力と曲げ方向が釣り合わなければ未判定。
    pub fn utilization(&self, axial_n: f64, [mz, my]: [f64; 2]) -> Option<f64> {
        let demand = mz.hypot(my);
        if !axial_n.is_finite() || !demand.is_finite() || demand == 0. {
            return None;
        }
        let (x, y) = (-my / demand, mz / demand);
        let mut angle = y.atan2(x);
        let mut span = std::f64::consts::FRAC_PI_2;
        for _ in 0..28 {
            let [a, b] = self.limit(axial_n, angle)?;
            let aligned = a * x + b * y;
            let cross = b * x - a * y;
            if aligned > 0. && cross.abs() <= aligned * 1e-6 {
                return Some(demand / aligned);
            }
            span *= 0.5;
            angle -= span * cross.signum();
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sepika_core::section_shape::{RcRectColumnRebar, RebarSize, RectColumnHoop};
    fn section(b: f64, d: f64) -> UltimateColumn {
        let shape = SectionShape::RcColumnRect {
            b,
            d,
            rebar: RcRectColumnRebar {
                main_dia: RebarSize::DiameterMm(22.),
                x: vec![3],
                y: vec![3],
                cover: 40.,
                hoop: RectColumnHoop {
                    dia: RebarSize::DiameterMm(10.),
                    pitch: 100.,
                    legs_x: 2,
                    legs_y: 2,
                },
            },
        };
        UltimateColumn::new(&shape, 24., 345.).unwrap()
    }
    #[test]
    fn 一様圧縮は主筋位置のコンクリートを二重に数えない() {
        // 600角、Fc24、直径22mmの主筋8本が345 N/mm²で降伏。
        assert!((section(600., 600.).compression_limit_n() - 9_616_180.802).abs() < 0.01);
    }
    #[test]
    fn 軸力ゼロの正方形柱は圧縮域の帯積分と一致する() {
        // 4096帯による独立積分。中立軸深さ63.32 mm、終局モーメント274.23 kN·m。
        let ratio = section(600., 600.).utilization(0., [1e8, 0.]).unwrap();
        assert!((ratio - 0.36465).abs() < 0.001);
    }

    #[test]
    fn 正方形実配筋の回転対称と軸耐力超過() {
        let column = section(600., 600.);
        let a = column.utilization(0., [1e8, 2e8]).unwrap();
        let b = column.utilization(0., [-2e8, 1e8]).unwrap();
        assert!((a - b).abs() < 1e-6);
        assert!(column.utilization(1e8, [1e8, 1e8]).is_none());
        assert!(column.utilization(-1e8, [1e8, 1e8]).is_none());
    }
    #[test]
    fn 断面せいが大きい柱の強軸は局所mz() {
        let column = section(400., 800.);
        let strong = column.utilization(0., [1e8, 0.]).unwrap();
        let weak = column.utilization(0., [0., 1e8]).unwrap();
        assert!(strong < weak);
    }
}
