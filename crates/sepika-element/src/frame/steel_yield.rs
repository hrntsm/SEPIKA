//! 鋼材端の全塑性降伏面。

use sepika_core::section_shape::SectionShape;
use std::f64::consts::PI;

mod projection;
pub(crate) use projection::{SteelCut, SteelProjection, SteelProjectionError};

#[derive(Clone, Copy, Debug)]
enum Interaction {
    H {
        flange_web_area_ratio: f64,
        weak_web_fraction: f64,
    },
    Box {
        side_fractions: [f64; 2],
        centerline_area_ratio: f64,
    },
    Pipe,
}

/// 両対称鋼断面の全塑性降伏面。軸力は引張正。
#[derive(Clone, Copy, Debug)]
pub struct SteelYieldSurface {
    interaction: Interaction,
    capacities: [f64; 3],
}

impl SteelYieldSurface {
    /// 降伏応力度は [N/mm²]。H形、矩形中空、円形中空の断面に適用できる。
    /// H形断面の片側フランジ面積とウェブ面積の比が 0.5 以下の場合はエラー。
    pub fn new(shape: &SectionShape, fy_n_per_mm2: f64) -> Result<Self, String> {
        let (interaction, capacities) = Self::section_properties(shape, fy_n_per_mm2)?;
        if let Interaction::H {
            flange_web_area_ratio,
            ..
        } = interaction
        {
            if flange_web_area_ratio <= 0.5 {
                return Err(format!(
                    "H形断面の弱軸全塑性相関式の適用範囲外です。片側フランジ面積とウェブ面積の比 Af/Aw={flange_web_area_ratio} に対し、Af/Aw > 0.5 が必要です"
                ));
            }
        }
        Ok(Self {
            interaction,
            capacities,
        })
    }

    /// 純軸降伏力 [N]、強軸・弱軸の純曲げ全塑性モーメント [N·mm] の順に返す。
    pub(crate) fn section_capacities(
        shape: &SectionShape,
        fy_n_per_mm2: f64,
    ) -> Result<[f64; 3], String> {
        Self::section_properties(shape, fy_n_per_mm2).map(|(_, capacities)| capacities)
    }

    fn section_properties(
        shape: &SectionShape,
        fy_n_per_mm2: f64,
    ) -> Result<(Interaction, [f64; 3]), String> {
        if !fy_n_per_mm2.is_finite() || fy_n_per_mm2 <= 0.0 {
            return Err("鋼材の降伏応力度が有限な正値ではありません".into());
        }
        let area_mm2 = shape.try_calc_area()?;
        let (interaction, weak_modulus_mm3) = match *shape {
            SectionShape::SteelH {
                height,
                width,
                web_thick,
                flange_thick,
                root_r,
            } => {
                let web_height = height - 2.0 * flange_thick;
                let web_area = web_height * web_thick;
                let r = root_r.unwrap_or(0.0);
                let fillet_area = (1.0 - PI / 4.0) * r.powi(2);
                let z_weak = (2.0 * flange_thick * width.powi(2) + web_height * web_thick.powi(2))
                    / 4.0
                    + 4.0 * ((web_thick / 2.0 + r) * fillet_area - r.powi(3) / 6.0);
                (
                    Interaction::H {
                        flange_web_area_ratio: width * flange_thick / web_area,
                        weak_web_fraction: web_area / area_mm2,
                    },
                    z_weak,
                )
            }
            SectionShape::SteelBox {
                height,
                width,
                thick,
                horizontal_thick,
                corner_r,
            } => {
                let vertical_clear = height - 2.0 * horizontal_thick;
                let horizontal_clear = width - 2.0 * thick;
                let plate_area = 2.0 * (vertical_clear * thick + width * horizontal_thick);
                let side_fractions = [
                    2.0 * vertical_clear * thick / plate_area,
                    2.0 * horizontal_clear * horizontal_thick / plate_area,
                ];
                let centerline_area_ratio = (width - thick) * horizontal_thick
                    / (2.0 * (height - horizontal_thick) * thick);
                let rotated = SectionShape::SteelBox {
                    height: width,
                    width: height,
                    thick: horizontal_thick,
                    horizontal_thick: thick,
                    corner_r,
                };
                (
                    Interaction::Box {
                        side_fractions,
                        centerline_area_ratio,
                    },
                    rotated
                        .try_plastic_modulus_strong()?
                        .ok_or("矩形中空断面の弱軸塑性断面係数を算定できません")?,
                )
            }
            SectionShape::SteelPipe { outer_dia, thick }
                if outer_dia.is_finite()
                    && thick.is_finite()
                    && thick > 0.0
                    && 2.0 * thick < outer_dia =>
            {
                (
                    Interaction::Pipe,
                    shape
                        .try_plastic_modulus_strong()?
                        .ok_or("円形中空断面の塑性断面係数を算定できません")?,
                )
            }
            _ => return Err("全塑性降伏面を適用できる鋼断面形状ではありません".into()),
        };
        let strong_modulus_mm3 = shape
            .try_plastic_modulus_strong()?
            .ok_or("強軸塑性断面係数を算定できません")?;
        let capacities =
            [area_mm2, strong_modulus_mm3, weak_modulus_mm3].map(|value| value * fy_n_per_mm2);
        if capacities
            .iter()
            .any(|value| !value.is_finite() || *value <= 0.0)
        {
            return Err("鋼断面の全塑性耐力が有限な正値ではありません".into());
        }
        Ok((interaction, capacities))
    }

    /// 純軸降伏力 \[N\]、強軸、弱軸の純曲げ全塑性モーメント [N·mm] の順に返す。
    pub fn capacities(&self) -> [f64; 3] {
        self.capacities
    }

    /// 有限の軸力 \[N\] に対する一軸全塑性モーメント [N·mm] を強軸、弱軸の順に返す。
    /// 軸力の絶対値が純軸降伏力以上なら両軸ともゼロ。
    pub fn moment_limits(&self, axial_force_n: f64) -> [f64; 2] {
        let n = (axial_force_n / self.capacities[0]).abs();
        if n >= 1.0 {
            return [0.0; 2];
        }
        let ratios = match self.interaction {
            Interaction::Pipe => [1.0_f64.min(1.25 * (1.0 - n)); 2],
            _ => self
                .interaction
                .moment_ratio_over_axial_gap(Jet::constant(n))
                .map(|ratio| ratio.value * (1.0 - n * n)),
        };
        std::array::from_fn(|i| ratios[i] * self.capacities[i + 1])
    }

    /// 力の順序は軸力 \[N\]、強軸曲げ、弱軸曲げ [N·mm]。境界では 1 を返す。
    /// 曲げ低減率は強軸、弱軸の順に 0 以上 1 以下。範囲外の入力は無限大を返す。
    pub fn utilization(&self, force: [f64; 3], bending_factors: [f64; 2]) -> f64 {
        if force.iter().any(|value| !value.is_finite())
            || bending_factors
                .iter()
                .any(|factor| !(0.0..=1.0).contains(factor))
        {
            return f64::INFINITY;
        }
        let n = (force[0] / self.capacities[0]).abs();
        let limits = self.moment_limits(force[0]);
        let moments: [Jet; 2] = std::array::from_fn(|i| {
            let capacity = limits[i] * bending_factors[i];
            Jet::constant(if capacity == 0.0 {
                if force[i + 1] == 0.0 {
                    0.0
                } else {
                    f64::INFINITY
                }
            } else {
                force[i + 1] / capacity
            })
        });
        if moments.iter().any(|m| !m.value.is_finite()) {
            return f64::INFINITY;
        }
        self.interaction
            .moment_gauges(moments)
            .into_iter()
            .map(|gauge| gauge.value)
            .fold(n, f64::max)
    }
}

impl Interaction {
    // 軸降伏点で曲げの正規化が特異にならないよう、両軸が共有する零因子を除いて評価する。
    fn moment_ratio_over_axial_gap(self, n: Jet) -> [Jet; 2] {
        fn strong(n: Jet, fraction: f64) -> Jet {
            if n.value <= fraction {
                (Jet::constant(1.0) - (n * n).scale(1.0 / (fraction * (2.0 - fraction))))
                    / (Jet::constant(1.0) - n * n)
            } else {
                (Jet::constant(1.0) + n)
                    .reciprocal()
                    .scale(2.0 / (2.0 - fraction))
            }
        }
        match self {
            Self::H {
                flange_web_area_ratio,
                weak_web_fraction,
            } => {
                let weak = if n.value <= weak_web_fraction {
                    (Jet::constant(1.0) - n * n).reciprocal()
                } else {
                    (Jet::constant(1.0 - 2.0 * weak_web_fraction) + n)
                        / (Jet::constant(1.0) + n).scale((1.0 - weak_web_fraction).powi(2))
                };
                [strong(n, 1.0 / (1.0 + 2.0 * flange_web_area_ratio)), weak]
            }
            Self::Box { side_fractions, .. } => side_fractions.map(|fraction| strong(n, fraction)),
            Self::Pipe => unreachable!(),
        }
    }

    fn moment_gauges(self, [strong, weak]: [Jet; 2]) -> smallvec::SmallVec<[Jet; 3]> {
        match self {
            // 共通の正規化では、式(3.5.3.a)の強軸項は式(3.5.5)の強軸項以下となる。
            Self::H { .. } => smallvec::smallvec![
                parabolic_gauge(strong, weak, 1.0),
                parabolic_gauge(strong, weak.scale(-1.0), 1.0),
            ],
            Self::Box {
                centerline_area_ratio,
                ..
            } => smallvec::smallvec![
                box_gauge(strong.abs(), weak.abs(), centerline_area_ratio),
                box_gauge(strong.abs(), weak.abs(), 0.5),
            ],
            Self::Pipe => smallvec::smallvec![(strong * strong + weak * weak).sqrt()],
        }
    }

    fn normalized_constraints(
        self,
        force: [f64; 3],
        bending_factors: [f64; 2],
    ) -> smallvec::SmallVec<[Jet; 3]> {
        let n = Jet::variable(force[0], 0);
        let moments = std::array::from_fn(|i| {
            if bending_factors[i] == 0.0 {
                Jet::constant(0.0)
            } else {
                Jet::variable(force[i + 1], i + 1).scale(bending_factors[i].recip())
            }
        });
        if matches!(self, Self::Pipe) {
            let radius = self.moment_gauges(moments)[0];
            let cone = radius.scale(0.8) - Jet::constant(1.0);
            return smallvec::smallvec![radius - Jet::constant(1.0), cone + n, cone - n];
        }
        let ratios = self.moment_ratio_over_axial_gap(n.abs());
        let offset = n * n - Jet::constant(1.0);
        let mut gauges = self.moment_gauges(std::array::from_fn(|i| moments[i] / ratios[i]));
        for gauge in &mut gauges {
            *gauge = *gauge + offset;
        }
        gauges
    }

    // 軸降伏点で曲げ方向が一意に決まらないため、隣接する降伏面全体に対して法線を判定する。
    fn tip_normal_cost(self, moments: [f64; 2], bending_factors: [f64; 2]) -> f64 {
        let slopes = match self {
            Self::Pipe => [1.25; 2],
            _ => self
                .moment_ratio_over_axial_gap(Jet::constant(1.0))
                .map(|ratio| 2.0 * ratio.value),
        };
        let [a, b] = std::array::from_fn(|i| moments[i].abs() * slopes[i] * bending_factors[i]);
        if matches!(self, Self::Pipe) {
            return a.hypot(b);
        }
        let ordinate = |x: f64| match self {
            Self::H { .. } => 1.0 - x * x,
            Self::Box {
                centerline_area_ratio,
                ..
            } => box_ordinate(x, centerline_area_ratio).min(box_ordinate(x, 0.5)),
            Self::Pipe => unreachable!(),
        };
        let support = |x: f64| a * x + b * ordinate(x);
        let (mut lower, mut upper) = (0.0, 1.0);
        for _ in 0..65 {
            let l = lower + (upper - lower) / 3.0;
            let u = upper - (upper - lower) / 3.0;
            if support(l) < support(u) {
                lower = l;
            } else {
                upper = u;
            }
        }
        support((lower + upper) / 2.0).max(a).max(b)
    }
}

fn box_ordinate(x: f64, rho: f64) -> f64 {
    if x >= 4.0 * rho / (4.0 * rho + 1.0) {
        ((1.0 - x) * (1.0 + 4.0 * rho)).sqrt() / (1.0 + rho)
    } else {
        1.0 - x * x * (1.0 + 4.0 * rho).powi(2) / (16.0 * rho * (1.0 + rho))
    }
}

fn box_gauge(strong: Jet, weak: Jet, rho: f64) -> Jet {
    let cross = (1.0 + 4.0 * rho) / (4.0 * rho * (1.0 + rho));
    if weak.value <= cross * strong.value {
        parabolic_gauge(weak, strong, (1.0 + rho).powi(2) / (1.0 + 4.0 * rho))
    } else {
        parabolic_gauge(
            strong,
            weak,
            (1.0 + 4.0 * rho).powi(2) / (16.0 * rho * (1.0 + rho)),
        )
    }
}

fn parabolic_gauge(quadratic: Jet, linear: Jet, coefficient: f64) -> Jet {
    (linear + (linear * linear + (quadratic * quadratic).scale(4.0 * coefficient)).sqrt())
        .scale(0.5)
}

#[derive(Clone, Copy)]
struct Jet {
    value: f64,
    gradient: [f64; 3],
    hessian: [[f64; 3]; 3],
}

impl Jet {
    fn constant(value: f64) -> Self {
        Self {
            value,
            gradient: [0.0; 3],
            hessian: [[0.0; 3]; 3],
        }
    }

    fn variable(value: f64, index: usize) -> Self {
        let mut jet = Self::constant(value);
        jet.gradient[index] = 1.0;
        jet
    }

    fn scalar(self, value: f64, first: f64, second: f64) -> Self {
        Self {
            value,
            gradient: self.gradient.map(|v| first * v),
            hessian: std::array::from_fn(|i| {
                std::array::from_fn(|j| {
                    first * self.hessian[i][j] + second * self.gradient[i] * self.gradient[j]
                })
            }),
        }
    }

    fn scale(self, factor: f64) -> Self {
        self.scalar(self.value * factor, factor, 0.0)
    }

    fn reciprocal(self) -> Self {
        let inv = self.value.recip();
        self.scalar(inv, -inv * inv, 2.0 * inv.powi(3))
    }

    fn sqrt(self) -> Self {
        let root = self.value.sqrt();
        if root == 0.0 {
            Self::constant(0.0)
        } else {
            self.scalar(root, 0.5 / root, -0.25 / root.powi(3))
        }
    }

    fn abs(self) -> Self {
        if self.value < 0.0 {
            self.scale(-1.0)
        } else {
            self
        }
    }

    fn product(self, rhs: Self) -> Self {
        Self {
            value: self.value * rhs.value,
            gradient: std::array::from_fn(|i| {
                self.gradient[i] * rhs.value + self.value * rhs.gradient[i]
            }),
            hessian: std::array::from_fn(|i| {
                std::array::from_fn(|j| {
                    self.hessian[i][j] * rhs.value
                        + self.value * rhs.hessian[i][j]
                        + self.gradient[i] * rhs.gradient[j]
                        + self.gradient[j] * rhs.gradient[i]
                })
            }),
        }
    }
}

impl std::ops::Add for Jet {
    type Output = Self;
    fn add(self, rhs: Self) -> Self {
        Self {
            value: self.value + rhs.value,
            gradient: std::array::from_fn(|i| self.gradient[i] + rhs.gradient[i]),
            hessian: std::array::from_fn(|i| {
                std::array::from_fn(|j| self.hessian[i][j] + rhs.hessian[i][j])
            }),
        }
    }
}

impl std::ops::Sub for Jet {
    type Output = Self;
    fn sub(self, rhs: Self) -> Self {
        std::ops::Add::add(self, rhs.scale(-1.0))
    }
}

impl std::ops::Mul for Jet {
    type Output = Self;
    fn mul(self, rhs: Self) -> Self {
        self.product(rhs)
    }
}

impl std::ops::Div for Jet {
    type Output = Self;
    fn div(self, rhs: Self) -> Self {
        self.product(rhs.reciprocal())
    }
}

#[cfg(test)]
mod tests;
