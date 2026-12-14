use sepika_core::section_shape::{RebarPoint, SectionShape};
use smallvec::SmallVec;

type Vector = [f64; 3];
type Matrix = [Vector; 3];

enum ConcreteSection {
    Rectangle { half_width: f64, half_depth: f64 },
    Circle,
}

struct Section {
    concrete: ConcreteSection,
    bars: Vec<RebarPoint>,
    bar_area: f64,
    scale_mm: f64,
    modulus_ratio: f64,
}

pub(super) struct SectionStress {
    pub(super) concrete_compression_mpa: f64,
    pub(super) steel_compression_mpa: f64,
    pub(super) steel_tension_mpa: f64,
}

pub(super) fn solve(
    shape: &SectionShape,
    modulus_ratio: f64,
    compression_n: f64,
    my_nmm: f64,
    mz_nmm: f64,
) -> Result<SectionStress, String> {
    let section = Section::from_shape(shape, modulus_ratio)?;
    let scale = section.scale_mm;
    let target = [compression_n, -my_nmm / scale, mz_nmm / scale];
    let norm = max_abs(target);
    if !target.into_iter().all(f64::is_finite) {
        return Err("RC柱の軸力・二軸曲げが有限ではありません".into());
    }
    if norm == 0.0 {
        return Ok(SectionStress {
            concrete_compression_mpa: 0.0,
            steel_compression_mpa: 0.0,
            steel_tension_mpa: 0.0,
        });
    }
    let state = section
        .equilibrium(target.map(|value| value / norm))
        .ok_or("RC柱の軸力と二方向の曲げの釣合いを確認できません")?;
    let concrete_compression = (state[0] + section.edge_offset(state)).max(0.0);
    let mut steel_compression: f64 = 0.0;
    let mut steel_tension: f64 = 0.0;
    for bar in &section.bars {
        let stress = dot(state, [1.0, bar.x, bar.y]) * modulus_ratio;
        steel_compression = steel_compression.max(stress);
        steel_tension = steel_tension.max(-stress);
    }
    let scale_mpa = norm / scale / scale;
    Ok(SectionStress {
        concrete_compression_mpa: concrete_compression * scale_mpa,
        steel_compression_mpa: steel_compression * scale_mpa,
        steel_tension_mpa: steel_tension * scale_mpa,
    })
}

pub(super) fn unconditional_moment_limits(
    shape: &SectionShape,
    modulus_ratio: f64,
    concrete_mpa: f64,
    steel_mpa: f64,
) -> Option<[f64; 2]> {
    let section = Section::from_shape(shape, modulus_ratio).ok()?;
    let [mut my, mut mz] = match section.concrete {
        ConcreteSection::Rectangle {
            half_width,
            half_depth,
        } => [
            concrete_mpa * half_width.powi(2) * half_depth,
            concrete_mpa * half_width * half_depth.powi(2),
        ],
        ConcreteSection::Circle => [2.0 / 3.0 * concrete_mpa; 2],
    };
    // 配筋位置でコンクリートを控除しない上限なら、未知の軸力・曲げが同時に作用しても超えられない。
    for bar in &section.bars {
        my += steel_mpa * section.bar_area * bar.x.abs();
        mz += steel_mpa * section.bar_area * bar.y.abs();
    }
    Some([my, mz].map(|value| value * section.scale_mm.powi(3)))
}

impl Section {
    fn from_shape(shape: &SectionShape, modulus_ratio: f64) -> Result<Self, String> {
        let (concrete, scale_mm, bars, bar_area) = match shape {
            SectionShape::RcColumnRect { b, d, rebar } => {
                let scale = b.max(*d) / 2.0;
                (
                    ConcreteSection::Rectangle {
                        half_width: b / 2.0 / scale,
                        half_depth: d / 2.0 / scale,
                    },
                    scale,
                    rebar.bar_positions(*b, *d),
                    rebar.main_dia.area_mm2(),
                )
            }
            SectionShape::RcColumnCircle { d, rebar } => (
                ConcreteSection::Circle,
                *d / 2.0,
                rebar.bar_positions(*d),
                rebar.main_dia.area_mm2(),
            ),
            _ => return Err("RC柱の断面形状を確認できません".into()),
        };
        let bars = bars.map_err(|error| format!("RC柱の主筋位置を確認できません（{error}）"))?;
        Self::new(concrete, scale_mm, bars, bar_area, modulus_ratio, "RC柱")
    }

    fn new(
        concrete: ConcreteSection,
        scale_mm: f64,
        mut bars: Vec<RebarPoint>,
        bar_area: f64,
        modulus_ratio: f64,
        member: &str,
    ) -> Result<Self, String> {
        if !scale_mm.is_finite() || scale_mm <= 0.0 || bars.is_empty() {
            return Err(format!("{member}の断面寸法または主筋位置を確認できません"));
        }
        let bar_area = bar_area / scale_mm / scale_mm;
        if !bar_area.is_finite()
            || bar_area <= 0.0
            || !modulus_ratio.is_finite()
            || modulus_ratio <= 1.0
        {
            return Err(format!(
                "{member}の主筋面積またはヤング係数比を確認できません"
            ));
        }
        for bar in &mut bars {
            bar.x /= scale_mm;
            bar.y /= scale_mm;
        }
        Ok(Self {
            concrete,
            bars,
            bar_area,
            scale_mm,
            modulus_ratio,
        })
    }

    fn edge_offset(&self, state: Vector) -> f64 {
        match self.concrete {
            ConcreteSection::Rectangle {
                half_width,
                half_depth,
            } => state[1].abs() * half_width + state[2].abs() * half_depth,
            ConcreteSection::Circle => state[1].hypot(state[2]),
        }
    }

    fn stiffness(&self, state: Vector) -> Matrix {
        let radius = self.edge_offset(state);
        let mut stiffness = if state[0] <= -radius {
            [[0.0; 3]; 3]
        } else {
            match self.concrete {
                ConcreteSection::Rectangle {
                    half_width,
                    half_depth,
                } => rectangle_stiffness(state, half_width, half_depth),
                ConcreteSection::Circle if state[0] >= radius => full_circle_stiffness(),
                ConcreteSection::Circle => circle_stiffness(state, radius),
            }
        };
        for bar in &self.bars {
            let basis = [1.0, bar.x, bar.y];
            let overlap = (dot(state, basis) > 0.0) as u8 as f64;
            add_outer(
                &mut stiffness,
                basis,
                (self.modulus_ratio - overlap) * self.bar_area,
            );
        }
        stiffness
    }

    fn equilibrium(&self, target: Vector) -> Option<Vector> {
        let mut state = [0.0; 3];
        for _ in 0..60 {
            let stiffness = self.stiffness(state);
            let internal = stiffness.map(|row| dot(row, state));
            let residual = std::array::from_fn(|i| target[i] - internal[i]);
            let error = max_abs(residual);
            if error <= 2.0e-13 {
                return Some(state);
            }
            let increment = solve_positive_definite(stiffness, residual)?;
            let energy = dot(state, internal) / 2.0 - dot(state, target);
            let slope = -dot(residual, increment);
            let mut step: f64 = 1.0;
            state = (0..30).find_map(|_| {
                let trial = std::array::from_fn(|i| step.mul_add(increment[i], state[i]));
                let trial_internal = self.stiffness(trial).map(|row| dot(row, trial));
                let trial_energy = dot(trial, trial_internal) / 2.0 - dot(trial, target);
                let trial_error = max_abs(std::array::from_fn(|i| target[i] - trial_internal[i]));
                let accepted =
                    trial_energy <= energy + 1.0e-4 * step * slope || trial_error <= 0.5 * error;
                step *= 0.5;
                accepted.then_some(trial)
            })?;
        }
        None
    }
}

pub(super) fn beam_axial_stresses(
    width_mm: f64,
    depth_mm: f64,
    bars: &[RebarPoint],
    area_mm2: f64,
    modulus_ratio: f64,
    axial_n: f64,
    mz_nmm: f64,
) -> Result<Vec<f64>, String> {
    let scale = width_mm.max(depth_mm) / 2.0;
    let section = Section::new(
        ConcreteSection::Rectangle {
            half_width: width_mm / 2.0 / scale,
            half_depth: depth_mm / 2.0 / scale,
        },
        scale,
        bars.to_vec(),
        area_mm2,
        modulus_ratio,
        "RC梁",
    )?;
    // 断面の釣合いは圧縮正、解析軸力と梁主筋の応力度は引張正。
    let target = [-axial_n, 0.0, mz_nmm / scale];
    let norm = max_abs(target);
    let state = section
        .equilibrium(target.map(|value| value / norm))
        .ok_or("RC梁の軸力と強軸曲げの釣合いを確認できません")?;
    if state[0].abs() >= section.edge_offset(state) {
        return Err("RC梁の全断面引張・全断面圧縮は応力度の自動取得の対象外です".into());
    }
    let factor = -modulus_ratio * (norm / scale / scale);
    Ok(section
        .bars
        .iter()
        .map(|bar| dot(state, [1.0, bar.x, bar.y]) * factor)
        .collect())
}

fn rectangle_stiffness(state: Vector, w: f64, h: f64) -> Matrix {
    let area = 4.0 * w * h;
    if state[0] >= state[1].abs() * w + state[2].abs() * h {
        return [
            [area, 0.0, 0.0],
            [0.0, area * w * w / 3.0, 0.0],
            [0.0, 0.0, area * h * h / 3.0],
        ];
    }
    let corners = [[1.0, -w, -h], [1.0, w, -h], [1.0, w, h], [1.0, -w, h]];
    let mut vertices = SmallVec::<[Vector; 6]>::new();
    for (a, b) in corners.into_iter().zip(corners.into_iter().cycle().skip(1)) {
        let sa = dot(state, a);
        let sb = dot(state, b);
        if sa >= 0.0 {
            vertices.push(a);
        }
        if (sa > 0.0 && sb < 0.0) || (sa < 0.0 && sb > 0.0) {
            let t = sa / (sa - sb);
            vertices.push(std::array::from_fn(|i| t.mul_add(b[i] - a[i], a[i])));
        }
    }
    let mut stiffness = [[0.0; 3]; 3];
    if let Some(&a) = vertices.first() {
        for edge in vertices[1..].windows(2) {
            let b = edge[0];
            let c = edge[1];
            let area = ((b[1] - a[1]) * (c[2] - a[2]) - (c[1] - a[1]) * (b[2] - a[2])).abs() / 2.0;
            for vertex in [a, b, c] {
                let basis = std::array::from_fn(|i| (a[i] + b[i] + c[i] + 3.0 * vertex[i]) / 6.0);
                add_outer(&mut stiffness, basis, area / 3.0);
            }
        }
    }
    stiffness
}

fn full_circle_stiffness() -> Matrix {
    let pi = std::f64::consts::PI;
    [[pi, 0.0, 0.0], [0.0, pi / 4.0, 0.0], [0.0, 0.0, pi / 4.0]]
}

fn circle_stiffness(state: Vector, radius: f64) -> Matrix {
    const GAUSS: [(f64, f64); 6] = [
        (0.125_233_408_511_468_9, 0.249_147_045_813_402_8),
        (0.367_831_498_998_180_2, 0.233_492_536_538_354_8),
        (0.587_317_954_286_617_5, 0.203_167_426_723_065_9),
        (0.769_902_674_194_304_7, 0.160_078_328_543_346_2),
        (0.904_117_256_370_474_9, 0.106_939_325_995_318_4),
        (0.981_560_634_246_719_2, 0.047_175_336_386_511_83),
    ];
    let (mut stiffness, sign) = if state[0] > 0.0 {
        (full_circle_stiffness(), -1.0)
    } else {
        ([[0.0; 3]; 3], 1.0)
    };
    let x = sign * state[1] / radius;
    let y = sign * state[2] / radius;
    let half_angle = (state[0].abs() / radius).min(1.0).acos() / 2.0;
    // 角度で積分して円弧端の平方根の特異性と薄い圧縮域での差の桁落ちを避ける。
    for (node, weight) in GAUSS {
        for node in [-node, node] {
            let (sin, cos) = (half_angle * (1.0 + node)).sin_cos();
            let strip = sign * 2.0 * half_angle * weight * sin * sin;
            add_outer(&mut stiffness, [1.0, x * cos, y * cos], strip);
            add_outer(&mut stiffness, [0.0, -y, x], strip * sin * sin / 3.0);
        }
    }
    stiffness
}

fn add_outer(matrix: &mut Matrix, vector: Vector, weight: f64) {
    for (row, value) in matrix.iter_mut().zip(vector) {
        for (slot, other) in row.iter_mut().zip(vector) {
            *slot += weight * value * other;
        }
    }
}

fn dot(a: Vector, b: Vector) -> f64 {
    a[0].mul_add(b[0], a[1].mul_add(b[1], a[2] * b[2]))
}

fn max_abs(values: Vector) -> f64 {
    values.into_iter().map(f64::abs).fold(0.0, f64::max)
}

fn solve_positive_definite(a: Matrix, b: Vector) -> Option<Vector> {
    let l00 = a[0][0].sqrt();
    let l10 = a[1][0] / l00;
    let l20 = a[2][0] / l00;
    let l11 = (a[1][1] - l10 * l10).sqrt();
    let l21 = (a[2][1] - l20 * l10) / l11;
    let l22 = (a[2][2] - l20 * l20 - l21 * l21).sqrt();
    let y0 = b[0] / l00;
    let y1 = (b[1] - l10 * y0) / l11;
    let y2 = (b[2] - l20 * y0 - l21 * y1) / l22;
    let x2 = y2 / l22;
    let x1 = (y1 - l21 * x2) / l11;
    let x0 = (y0 - l10 * x1 - l20 * x2) / l00;
    let result = [x0, x1, x2];
    result.into_iter().all(f64::is_finite).then_some(result)
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_relative_eq;
    use sepika_core::section_shape::{
        CircleColumnHoop, CircleColumnHoopKind, RcCircleColumnRebar, RcRectColumnRebar, RebarSize,
        RectColumnHoop,
    };
    use std::f64::consts::{PI, SQRT_2};

    #[test]
    fn rectangular_section_under_compression_and_two_moments() {
        let shape = SectionShape::RcColumnRect {
            b: 400.0,
            d: 600.0,
            rebar: RcRectColumnRebar {
                main_dia: RebarSize::DiameterMm(20.0),
                x: vec![2],
                y: vec![2],
                cover: 30.0,
                hoop: RectColumnHoop {
                    dia: RebarSize::DiameterMm(10.0),
                    pitch: 100.0,
                    legs_x: 2,
                    legs_y: 2,
                },
            },
        };
        // 四隅の鉄筋座標は (±150, ±250)。全断面が圧縮で線形応力度は 5 + 0.004z - 0.005y。
        let additional_area = 14.0 * 400.0 * PI;
        let n = 5.0 * (240_000.0 + additional_area);
        let my = -0.004 * (3.2e9 + additional_area * 150.0_f64.powi(2));
        let mz = -0.005 * (7.2e9 + additional_area * 250.0_f64.powi(2));
        let stress = solve(&shape, 15.0, n, my, mz).unwrap();
        assert_relative_eq!(stress.concrete_compression_mpa, 7.3, epsilon = 1.0e-10);
        assert_relative_eq!(stress.steel_compression_mpa, 102.75, epsilon = 1.0e-10);
        assert_eq!(stress.steel_tension_mpa, 0.0);

        // 応力度0.01(z + y) - 3の圧縮域は直角二等辺三角形。圧縮力の作用点は (150, 250)。
        let concrete_n = 40_000.0 / 3.0;
        let bar_area = 100.0 * PI;
        let stress = solve(
            &shape,
            15.0,
            concrete_n - 181.0 * bar_area,
            -(150.0 * concrete_n + 13_350.0 * bar_area),
            250.0 * concrete_n + 37_250.0 * bar_area,
        )
        .unwrap();
        assert_relative_eq!(stress.concrete_compression_mpa, 2.0, epsilon = 1.0e-10);
        assert_relative_eq!(stress.steel_compression_mpa, 15.0, epsilon = 1.0e-10);
        assert_relative_eq!(stress.steel_tension_mpa, 105.0, epsilon = 1.0e-10);
    }

    #[test]
    fn circular_section_with_half_disk_in_compression() {
        let shape = SectionShape::RcColumnCircle {
            d: 600.0,
            rebar: RcCircleColumnRebar {
                main_dia: RebarSize::DiameterMm(20.0),
                count: 8,
                cover: 30.0,
                hoop: CircleColumnHoop {
                    dia: RebarSize::DiameterMm(10.0),
                    pitch: 100.0,
                    kind: CircleColumnHoopKind::SingleSpiral,
                },
            },
        };
        // 中立軸が円中心。半円の一次・二次モーメントは 2r³/3、πr⁴/8。主筋半径は250 mm。
        let gradient = 4.0 / 300.0;
        let n = gradient * (18_000_000.0 - 100.0 * PI * 250.0 * (1.0 + SQRT_2));
        let my = -gradient * (PI * 300.0_f64.powi(4) / 8.0 + 58.0 * 100.0 * PI * 250.0_f64.powi(2));
        let stress = solve(&shape, 15.0, n, my, 0.0).unwrap();
        assert_relative_eq!(stress.concrete_compression_mpa, 4.0, epsilon = 1.0e-10);
        assert_relative_eq!(stress.steel_compression_mpa, 50.0, epsilon = 1.0e-10);
        assert_relative_eq!(stress.steel_tension_mpa, 50.0, epsilon = 1.0e-10);
    }

    #[test]
    fn circular_section_with_near_full_compression_converges() {
        let shape = SectionShape::RcColumnCircle {
            d: 600.0,
            rebar: RcCircleColumnRebar {
                main_dia: RebarSize::DiameterMm(25.0),
                count: 9,
                cover: 37.5,
                hoop: CircleColumnHoop {
                    dia: RebarSize::DiameterMm(10.0),
                    pitch: 100.0,
                    kind: CircleColumnHoopKind::SingleSpiral,
                },
            },
        };
        let stress = solve(
            &shape,
            15.0,
            344_593.444_190_630_34,
            23_331_607.740_518_887,
            13_870_764.252_272_453,
        )
        .unwrap();
        assert_relative_eq!(stress.concrete_compression_mpa, 2.0, epsilon = 1.0e-8);
        assert_relative_eq!(stress.steel_compression_mpa, 26.790_118_8, epsilon = 1.0e-7);
        assert_eq!(stress.steel_tension_mpa, 0.0);
    }
}
