use super::{Jet, SteelYieldSurface};
use sepika_math::dense_lu::CheckedDenseLu;
use smallvec::SmallVec;

const N: usize = 5;
const END_COMPONENTS: [[usize; 3]; 2] = [[0, 1, 2], [0, 3, 4]];
const TOL: f64 = 2e-10;
type Force = [f64; N];
type Stiffness = [[f64; N]; N];

#[derive(Clone, Debug)]
pub(crate) struct SteelProjection {
    /// 共通軸力 [N]、i端の強軸・弱軸、j端の強軸・弱軸の曲げモーメント [N·mm]。
    pub(crate) force: Force,
    /// 同じ順序での力－変形接線。
    pub(crate) tangent: Stiffness,
    /// i端、j端ごとの伸縮 [mm]、強軸回転、弱軸回転 [rad]。
    pub(crate) plastic_increment: [[f64; 3]; 2],
    /// 基本力に仕事共役な可撓端の等価塑性回転増分 [rad]。各端の強軸・弱軸の順。
    pub(crate) flex_rotation_increment: [[f64; 2]; 2],
}

#[derive(Clone, Debug, thiserror::Error)]
pub(crate) enum SteelProjectionError {
    #[error("鋼材端の降伏面に非有限値または範囲外の曲げ低減率が入力されました")]
    InvalidInput,
    #[error("両材端の降伏軸力を同時に満たす軸力がありません")]
    InfeasibleAxialForces,
    #[error("鋼材端の弾性剛性が正定値または端部解放ではありません")]
    InvalidStiffness,
    #[error("鋼材端の軸力・二軸曲げの局所釣合が収束しません")]
    Convergence,
}

/// 可撓端力を同じ実位置の N, Mz, My に写す。曲げ符号は各端の節点力に合わせる。
#[derive(Clone, Copy)]
pub(crate) struct SteelCut {
    pub end: usize,
    pub map: [[f64; N]; 3],
    pub offset: [f64; 3],
}

impl SteelCut {
    pub fn face(end: usize, axial_offset_n: f64) -> Self {
        Self {
            end,
            map: END_COMPONENTS[end].map(|slot| std::array::from_fn(|i| f64::from(i == slot))),
            offset: [axial_offset_n, 0., 0.],
        }
    }

    pub fn at(&self, x: Force) -> [f64; 3] {
        std::array::from_fn(|i| self.offset[i] + dot(self.map[i], x))
    }
}

impl SteelYieldSurface {
    pub(crate) fn scales(ends: &[Self; 2]) -> Force {
        let [[ni, mzi, myi], [nj, mzj, myj]] = ends.each_ref().map(|end| end.capacities());
        [ni.min(nj), mzi, myi, mzj, myj]
    }

    /// 前回確定までの塑性変形を控除した弾性予測を補正する。
    /// 要素の共通軸力に端別の軸力オフセット [N] を加えて各端を評価する。
    pub(crate) fn project(
        ends: &[Self; 2],
        trial_force: Force,
        elastic_stiffness: Stiffness,
        sections: &[SteelCut],
        bending_factors: [[f64; 2]; 2],
    ) -> Result<SteelProjection, SteelProjectionError> {
        if sections.is_empty() {
            return Err(SteelProjectionError::InvalidInput);
        }
        if trial_force
            .iter()
            .chain(
                sections
                    .iter()
                    .flat_map(|cut| cut.offset.iter().chain(cut.map.iter().flatten())),
            )
            .any(|v| !v.is_finite())
            || elastic_stiffness.iter().flatten().any(|v| !v.is_finite())
            || bending_factors
                .iter()
                .flatten()
                .any(|v| !(0.0..=1.0).contains(v))
        {
            return Err(SteelProjectionError::InvalidInput);
        }
        let scales = Self::scales(ends);
        let lower = sections
            .iter()
            .map(|s| (-ends[s.end].capacities[0] - s.offset[0]) / scales[0])
            .fold(f64::NEG_INFINITY, f64::max);
        let upper = sections
            .iter()
            .map(|s| (ends[s.end].capacities[0] - s.offset[0]) / scales[0])
            .fold(f64::INFINITY, f64::min);
        if lower > upper {
            return Err(SteelProjectionError::InfeasibleAxialForces);
        }
        if sections.iter().all(|cut| {
            let end = cut.end;
            let force = cut.at(trial_force);
            force[0].abs() <= ends[end].capacities[0]
                && ends[end].utilization(force, bending_factors[end]) <= 1.0 + TOL
        }) {
            return Ok(SteelProjection {
                force: trial_force,
                tangent: elastic_stiffness,
                plastic_increment: [[0.0; 3]; 2],
                flex_rotation_increment: [[0.0; 2]; 2],
            });
        }
        let trial = std::array::from_fn(|i| trial_force[i] / scales[i]);
        let mut stiffness = std::array::from_fn(|i| {
            std::array::from_fn(|j| elastic_stiffness[i][j] / scales[i] / scales[j])
        });
        let stiffness_scale = (0..N).map(|i| stiffness[i][i]).fold(0.0, f64::max);
        if !stiffness_scale.is_finite() || stiffness_scale <= 0.0 {
            return Err(SteelProjectionError::InvalidStiffness);
        }
        let free = std::array::from_fn(|i| stiffness[i][i] > 0.0);
        for i in 0..N {
            if stiffness[i][i] < 0.0 || (!free[i] && stiffness[i].iter().any(|v| *v != 0.0)) {
                return Err(SteelProjectionError::InvalidStiffness);
            }
            for value in &mut stiffness[i] {
                *value /= stiffness_scale;
            }
        }
        let metric =
            positive_inverse(stiffness, free).ok_or(SteelProjectionError::InvalidStiffness)?;
        let problem = ProjectionProblem {
            ends: *ends,
            trial,
            // 共通軸力と両端の曲げは尺度が違う。断面位置への補間も正規化前と同じ実単位で行う。
            sections: sections
                .iter()
                .map(|cut| {
                    let capacities = ends[cut.end].capacities;
                    SteelCut {
                        map: std::array::from_fn(|i| {
                            std::array::from_fn(|j| cut.map[i][j] * (scales[j] / capacities[i]))
                        }),
                        offset: std::array::from_fn(|i| cut.offset[i] / capacities[i]),
                        end: cut.end,
                    }
                })
                .collect(),
            bending_factors,
            metric,
            free,
        };
        let nearest = if trial[0] - lower <= upper - trial[0] {
            lower
        } else {
            upper
        };
        let farthest = if nearest == lower { upper } else { lower };
        let result = if (nearest - trial[0]).abs() < 0.05 || trial[0] < lower || trial[0] > upper {
            problem.at_tip(nearest)
        } else {
            None
        }
        .or_else(|| problem.within(lower, upper))
        .or_else(|| problem.at_tip(nearest))
        .or_else(|| problem.at_tip(farthest))
        .ok_or(SteelProjectionError::Convergence)?;
        Ok(SteelProjection {
            force: std::array::from_fn(|i| result.force[i] * scales[i]),
            tangent: std::array::from_fn(|i| {
                std::array::from_fn(|j| {
                    result.tangent[i][j] * stiffness_scale * scales[i] * scales[j]
                })
            }),
            flex_rotation_increment: std::array::from_fn(|end| {
                std::array::from_fn(|axis| {
                    result.flex_rotation_increment[end][axis]
                        / stiffness_scale
                        / scales[END_COMPONENTS[end][axis + 1]]
                })
            }),
            plastic_increment: std::array::from_fn(|end| {
                std::array::from_fn(|i| {
                    result.plastic_increment[end][i]
                        / stiffness_scale
                        / scales[END_COMPONENTS[end][i]]
                })
            }),
        })
    }
}

struct ProjectionProblem {
    ends: [SteelYieldSurface; 2],
    trial: Force,
    sections: SmallVec<[SteelCut; 4]>,
    bending_factors: [[f64; 2]; 2],
    metric: Stiffness,
    free: [bool; N],
}

#[derive(Clone, Copy)]
struct Constraint {
    end: usize,
    value: f64,
    normal: Force,
    section_normal: [f64; 3],
    curvature: Stiffness,
    scale: f64,
}

type Constraints = SmallVec<[Constraint; 6]>;
type Multipliers = SmallVec<[f64; 6]>;

impl Constraint {
    fn new(cut: &SteelCut, jet: Jet, free: [bool; N]) -> Self {
        let end = cut.end;
        let mut result = Self {
            end,
            value: jet.value,
            normal: [0.0; N],
            section_normal: std::array::from_fn(|i| {
                if i == 0 {
                    jet.gradient[0] * cut.map[0][0]
                } else if cut.map[i]
                    .iter()
                    .zip(free)
                    .any(|(weight, active)| active && *weight != 0.)
                {
                    jet.gradient[i]
                } else {
                    0.
                }
            }),
            curvature: [[0.0; N]; N],
            scale: 1.0,
        };
        for row in 0..N {
            if !free[row] {
                continue;
            }
            for i in 0..3 {
                let a = cut.map[i][row];
                if a == 0. {
                    continue;
                }
                result.normal[row] += a * jet.gradient[i];
                for (col, enabled) in free.iter().enumerate() {
                    if *enabled {
                        for j in 0..3 {
                            result.curvature[row][col] += a * jet.hessian[i][j] * cut.map[j][col];
                        }
                    }
                }
            }
        }
        let scale = max_abs(result.normal).max(1.0).recip();
        result.scale = scale;
        result.section_normal = result.section_normal.map(|value| value * scale);
        result.value *= scale;
        for (normal, curvature) in result.normal.iter_mut().zip(&mut result.curvature) {
            *normal *= scale;
            for value in curvature {
                *value *= scale;
            }
        }
        result
    }
}

impl ProjectionProblem {
    fn fixed(&self) -> [Option<f64>; N] {
        [
            None,
            (self.bending_factors[0][0] == 0.0).then_some(0.0),
            (self.bending_factors[0][1] == 0.0).then_some(0.0),
            (self.bending_factors[1][0] == 0.0).then_some(0.0),
            (self.bending_factors[1][1] == 0.0).then_some(0.0),
        ]
    }

    fn within(&self, lower: f64, upper: f64) -> Option<SteelProjection> {
        if lower == upper {
            return None;
        }
        let margin = 0.01 * (upper - lower);
        let mut seed = self.trial;
        seed[0] = seed[0].clamp(lower + margin, upper - margin);
        self.solve(seed, self.fixed(), [None; 2])
            .or_else(|| {
                // 純軸降伏点に近いほど曲げ方向を誤った初期値の曲率が大きくなる。
                let margin = 1e-4 * (upper - lower);
                let mut fixed = self.fixed();
                fixed[0] = Some(self.trial[0].clamp(lower + margin, upper - margin));
                let bending = self.solve(seed, fixed, [None; 2])?;
                self.solve(bending.force, self.fixed(), [None; 2])
            })
            .filter(|result| lower < result.force[0] && result.force[0] < upper)
            .or_else(|| {
                self.solve(
                    [(lower + upper) / 2.0, 0.0, 0.0, 0.0, 0.0],
                    self.fixed(),
                    [None; 2],
                )
                .filter(|result| lower < result.force[0] && result.force[0] < upper)
            })
    }

    fn at_tip(&self, axial: f64) -> Option<SteelProjection> {
        let mut fixed = self.fixed();
        fixed[0] = Some(axial);
        let mut tips = [None; 2];
        for cut in &self.sections {
            let n = axial * cut.map[0][0] + cut.offset[0];
            if (n.abs() - 1.).abs() <= 8. * f64::EPSILON {
                tips[cut.end] = Some(n.signum());
            }
        }
        for (tip, indices) in tips.iter().zip(END_COMPONENTS) {
            if tip.is_some() {
                fixed[indices[1]] = Some(0.0);
                fixed[indices[2]] = Some(0.0);
            }
        }
        self.solve(self.trial, fixed, tips)
    }

    fn constraints(&self, x: Force, free: [bool; N], tips: [Option<f64>; 2]) -> Constraints {
        let mut constraints = Constraints::new();
        for cut in &self.sections {
            let end = cut.end;
            let q = cut.at(x);
            if tips[end].is_none() || (q[0].abs() - 1.).abs() > 8. * f64::EPSILON {
                constraints.extend(
                    self.ends[end]
                        .interaction
                        .normalized_constraints(q, self.bending_factors[end])
                        .into_iter()
                        .map(|jet| Constraint::new(cut, jet, free)),
                );
            }
        }
        constraints
    }

    fn solve(
        &self,
        seed: Force,
        fixed: [Option<f64>; N],
        tips: [Option<f64>; 2],
    ) -> Option<SteelProjection> {
        let mut x = seed;
        let free = std::array::from_fn(|i| self.free[i] && fixed[i].is_none());
        for i in 0..N {
            if let Some(value) = fixed[i] {
                if !self.free[i] && value != self.trial[i] {
                    return None;
                }
                x[i] = value;
            } else if !self.free[i] {
                x[i] = self.trial[i];
            }
        }
        let elastic = positive_inverse(self.metric, free)?;
        let mut penalties = 1.0_f64;
        let mut previous_multipliers = Multipliers::new();
        let mut constraints = self.constraints(x, free, tips);
        for _ in 0..100 {
            let gradient = mat_vec(&self.metric, difference(x, self.trial));
            let newton = positive_inverse(
                lagrangian(self.metric, &constraints, &previous_multipliers),
                free,
            );
            let mut accepted = None;
            for inverse in newton.iter().chain(std::iter::once(&elastic)) {
                let Some((direction, multipliers)) =
                    quadratic_step(inverse, gradient, &constraints)
                else {
                    continue;
                };
                if max_abs(direction) <= TOL && raw_violation(&constraints) <= TOL {
                    return self.finish(x, fixed, tips, constraints, multipliers);
                }
                penalties = penalties.max(
                    1.5 * multipliers
                        .iter()
                        .zip(&constraints)
                        .map(|(v, c)| v.abs() * c.scale)
                        .fold(0.0, f64::max),
                );
                let violation_old = raw_violation(&constraints);
                let current = self.energy(x) + penalties * violation_old;
                let slope = dot(gradient, direction) - penalties * violation_old;
                let mut step = 1.0;
                for _ in 0..24 {
                    let candidate = std::array::from_fn(|i| x[i] + step * direction[i]);
                    // 純軸降伏点では法線が一意でないため、内側からの反復で降伏軸力を越えない。
                    if fixed[0].is_none()
                        && self
                            .sections
                            .iter()
                            .any(|s| (candidate[0] * s.map[0][0] + s.offset[0]).abs() >= 1.0)
                    {
                        step *= 0.5;
                        continue;
                    }
                    let values = self.constraints(candidate, free, tips);
                    let merit = self.energy(candidate) + penalties * raw_violation(&values);
                    if merit <= current + 1e-4 * step * slope + 8.0 * f64::EPSILON * current.abs() {
                        accepted = Some((candidate, values, multipliers));
                        break;
                    }
                    step *= 0.5;
                }
                if accepted.is_some() {
                    break;
                }
            }
            (x, constraints, previous_multipliers) = accepted?;
        }
        None
    }

    fn energy(&self, x: Force) -> f64 {
        let delta = difference(x, self.trial);
        0.5 * dot(delta, mat_vec(&self.metric, delta))
    }

    fn finish(
        &self,
        x: Force,
        fixed: [Option<f64>; N],
        tips: [Option<f64>; 2],
        constraints: Constraints,
        multipliers: Multipliers,
    ) -> Option<SteelProjection> {
        let free = std::array::from_fn(|i| self.free[i] && fixed[i].is_none());
        let residual = mat_vec(&self.metric, difference(self.trial, x));
        let mut plastic_increment = [[0.0; 3]; 2];
        let mut flex_rotation_increment = [[0.0; 2]; 2];
        for (end, indices) in END_COMPONENTS.iter().enumerate() {
            for i in 1..3 {
                if fixed[indices[i]].is_some() {
                    plastic_increment[end][i] = residual[indices[i]];
                    flex_rotation_increment[end][i - 1] = residual[indices[i]];
                }
            }
        }
        for (constraint, multiplier) in constraints.iter().zip(&multipliers) {
            // 補間の転置で生じる反対端の等価回転は、その端のヒンジ形成を意味しない。
            for (increment, normal) in plastic_increment[constraint.end]
                .iter_mut()
                .zip(constraint.section_normal)
            {
                *increment += multiplier * normal;
            }
            for i in 1..3 {
                for end in 0..2 {
                    let index = END_COMPONENTS[end][i];
                    flex_rotation_increment[end][i - 1] += multiplier * constraint.normal[index];
                }
            }
        }
        let axial_remainder = residual[0] - plastic_increment.iter().map(|p| p[0]).sum::<f64>();
        let tip_count = tips.iter().flatten().count();
        if tip_count != 0 {
            let mut free_axial = axial_remainder;
            for (end, sign) in tips
                .iter()
                .enumerate()
                .filter_map(|(end, sign)| sign.map(|sign| (end, sign)))
            {
                let [_, strong, weak] = plastic_increment[end];
                let minimum = sign
                    * (SteelYieldSurface::scales(&self.ends)[0] / self.ends[end].capacities[0])
                    * self.ends[end]
                        .interaction
                        .tip_normal_cost([strong, weak], self.bending_factors[end]);
                plastic_increment[end][0] = minimum;
                free_axial -= minimum;
            }
            let compatible: SmallVec<[usize; 2]> = (0..2)
                .filter(|&end| tips[end].is_some_and(|sign| sign * free_axial >= 0.0))
                .collect();
            if compatible.is_empty() {
                if free_axial.abs() > 20.0 * TOL * max_abs(residual).max(1.0) {
                    return None;
                }
                let end = tips.iter().position(Option::is_some)?;
                plastic_increment[end][0] += free_axial;
            } else {
                for &end in &compatible {
                    plastic_increment[end][0] += free_axial / compatible.len() as f64;
                }
            }
        } else if plastic_increment.iter().any(|p| p[0] != 0.0) {
            let end = plastic_increment
                .iter()
                .enumerate()
                .max_by(|(_, a), (_, b)| a[0].abs().total_cmp(&b[0].abs()))?
                .0;
            plastic_increment[end][0] += axial_remainder;
        }
        // 純軸降伏点では他端から補間した曲げが残る場合がある。
        if self.sections.iter().any(|cut| {
            let q = cut.at(x);
            (q[0].abs() - 1.).abs() <= 8. * f64::EPSILON && (q[1].abs() > TOL || q[2].abs() > TOL)
        }) {
            return None;
        }
        let tangent = consistent_tangent(
            lagrangian(self.metric, &constraints, &multipliers),
            free,
            &constraints,
            &multipliers,
        )?;
        Some(SteelProjection {
            force: x,
            tangent,
            plastic_increment,
            flex_rotation_increment,
        })
    }
}

fn quadratic_step(
    inverse: &Stiffness,
    gradient: Force,
    constraints: &[Constraint],
) -> Option<(Force, Multipliers)> {
    let free_step = mat_vec(inverse, gradient).map(|value| -value);
    let linear: Multipliers = constraints
        .iter()
        .map(|c| c.value + dot(c.normal, free_step))
        .collect();
    let response: SmallVec<[Force; 6]> = constraints
        .iter()
        .map(|c| mat_vec(inverse, c.normal))
        .collect();
    let count = constraints.len();
    let mut masks = (0..1_usize << count).collect::<SmallVec<[usize; 64]>>();
    let most_likely = (0..count)
        .filter(|&i| linear[i] > 0.0)
        .fold(0, |mask, i| mask | (1 << i));
    masks.sort_by_key(|mask| (mask ^ most_likely).count_ones());
    for mask in masks {
        let active: SmallVec<[usize; 6]> = (0..count).filter(|&i| mask & (1 << i) != 0).collect();
        if active.len() > N {
            continue;
        }
        let rhs: Multipliers = active.iter().map(|&i| linear[i]).collect();
        let Some(weights) =
            active_factor(constraints, &response, &active).and_then(|lu| lu.solve(&rhs, 1).ok())
        else {
            continue;
        };
        if weights.iter().any(|lambda| *lambda < -TOL) {
            continue;
        }
        let mut multipliers = smallvec::smallvec![0.0; count];
        let mut step = free_step;
        for (&index, weight) in active.iter().zip(weights) {
            multipliers[index] = weight.max(0.0);
            for (component, response) in step.iter_mut().zip(response[index]) {
                *component -= response * multipliers[index];
            }
        }
        if constraints
            .iter()
            .all(|c| c.value + dot(c.normal, step) <= 4.0 * TOL)
        {
            return Some((step, multipliers));
        }
    }
    None
}

fn consistent_tangent(
    hessian: Stiffness,
    free: [bool; N],
    constraints: &[Constraint],
    multipliers: &[f64],
) -> Option<Stiffness> {
    let active: SmallVec<[usize; 6]> = multipliers
        .iter()
        .enumerate()
        .filter_map(|(i, weight)| (*weight > 0.0).then_some(i))
        .collect();
    if active.is_empty() {
        return positive_inverse(hessian, free);
    }
    let size = N + active.len();
    let mut system = [0.0; 4 * N * N];
    let mut rhs = [0.0; 2 * N * N];
    // 降伏面の法線方向の曲率は非負に限らないため、制約を含む行列を直接解く。
    for i in 0..N {
        if free[i] {
            rhs[i * N + i] = 1.0;
            for j in (0..N).filter(|&j| free[j]) {
                system[i * size + j] = hessian[i][j];
            }
        } else {
            system[i * size + i] = 1.0;
        }
    }
    for (row, &index) in (N..).zip(&active) {
        for (col, &normal) in constraints[index].normal.iter().enumerate() {
            system[row * size + col] = normal;
            system[col * size + row] = normal;
        }
    }
    let solution = CheckedDenseLu::factorize(&system[..size * size], size)
        .ok()?
        .solve(&rhs[..size * N], N)
        .ok()?;
    Some(std::array::from_fn(|row| {
        std::array::from_fn(|col| solution[row * N + col])
    }))
}

fn active_factor(
    constraints: &[Constraint],
    response: &[Force],
    active: &[usize],
) -> Option<CheckedDenseLu> {
    let matrix: SmallVec<[f64; 36]> = active
        .iter()
        .flat_map(|&i| {
            active
                .iter()
                .map(move |&j| dot(constraints[i].normal, response[j]))
        })
        .collect();
    CheckedDenseLu::factorize(&matrix, active.len()).ok()
}

fn lagrangian(mut matrix: Stiffness, constraints: &[Constraint], multipliers: &[f64]) -> Stiffness {
    for (constraint, &weight) in constraints.iter().zip(multipliers) {
        for (row, curvature) in matrix.iter_mut().zip(constraint.curvature) {
            for (value, curvature) in row.iter_mut().zip(curvature) {
                *value += weight * curvature;
            }
        }
    }
    matrix
}

fn positive_inverse(matrix: Stiffness, free: [bool; N]) -> Option<Stiffness> {
    let mut lower = [[0.0; N]; N];
    for i in 0..N {
        if free[i] {
            for j in 0..=i {
                if free[j] {
                    let value =
                        matrix[i][j] - (0..j).map(|k| lower[i][k] * lower[j][k]).sum::<f64>();
                    if i == j {
                        if value <= 0.0 || !value.is_finite() {
                            return None;
                        }
                        lower[i][i] = value.sqrt();
                    } else {
                        lower[i][j] = value / lower[j][j];
                    }
                }
            }
        }
    }
    let mut inverse_lower = [[0.0; N]; N];
    for i in 0..N {
        if free[i] {
            inverse_lower[i][i] = lower[i][i].recip();
            for j in 0..i {
                inverse_lower[i][j] = -(j..i)
                    .map(|k| lower[i][k] * inverse_lower[k][j])
                    .sum::<f64>()
                    / lower[i][i];
            }
        }
    }
    Some(std::array::from_fn(|i| {
        std::array::from_fn(|j| {
            (i.max(j)..N)
                .map(|k| inverse_lower[k][i] * inverse_lower[k][j])
                .sum()
        })
    }))
}

fn raw_violation(constraints: &[Constraint]) -> f64 {
    constraints
        .iter()
        .map(|c| {
            if c.value.is_finite() {
                c.value.max(0.0) / c.scale
            } else {
                f64::INFINITY
            }
        })
        .sum()
}

fn difference(a: Force, b: Force) -> Force {
    std::array::from_fn(|i| a[i] - b[i])
}

fn mat_vec(matrix: &Stiffness, vector: Force) -> Force {
    std::array::from_fn(|i| dot(matrix[i], vector))
}

fn dot(a: Force, b: Force) -> f64 {
    a.into_iter().zip(b).map(|(x, y)| x * y).sum()
}

fn max_abs(vector: Force) -> f64 {
    vector.into_iter().map(f64::abs).fold(0.0, f64::max)
}
