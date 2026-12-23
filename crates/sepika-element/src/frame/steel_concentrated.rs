use super::beam::{BeamElement, MemberForces};
use super::rigid_arm;
use super::steel_shear::{SteelShear, SteelShearBending, SteelShearDemand};
use super::steel_yield::{SteelCut, SteelProjection, SteelProjectionError, SteelYieldSurface};
use crate::behavior::{
    downcast_snapshot, node_global_dofs, validate_trial_increment, CheckpointError, Ctx,
    ElementBehavior, ElementUpdateError, LoadedFrameResponse, LocalMat, LocalVec, MassOption,
    SteelEndPlasticState, SteelEndShearBendingStatus,
};
use crate::factory::StrengthBasis;
use sepika_core::dof::DofMap;
use sepika_core::model::{ElementData, EndCondition, MemberLoad, MemberLoadKind, Model};
use smallvec::SmallVec;
use std::any::Any;

#[cfg(test)]
mod tests;

// 軸伸縮は両端の和で独立変形が一つになる。
const BASIC_DOFS: [usize; 5] = [6, 5, 4, 11, 10];

#[derive(Clone, Default, serde::Serialize, serde::Deserialize)]
struct State {
    displacement: [f64; 12],
    loads: Vec<MemberLoad>,
    plastic: [SteelEndPlasticState; 2],
    flex_rotation_rad: [[f64; 2]; 2],
    tangent: Option<[[f64; 5]; 5]>,
}

#[derive(Clone, Default, serde::Serialize, serde::Deserialize)]
struct History {
    committed: State,
    trial: State,
}

pub(crate) struct SteelConcentratedBeam {
    elastic: BeamElement,
    surfaces: [SteelYieldSurface; 2],
    shear: [SteelShear; 2],
    elastic_flex: LocalMat,
    elastic_basic: [[f64; 5]; 5],
    lengths_mm: [f64; 2],
    pub(crate) gravity_face_force: Option<[f64; 12]>,
    history: History,
}

pub(crate) fn yield_surface(
    data: &ElementData,
    model: &Model,
    basis: StrengthBasis,
) -> Result<SteelYieldSurface, String> {
    let section = model.element_section(data).ok_or("断面が未割当です")?;
    let shape = section.shape.as_ref().ok_or("鋼断面形状が未指定です")?;
    let fy_mpa = basis
        .steel_yield_mpa(data, model)?
        .ok_or("鋼材の降伏強度が未指定です")?;
    SteelYieldSurface::new(shape, fy_mpa)
}

impl SteelConcentratedBeam {
    pub(crate) fn new(
        data: &ElementData,
        model: &Model,
        basis: StrengthBasis,
    ) -> Result<Self, String> {
        let elastic = BeamElement::try_new(data, model)?;
        elastic.validate_stiffness()?;
        let lengths_mm = elastic.flex_lengths_mm();
        let elastic_flex = elastic.local_stiffness_flex();
        let [i, j] = elastic.end_cond.map(|end| match end {
            EndCondition::Fixed => true,
            EndCondition::Pinned => false,
            EndCondition::SemiRigid { k_theta } => k_theta > 0.0,
        });
        let active = [true, i, i, j, j];
        let elastic_basic = std::array::from_fn(|i| {
            std::array::from_fn(|j| {
                if active[i] && active[j] {
                    elastic_flex.get(BASIC_DOFS[i], BASIC_DOFS[j])
                } else {
                    0.0
                }
            })
        });
        let at = |end| -> Result<_, String> {
            let local =
                model.member_at_position(data, sepika_core::model::MemberPosition::end(end));
            let surface = yield_surface(&local, model, basis)?;
            let shear = SteelShear::from_model(model, &local, basis)?
                .ok_or("鋼材端のせん断照査を構成できません")?;
            Ok((surface, shear))
        };
        let (i, si) = at(0).map_err(|e| format!("i端: {e}"))?;
        let (j, sj) = at(1).map_err(|e| format!("j端: {e}"))?;
        Ok(Self {
            elastic,
            surfaces: [i, j],
            shear: [si, sj],
            elastic_flex,
            elastic_basic,
            lengths_mm,
            gravity_face_force: None,
            history: History::default(),
        })
    }

    fn response(
        &self,
        displacement: &[f64; 12],
        loads: &[MemberLoad],
        plastic: &[SteelEndPlasticState; 2],
        flex_rotation_rad: &[[f64; 2]; 2],
    ) -> Result<LoadedFrameResponse, String> {
        let mut plastic_flex = [0.0; 12];
        plastic_flex[6] = plastic[0].deformation[0] + plastic[1].deformation[0];
        for end in 0..2 {
            plastic_flex[6 * end + 5] = flex_rotation_rad[end][0];
            plastic_flex[6 * end + 4] = flex_rotation_rad[end][1];
        }
        let plastic_node = rigid_arm::to_flex_disp_by_axis(
            &plastic_flex,
            rigid_arm::inverse(self.elastic.bending_arms_mm()),
        );
        let plastic_global = self.elastic.axis.rotate_to_global(&plastic_node);
        let elastic_global: [f64; 12] =
            std::array::from_fn(|i| displacement[i] - plastic_global[i]);
        self.elastic.loaded_response(&elastic_global, loads, None)
    }

    fn current_response(&self) -> Result<LoadedFrameResponse, String> {
        let state = &self.history.trial;
        self.response(
            &state.displacement,
            &state.loads,
            &state.plastic,
            &state.flex_rotation_rad,
        )
    }

    fn has_constant_shear(&self, loads: &[MemberLoad]) -> bool {
        let [y, z] = self.elastic.bending_arms_mm();
        let i_mm = y[0].min(z[0]);
        let j_mm = self.elastic.length - y[1].min(z[1]);
        loads.iter().all(|load| match load.kind {
            MemberLoadKind::Point { a, p } => p == 0.0 || a <= i_mm || a >= j_mm,
            MemberLoadKind::Distributed { a, b, w1, w2 } => {
                (w1 == 0.0 && w2 == 0.0) || b.min(j_mm) <= a.max(i_mm)
            }
        })
    }

    fn demand(
        &self,
        response: &LoadedFrameResponse,
        loads: &[MemberLoad],
    ) -> Result<SteelShearDemand, String> {
        let f = &response.flex_face_force_local;
        let [i, j] = response.section.flex_face_point_loads();
        let [i, j] = [i?, j?];
        Ok(SteelShearDemand {
            axial_compression_n: [f[0] + i[0], -f[6] - j[0]],
            moments_nmm: [[-f[5], -f[4]], [f[11], f[10]]],
            shear_n: [[f[1] + i[1], f[2] + i[2]], [-f[7] - j[1], -f[8] - j[2]]],
            flexible_length_mm: self.lengths_mm,
            constant_shear: self.has_constant_shear(loads),
        })
    }

    fn yield_sections(
        &self,
        response: &LoadedFrameResponse,
        trial: [f64; 5],
        demand: &SteelShearDemand,
    ) -> Result<SmallVec<[SteelCut; 4]>, String> {
        let arms = self.elastic.bending_arms_mm();
        let mut cuts = SmallVec::<[SteelCut; 4]>::new();
        for end in 0..2 {
            let [y, z] = arms.map(|a| a[end]);
            if arms[0] == arms[1] {
                cuts.push(SteelCut::face(
                    end,
                    -demand.axial_compression_n[end] - trial[0],
                ));
                continue;
            }
            let sign = if end == 0 { -1. } else { 1. };
            for arm in [y, z].into_iter().take(if y == z { 1 } else { 2 }) {
                let x_mm = if end == 0 {
                    arm
                } else {
                    self.elastic.length - arm
                };
                let [n, _, _, _, my, mz] =
                    response
                        .section
                        .at_section_face_mm(x_mm, self.elastic.length, end == 0)?;
                let mut cut = SteelCut::face(end, n? - trial[0]);
                for (axis, moment) in [mz?, my?].into_iter().enumerate() {
                    let distance = arm - arms[axis][end];
                    let row = &mut cut.map[1 + axis];
                    if distance < 0. || distance > self.lengths_mm[axis] {
                        *row = [0.; 5];
                    } else if distance > 0. {
                        let t = distance / self.lengths_mm[axis];
                        row[1 + axis + 2 * end] = 1. - t;
                        row[1 + axis + 2 * (1 - end)] = -t;
                        cut.offset[1 + axis] = sign * moment - cut.at(trial)[1 + axis];
                    }
                }
                cuts.push(cut);
            }
        }
        if let Some(gravity) = self.gravity_face_force {
            let base = BASIC_DOFS.map(|i| gravity[i]);
            for cut in &mut cuts {
                // 同じ部材荷重の断面間の曲げは差分で消える。
                let initial = cut.at(base);
                for c in [1, 2] {
                    cut.offset[c] -= initial[c];
                }
            }
        }
        Ok(cuts)
    }

    fn project(
        &self,
        cuts: &[SteelCut],
        trial_force: [f64; 5],
        demand: &SteelShearDemand,
    ) -> Result<(SteelProjection, [[f64; 2]; 2]), ElementUpdateError> {
        let shear = SteelShear::assess_ends(
            self.shear.each_ref(),
            self.demand_at_force(demand, trial_force, trial_force),
        )?;
        let mut factors = shear_factors(shear.map(|end| end.bending));
        let mut restarted = [false; 2];
        for _ in 0..64 {
            let projection = SteelYieldSurface::project(
                &self.surfaces,
                trial_force,
                self.elastic_basic,
                cuts,
                factors,
            )
            .map_err(|error| {
                if matches!(error, SteelProjectionError::Convergence) {
                    ElementUpdateError::SteelPlasticConvergence(error.to_string())
                } else {
                    ElementUpdateError::Other(error.to_string())
                }
            })?;
            let shear = SteelShear::assess_ends(
                self.shear.each_ref(),
                self.demand_at_force(demand, trial_force, projection.force),
            )?;
            let target = shear_factors(shear.map(|end| end.bending));
            if factors
                .iter()
                .flatten()
                .zip(target.iter().flatten())
                .all(|(used, next)| (used - next).abs() <= 1e-10)
            {
                let mut retry = false;
                if has_plastic_increment(&projection) {
                    // 無低減解がせん断上限を超えても、低減で曲げとせん断がともに下がる場合がある。
                    for end in 0..2 {
                        let seed = shear[end].restart_reduction;
                        if let Some(seed) =
                            seed.filter(|seed| *seed != factors[end] && !restarted[end])
                        {
                            factors[end] = seed;
                            restarted[end] = true;
                            retry = true;
                        }
                    }
                }
                if retry {
                    continue;
                }
                if shear.iter().zip(restarted).any(|(end, restarted)| {
                    restarted && matches!(end.bending, SteelShearBending::Unsupported(_))
                }) {
                    return Err(ElementUpdateError::SteelPlasticConvergence(
                        "せん断耐力の範囲内で材端曲げ耐力の低減が収束しません".into(),
                    ));
                }
                return Ok((projection, target));
            }
            for end in 0..2 {
                for axis in 0..2 {
                    factors[end][axis] = factors[end][axis].midpoint(target[end][axis]);
                }
            }
        }
        Err(ElementUpdateError::SteelPlasticConvergence(
            "材端の軸力・二軸曲げとせん断力による曲げ低減の釣合いが収束しません".into(),
        ))
    }

    fn demand_at_force(
        &self,
        demand: &SteelShearDemand,
        trial_force: [f64; 5],
        force: [f64; 5],
    ) -> SteelShearDemand {
        let delta: [f64; 5] = std::array::from_fn(|i| force[i] - trial_force[i]);
        let dq_n = [
            (delta[1] + delta[3]) / self.lengths_mm[0],
            -(delta[2] + delta[4]) / self.lengths_mm[1],
        ];
        SteelShearDemand {
            axial_compression_n: demand.axial_compression_n.map(|n| n - delta[0]),
            moments_nmm: [[-force[1], -force[2]], [force[3], force[4]]],
            shear_n: demand
                .shear_n
                .map(|q| std::array::from_fn(|axis| q[axis] + dq_n[axis])),
            flexible_length_mm: demand.flexible_length_mm,
            constant_shear: demand.constant_shear,
        }
    }

    fn shear_coupled_tangent(
        &self,
        cuts: &[SteelCut],
        trial_force: [f64; 5],
        demand: &SteelShearDemand,
        projection: &SteelProjection,
        factors: [[f64; 2]; 2],
    ) -> [[f64; 5]; 5] {
        let mut tangent = projection.tangent;
        if factors == [[1.0; 2]; 2] || !has_plastic_increment(projection) {
            return tangent;
        }
        let capacities = SteelYieldSurface::scales(&self.surfaces);
        for j in 0..5 {
            let k = self.elastic_basic[j][j];
            if k <= 0.0 {
                continue;
            }
            let h = 1e-6 * capacities[j] / k;
            let difference = [h, -h].map(|side| {
                let force =
                    std::array::from_fn(|i| trial_force[i] + side * self.elastic_basic[i][j]);
                let perturbed = self.demand_at_force(demand, trial_force, force);
                self.project(cuts, force, &perturbed)
            });
            // 適用条件の境界をまたぐ差分を接線にすると不連続量を剛性に含めてしまう。
            if let [Ok((plus, plus_factors)), Ok((minus, minus_factors))] = difference {
                let same_pattern = [plus_factors, minus_factors].iter().all(|side| {
                    side.iter()
                        .flatten()
                        .zip(factors.iter().flatten())
                        .all(|(a, b)| (*a < 1.0) == (*b < 1.0))
                });
                if same_pattern && has_plastic_increment(&plus) && has_plastic_increment(&minus) {
                    for i in 0..5 {
                        tangent[i][j] = (plus.force[i] - minus.force[i]) / (2.0 * h);
                    }
                }
            }
        }
        tangent
    }

    fn basic_tangent_to_global(&self, basic: &[[f64; 5]; 5]) -> LocalMat {
        let mut b = [[0.0; 12]; 5];
        b[0][0] = -1.0;
        for (row, &dof) in BASIC_DOFS.iter().enumerate() {
            b[row][dof] = 1.0;
        }
        let inv_l = 1.0 / self.lengths_mm[0];
        for row in [1, 3] {
            b[row][1] = inv_l;
            b[row][7] = -inv_l;
        }
        let inv_l = 1.0 / self.lengths_mm[1];
        for row in [2, 4] {
            b[row][2] = -inv_l;
            b[row][8] = inv_l;
        }
        let mut flex = LocalMat::zeros(12);
        for i in 0..12 {
            for j in 0..12 {
                let stiffness = (0..5)
                    .map(|p| b[p][i] * (0..5).map(|q| basic[p][q] * b[q][j]).sum::<f64>())
                    .sum();
                flex.set(i, j, stiffness);
            }
        }
        for i in [3, 9] {
            for j in [3, 9] {
                flex.set(i, j, self.elastic_flex.get(i, j));
            }
        }

        self.elastic
            .axis
            .to_global(&self.elastic.transform_flex_stiffness(&flex))
    }

    fn update_trial(
        &self,
        du: &LocalVec,
        loads: &[MemberLoad],
    ) -> Result<State, ElementUpdateError> {
        let displacement = std::array::from_fn(|i| self.history.trial.displacement[i] + du.data[i]);
        let mut plastic = self.history.committed.plastic;
        let mut flex_rotation_rad = self.history.committed.flex_rotation_rad;
        let predictor = self.response(&displacement, loads, &plastic, &flex_rotation_rad)?;
        let demand = self.demand(&predictor, loads)?;
        let mut trial_force = std::array::from_fn(|i| {
            if self.elastic_basic[i][i] > 0.0 {
                predictor.flex_face_force_local[BASIC_DOFS[i]]
            } else {
                0.0
            }
        });
        trial_force[0] = -demand.axial_compression_n[1];
        let cuts = self.yield_sections(&predictor, trial_force, &demand)?;
        let (projection, factors) = self.project(&cuts, trial_force, &demand)?;
        let is_plastic = has_plastic_increment(&projection);
        let tangent = is_plastic
            .then(|| self.shear_coupled_tangent(&cuts, trial_force, &demand, &projection, factors));
        for (end, increment) in plastic.iter_mut().zip(projection.plastic_increment) {
            end.increment = increment;
            for (total, delta) in end.deformation.iter_mut().zip(increment) {
                *total += delta;
            }
            end.has_plastic_rotation |= end.has_plastic_rotation_increment();
        }
        for (rotation, increment) in flex_rotation_rad
            .iter_mut()
            .flatten()
            .zip(projection.flex_rotation_increment.into_iter().flatten())
        {
            *rotation += increment;
        }
        let response = if is_plastic {
            let response = self.response(&displacement, loads, &plastic, &flex_rotation_rad)?;
            let mut recovered = BASIC_DOFS.map(|dof| response.flex_face_force_local[dof]);
            recovered[0] -= demand.axial_compression_n[1] + predictor.flex_face_force_local[6];

            if let Some((component, ((actual, expected), _))) = recovered
                .iter()
                .zip(projection.force)
                .zip(SteelYieldSurface::scales(&self.surfaces))
                .enumerate()
                .find(|(_, ((actual, expected), capacity))| {
                    (*actual - expected).abs() > 1e-8 * capacity
                })
            {
                let label = ["N", "i端 Mz", "i端 My", "j端 Mz", "j端 My"][component];
                return Err(ElementUpdateError::SteelPlasticConvergence(
                    format!("塑性補正による可撓端 {label} の断面力 {actual} と投影値 {expected} が一致しません"),
                ));
            }
            response
        } else {
            predictor
        };
        response.section.recover(&self.elastic.eval_sections)?;
        Ok(State {
            displacement,
            loads: loads.to_vec(),
            plastic,
            flex_rotation_rad,
            tangent,
        })
    }
}

fn has_plastic_increment(projection: &SteelProjection) -> bool {
    projection
        .plastic_increment
        .iter()
        .flatten()
        .any(|&value| value != 0.0)
}

fn shear_factors(bending: [SteelShearBending; 2]) -> [[f64; 2]; 2] {
    bending.map(|mode| {
        let mut factors = [1.0; 2];
        if let SteelShearBending::Reduced { axis, factor } = mode {
            factors[axis] = factor;
        }
        factors
    })
}

impl ElementBehavior for SteelConcentratedBeam {
    fn n_dof(&self) -> usize {
        12
    }

    fn global_dofs(&self, dof: &DofMap) -> SmallVec<[usize; 24]> {
        node_global_dofs(&self.elastic.nodes, dof)
    }

    fn tangent_stiffness(&self, ctx: &Ctx) -> LocalMat {
        self.history.trial.tangent.as_ref().map_or_else(
            || self.elastic.tangent_stiffness(ctx),
            |basic| self.basic_tangent_to_global(basic),
        )
    }

    fn internal_force(&self, _ctx: &Ctx) -> LocalVec {
        self.current_response()
            .expect("鋼材端集中ばねの試行応答が不正です")
            .nodal_residual
    }

    fn owns_frame_member_loads(&self) -> bool {
        true
    }

    fn member_shear_uses_nonsymmetric_tangent(&self) -> bool {
        true
    }

    fn state_frame_load_response(&self) -> Result<Option<LoadedFrameResponse>, String> {
        self.current_response().map(Some)
    }

    fn state_member_forces(&self, _ctx: &Ctx) -> Option<MemberForces> {
        self.current_response()
            .ok()?
            .section
            .recover(&self.elastic.eval_sections)
            .ok()
    }

    fn end_spring_rotations(&self) -> Option<[f64; 2]> {
        Some(self.history.committed.plastic.map(|end| end.deformation[1]))
    }

    fn steel_end_plasticity(&self) -> Option<[SteelEndPlasticState; 2]> {
        Some(self.history.trial.plastic)
    }

    fn steel_end_shear_bending(&self) -> Option<[SteelEndShearBendingStatus; 2]> {
        let assessment = self.current_response().and_then(|response| {
            let demand = self.demand(&response, &self.history.trial.loads)?;
            let shear = demand.shear_n;
            Ok((
                SteelShear::assess_ends(self.shear.each_ref(), demand)?,
                shear,
            ))
        });
        Some(match assessment {
            Ok((status, shear)) => {
                let reduction = shear_factors(status.map(|end| end.bending));

                std::array::from_fn(|end| SteelEndShearBendingStatus {
                    guideline_ratio: if shear[end][0].hypot(shear[end][1])
                        <= 64.0 * f64::EPSILON * self.surfaces[end].capacities()[0]
                    {
                        [None; 2]
                    } else {
                        status[end].guideline_ratio
                    },
                    reduction: reduction[end],
                    issue: match status[end].bending {
                        SteelShearBending::Unsupported(reason) => Some(reason),
                        _ => None,
                    },
                })
            }
            Err(_) => {
                [SteelEndShearBendingStatus {
                    guideline_ratio: [None; 2],
                    reduction: [1.0; 2],
                    issue: Some("鋼材端のせん断力による曲げ耐力の照査が成立しません"),
                }; 2]
            }
        })
    }

    fn update_state(
        &mut self,
        du: &LocalVec,
        commit: bool,
        ctx: &Ctx,
    ) -> Result<(), ElementUpdateError> {
        self.update_state_with_member_loads(du, &self.history.trial.loads.clone(), commit, ctx)
    }

    fn update_state_with_member_loads(
        &mut self,
        du: &LocalVec,
        loads: &[MemberLoad],
        commit: bool,
        _ctx: &Ctx,
    ) -> Result<(), ElementUpdateError> {
        validate_trial_increment(du, 12)?;
        self.history.trial = self.update_trial(du, loads).map_err(|error| {
            error.with_context(format!("部材 ID {} の鋼材端集中ばね", self.elastic.id.0))
        })?;
        if commit {
            self.commit_state();
        }
        Ok(())
    }

    fn mass_matrix(&self, opt: MassOption) -> LocalMat {
        self.elastic.mass_matrix(opt)
    }

    fn try_mass_matrix(&self, opt: MassOption) -> Result<LocalMat, String> {
        self.elastic.try_mass_matrix(opt)
    }

    fn snapshot_state(&self) -> Box<dyn Any> {
        Box::new(self.history.clone())
    }

    fn restore_state(&mut self, state: &dyn Any) {
        self.history = downcast_snapshot::<History>("SteelConcentratedBeam", state).clone();
    }

    fn commit_state(&mut self) {
        self.history.committed = self.history.trial.clone();
    }

    fn revert_state(&mut self) {
        self.history.trial = self.history.committed.clone();
    }

    fn serialize_checkpoint(&self) -> Vec<u8> {
        bincode::serialize(&self.history).expect("鋼材端集中ばねのチェックポイントの直列化")
    }

    fn deserialize_checkpoint(&mut self, data: &[u8]) -> Result<(), CheckpointError> {
        let history: History = bincode::deserialize(data)
            .map_err(|error| CheckpointError::Decode(error.to_string()))?;
        for state in [&history.committed, &history.trial] {
            if state
                .plastic
                .iter()
                .flat_map(|end| end.deformation.iter().chain(&end.increment))
                .chain(state.flex_rotation_rad.iter().flatten())
                .chain(state.tangent.iter().flatten().flatten())
                .any(|v| !v.is_finite())
            {
                return Err(CheckpointError::Decode(
                    "鋼材端集中ばねの状態が非有限です".into(),
                ));
            }
            self.response(
                &state.displacement,
                &state.loads,
                &state.plastic,
                &state.flex_rotation_rad,
            )
            .and_then(|response| response.section.recover(&self.elastic.eval_sections))
            .map_err(CheckpointError::Decode)?;
        }
        self.history = history;
        Ok(())
    }
}
