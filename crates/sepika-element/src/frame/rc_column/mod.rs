//! 矩形RC柱の増分解析。軸力一定断面の初降伏境界に沿う二軸曲げばね。
mod section;
use super::{
    beam::{BeamElement, MemberForces},
    rigid_arm,
};
use crate::behavior::{
    downcast_snapshot, node_global_dofs, validate_trial_increment, CheckpointError, Ctx,
    ElementBehavior, ElementUpdateError, LoadedFrameResponse, LocalMat, LocalVec, MassOption,
    RcColumnEnd,
};
use crate::factory::StrengthBasis;
use crate::wall::side_column::{
    release_axis_for_normal, release_connection::ReleaseConnection, InPlaneReleasedColumn,
    ReleaseAxis,
};
use section::{End, Return};
use sepika_core::{
    dof::DofMap,
    model::{ElementData, MemberLoad, Model},
};
use smallvec::SmallVec;
use std::{any::Any, sync::Arc};

const DOF: [usize; 4] = [4, 5, 10, 11];
type Four = [f64; 4];

#[derive(Clone, Default, serde::Serialize, serde::Deserialize)]
struct State {
    displacement: [f64; 12],
    loads: Vec<MemberLoad>,
    plastic: Four,
    rotation: Four,
    ends: [RcColumnEnd; 2],
    derivative: [[f64; 5]; 4],
}
#[derive(Clone, Default, serde::Serialize, serde::Deserialize)]
struct History {
    trial: State,
    committed: State,
}

#[derive(Clone)]
pub(crate) struct Column {
    elastic: BeamElement,
    ends: [Arc<End>; 2],
    connection: Option<ReleaseConnection>,
    retained: Option<[f64; 2]>,
    k: LocalMat,
    pub(crate) gravity_face_force: Option<[f64; 12]>,
    history: History,
}

impl Column {
    pub(crate) fn new(
        data: &ElementData,
        model: &Model,
        basis: StrengthBasis,
        normal: Option<[f64; 3]>,
    ) -> Result<Self, String> {
        let elastic = BeamElement::try_new(data, model)?;
        elastic.validate_stiffness()?;
        let (connection, retained, k) = if let Some(n) = normal {
            let axis = release_axis_for_normal(data, model, n).ok_or("壁法線が不正です")?;
            let ReleaseAxis::LocalDirection([y, z]) = axis else {
                return Err("壁法線が不正です".into());
            };
            let connection = InPlaneReleasedColumn::connection(&elastic, axis)?;
            let (k, _) = connection
                .initial_linear_mapping(&elastic.local_stiffness_flex_raw())
                .map_err(|e| e.to_string())?;
            (Some(connection), Some([-z, y]), k)
        } else {
            (None, None, elastic.local_stiffness_flex())
        };
        let at = |i| {
            End::new(
                &model.member_at_position(data, sepika_core::model::MemberPosition::end(i)),
                model,
                basis,
                &elastic,
            )
        };
        let first = Arc::new(at(0)?);
        let second = if model
            .member_at_position(data, sepika_core::model::MemberPosition::I)
            .section
            == model
                .member_at_position(data, sepika_core::model::MemberPosition::J)
                .section
        {
            first.clone()
        } else {
            Arc::new(at(1)?)
        };
        let ends = [first, second];
        Ok(Self {
            elastic,
            ends,
            connection,
            retained,
            k,
            gravity_face_force: None,
            history: History::default(),
        })
    }
    pub(crate) fn surface(&self, end: usize) -> &sepika_section::rc_column_surface::ColumnSurface {
        &self.ends[end].surface
    }
    fn response(&self, state: &State) -> Result<LoadedFrameResponse, String> {
        let mut flex = [0.; 12];
        for (r, angle) in DOF.into_iter().zip(state.rotation) {
            flex[r] = angle;
        }
        let node = rigid_arm::to_flex_disp_by_axis(
            &flex,
            rigid_arm::inverse(self.elastic.bending_arms_mm()),
        );
        let u = self.elastic.axis.rotate_to_global(&node);
        let displacement: [f64; 12] = std::array::from_fn(|i| state.displacement[i] - u[i]);
        self.elastic
            .loaded_response(&displacement, &state.loads, self.connection.clone())
    }
    fn current_response(&self) -> Result<LoadedFrameResponse, String> {
        self.response(&self.history.trial)
    }

    // 反対端の補正を固定し、自端の弾性回転と追加回転を直列に解く。
    fn solve(&self, p: Four, slices: &[section::Slice; 2]) -> Result<([Return; 2], Four), String> {
        // 差分の両側で始点をそろえ、未摂動の直交軸に収束残差の差を持ち込まない。
        let mut theta = [0.; 4];
        let mut ends = [Return::default(); 2];
        for _ in 0..80 {
            let before = theta;
            for (i, end) in ends.iter_mut().enumerate() {
                let a = 2 * i;
                let b = 2 - a;
                let trial = std::array::from_fn(|j| {
                    p[a + j]
                        - self.k.get(DOF[a + j], DOF[b]) * theta[b]
                        - self.k.get(DOF[a + j], DOF[b + 1]) * theta[b + 1]
                });
                let diagonal = std::array::from_fn(|j| self.k.get(DOF[a + j], DOF[a + j]));
                *end = slices[i].solve(trial, diagonal, self.retained);
                theta[a..a + 2].copy_from_slice(&end.rotation);
            }
            if theta.iter().zip(before).all(|(a, b)| (a - b).abs() < 1e-15) {
                return Ok((ends, theta));
            }
        }
        Err("RC柱材端の局所釣合いが収束しません".into())
    }

    fn slices(&self, n: [f64; 2]) -> Result<[section::Slice; 2], ElementUpdateError> {
        Ok([self.ends[0].slice(n[0])?, self.ends[1].slice(n[1])?])
    }
    fn update_trial(
        &self,
        du: &LocalVec,
        loads: &[MemberLoad],
    ) -> Result<State, ElementUpdateError> {
        let mut state = State {
            displacement: std::array::from_fn(|i| self.history.trial.displacement[i] + du.data[i]),
            loads: loads.to_vec(),
            plastic: self.history.committed.plastic,
            rotation: self.history.committed.plastic,
            ends: self.history.committed.ends,
            ..Default::default()
        };
        let predictor = self.response(&state)?;
        let f = predictor.flex_face_force_local;
        let [left, right] = predictor.section.flex_face_point_loads();
        let n = [f[0] + left?[0], -f[6] - right?[0]];
        let reference = self.gravity_face_force.unwrap_or_default();
        let p = DOF.map(|r| f[r] - reference[r]);
        let slices = self.slices(n)?;
        let (ends, theta) = self.solve(p, &slices)?;
        for (i, r) in ends.iter().enumerate() {
            if r.compression {
                return Err(ElementUpdateError::ConcreteCompressionLimit(format!(
                    "{}端は主筋降伏より先にコンクリート圧縮強度時ひずみに到達しました",
                    ["i", "j"][i]
                )));
            }
            let end = &mut state.ends[i];
            end.cracked |= r.cracked;
            end.yielded |= r.yielded;
            for j in 0..2 {
                let a = 2 * i + j;
                state.rotation[a] += theta[a];
                state.plastic[a] += r.plastic[j];
            }
            let total = std::array::from_fn(|j| {
                state.rotation[i * 2 + j] + r.moment[j] / slices[i].axes[j].elastic
            });
            let norm = section::dot(total, total).sqrt();
            if end.yielded && end.yield_rotation_rad == 0. {
                // 増分が降伏点を越えた分を基準角に含めると、塑性率が刻み幅に依存する。
                let at_yield = std::array::from_fn(|j| total[j] - r.plastic[j]);
                end.yield_rotation_rad = section::dot(at_yield, at_yield).sqrt();
            }
            if end.yield_rotation_rad > 0. {
                end.ductility = end.ductility.max(norm / end.yield_rotation_rad);
            }
        }
        // 同じ確定履歴からの局所釣合いを差分化する。Nの変動は耐力・ひび割れ・割線の全てに効く。
        if theta.iter().any(|v| v.abs() > 1e-14) {
            for col in 0..5 {
                let (next, h) = if col < 4 {
                    let mut pp = p;
                    let step = (slices[col / 2].axes[col % 2].limit * 1e-6).copysign(pp[col]);
                    pp[col] += step;
                    (self.solve(pp, &slices)?.1, step)
                } else {
                    let step = if n.iter().any(|x| *x < 1.) { 1. } else { -1. };
                    let shifted = self.slices(n.map(|v| v + step))?;
                    (self.solve(p, &shifted)?.1, step)
                };
                for row in 0..4 {
                    state.derivative[row][col] = (next[row] - theta[row]) / h;
                }
            }
        }
        let actual = self.response(&state)?;
        for (j, r) in DOF.iter().enumerate() {
            let error =
                actual.flex_face_force_local[*r] - reference[*r] - ends[j / 2].moment[j % 2];
            if !error.is_finite() || error.abs() > 1e-8 * slices[j / 2].axes[j % 2].limit {
                return Err(format!("RC柱の端力の釣合い誤差 {error} N·mm").into());
            }
        }
        actual.section.recover(&self.elastic.eval_sections)?;
        Ok(state)
    }
}

impl ElementBehavior for Column {
    fn n_dof(&self) -> usize {
        12
    }
    fn global_dofs(&self, dof: &DofMap) -> SmallVec<[usize; 24]> {
        node_global_dofs(&self.elastic.nodes, dof)
    }
    fn tangent_stiffness(&self, _ctx: &Ctx) -> LocalMat {
        let mut result = self.k.clone();
        for (row, d) in self.history.trial.derivative.iter().enumerate() {
            for j in 0..12 {
                let dt = d[4] * self.k.get(0, j)
                    + (0..4).map(|a| d[a] * self.k.get(DOF[a], j)).sum::<f64>();
                for i in 0..12 {
                    result.set(i, j, result.get(i, j) - self.k.get(i, DOF[row]) * dt);
                }
            }
        }
        self.elastic
            .axis
            .to_global(&self.elastic.transform_flex_stiffness(&result))
    }
    fn internal_force(&self, _ctx: &Ctx) -> LocalVec {
        self.current_response()
            .expect("RC柱の確定応答")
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
        let a = self.history.committed.rotation;
        Some([a[1], a[3]])
    }
    fn rc_column_ends(&self) -> Option<[RcColumnEnd; 2]> {
        Some(self.history.trial.ends)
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
        self.history.trial = self.update_trial(du, loads).map_err(|e| {
            e.with_context(format!("部材 ID {} のRC柱材端集中ばね", self.elastic.id.0))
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
        self.history = downcast_snapshot::<History>("RcColumnSpring", state).clone();
    }
    fn commit_state(&mut self) {
        self.history.committed = self.history.trial.clone();
    }
    fn revert_state(&mut self) {
        self.history.trial = self.history.committed.clone();
    }
    fn serialize_checkpoint(&self) -> Vec<u8> {
        bincode::serialize(&self.history).expect("RC柱の材端集中ばね")
    }
    fn deserialize_checkpoint(&mut self, data: &[u8]) -> Result<(), CheckpointError> {
        let h: History =
            bincode::deserialize(data).map_err(|e| CheckpointError::Decode(e.to_string()))?;
        for s in [&h.trial, &h.committed] {
            if s.ends.iter().any(|e| {
                !e.ductility.is_finite()
                    || !e.yield_rotation_rad.is_finite()
                    || e.ductility < 0.
                    || e.yield_rotation_rad < 0.
            }) || s
                .derivative
                .iter()
                .flatten()
                .chain(&s.rotation)
                .chain(&s.plastic)
                .chain(&s.displacement)
                .any(|x| !x.is_finite())
            {
                return Err(CheckpointError::Decode(
                    "RC柱の状態に非有限値があります".into(),
                ));
            }
            self.response(s).map_err(CheckpointError::Decode)?;
        }
        self.history = h;
        Ok(())
    }
}
