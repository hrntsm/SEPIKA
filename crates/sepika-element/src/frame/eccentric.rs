//! 大梁・柱・ブレースの実材軸端と接続節点の固定初期幾何による適合。
use crate::behavior::{Ctx, ElementBehavior, LocalMat, LocalVec, MassOption};
use sepika_core::model::{ElementData, Model};
use smallvec::SmallVec;

fn offsets(data: &ElementData, model: &Model) -> Option<[[f64; 3]; 2]> {
    model
        .primary_frame_axis_ends(data)
        .unwrap_or_else(|reason| panic!("{reason}"))
        .map(|ends| resolved_offsets(data, model, ends))
}

/// 解決済みの実材軸端から節点に対する偏心 \[mm\] を i, j 順で返す。両節点が存在すること。
pub fn resolved_offsets(data: &ElementData, model: &Model, ends: [[f64; 3]; 2]) -> [[f64; 3]; 2] {
    std::array::from_fn(|side| {
        sepika_core::geom::vec3::sub(
            ends[side],
            model
                .node(data.nodes[side])
                .expect("材軸の解決済み節点")
                .coord,
        )
    })
}

/// 実材軸端の12成分の荷重を接続節点と既存仕口パネル自由度へ写す。
pub fn transform_nodal_load(data: &ElementData, model: &Model, force: &[f64; 12]) -> LocalVec {
    let force = offsets(data, model).map_or(*force, |r| force_to_node(force, r));
    crate::frame::panel_offset::transform_nodal_load(data, model, &force)
}

pub(crate) fn connect(
    inner: Box<dyn ElementBehavior>,
    data: &ElementData,
    model: &Model,
) -> Box<dyn ElementBehavior> {
    match offsets(data, model) {
        Some(r) if r.iter().flatten().any(|v| *v != 0.0) => Box::new(EccentricMember { inner, r }),
        _ => inner,
    }
}

fn coupling(r: [[f64; 3]; 2]) -> [(usize, usize, f64); 12] {
    std::array::from_fn(|index| {
        let side = index / 6;
        let base = side * 6;
        let [x, y, z] = r[side];
        let (row, col, value) = [
            (0, 4, z),
            (0, 5, -y),
            (1, 3, -z),
            (1, 5, x),
            (2, 3, y),
            (2, 4, -x),
        ][index % 6];
        (base + row, base + col, value)
    })
}

fn apply_offset_displacement(result: &mut [f64], u: &[f64], offsets: [[f64; 3]; 2]) {
    for (row, col, value) in coupling(offsets) {
        result[row] += value * u[col];
    }
}

/// 節点変位 [mm, rad] から剛体偏心先の材端変位を i, j の順に求める。偏心は全体座標 \[mm\]。
pub fn end_displacements(u: [[f64; 6]; 2], offsets: [[f64; 3]; 2]) -> [[f64; 6]; 2] {
    let mut result = u;
    apply_offset_displacement(result.as_flattened_mut(), u.as_flattened(), offsets);
    result
}

/// 節点に移した力・モーメント [N, N·mm] を、剛体偏心先の材端に戻す。偏心は全体座標 \[mm\]。
pub fn end_forces(force: &[f64; 12], offsets: [[f64; 3]; 2]) -> [f64; 12] {
    force_to_node(force, offsets.map(|r| r.map(|v| -v)))
}

fn force_to_node(force: &[f64; 12], r: [[f64; 3]; 2]) -> [f64; 12] {
    let mut result = *force;
    for (row, col, value) in coupling(r) {
        result[col] += value * force[row];
    }
    result
}

struct EccentricMember {
    inner: Box<dyn ElementBehavior>,
    r: [[f64; 3]; 2],
}

impl EccentricMember {
    fn to_inner(&self, u: &[f64]) -> LocalVec {
        let mut result = SmallVec::from_slice(u);
        apply_offset_displacement(&mut result, u, self.r);
        LocalVec { data: result }
    }

    fn to_node(&self, force: &LocalVec) -> LocalVec {
        let force: &[f64; 12] = force
            .data
            .as_slice()
            .try_into()
            .expect("偏心接続の内側は12自由度");
        LocalVec {
            data: SmallVec::from_slice(&force_to_node(force, self.r)),
        }
    }

    fn transform_matrix(&self, matrix: &LocalMat) -> LocalMat {
        let mut result = LocalMat {
            n: matrix.n,
            data: matrix.data.clone(),
        };
        crate::transform::add_offset_matrix_terms(matrix, &mut result, &coupling(self.r));
        result
    }
}

crate::behavior::forward_element_behavior!(EccentricMember, inner, {
    n_dof: forward,
    global_dofs: forward,
    tangent_stiffness: custom,
    internal_force: custom,
    update_state: custom,
    update_state_with_member_loads: custom,
    mass_matrix: custom,
    try_mass_matrix: custom,
    owns_frame_member_loads: forward,
    frame_load_response: custom,
    state_frame_load_response: custom,
    member_shear_status: forward,
    member_shear_uses_nonsymmetric_tangent: forward,
    recover_forces: custom,
    state_member_forces: forward,
    snapshot_state: forward,
    restore_state: forward,
    commit_state: forward,
    revert_state: forward,
    serialize_checkpoint: forward,
    deserialize_checkpoint: forward,
    panel_moments_from: forward,
    ductility_probe: forward,
    fiber_section_states: forward,
    end_spring_rotations: forward,
    steel_end_plasticity: forward,
    steel_end_shear_bending: forward,
    set_time_step: forward,
}, custom {
    fn tangent_stiffness(&self, ctx: &Ctx) -> LocalMat {
        self.transform_matrix(&self.inner.tangent_stiffness(ctx))
    }

    fn internal_force(&self, ctx: &Ctx) -> LocalVec {
        self.to_node(&self.inner.internal_force(ctx))
    }
    fn mass_matrix(&self, option: MassOption) -> LocalMat {
        self.try_mass_matrix(option).unwrap_or_else(|reason| panic!("{reason}"))
    }
    fn try_mass_matrix(&self, option: MassOption) -> Result<LocalMat, String> {
        Ok(self.transform_matrix(&self.inner.try_mass_matrix(option)?))
    }
    fn update_state(&mut self, du: &LocalVec, commit: bool, ctx: &Ctx) -> Result<(), crate::behavior::ElementUpdateError> {
        crate::behavior::validate_trial_increment(du, 12)?;
        self.inner.update_state(&self.to_inner(&du.data), commit, ctx)
    }
    fn update_state_with_member_loads(&mut self, du: &LocalVec, loads: &[sepika_core::model::MemberLoad], commit: bool, ctx: &Ctx) -> Result<(), crate::behavior::ElementUpdateError> {
        crate::behavior::validate_trial_increment(du, 12)?;
        self.inner.update_state_with_member_loads(&self.to_inner(&du.data), loads, commit, ctx)
    }
    fn recover_forces(&self, displacement: &[f64]) -> Option<crate::frame::beam::MemberForces> {
        self.inner.recover_forces(&self.to_inner(displacement).data)
    }
    fn frame_load_response(&self, displacement: &[f64], loads: &[sepika_core::model::MemberLoad]) -> Result<Option<crate::behavior::LoadedFrameResponse>, String> {
        if displacement.len() != 12 || displacement.iter().any(|v| !v.is_finite()) {
            return Err("偏心接続部材の荷重応答変位が不正です".into());
        }
        self.inner.frame_load_response(&self.to_inner(displacement).data, loads).map(|response| response.map(|mut response| {
            response.nodal_residual = self.to_node(&response.nodal_residual);
            response
        }))
    }
    fn state_frame_load_response(&self) -> Result<Option<crate::behavior::LoadedFrameResponse>, String> {
        self.inner.state_frame_load_response().map(|response| response.map(|mut response| {
            response.nodal_residual = self.to_node(&response.nodal_residual);
            response
        }))
    }
});

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn recording_recovers_translation_and_moment_at_offset_end() {
        let offsets = [[0., 100., 0.], [0.; 3]];
        let mut u = [[0.; 6]; 2];
        u[0][5] = 0.01;
        assert_eq!(
            end_displacements(u, offsets)[0],
            [-1., 0., 0., 0., 0., 0.01]
        );
        let mut force = [0.; 12];
        force[0] = 10.;
        force[5] = -1000.;
        assert_eq!(end_forces(&force, offsets)[5], 0.);
    }

    #[test]
    fn column_gravity_arm_transfers_fifty_kn_with_virtual_work_once() {
        let mut force = [0.0; 12];
        force[2] = -50000.0;
        let r = [[100.0, 0.0, 0.0], [0.0; 3]];
        let nodal = force_to_node(&force, r);
        assert_eq!(&nodal[..6], &[0.0, 0.0, -50000.0, 0.0, 5000000.0, 0.0]);
        let node = [0.2, -0.3, 0.4, 0.001, 0.002, 0.003];
        let actual_vertical = 0.2;
        let work: f64 = nodal[..6].iter().zip(node).map(|(f, u)| f * u).sum();
        assert_eq!(work, -50000.0 * actual_vertical);
    }

    #[test]
    fn vertical_arm_keeps_force_sign_and_parallel_force_has_no_moment() {
        for e in [-100.0, 0.0, 100.0] {
            let r = [[0.0, 0.0, e]; 2];
            let mut force = [0.0; 12];
            force[0] = 1000.0;
            let mapped = force_to_node(&force, r);
            assert_eq!(mapped[0], 1000.0);
            assert_eq!(mapped[4], 1000.0 * e);
            force[0] = 0.0;
            force[2] = 1000.0;
            assert_eq!(force_to_node(&force, r), force);
        }
    }
    #[test]
    fn xyz_arm_transfers_moment_and_preserves_virtual_work() {
        let r = [[100.0, 200.0, 300.0], [-20.0, 40.0, -60.0]];
        let mut force = [0.0; 12];
        force[0] = 1000.0;
        force[1] = 2000.0;
        let nodal = force_to_node(&force, r);
        assert_eq!(
            &nodal[..6],
            &[1000.0, 2000.0, 0.0, -600000.0, 300000.0, 0.0]
        );
        let node_displacement = [0.5, -0.25, 0.75, 0.001, -0.002, 0.003];
        let physical_displacement = [-0.7, -0.25, 1.15];
        let nodal_work: f64 = nodal[..6]
            .iter()
            .zip(node_displacement)
            .map(|(f, u)| f * u)
            .sum();
        let physical_work: f64 = force[..3]
            .iter()
            .zip(physical_displacement)
            .map(|(f, u)| f * u)
            .sum();
        assert!((nodal_work + 1200.0).abs() < 1e-10);
        assert!((nodal_work - physical_work).abs() < 1e-10);
        force[6] = -1000.0;
        force[7] = -2000.0;
        let balanced = force_to_node(&force, r);
        assert_eq!(balanced[0] + balanced[6], 0.0);
        assert_eq!(balanced[1] + balanced[7], 0.0);
    }
}
