use crate::behavior::{Ctx, ElementBehavior, LocalMat, LocalVec, MassOption};
use crate::frame::rigid_arm;
use sepika_core::dof::DofMap;

use sepika_material::uniaxial::UniaxialMaterial;
use smallvec::SmallVec;
use std::any::Any;

/// 端バネの N-M 相関パラメータ。
#[derive(Clone, Copy, Debug)]
pub struct MnInteraction {
    /// N=0 での降伏モーメント [N·mm]。
    pub my0: f64,
    /// 軸許容耐力 `[N]`（正値。`new` で 1 N 以上へクランプする）。
    pub n_allow: f64,
}

impl MnInteraction {
    /// 軸許容耐力 `n_allow` `[N]` を正値（1 N 以上）へクランプして構築する。
    pub fn new(my0: f64, n_allow: f64) -> Self {
        MnInteraction {
            my0,
            n_allow: n_allow.max(1.0),
        }
    }

    /// 許容軸力の負側から正側までの正負曲げの点列 [M (N·mm), N (N、圧縮正)]。
    /// 0 分割なら両側とも空。
    pub fn interaction_curves(&self, divisions: usize) -> [Vec<[f64; 2]>; 2] {
        if divisions == 0 {
            return Default::default();
        }
        let mut positive = Vec::with_capacity(divisions + 1);
        let mut negative = Vec::with_capacity(divisions + 1);
        for k in 0..=divisions {
            let n = -self.n_allow + 2.0 * self.n_allow * k as f64 / divisions as f64;
            let m_nmm = self.moment_limit(-n);
            positive.push([m_nmm, n]);
            negative.push([-m_nmm, n]);
        }
        [positive, negative]
    }

    /// 軸力 `axial_force` `[N]`（引張正）に対する曲げ許容モーメント [N·mm]。
    /// `my0·(1 − |N|/N許容)`、下限は `0.02·my0`。
    pub fn moment_limit(&self, axial_force: f64) -> f64 {
        (self.my0 * (1.0 - axial_force.abs() / self.n_allow)).max(0.02 * self.my0)
    }
}

/// 材端集中ばね梁。
pub struct ConcentratedSpringBeam {
    pub elastic: crate::frame::beam::BeamElement,
    pub spring_i: Box<dyn UniaxialMaterial>,
    pub spring_j: Box<dyn UniaxialMaterial>,
    initial_spring_stiffness_i: f64,
    initial_spring_stiffness_j: f64,
    pub(crate) gravity_face_force: Option<[f64; 12]>,
    total_rotation_reference: Option<[f64; 2]>,
    /// i 端・j 端の N-M 線形相関。
    pub mn: [Option<MnInteraction>; 2],
    /// ばね変形の確定値。
    rot_i: f64,
    rot_j: f64,
    /// ばね変形のトライアル値。
    trial_rot_i: f64,
    trial_rot_j: f64,
    /// 可撓端回転の確定値。
    thb_i: f64,
    thb_j: f64,
    /// 可撓端回転のトライアル値。
    trial_thb_i: f64,
    trial_thb_j: f64,
    flex_stiffness_cache: std::sync::OnceLock<LocalMat>,
}

impl ConcentratedSpringBeam {
    pub fn new(
        elastic: crate::frame::beam::BeamElement,
        spring_i: Box<dyn UniaxialMaterial>,
        spring_j: Box<dyn UniaxialMaterial>,
    ) -> Self {
        Self {
            initial_spring_stiffness_i: spring_i.probe(0.0).1,
            initial_spring_stiffness_j: spring_j.probe(0.0).1,
            elastic,
            spring_i,
            spring_j,
            gravity_face_force: None,
            total_rotation_reference: None,
            mn: [None; 2],
            rot_i: 0.0,
            rot_j: 0.0,
            trial_rot_i: 0.0,
            trial_rot_j: 0.0,
            thb_i: 0.0,
            thb_j: 0.0,
            trial_thb_i: 0.0,
            trial_thb_j: 0.0,
            flex_stiffness_cache: std::sync::OnceLock::new(),
        }
    }

    /// 総角骨格から弾性梁で評価済みの回転 M/S を除く。S は [N·mm/rad]。
    pub fn with_total_rotation_reference(self, s_nmm: f64) -> Self {
        self.with_end_references([s_nmm; 2])
    }
    pub(crate) fn with_end_references(mut self, s: [f64; 2]) -> Self {
        assert!(s.iter().all(|v| v.is_finite() && *v > 0.));
        self.total_rotation_reference = Some(s);
        self
    }

    fn total_material_probe(&self, end: usize, theta: f64) -> (f64, f64) {
        let material = if end == 0 {
            &self.spring_i
        } else {
            &self.spring_j
        };
        let (m, kt) = material.probe(theta);
        match self.total_rotation_reference {
            Some(reference) if theta == 0. && kt == 0. => (m, reference[end]),
            _ => (m, kt),
        }
    }

    pub fn with_mn_interaction(mut self, my0: f64, n_allow: f64) -> Self {
        self.mn = [Some(MnInteraction::new(my0, n_allow)); 2];
        self
    }

    fn apply_mn_interaction(&mut self) -> Result<(), String> {
        if self.mn.iter().all(Option::is_none) {
            return Ok(());
        }
        let response = self.response_at_flex(&self.u_flex_local())?;
        if let Some(mn) = self.mn[0] {
            self.spring_i
                .set_yield(mn.moment_limit(response.section.bending_face_nm(0, true)?[0]));
        }
        if let Some(mn) = self.mn[1] {
            self.spring_j
                .set_yield(mn.moment_limit(response.section.bending_face_nm(1, true)?[0]));
        }
        Ok(())
    }

    fn response_at_flex(
        &self,
        u: &[f64; 12],
    ) -> Result<crate::behavior::LoadedFrameResponse, String> {
        let arms = self.elastic.bending_arms_mm();
        let node = rigid_arm::to_flex_disp_by_axis(u, rigid_arm::inverse(arms));
        self.elastic.loaded_response(
            &self.elastic.axis.rotate_to_global(&node),
            &self.elastic.trial_member_loads,
            None,
        )
    }

    fn current_response(&self) -> Result<crate::behavior::LoadedFrameResponse, String> {
        let mut u = self.u_flex_local();
        u[5] = self.trial_thb_i;
        u[11] = self.trial_thb_j;
        self.response_at_flex(&u)
    }

    fn condensed_load(&self) -> Result<[f64; 12], String> {
        let response = self.response_at_flex(&[0.0; 12])?;
        let local = self
            .elastic
            .axis
            .rotate_to_local(&std::array::from_fn(|i| response.nodal_residual.data[i]));
        let arms = self.elastic.bending_arms_mm();
        let map = crate::frame::member_load::FrameDeadLoadMap::with_shear_factors(
            &self.elastic.trial_member_loads,
            &self.elastic.axis,
            self.elastic.length,
            arms,
            self.elastic.flex_shear_factors(),
        )?;
        let node = std::array::from_fn(|i| local[i] + map.rigid_node_load()[i]);
        Ok(rigid_arm::to_flex_force_by_axis(&node, arms).map(|f| -f))
    }

    fn k_flex(&self) -> &LocalMat {
        self.flex_stiffness_cache
            .get_or_init(|| self.elastic.local_stiffness_flex())
    }

    fn u_flex_local(&self) -> [f64; 12] {
        let u_local = self.elastic.axis.rotate_to_local(&self.elastic.trial_disp);
        let arms = self.elastic.bending_arms_mm();
        rigid_arm::to_flex_disp_by_axis(&u_local, arms)
    }

    fn solve_internal_equilibrium(&mut self, load: &[f64; 12]) -> Result<(), String> {
        let k = self.k_flex();
        let u = self.u_flex_local();
        let er = SPRING_ROT_DOFS;
        let mut thb = [self.trial_thb_i, self.trial_thb_j];
        let evaluate = |angle: [f64; 2]| {
            let mut ub = u;
            [ub[5], ub[11]] = angle;
            let mb: [f64; 2] = er.map(|r| {
                (0..12).map(|j| k.get(r, j) * ub[j]).sum::<f64>()
                    - load[r]
                    - self.gravity_face_force.map_or(0., |f| f[r])
            });
            let total: [f64; 2] = std::array::from_fn(|i| {
                u[er[i]] - angle[i] + self.total_rotation_reference.map_or(0., |s| mb[i] / s[i])
            });
            let probes = [
                self.total_material_probe(0, total[0]),
                self.total_material_probe(1, total[1]),
            ];
            let r = [mb[0] - probes[0].0, mb[1] - probes[1].0];
            let scale = mb[0]
                .abs()
                .max(mb[1].abs())
                .max(probes[0].0.abs())
                .max(probes[1].0.abs())
                .max(1.);
            (r, probes.map(|p| p.1), total, scale)
        };
        let norm = |r: [f64; 2]| r[0].abs().max(r[1].abs());
        for _ in 0..50 {
            let (r, kt, total, scale) = evaluate(thb);
            if norm(r) < 1e-9 * scale {
                [self.trial_thb_i, self.trial_thb_j] = thb;
                [self.trial_rot_i, self.trial_rot_j] = total;
                self.spring_i.trial(total[0]);
                self.spring_j.trial(total[1]);
                return Ok(());
            }
            let (inverse, _) = end_equilibrium_inverse(k, kt, self.total_rotation_reference)?;
            let delta = inverse.map(|row| row[0] * r[0] + row[1] * r[1]);
            let mut step = 1.;
            for _ in 0..20 {
                let candidate = [thb[0] - step * delta[0], thb[1] - step * delta[1]];
                if norm(evaluate(candidate).0) < norm(r) {
                    thb = candidate;
                    break;
                }
                step *= 0.5;
            }
        }
        Err("集中ばね梁の局所釣合が収束しません".into())
    }
}

/// 材端曲げばねが作用する局所回転自由度（局所 DOF 5・11）。
const SPRING_ROT_DOFS: [usize; 2] = [5, 11];

fn condense_springs(k_elem: &LocalMat, k_i: f64, k_j: f64) -> LocalMat {
    let releases = [(SPRING_ROT_DOFS[0], k_i), (SPRING_ROT_DOFS[1], k_j)];
    crate::frame::prismatic::condense_end_releases(k_elem, &releases).unwrap_or_else(|| {
        let mut kaa = LocalMat {
            n: k_elem.n,
            data: k_elem.data.clone(),
        };
        for &(dof, stiffness) in &releases {
            kaa.set(dof, dof, kaa.get(dof, dof) + stiffness);
        }
        kaa
    })
}

fn end_equilibrium_inverse(
    k: &LocalMat,
    kt: [f64; 2],
    reference: Option<[f64; 2]>,
) -> Result<([[f64; 2]; 2], [f64; 2]), String> {
    let er = SPRING_ROT_DOFS;
    let b = reference.map_or([1.; 2], |s| [1. - kt[0] / s[0], 1. - kt[1] / s[1]]);
    let a00 = kt[0] + b[0] * k.get(er[0], er[0]);
    let a01 = b[0] * k.get(er[0], er[1]);
    let a10 = b[1] * k.get(er[1], er[0]);
    let a11 = kt[1] + b[1] * k.get(er[1], er[1]);
    let det = a00 * a11 - a01 * a10;
    if !det.is_finite() || det == 0. {
        return Err("集中ばね梁の局所釣合が特異です".into());
    }
    Ok(([[a11 / det, -a01 / det], [-a10 / det, a00 / det]], b))
}

fn condense_total_rotation(k: &LocalMat, kt: [f64; 2], s: [f64; 2]) -> LocalMat {
    let er = SPRING_ROT_DOFS;
    let (inverse, b) = end_equilibrium_inverse(k, kt, Some(s)).expect("追加柔性の縮約が特異です");
    let mut result = k.clone();
    for col in 0..k.n {
        let v0 = b[0] * k.get(er[0], col);
        let v1 = b[1] * k.get(er[1], col);
        let [d0, d1] = inverse.map(|row| row[0] * v0 + row[1] * v1);
        for row in 0..k.n {
            result.set(
                row,
                col,
                k.get(row, col) - k.get(row, er[0]) * d0 - k.get(row, er[1]) * d1,
            );
        }
    }
    result
}

fn compute_kstar(
    elastic: &crate::frame::beam::BeamElement,
    k_flex: &LocalMat,
    kti: f64,
    ktj: f64,
) -> LocalMat {
    let k_end = condense_springs(k_flex, kti, ktj);
    elastic.transform_flex_stiffness(&k_end)
}

impl ElementBehavior for ConcentratedSpringBeam {
    fn n_dof(&self) -> usize {
        12
    }

    fn global_dofs(&self, dof: &DofMap) -> SmallVec<[usize; 24]> {
        crate::behavior::node_global_dofs(&self.elastic.nodes, dof)
    }

    fn tangent_stiffness(&self, _ctx: &Ctx) -> LocalMat {
        if let Some(s) = self.total_rotation_reference {
            let kt = [
                self.total_material_probe(0, self.trial_rot_i).1,
                self.total_material_probe(1, self.trial_rot_j).1,
            ];
            let local = condense_total_rotation(self.k_flex(), kt, s);
            return self
                .elastic
                .axis
                .to_global(&self.elastic.transform_flex_stiffness(&local));
        }
        let kti = self.spring_i.probe(self.trial_rot_i).1;
        let ktj = self.spring_j.probe(self.trial_rot_j).1;

        let k_local = compute_kstar(&self.elastic, self.k_flex(), kti, ktj);
        self.elastic.axis.to_global(&k_local)
    }

    fn internal_force(&self, _ctx: &Ctx) -> LocalVec {
        self.current_response()
            .expect("集中ばね梁の試行応答が不正です")
            .nodal_residual
    }

    fn owns_frame_member_loads(&self) -> bool {
        true
    }

    fn state_frame_load_response(
        &self,
    ) -> Result<Option<crate::behavior::LoadedFrameResponse>, String> {
        self.current_response().map(Some)
    }

    fn state_member_forces(&self, _ctx: &Ctx) -> Option<crate::frame::beam::MemberForces> {
        self.current_response()
            .ok()?
            .section
            .recover(&self.elastic.eval_sections)
            .ok()
    }

    fn spring_plastic_rotations_rad(&self) -> Option<[f64; 2]> {
        Some([
            self.spring_i.plastic_strain()?,
            self.spring_j.plastic_strain()?,
        ])
    }

    fn end_spring_rotations(&self) -> Option<[f64; 2]> {
        if let Some(s) = self.total_rotation_reference {
            return Some([
                self.rot_i - self.spring_i.probe(self.rot_i).0 / s[0],
                self.rot_j - self.spring_j.probe(self.rot_j).0 / s[1],
            ]);
        }
        Some([self.rot_i, self.rot_j])
    }

    fn update_state(
        &mut self,
        du: &LocalVec,
        commit: bool,
        _ctx: &Ctx,
    ) -> Result<(), crate::behavior::ElementUpdateError> {
        self.update_state_with_member_loads(
            du,
            &self.elastic.trial_member_loads.clone(),
            commit,
            _ctx,
        )
    }

    fn update_state_with_member_loads(
        &mut self,
        du: &LocalVec,
        absolute_loads: &[sepika_core::model::MemberLoad],
        commit: bool,
        _ctx: &Ctx,
    ) -> Result<(), crate::behavior::ElementUpdateError> {
        crate::behavior::validate_trial_increment(du, 12)?;
        super::update_with_rollback(self, commit, |beam| {
            if absolute_loads
                .iter()
                .any(|load| load.elem != beam.elastic.id)
            {
                return Err("異なる部材IDの荷重が含まれています".into());
            }
            for (i, increment) in du.data.iter().enumerate() {
                beam.elastic.trial_disp[i] += increment;
            }
            beam.elastic.trial_member_loads = absolute_loads.to_vec();
            let load = beam.condensed_load()?;
            beam.apply_mn_interaction()?;
            beam.solve_internal_equilibrium(&load)?;
            beam.current_response()?
                .section
                .recover(&beam.elastic.eval_sections)?;
            Ok(())
        })
        .map_err(|e| e.with_context(format!("部材 {:?}", self.elastic.id)))
    }

    fn mass_matrix(&self, opt: MassOption) -> LocalMat {
        match opt {
            MassOption::Lumped => self.elastic.mass_matrix(opt),
            MassOption::Consistent => {
                let mass_properties = self
                    .elastic
                    .mass_properties_error
                    .as_ref()
                    .map_or(self.elastic.mass_properties, |error| {
                        panic!("質量特性を解決できません: {error}")
                    });
                if self.total_rotation_reference.is_some() {
                    return self.elastic.mass_matrix(opt);
                }
                let flex = self.elastic.flexible_mass();
                let releases = [
                    (SPRING_ROT_DOFS[0], self.initial_spring_stiffness_i),
                    (SPRING_ROT_DOFS[1], self.initial_spring_stiffness_j),
                ];
                let mm = crate::frame::prismatic::condense_end_releases_with_mass(
                    self.k_flex(),
                    &flex,
                    mass_properties,
                    self.elastic.bending_arms_mm(),
                    &releases,
                )
                .unwrap_or_else(|| {
                    panic!(
                        "ConcentratedSpringBeam の端部解放質量を縮約できません: Kbb が特異です（解放条件を確認してください）"
                    )
                });
                self.elastic.axis.to_global(&mm)
            }
        }
    }

    fn snapshot_state(&self) -> Box<dyn Any> {
        let materials: Vec<Box<dyn UniaxialMaterial>> =
            vec![self.spring_i.clone_box(), self.spring_j.clone_box()];
        Box::new((
            materials,
            [self.rot_i, self.rot_j, self.trial_rot_i, self.trial_rot_j],
            [self.thb_i, self.thb_j, self.trial_thb_i, self.trial_thb_j],
            self.elastic.elastic_load_state(),
        ))
    }

    fn restore_state(&mut self, state: &dyn Any) {
        type Snapshot = (
            Vec<Box<dyn UniaxialMaterial>>,
            [f64; 4],
            [f64; 4],
            crate::frame::beam::state::ElasticLoadState,
        );
        let snapshot =
            crate::behavior::downcast_snapshot::<Snapshot>("ConcentratedSpringBeam", state);
        if snapshot.0.len() == 2 {
            self.spring_i = snapshot.0[0].clone_box();
            self.spring_j = snapshot.0[1].clone_box();
        }
        [self.rot_i, self.rot_j, self.trial_rot_i, self.trial_rot_j] = snapshot.1;
        [self.thb_i, self.thb_j, self.trial_thb_i, self.trial_thb_j] = snapshot.2;
        self.elastic.restore_elastic_load_state(snapshot.3.clone());
    }

    fn commit_state(&mut self) {
        self.elastic.commit_state();
        self.spring_i.commit();
        self.spring_j.commit();
        self.rot_i = self.trial_rot_i;
        self.rot_j = self.trial_rot_j;
        self.thb_i = self.trial_thb_i;
        self.thb_j = self.trial_thb_j;
    }

    fn revert_state(&mut self) {
        self.elastic.revert_state();
        self.spring_i.revert();
        self.spring_j.revert();
        self.trial_rot_i = self.rot_i;
        self.trial_rot_j = self.rot_j;
        self.trial_thb_i = self.thb_i;
        self.trial_thb_j = self.thb_j;
        self.apply_mn_interaction()
            .expect("集中ばね梁の確定軸力が不正です");
    }

    fn serialize_checkpoint(&self) -> Vec<u8> {
        let cp = ConcentratedSpringCheckpoint {
            rot_i: self.rot_i,
            rot_j: self.rot_j,
            trial_rot_i: self.trial_rot_i,
            trial_rot_j: self.trial_rot_j,
            thb_i: self.thb_i,
            thb_j: self.thb_j,
            trial_thb_i: self.trial_thb_i,
            trial_thb_j: self.trial_thb_j,
            spring_i: self.spring_i.serialize_state(),
            spring_j: self.spring_j.serialize_state(),
            elastic: self.elastic.elastic_load_state(),
        };
        bincode::serialize(&cp).expect("serialize checkpoint")
    }

    fn deserialize_checkpoint(
        &mut self,
        data: &[u8],
    ) -> Result<(), crate::behavior::CheckpointError> {
        let cp: ConcentratedSpringCheckpoint = bincode::deserialize(data)
            .map_err(|e| crate::behavior::CheckpointError::Decode(e.to_string()))?;
        if [
            cp.rot_i,
            cp.rot_j,
            cp.trial_rot_i,
            cp.trial_rot_j,
            cp.thb_i,
            cp.thb_j,
            cp.trial_thb_i,
            cp.trial_thb_j,
        ]
        .iter()
        .any(|value| !value.is_finite())
        {
            return Err(crate::behavior::CheckpointError::Decode(
                "集中ばね梁の回転が非有限です".into(),
            ));
        }
        let previous = self.snapshot_state();
        let result = (|| {
            self.rot_i = cp.rot_i;
            self.rot_j = cp.rot_j;
            self.trial_rot_i = cp.trial_rot_i;
            self.trial_rot_j = cp.trial_rot_j;
            self.thb_i = cp.thb_i;
            self.thb_j = cp.thb_j;
            self.trial_thb_i = cp.trial_thb_i;
            self.trial_thb_j = cp.trial_thb_j;
            self.spring_i.deserialize_state(&cp.spring_i)?;
            self.spring_j.deserialize_state(&cp.spring_j)?;
            self.elastic.restore_elastic_load_state(cp.elastic);
            self.elastic
                .loaded_response(
                    &self.elastic.committed_disp,
                    &self.elastic.committed_member_loads,
                    None,
                )
                .map_err(crate::behavior::CheckpointError::Decode)?;
            self.current_response()
                .and_then(|response| response.section.recover(&self.elastic.eval_sections))
                .map_err(crate::behavior::CheckpointError::Decode)?;
            Ok(())
        })();
        if let Err(error) = result {
            self.restore_state(previous.as_ref());
            return Err(error);
        }

        Ok(())
    }
}

#[derive(serde::Serialize, serde::Deserialize)]
struct ConcentratedSpringCheckpoint {
    rot_i: f64,
    rot_j: f64,
    trial_rot_i: f64,
    trial_rot_j: f64,
    thb_i: f64,
    thb_j: f64,
    trial_thb_i: f64,
    trial_thb_j: f64,
    spring_i: Vec<u8>,
    spring_j: Vec<u8>,
    elastic: crate::frame::beam::state::ElasticLoadState,
}

#[cfg(test)]
mod tests;
