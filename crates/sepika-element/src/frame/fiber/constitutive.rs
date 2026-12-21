use super::{FiberBeam, GaussPoint, HingeState, Station, HINGE_SLOTS};
use crate::behavior::{ElementUpdateError, LocalMat};
use sepika_math::dense_lu::{solve_consistent_min_norm, CheckedDenseLu, DenseSolveError};

impl HingeState {
    pub(super) fn new(
        lp_mm: [[f64; 2]; 2],
        k_el: LocalMat,
        points: &[GaussPoint],
        stations: Vec<Station>,
    ) -> Self {
        let n = points.len() * 3;
        Self {
            lp_mm,
            k_el,
            stations,
            d0: points.iter().map(|p| p.cached_stiff).collect(),
            trial_eta: vec![0.; n],
            committed_eta: vec![0.; n],
            trial_plastic: vec![0.; n],
            committed_plastic: vec![0.; n],
        }
    }
}

struct SectionTrial {
    force: Vec<f64>,
    plastic: Vec<f64>,
    plastic_derivative: Vec<f64>,
    jacobian: Vec<f64>,
    residual: Vec<f64>,
    normalized_residual: f64,
    scales: Vec<f64>,
}

impl GaussPoint {
    pub(super) fn update_trial(
        &mut self,
        eta: &[f64],
        end: usize,
    ) -> Result<(), ElementUpdateError> {
        for (i, fiber) in self.section.fibers.iter().enumerate() {
            let strain = eta[0] + eta[1] * fiber.z - eta[2] * fiber.y;
            if !strain.is_finite() {
                return Err("ファイバーのひずみが非有限です".into());
            }
            let material = &mut self.mats[i];
            if let Some(limit) = material.compression_strain_limit() {
                if -strain > limit {
                    let end_name = if end == 0 { "i" } else { "j" };
                    let region = if fiber.material == super::attached::WALL_CONCRETE {
                        "付帯壁の"
                    } else {
                        ""
                    };
                    return Err(ElementUpdateError::ConcreteCompressionLimit(format!(
                            "{end_name}端の{region}コンクリートファイバーが圧縮強度時ひずみを超えました（圧縮ひずみの大きさ {:e}、上限 {limit:e}）",
                            -strain
                        )));
                }
            }
            material.revert();
            let (stress, tangent) = material.trial(strain);
            self.trial_stress[i] = stress;
            self.trial_et[i] = tangent;
        }
        self.refresh_response();
        Ok(())
    }

    pub(super) fn force_scale(&self, component: usize) -> f64 {
        self.section
            .fibers
            .iter()
            .zip(&self.trial_stress)
            .map(|(fiber, stress)| {
                let lever = match component {
                    0 => 1.0,
                    1 => fiber.z,
                    _ => fiber.y,
                };
                (stress * fiber.area * lever).abs()
            })
            .sum()
    }
}

impl FiberBeam {
    pub(super) fn constitutive_failure(&self, error: &str) -> ! {
        panic!(
            "Fiber 要素 {:?}（節点 {:?}）の構成則を解けません: {error}",
            self.element_id, self.nodes
        )
    }

    pub(super) fn section_lu(d: &[[f64; 3]; 3]) -> Result<([f64; 3], CheckedDenseLu), String> {
        let scales: [f64; 3] = std::array::from_fn(|a| d[a][a].abs().sqrt());
        if scales.iter().any(|s| !s.is_finite() || *s == 0.0) {
            return Err("断面剛性の尺度が非正または非有限です".into());
        }
        let initial: Vec<f64> = (0..9)
            .map(|i| d[i / 3][i % 3] / scales[i / 3] / scales[i % 3])
            .collect();
        let lu = CheckedDenseLu::factorize(&initial, 3).map_err(|error| error.to_string())?;
        Ok((scales, lu))
    }

    pub(crate) fn validate_initial_section_stiffness(&self) -> Result<(), String> {
        for (end, point) in self.gauss_points.iter().enumerate() {
            Self::section_lu(&point.cached_stiff)
                .map_err(|reason| format!("内側端{end}の初期断面剛性: {reason}"))?;
        }
        Ok(())
    }

    fn update_hinge_trial_sections(&mut self, eta: &[f64]) -> Result<(), ElementUpdateError> {
        for (end, gp) in self.gauss_points.iter_mut().enumerate() {
            let eta = &eta[end * 3..end * 3 + 3];
            gp.update_trial(eta, self.hinge.stations[end].end)?;
        }
        Ok(())
    }

    pub(super) fn hinge_uhat(h: &HingeState, u: &[f64; 12]) -> [f64; 12] {
        h.elastic_displacement(u, &h.trial_plastic)
    }

    pub(super) fn hinge_internal_force(h: &HingeState, u: &[f64; 12]) -> [f64; 12] {
        let uhat = Self::hinge_uhat(h, u);
        std::array::from_fn(|i| (0..12).map(|j| h.k_el.get(i, j) * uhat[j]).sum())
    }

    fn hinge_section_system(&self, eta: &[f64], u: &[f64; 12]) -> Result<SectionTrial, String> {
        let h = &self.hinge;
        let n = eta.len();
        let mut result = SectionTrial {
            force: vec![0.; n],
            plastic: vec![0.; n],
            plastic_derivative: vec![0.; n * n],
            jacobian: vec![0.; n * n],
            residual: vec![0.; n],
            normalized_residual: 0.0,
            scales: vec![1.; n],
        };
        for (end, station) in h.stations.iter().enumerate() {
            let gp = &self.gauss_points[end];
            let d0 = station.restrict(h.d0[end], h.d0[end]);
            let d = station.restrict(gp.cached_stiff, d0);
            let (scales, lu) = Self::section_lu(&d0)
                .map_err(|error| format!("積分点{end}の初期断面剛性: {error}"))?;
            let force: [f64; 3] = std::array::from_fn(|a| gp.cached_force[a] / scales[a]);
            let elastic = lu
                .solve(&force, 1)
                .map_err(|error| format!("内側端{end}の弾性変形控除: {error}"))?;
            let tangent: Vec<f64> = (0..9)
                .map(|i| d[i / 3][i % 3] / scales[i / 3] / scales[i % 3])
                .collect();
            let elastic_derivative = lu
                .solve(&tangent, 3)
                .map_err(|error| format!("内側端{end}の断面接線: {error}"))?;
            for a in 0..3 {
                let row = end * 3 + a;
                if !station.active[a] {
                    result.force[row] = eta[row] * d0[a][a];
                    result.jacobian[row * n + row] = d0[a][a];
                    continue;
                }
                result.force[row] = gp.cached_force[a];
                result.plastic[row] = station.weight_mm * (eta[row] - elastic[a] / scales[a]);
                for b in 0..3 {
                    let col = end * 3 + b;
                    result.plastic_derivative[row * n + col] = station.weight_mm
                        * (f64::from(a == b)
                            - elastic_derivative[a * 3 + b] * scales[b] / scales[a]);
                    result.jacobian[row * n + col] = d[a][b];
                }
            }
        }
        let uhat = h.elastic_displacement(u, &result.plastic);
        let loads = self.station_loads()?;
        let pk = h.projected_stiffness();
        for a in 0..n {
            let demand = pk[a].iter().zip(uhat).map(|(k, u)| k * u).sum::<f64>() + loads[a];
            result.residual[a] = result.force[a] - demand;
            let section_scale = self.gauss_points[a / 3].force_scale(a % 3);
            let demand_scale: f64 = pk[a].iter().zip(uhat).map(|(k, u)| (k * u).abs()).sum();
            if !section_scale.is_finite() || !demand_scale.is_finite() {
                return Err("内側断面釣合いの残差尺度が非有限です".into());
            }
            result.scales[a] = result.force[a]
                .abs()
                .max(demand.abs())
                .max(section_scale)
                .max(demand_scale)
                .max(loads[a].abs());
            for (point, station) in h.stations.iter().enumerate() {
                for c in 0..3 {
                    let kc = station.project(c, &pk[a]);
                    let row = point * 3 + c;
                    for b in point * 3..point * 3 + 3 {
                        result.jacobian[a * n + b] += kc * result.plastic_derivative[row * n + b];
                    }
                }
            }
        }
        let stiffness_scales = self.hinge_scales();
        let force_scale = (0..n)
            .map(|a| result.scales[a] / stiffness_scales[a])
            .fold(0.0, f64::max);
        for (a, stiffness_scale) in stiffness_scales.into_iter().enumerate() {
            let scale = if force_scale == 0.0 {
                1.0
            } else {
                stiffness_scale * force_scale
            };
            // 外側の端部解放より緩い内側残差を許すと、微小回転の修正を材料求解が無視して再試行が停滞する。
            let scale = if self
                .releases
                .iter()
                .any(|release| release.dof == HINGE_SLOTS[3 * h.stations[a / 3].end + a % 3])
            {
                scale.min(result.scales[a].max(1.0))
            } else {
                scale
            };
            result.scales[a] = scale;
            result.normalized_residual = result
                .normalized_residual
                .max(result.residual[a].abs() / scale);
        }
        if result
            .force
            .iter()
            .chain(result.plastic.iter())
            .chain(result.residual.iter())
            .chain(result.jacobian.iter())
            .chain(result.plastic_derivative.iter())
            .chain(result.scales.iter())
            .any(|x| !x.is_finite())
        {
            return Err("内側断面釣合いに非有限値があります".into());
        }
        if !result.normalized_residual.is_finite() {
            return Err("内側断面釣合いの正規化残差が非有限です".into());
        }
        Ok(result)
    }

    fn hinge_scales(&self) -> Vec<f64> {
        self.hinge
            .d0
            .iter()
            .flat_map(|d| (0..3).map(|a| d[a][a].abs().sqrt()))
            .collect()
    }

    pub(super) fn solve_hinges(&mut self, u: &[f64; 12]) -> Result<(), ElementUpdateError> {
        let mut eta = self.hinge.trial_eta.clone();
        let n = eta.len();
        let concrete = self
            .gauss_points
            .iter()
            .any(|p| p.section.fibers.iter().any(|f| f.material == 0));
        let mut compression_limit = None;
        for iteration in 0..80 {
            self.update_hinge_trial_sections(&eta)?;
            let response = self.hinge_section_system(&eta, u)?;
            let scales = self.hinge_scales();
            let normalized_jacobian: Vec<f64> = (0..n * n)
                .map(|i| response.jacobian[i] / scales[i / n] / scales[i % n])
                .collect();
            if response.normalized_residual <= 1.0e-10 {
                let h = &mut self.hinge;
                h.trial_eta = eta;
                h.trial_plastic = response.plastic;
                return Ok(());
            }
            let rhs: Vec<_> = (0..n).map(|i| response.residual[i] / scales[i]).collect();
            let correction =
                solve_consistent_min_norm(&normalized_jacobian, n, &rhs, 1).map_err(|error| {
                    let reason = format!(
                        "内側断面釣合いのJacobian: {error}; iteration={iteration}, residual={:?}",
                        response.residual
                    );
                    if matches!(
                        error,
                        DenseSolveError::Residual { .. } | DenseSolveError::Svd
                    ) && self
                        .gauss_points
                        .iter()
                        .all(|gp| gp.section.fibers.iter().all(|f| f.material == 2))
                    {
                        ElementUpdateError::SteelPlasticConvergence(reason)
                    } else {
                        ElementUpdateError::Other(reason)
                    }
                })?;
            let merit: f64 = (0..n)
                .map(|a| (response.residual[a] / response.scales[a]).powi(2))
                .sum();
            let mut accepted = false;
            let mut full_step_limit = false;
            let mut step = 1.0;
            for _ in 0..30 {
                let candidate: Vec<_> = (0..n)
                    .map(|a| eta[a] - step * correction[a] / scales[a])
                    .collect();
                match self.update_hinge_trial_sections(&candidate) {
                    Ok(()) => {}
                    Err(error @ ElementUpdateError::ConcreteCompressionLimit(_)) => {
                        full_step_limit |= step == 1.0;
                        compression_limit.get_or_insert(error);
                        step *= 0.5;
                        continue;
                    }
                    Err(error) => return Err(error),
                }
                if let Ok(trial) = self.hinge_section_system(&candidate, u) {
                    let trial_merit: f64 = (0..n)
                        .map(|a| (trial.residual[a] / response.scales[a]).powi(2))
                        .sum();
                    // 引張ひび割れの応力の跳びで縮小反復が境界に張り付く場合は、完全 Newton 補正で分岐を越える。
                    // 圧縮限界と元の断面残差は改めて検査する。
                    if trial_merit < merit || (step == 1. && iteration >= 4 && concrete) {
                        eta = candidate;
                        accepted = true;
                        break;
                    }
                }
                step *= 0.5;
            }
            if !accepted {
                if full_step_limit {
                    return Err(compression_limit.expect("圧縮ひずみの適用範囲超過"));
                }
                // 応力が不連続に変わるひび割れ境界では、残差単調減少だけを要求すると別の材料分岐へ進めない。
                for a in 0..n {
                    eta[a] -= correction[a] / scales[a];
                }
            }
            if iteration == 79 {
                if let Some(error) = compression_limit {
                    return Err(error);
                }
                return Err(format!(
                    "内側断面釣合いが80反復で収束しません: residual={:?}, normalized={}",
                    response.residual, response.normalized_residual
                )
                .into());
            }
        }
        unreachable!()
    }

    pub(super) fn hinge_tangent(&self, h: &HingeState) -> Result<LocalMat, String> {
        let u = self.elem_disp(&self.flex_disp());
        let response = self.hinge_section_system(&h.trial_eta, &u)?;
        let n = h.trial_eta.len();
        let scales = self.hinge_scales();
        let normalized_jacobian: Vec<f64> = (0..n * n)
            .map(|i| response.jacobian[i] / scales[i / n] / scales[i % n])
            .collect();
        let pk = h.projected_stiffness();
        let rhs: Vec<_> = (0..n * 12)
            .map(|i| pk[i / 12][i % 12] / scales[i / 12])
            .collect();
        let derivative = solve_consistent_min_norm(&normalized_jacobian, n, &rhs, 12)
            .map_err(|error| format!("内側断面の整合接線: {error}"))?;
        let mut tangent = h.k_el.clone();
        for i in 0..12 {
            for j in 0..12 {
                let mut correction = 0.0;
                for (a, row) in pk.iter().enumerate() {
                    let start = (a / 3) * 3;
                    for b in start..start + 3 {
                        correction += row[i]
                            * response.plastic_derivative[a * n + b]
                            * derivative[b * 12 + j]
                            / scales[b];
                    }
                }
                tangent.set(i, j, tangent.get(i, j) - correction);
            }
        }
        if tangent.data.iter().any(|value| !value.is_finite()) {
            return Err("整合接線が非有限です".into());
        }
        // 可撓端で断面力の微分がゼロなら、弾性項と補正項の桁落ちを接合部の拘束剛性にしない。
        for (station, gp) in h.stations.iter().zip(&self.gauss_points) {
            for (a, row) in gp.cached_stiff.iter().enumerate() {
                if station.active[a] && *row == [0.; 3] {
                    let [(slot, _), (_, arm)] = station.terms(a);
                    if arm == 0. {
                        for j in 0..12 {
                            tangent.set(slot, j, 0.);
                            tangent.set(j, slot, 0.);
                        }
                    }
                }
            }
        }
        Ok(tangent)
    }

    pub(super) fn flex_member_load(&self) -> [f64; 12] {
        self.member_load_state
            .trial_load_map
            .as_ref()
            .map_or([0.0; 12], |map| *map.flex_load())
    }

    pub(super) fn rigid_member_load(&self) -> [f64; 12] {
        self.member_load_state
            .trial_load_map
            .as_ref()
            .map_or([0.0; 12], |map| *map.rigid_node_load())
    }

    pub(super) fn current_loaded_response(
        &self,
    ) -> Result<Option<crate::behavior::LoadedFrameResponse>, String> {
        let Some(map) = &self.member_load_state.trial_load_map else {
            return Ok(None);
        };
        self.current_response_from_map(map).map(Some)
    }

    pub(super) fn current_response_from_map(
        &self,
        map: &crate::frame::member_load::FrameDeadLoadMap,
    ) -> Result<crate::behavior::LoadedFrameResponse, String> {
        let e = self.elem_disp(&self.flex_disp());
        let raw = self.elem_internal_force(&e);
        let gf = std::array::from_fn(|i| raw[i] - map.flex_load()[i]);
        let node = crate::frame::rigid_arm::to_node_force_by_axis(&gf, self.arms_mm());
        let physical = std::array::from_fn(|i| node[i] - map.rigid_node_load()[i]);
        let global = self.axis.rotate_to_global(&physical);
        if gf
            .iter()
            .chain(&physical)
            .chain(&global)
            .any(|v| !v.is_finite())
        {
            return Err("荷重込み物理材端力が非有限です".into());
        }
        Ok(crate::behavior::LoadedFrameResponse {
            nodal_residual: crate::behavior::LocalVec {
                data: smallvec::SmallVec::from_slice(&self.trial_global_force()?),
            },
            physical_frame_end_force_global: global,
            flex_face_force_local: gf,
            section: crate::frame::member_load::LoadedFrameSection::new(map.clone(), physical),
        })
    }

    pub(super) fn trial_global_force(&self) -> Result<[f64; 12], String> {
        let u_flex = self.flex_disp();
        let u_elem = self.elem_disp(&u_flex);
        let mut force = self.elem_internal_force(&u_elem);
        if u_flex
            .iter()
            .chain(&u_elem)
            .chain(&force)
            .any(|value| !value.is_finite())
        {
            return Err("可撓端変位または全12成分内力が非有限です".into());
        }
        if let Some(connection) = &self.wall_connection {
            let tangent = LocalMat::zeros(12);
            force = self
                .wall_connection_response(connection, &tangent)?
                .retained_force;
        } else {
            let qf = self.flex_member_load();
            for i in 0..12 {
                force[i] -= qf[i];
            }
            for release in &self.releases {
                force[release.dof] = release.spring * (u_flex[release.dof] - u_elem[release.dof]);
            }
            let d = crate::frame::rigid_arm::to_flex_force_by_axis(
                &self.rigid_member_load(),
                self.arms_mm(),
            );
            for i in 0..12 {
                force[i] -= d[i];
            }
        }
        let node_force = crate::frame::rigid_arm::to_node_force_by_axis(&force, self.arms_mm());
        let global_force = self.axis.rotate_to_global(&node_force);
        if force
            .iter()
            .chain(&node_force)
            .chain(&global_force)
            .any(|value| !value.is_finite())
        {
            return Err("端部接続・剛域・全体変換後の全12成分内力が非有限です".into());
        }
        Ok(global_force)
    }
}

impl FiberBeam {
    pub(super) fn active_release_indices(&self) -> Vec<usize> {
        let pinned_torsion = [3, 9].iter().all(|slot| {
            self.releases
                .iter()
                .any(|r| r.dof == *slot && r.spring == 0.0)
        });
        self.releases
            .iter()
            .enumerate()
            .filter_map(|(index, release)| {
                // 両端自由ねじりの共通回転は無応力の座標ゲージであり、ばねで拘束しない。
                (!(pinned_torsion && release.dof == 9)).then_some(index)
            })
            .collect()
    }

    pub(super) fn condensed_release_tangent(&self, element: &LocalMat) -> Result<LocalMat, String> {
        if let Some(connection) = &self.wall_connection {
            return self.wall_connection_tangent(connection, element);
        }
        let indices = self.active_release_indices();
        let n = indices.len();
        let mut tangent = element.clone();
        for release in &self.releases {
            for i in 0..12 {
                tangent.set(release.dof, i, 0.0);
                tangent.set(i, release.dof, 0.0);
            }
            tangent.set(release.dof, release.dof, release.spring);
        }
        let mut kbb = vec![0.0; n * n];
        let mut kba = vec![0.0; n * 12];
        let mut kab = vec![0.0; 12 * n];
        for (a, &index) in indices.iter().enumerate() {
            let release = &self.releases[index];
            for (b, &other) in indices.iter().enumerate() {
                kbb[a * n + b] = element.get(release.dof, self.releases[other].dof);
            }
            kbb[a * n + a] += release.spring;
            for i in 0..12 {
                if self.releases.iter().all(|r| r.dof != i) {
                    kba[a * 12 + i] = element.get(release.dof, i);
                    kab[i * n + a] = element.get(i, release.dof);
                }
            }
            kba[a * 12 + release.dof] = -release.spring;
            kab[release.dof * n + a] = -release.spring;
        }
        if indices.iter().any(|&index| {
            let r = &self.releases[index];
            self.initial_elastic_stiffness.get(r.dof, r.dof) + r.spring <= 0.0
        }) {
            return Err("端部解放の初期剛性が特異です".into());
        }
        let solved = solve_consistent_min_norm(&kbb, n, &kba, 12)
            .map_err(|error| format!("外側端部接続の整合接線: {error}"))?;
        for i in 0..12 {
            for j in 0..12 {
                let correction: f64 = (0..n).map(|a| kab[i * n + a] * solved[a * 12 + j]).sum();
                tangent.set(i, j, tangent.get(i, j) - correction);
            }
        }
        if tangent.data.iter().any(|value| !value.is_finite()) {
            return Err("整合接線が非有限です".into());
        }
        Ok(tangent)
    }
}
