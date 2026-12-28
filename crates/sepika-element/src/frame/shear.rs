use super::{beam::BeamElement, member_load::ShearSpan, shear_capacity::ShearCapacity};
use crate::{
    behavior::{
        downcast_snapshot, validate_trial_increment, CheckpointError, Ctx, ElementBehavior,
        ElementUpdateError, LoadedFrameResponse, LocalMat, LocalVec, MemberShearEnd,
        MemberShearStatus,
    },
    transform::LocalFrame,
};
use sepika_core::face_distance::{
    rc_girder_faces_mm, rc_girder_position, rc_girder_rebar_boundaries_mm,
};
use sepika_core::model::{ElementData, MemberLoad, MemberPosition, Model};
use sepika_math::dense_lu::CheckedDenseLu;
use smallvec::SmallVec;
use std::any::Any;

#[cfg(test)]
mod tests;

pub(crate) fn connect(
    inner: Box<dyn ElementBehavior>,
    data: &ElementData,
    model: &Model,
    basis: crate::factory::StrengthBasis,
    zero_axial_for_shear: bool,
) -> Box<dyn ElementBehavior> {
    let capacity = match MemberCapacity::new(model, data, basis) {
        Ok(Some(capacity)) => capacity,
        Ok(None) => return inner,
        Err(reason) => {
            let is_rc = sepika_core::structure_kind::member_structure_kind(model, data)
                == sepika_core::structure_kind::StructureKind::Rc;
            return Box::new(ShearMember {
                inner,
                mechanics: Err(reason),
                committed: State::new(is_rc),
                trial: State::new(is_rc),
            });
        }
    };
    let beam = BeamElement::new(data, model);
    let lengths_mm = beam.flex_lengths_mm();
    let projection_scale_n_mm = std::array::from_fn(|axis| {
        let ga = beam.g * [beam.as_y, beam.as_z][axis];
        ga / lengths_mm[axis]
    });
    let is_rc = capacity.center.is_rc();
    if !projection_scale_n_mm
        .iter()
        .all(|h| h.is_finite() && *h > 0.0)
    {
        return Box::new(ShearMember {
            inner,
            mechanics: Err("線材せん断ばねの初期剛性を確定できません".into()),
            committed: State::new(is_rc),
            trial: State::new(is_rc),
        });
    }
    let state = State::new(is_rc);
    let zero_axial_for_shear = zero_axial_for_shear && is_rc && !capacity.center.uses_axial_force();
    Box::new(ShearMember {
        inner,
        mechanics: Ok(Mechanics {
            capacity,
            axis: beam.axis,
            length_mm: beam.length,
            rigid_mm: beam.bending_arms_mm(),
            projection_scale_n_mm,
            zero_axial_for_shear,
        }),
        committed: state.clone(),
        trial: state,
    })
}

struct MemberCapacity {
    center: ShearCapacity,
    ends: [Option<ShearCapacity>; 2],
    girder_faces_mm: Option<[f64; 2]>,
}

impl MemberCapacity {
    fn new(
        model: &Model,
        data: &ElementData,
        basis: crate::factory::StrengthBasis,
    ) -> Result<Option<Self>, String> {
        let Some(center) = ShearCapacity::with_basis(model, data, basis)? else {
            return Ok(None);
        };
        let mut ends = [None, None];
        for (end, slot) in ends.iter_mut().enumerate() {
            let local = model.member_at_position(data, MemberPosition::end(end));
            if local.section != data.section {
                let side = ["i", "j"][end];
                *slot = Some(
                    ShearCapacity::with_basis(model, &local, basis)
                        .map_err(|reason| format!("{side}端の断面: {reason}"))?
                        .ok_or_else(|| format!("{side}端のせん断耐力を算定できません"))?,
                );
            }
        }
        let girder_faces_mm =
            if ends.iter().any(Option::is_some) && model.is_general_rc_girder(data) {
                let adjacency = sepika_core::adjacency::NodeAdjacency::primary_frame(model);
                rc_girder_faces_mm(model, data, &adjacency)
            } else {
                None
            };
        Ok(Some(Self {
            center,
            ends,
            girder_faces_mm,
        }))
    }

    fn end(&self, index: usize) -> &ShearCapacity {
        self.ends[index].as_ref().unwrap_or(&self.center)
    }
}

struct Mechanics {
    capacity: MemberCapacity,
    axis: LocalFrame,
    length_mm: f64,
    rigid_mm: [[f64; 2]; 2],
    projection_scale_n_mm: [f64; 2],
    zero_axial_for_shear: bool,
}

#[derive(Clone, serde::Serialize, serde::Deserialize)]
struct State {
    displacement: [f64; 12],
    #[serde(skip)]
    predictor: bool,
    slip_mm: [f64; 2],
    loads: Vec<MemberLoad>,
    tangent: Option<Vec<f64>>,
    status: MemberShearStatus,
}

impl State {
    fn new(is_rc: bool) -> Self {
        Self {
            displacement: [0.0; 12],
            predictor: false,
            slip_mm: [0.0; 2],
            loads: Vec::new(),
            tangent: None,
            status: MemberShearStatus {
                is_rc,
                rc_column_tension: false,
                ends: [None, None],
                end_issues: [None, None],
                span_issue: None,
            },
        }
    }
}

struct ShearMember {
    inner: Box<dyn ElementBehavior>,
    mechanics: Result<Mechanics, String>,
    committed: State,
    trial: State,
}

#[cfg(test)]
pub(crate) fn axial_bending_snapshot(state: &dyn Any) -> &dyn Any {
    state
        .downcast_ref::<(State, State, Box<dyn Any>)>()
        .map_or(state, |(_, _, inner)| inner.as_ref())
}

#[derive(Clone, Copy)]
struct Face([f64; 6], usize);

impl Face {
    fn with_point_loads(mut self, forces: [f64; 3]) -> Self {
        for (i, force) in forces.into_iter().enumerate() {
            self.0[i] += force;
        }
        self
    }

    fn shear_sign(self) -> f64 {
        if self.1 == 0 {
            1.0
        } else {
            -1.0
        }
    }

    fn shear_n(self) -> [f64; 2] {
        [self.0[1], self.0[2]].map(|q| self.shear_sign() * q)
    }

    fn axial_compression_n(self) -> f64 {
        self.shear_sign() * self.0[0]
    }

    fn moments_nmm(self) -> [f64; 2] {
        [self.0[5], self.0[4]].map(|m| -self.shear_sign() * m)
    }

    fn has_shear(self) -> bool {
        let shear = self.shear_n();
        has_shear(shear, self.0[0].abs())
    }
}

fn has_shear(shear: [f64; 2], axial_scale: f64) -> bool {
    shear[0].hypot(shear[1]) > 64.0 * f64::EPSILON * axial_scale.max(1.0)
}

impl Mechanics {
    fn assessed_face(&self, face: Face) -> (Face, Option<String>) {
        let capacity = self.capacity.end(face.1);
        if !capacity.is_web() {
            return (face, None);
        }
        let issue = capacity
            .validate_response(
                face.shear_n(),
                face.axial_compression_n(),
                face.moments_nmm(),
            )
            .err()
            .map(|reason| format!("{reason}（Qz={:.3} N）", face.shear_n()[1]));
        let mut web = face;
        web.0[2] = 0.0;
        (web, issue)
    }

    fn end_status(&self, face: Face) -> Result<MemberShearEnd, String> {
        let shear_n = face.shear_n();
        let axial_n = face.axial_compression_n();
        let moments = face.moments_nmm();
        let capacity = self.capacity.end(face.1);
        capacity
            .validate_response(shear_n, axial_n, moments)
            .map_err(|reason| {
                format!(
                    "{reason}（Qy={:.3} N、Qz={:.3} N、圧縮正の軸力={axial_n:.3} N）",
                    shear_n[0], shear_n[1],
                )
            })?;
        let limit = capacity.limit(shear_n, axial_n, moments)?;
        let force_n = shear_n[0].hypot(shear_n[1]);
        let limit_n = if limit.utilization > 0.0 {
            force_n / limit.utilization
        } else {
            0.0
        };
        let governing_axis = match limit.normal_per_n.map(|g| g != 0.0) {
            [true, false] => Some(0),
            [false, true] => Some(1),
            _ => None,
        };
        if !limit_n.is_finite() || !limit.utilization.is_finite() {
            return Err("線材せん断ばねの到達比を確定できません".into());
        }
        Ok(MemberShearEnd {
            shear_n,
            limit_n,
            utilization: limit.utilization,
            reached: limit.utilization >= 1.0,
            exactly_at_limit: limit.utilization == 1.0,
            governing_axis,
        })
    }

    fn convergence_error(&self, reason: &str) -> ElementUpdateError {
        if self.capacity.center.is_rc() {
            ElementUpdateError::Other(reason.into())
        } else {
            ElementUpdateError::SteelPlasticConvergence(reason.into())
        }
    }

    // 両端が同時降伏すると個々のすべりは一意に定まらない。
    // 同じ向きにそろえた両端せん断力に共通の補正を与え、相対すべりだけを解く。
    fn projected_slip(
        &self,
        faces: [Option<Face>; 2],
        delta_mm: [f64; 2],
    ) -> Result<[f64; 2], ElementUpdateError> {
        let scale = self.projection_scale_n_mm.map(f64::sqrt);
        let target = std::array::from_fn(|i| delta_mm[i] * scale[i]);
        let mut surfaces = SmallVec::<[_; 2]>::new();
        for face in faces.into_iter().flatten() {
            let q = face.shear_n();
            let direction = if q == [0.; 2] {
                std::array::from_fn(|i| target[i] * scale[i])
            } else {
                q
            };
            let surface = self.capacity.end(face.1).prepare_projection(
                direction,
                face.axial_compression_n(),
                face.moments_nmm(),
            )?;
            surfaces.push((q, surface));
        }
        let mut point = target;
        let mut planes = SmallVec::<[[f64; 3]; 8]>::new();
        for _ in 0..48 {
            let count = planes.len();
            for (q, surface) in &surfaces {
                let limit = surface.limit(std::array::from_fn(|i| q[i] + point[i] * scale[i]))?;
                if limit.utilization <= 1. + 1e-12 {
                    continue;
                }
                let g = limit.normal_per_n;
                let normal = [g[0] * scale[0], g[1] * scale[1]];
                let norm = normal[0].hypot(normal[1]);
                if !norm.is_finite() || norm == 0. {
                    return Err(
                        self.convergence_error("線材せん断ばねの降伏面の法線を確定できません")
                    );
                }
                planes.push([
                    normal[0] / norm,
                    normal[1] / norm,
                    (1. - g[0] * q[0] - g[1] * q[1]) / norm,
                ]);
            }
            if planes.len() == count {
                return Ok(std::array::from_fn(|i| (target[i] - point[i]) / scale[i]));
            }
            point = nearest_feasible_point(target, &planes).ok_or_else(|| {
                self.convergence_error("両端のせん断耐力を同時に満たす補正がありません")
            })?;
        }
        Err(self.convergence_error("線材せん断ばねの降伏面への射影が収束しません"))
    }

    fn slip_derivative(
        &self,
        faces: [Option<Face>; 2],
        delta_mm: [f64; 2],
        target: [f64; 2],
    ) -> Result<[[f64; 12]; 2], ElementUpdateError> {
        let mut derivative = [[0.; 12]; 2];
        for face in faces.into_iter().flatten() {
            let end = face.1;
            let force_scale_n = face.0[1].hypot(face.0[2]).max(1.0);
            let capacity = self.capacity.end(face.1);
            for i in [0, 1, 2, 4, 5] {
                if (i == 0 && !capacity.uses_axial_force()) || (i >= 4 && !capacity.is_rc()) {
                    continue;
                }
                let scale = if i >= 4 {
                    force_scale_n * self.length_mm
                } else {
                    force_scale_n
                };
                let delta = f64::EPSILON.cbrt() * face.0[i].abs().max(scale);
                let mut plus = face;
                let mut minus = face;
                plus.0[i] += delta;
                minus.0[i] -= delta;
                let mut perturbed = faces;
                perturbed[end] = Some(plus);
                let p = self.projected_slip(perturbed, delta_mm);
                perturbed[end] = Some(minus);
                let m = self.projected_slip(perturbed, delta_mm);
                // 非対称配筋では曲げの符号が変わると引張側が変わる。
                let crosses_moment_sign = i >= 4 && face.0[i].abs() <= delta;
                let use_positive_branch = if crosses_moment_sign && face.0[i] == 0.0 {
                    let distance =
                        |value: &[f64; 2]| (value[0] - target[0]).hypot(value[1] - target[1]);
                    match (&p, &m) {
                        (Ok(p), Ok(m)) => distance(p) <= distance(m),
                        _ => p.is_ok(),
                    }
                } else {
                    face.0[i].is_sign_positive()
                };
                // 切替点を跨ぐ差分は弾性側を含むため、現在の塑性側の勾配を使う。
                let (upper, lower, interval) = match (p, m) {
                    (Ok(p), Ok(_)) if crosses_moment_sign && use_positive_branch => {
                        (p, target, delta)
                    }
                    (Ok(_), Ok(m)) if crosses_moment_sign => (target, m, delta),
                    (Ok(p), Ok(m)) if m == [0.; 2] && p != [0.; 2] => (p, target, delta),
                    (Ok(p), Ok(m)) if p == [0.; 2] && m != [0.; 2] => (target, m, delta),
                    (Ok(p), Ok(m)) => (p, m, 2.0 * delta),
                    (Ok(p), Err(_)) => (p, target, delta),
                    (Err(_), Ok(m)) => (target, m, delta),
                    (Err(p), Err(m)) => {
                        return Err(
                            p.with_context(format!("線材せん断接線、反対側の評価も失敗（{m}）"))
                        )
                    }
                };
                for (j, row) in derivative.iter_mut().enumerate() {
                    row[end * 6 + i] = (upper[j] - lower[j]) / interval;
                }
            }
        }
        Ok(derivative)
    }

    fn evaluate(
        &self,
        inner: &mut dyn ElementBehavior,
        committed: &State,
        trial: &mut State,
        ctx: &Ctx,
    ) -> Result<(), ElementUpdateError> {
        let external: [f64; 12] =
            std::array::from_fn(|i| trial.displacement[i] - committed.displacement[i]);
        let mut slip = trial.slip_mm;
        let mut previous_residual = f64::INFINITY;
        let mut previous_slip = slip;
        for _ in 0..64 {
            let mut local_slip = [0.0; 12];
            let delta_mm: [f64; 2] = std::array::from_fn(|i| slip[i] - committed.slip_mm[i]);
            for i in 0..2 {
                local_slip[i + 1] = 0.5 * delta_mm[i];
                local_slip[i + 7] = -0.5 * delta_mm[i];
            }
            let slip_global = self.axis.rotate_to_global(&local_slip);
            let increment: [f64; 12] = std::array::from_fn(|i| external[i] - slip_global[i]);
            inner.revert_state();
            inner.update_state_with_member_loads(
                &LocalVec {
                    data: SmallVec::from_slice(&increment),
                },
                &trial.loads,
                false,
                ctx,
            )?;
            let response = inner
                .state_frame_load_response()?
                .ok_or("線材せん断ばねの部材荷重応答がありません")?;
            let cuts = response.section.flex_face_point_loads();
            let mut faces = [None; 2];
            trial.status.rc_column_tension = false;
            for (end, probe) in trial.status.ends.iter_mut().enumerate() {
                let face = Face(
                    std::array::from_fn(|i| response.flex_face_force_local[end * 6 + i]),
                    end,
                );
                let cut = &cuts[end];
                let face = face.with_point_loads(cut.as_ref().copied().unwrap_or([0.0; 3]));
                let (mut assessed, issue) = self.assessed_face(face);
                trial.status.end_issues[end] = issue;
                let status = cut.as_ref().map_err(Clone::clone).and_then(|_| {
                    if self.zero_axial_for_shear {
                        if !assessed.0[0].is_finite() {
                            return Err("可撓端の軸力が非有限です".into());
                        }
                        assessed.0[0] = 0.0;
                    }
                    self.end_status(assessed)
                });
                if cut.is_ok()
                    && assessed.axial_compression_n() < 0.0
                    && self.capacity.end(end).uses_signed_column_stress()
                {
                    trial.status.rc_column_tension = true;
                    status.as_ref().map_err(|reason| {
                        ElementUpdateError::Other(format!(
                            "引張軸力を受けるRC柱のせん断耐力を確認できません。{reason}"
                        ))
                    })?;
                }
                if status.is_ok() {
                    faces[end] = Some(assessed);
                }
                *probe = if status.is_err() && !face.has_shear() && cut.is_ok() {
                    None
                } else {
                    Some(status)
                };
            }
            let target = if trial.predictor {
                [0.; 2]
            } else {
                self.projected_slip(faces, delta_mm)?
            };
            let residual: [f64; 2] = std::array::from_fn(|i| target[i] - delta_mm[i]);
            let converged = residual
                .iter()
                .zip(slip)
                .all(|(r, x)| r.abs() <= 1e-10 * x.abs().max(1.0));
            let residual_norm = residual.into_iter().map(f64::abs).fold(0.0, f64::max);
            if !converged && residual_norm >= previous_residual {
                for (current, previous) in slip.iter_mut().zip(previous_slip) {
                    *current = current.midpoint(previous);
                }
                continue;
            }
            if converged {
                if target != [0.; 2] {
                    // 完全塑性では降伏面に戻した力が丸めでわずかに内側になる。
                    for end in trial.status.ends.iter_mut().flatten().flatten() {
                        end.reached |= (end.utilization - 1.).abs() <= 1e-9;
                    }
                }
                trial.status.span_issue = self.span_issue(&response, &trial.status);
            }
            if converged && target == [0.; 2] {
                trial.slip_mm = slip;
                trial.tangent = None;
                return Ok(());
            }
            let stiffness = self.axis.to_local(&inner.tangent_stiffness(ctx));

            let compliance = self.slip_derivative(faces, delta_mm, target)?;
            let mut mapped = [[0.0; 12]; 2];
            for j in 0..12 {
                let nodal = std::array::from_fn(|i| stiffness.get(i, j));
                let flex = super::rigid_arm::to_flex_force_by_axis(&nodal, self.rigid_mm);
                for (row, d) in mapped.iter_mut().zip(&compliance) {
                    row[j] = d.iter().zip(flex).map(|(d, f)| d * f).sum();
                }
            }
            let mut jacobian = [0.; 4];
            for j in 0..2 {
                let h = f64::EPSILON.cbrt() * delta_mm[j].abs().max(1e-4);
                let mut probe = delta_mm;
                probe[j] += h;
                let plus = self.projected_slip(faces, probe)?;
                probe[j] -= 2. * h;
                let minus = self.projected_slip(faces, probe)?;
                for i in 0..2 {
                    let d = if target == [0.; 2] {
                        0.
                    } else {
                        (plus[i] - minus[i]) / (2. * h)
                    };
                    jacobian[2 * i + j] = (if i == j { 1. } else { 0. }) - d
                        + 0.5 * (mapped[i][1 + j] - mapped[i][7 + j]);
                }
            }
            let lu = CheckedDenseLu::factorize(&jacobian, 2);
            if converged {
                let lu = lu.map_err(|err| err.to_string())?;
                let rhs: Vec<_> = mapped.into_iter().flatten().collect();
                let gradient = lu.solve(&rhs, 12).map_err(|err| err.to_string())?;
                let mut condensed = stiffness;
                for i in 0..12 {
                    let row =
                        [0, 1].map(|j| 0.5 * (condensed.get(i, 1 + j) - condensed.get(i, 7 + j)));
                    for j in 0..12 {
                        let correction: f64 = (0..2).map(|k| row[k] * gradient[k * 12 + j]).sum();
                        condensed.set(i, j, condensed.get(i, j) - correction);
                    }
                }
                trial.slip_mm = slip;
                trial.tangent = Some(self.axis.to_global(&condensed).data);
                return Ok(());
            }
            // 曲げが先に頭打ちになると局所接線から有限なすべり修正量が求まらない。
            // 反復の探索幅だけを制限し、収束判定と確定接線には元の釣合い式を使う。
            let width_mm = external
                .as_chunks::<6>()
                .0
                .iter()
                .flat_map(|v| {
                    (0..6).map(move |i| v[i].abs() * if i < 3 { 1. } else { self.length_mm })
                })
                .chain(delta_mm.map(f64::abs))
                .fold(residual_norm, f64::max);
            let increment = lu
                .ok()
                .and_then(|lu| lu.solve(&residual, 1).ok())
                .filter(|step| step.iter().all(|x| x.abs() <= width_mm))
                .map_or_else(
                    || residual.map(|r| r / residual_norm * width_mm),
                    |step| [step[0], step[1]],
                );
            previous_residual = residual_norm;
            previous_slip = slip;
            for (value, delta) in slip.iter_mut().zip(increment) {
                *value += delta;
            }
        }
        Err(self.convergence_error("線材せん断ばねの局所釣合いが収束しません"))
    }

    fn span_issue(
        &self,
        response: &LoadedFrameResponse,
        status: &MemberShearStatus,
    ) -> Option<String> {
        let ends = &status.ends;
        if ends.iter().flatten().any(Result::is_err) {
            return None;
        }
        let max_end = ends
            .iter()
            .filter_map(|end| end.as_ref()?.as_ref().ok())
            .map(|end| end.utilization)
            .fold(0.0, f64::max);
        let sections = &self.capacity;
        let is_rc = sections.center.is_rc();
        let uniform = sections.ends.iter().all(Option::is_none);
        if uniform && ((is_rc && max_end > 1.0) || (!is_rc && response.section.is_unloaded())) {
            return None;
        }
        let boundaries_mm = sections.girder_faces_mm.map(rc_girder_rebar_boundaries_mm);
        let spans = match response.section.flex_shear_spans(boundaries_mm) {
            Ok(spans) => spans,
            Err(reason) => return Some(reason),
        };
        spans.iter().find_map(|(mid_mm, span)| {
            let check = |position: MemberPosition| {
                let (capacity, label) = match position {
                    MemberPosition::I => (sections.end(0), "i端"),
                    MemberPosition::Center => (&sections.center, "中央"),
                    MemberPosition::J => (sections.end(1), "j端"),
                };
                let end_weak_issue =
                    capacity.is_web() && status.end_issues.iter().any(Option::is_some);
                self.span_is_bounded(capacity, span, max_end, end_weak_issue, 8)
                    .err()
                    .map(|reason| {
                        if uniform {
                            reason
                        } else {
                            format!("{label}断面: {reason}")
                        }
                    })
            };
            if let Some(faces_mm) = sections.girder_faces_mm {
                return check(rc_girder_position(faces_mm, *mid_mm));
            }
            if uniform {
                return check(MemberPosition::Center);
            }
            // 切替位置が定まらない場合は、全候補で先行到達を除外できる区間だけを採用する。
            std::iter::once(MemberPosition::Center)
                .chain(
                    (0..2)
                        .filter(|&end| sections.ends[end].is_some())
                        .map(MemberPosition::end),
                )
                .find_map(check)
                .map(|reason| format!("断面の切替位置が未確定のため各候補を照査しました。{reason}"))
        })
    }

    fn span_is_bounded(
        &self,
        capacity: &ShearCapacity,
        span: &ShearSpan,
        max_end: f64,
        end_weak_issue: bool,
        depth: u8,
    ) -> Result<(), String> {
        let (shear, axial, moments) = span.bounds();
        let [min_axial, max_axial] = if self.zero_axial_for_shear {
            [0.0; 2]
        } else {
            axial
        };
        if !has_shear(shear, min_axial.abs().max(max_axial.abs())) {
            return Ok(());
        }
        let bounded = [shear, [shear[0], -shear[1]]]
            .into_iter()
            .try_for_each(|mut q| {
                if end_weak_issue {
                    q[1] = 0.0;
                }
                capacity
                    .validate_response(q, max_axial, moments.map(|[lo, _]| lo))?;
                let ratio = capacity.bound_utilization(q, min_axial, moments)?;
                if ratio > max_end.max(1.0) || (max_end < 1.0 && ratio == 1.0) {
                    return Err(format!(
                        "せん断利用率の上界 {ratio:.6} と端部の最大値 {max_end:.6} から先行到達を除外できません"
                    ));
                }
                Ok(())
            });
        match (bounded, depth) {
            (Ok(()), _) => Ok(()),
            (Err(reason), 0) => Err(format!(
                "可撓区間で材端より先にせん断耐力へ達しないことを確認できません。{reason}（Qy上界={:.3} N、Qz上界={:.3} N、圧縮軸力の下界={min_axial:.3} N・上界={max_axial:.3} N）",
                shear[0], shear[1],
            )),
            (Err(_), _) => span
                .bisect()
                .iter()
                .try_for_each(|child| self.span_is_bounded(capacity, child, max_end, end_weak_issue, depth - 1)),
        }
    }
}

fn nearest_feasible_point(target: [f64; 2], planes: &[[f64; 3]]) -> Option<[f64; 2]> {
    let mut best: Option<([f64; 2], f64)> = None;
    let mut consider = |point: [f64; 2]| {
        if planes.iter().any(|&[x, y, c]| {
            // 降伏面が原点に近いと内積の正負の項が相殺し、和では丸め誤差を評価できない。
            let (u, v) = (x * point[0], y * point[1]);
            u + v > c + 128.0 * f64::EPSILON * c.abs().max(u.abs() + v.abs())
        }) {
            return;
        }
        let distance = (point[0] - target[0]).hypot(point[1] - target[1]);
        if distance.is_finite() && best.is_none_or(|(_, old)| distance < old) {
            best = Some((point, distance));
        }
    };
    for (i, &[x, y, c]) in planes.iter().enumerate() {
        // 大きな試行力から同程度の補正量を引くと降伏面までの距離が桁落ちする。
        let along = x * target[1] - y * target[0];
        let norm_sq = x * x + y * y;
        consider([(x * c - y * along) / norm_sq, (y * c + x * along) / norm_sq]);
        for &[a, b, d] in &planes[..i] {
            let det = x * b - y * a;
            if det.abs() > 64.0 * f64::EPSILON {
                consider([(c * b - y * d) / det, (x * d - c * a) / det]);
            }
        }
    }
    best.map(|(point, _)| point)
}

crate::behavior::forward_element_behavior!(ShearMember, inner, {
    n_dof: forward,
    global_dofs: forward,
    tangent_stiffness: custom,
    internal_force: forward,
    update_state: custom,
    update_state_with_member_loads: custom,
    mass_matrix: forward,
    try_mass_matrix: forward,
    owns_frame_member_loads: forward,
    frame_load_response: forward,
    state_frame_load_response: forward,
    member_shear_status: custom,
    member_shear_uses_nonsymmetric_tangent: custom,
    recover_forces: forward,
    state_member_forces: forward,
    snapshot_state: custom,
    restore_state: custom,
    commit_state: custom,
    revert_state: custom,
    serialize_checkpoint: custom,
    deserialize_checkpoint: custom,
    panel_moments_from: forward,
    ductility_probe: forward,
    fiber_section_states: forward,
    end_spring_rotations: forward,
    steel_end_plasticity: forward,
    steel_end_shear_bending: forward,
    set_time_step: forward,
}, custom {
    fn begin_shear_predictor(&mut self) -> bool {
        if !self.trial.status.is_rc || self.mechanics.is_err() || self.committed.slip_mm != [0.; 2] {
            return false;
        }
        self.trial.predictor = true;
        true
    }
    fn member_shear_status(&self) -> Option<&MemberShearStatus> {
        Some(&self.trial.status)
    }
    fn member_shear_uses_nonsymmetric_tangent(&self) -> bool {
        self.mechanics.is_ok() || self.inner.member_shear_uses_nonsymmetric_tangent()
    }
    fn tangent_stiffness(&self, ctx: &Ctx) -> LocalMat {
        match &self.trial.tangent {
            Some(data) => LocalMat { n: 12, data: data.clone() },
            None => self.inner.tangent_stiffness(ctx),
        }
    }
    fn update_state(
        &mut self, du: &LocalVec, commit: bool, ctx: &Ctx,
    ) -> Result<(), ElementUpdateError> {
        self.update_state_with_member_loads(du, &self.trial.loads.clone(), commit, ctx)
    }
    fn update_state_with_member_loads(
        &mut self, du: &LocalVec, loads: &[MemberLoad], commit: bool, ctx: &Ctx,
    ) -> Result<(), ElementUpdateError> {
        if validate_trial_increment(du, 12).is_err() {
            return self.inner.update_state_with_member_loads(du, loads, commit, ctx);
        }
        let original = self.inner.snapshot_state();
        let mut trial = self.trial.clone();
        trial.loads = loads.to_vec();
        for (u, delta) in trial.displacement.iter_mut().zip(&du.data) {
            *u += delta;
        }
        let update = match &self.mechanics {
            Ok(mechanics) => mechanics.evaluate(self.inner.as_mut(), &self.committed, &mut trial, ctx),
            Err(reason) => self.inner.update_state_with_member_loads(du, loads, false, ctx)
                .and_then(|()| {
                    let response = self.inner.state_frame_load_response()?.ok_or("線材の部材荷重応答がありません")?;
                    let cuts = response.section.flex_face_point_loads();
                    for (end, probe) in trial.status.ends.iter_mut().enumerate() {
                        let base = end * 6;
                        let face = Face(std::array::from_fn(|i| response.flex_face_force_local[base + i]), end)
                            .with_point_loads(cuts[end].as_ref().copied().unwrap_or([0.0; 3]));
                        *probe = if let Err(cut) = &cuts[end] {
                            Some(Err(cut.clone()))
                        } else {
                            face.has_shear().then(|| Err(reason.clone()))
                        };
                    }
                    trial.status.span_issue = if trial.status.ends.iter().all(Option::is_none) && !response.section.is_unloaded() {
                        match response.section.flex_shear_spans(None) {
                            Ok(spans) => spans.iter().any(|(_,span)| {
                                let (shear, axial, _) = span.bounds();
                                has_shear(shear, axial[0].abs().max(axial[1].abs()))
                            }).then(|| reason.clone()),
                            Err(error) => Some(error),
                        }
                    } else { None };
                    Ok(())
                }),
        };
        if let Err(error) = update {
            self.inner.restore_state(original.as_ref());
            return Err(error);
        }
        self.trial = trial;
        if commit { self.commit_state(); }
        Ok(())
    }
    fn snapshot_state(&self) -> Box<dyn Any> {
        Box::new((self.committed.clone(), self.trial.clone(), self.inner.snapshot_state()))
    }
    fn restore_state(&mut self, state: &dyn Any) {
        let (committed, trial, inner) = downcast_snapshot::<(State, State, Box<dyn Any>)>("ShearMember", state);
        self.inner.restore_state(inner.as_ref());
        self.committed = committed.clone();
        self.trial = trial.clone();
    }
    fn commit_state(&mut self) {
        self.inner.commit_state();
        self.committed = self.trial.clone();
    }
    fn revert_state(&mut self) {
        self.inner.revert_state();
        self.trial = self.committed.clone();
    }
    fn serialize_checkpoint(&self) -> Vec<u8> {
        bincode::serialize(&(&self.committed, &self.trial, self.inner.serialize_checkpoint()))
            .expect("serialize member shear checkpoint")
    }
    fn deserialize_checkpoint(&mut self, data: &[u8]) -> Result<(), CheckpointError> {
        let (committed, trial, inner): (State, State, Vec<u8>) =
            bincode::deserialize(data).map_err(|err| CheckpointError::Decode(err.to_string()))?;
        if [&committed, &trial].into_iter().any(|s| {
            !s.displacement.iter().chain(&s.slip_mm).all(|v| v.is_finite()) ||
            s.tangent.as_ref().is_some_and(|k| k.len() != 144 || !k.iter().all(|v| v.is_finite()))
        }) {
            return Err(CheckpointError::Decode("線材せん断ばねの状態が不正です".into()));
        }
        self.inner.deserialize_checkpoint(&inner)?;
        self.committed = committed;
        self.trial = trial;
        Ok(())
    }
});
