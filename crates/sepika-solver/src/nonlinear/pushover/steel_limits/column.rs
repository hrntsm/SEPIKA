use super::*;
use sepika_core::dof::Dof6Mask;
use sepika_core::ids::NodeId;
use sepika_core::model::Constraint;

pub(super) struct ColumnGeometry {
    length_mm: f64,
    buckling_lengths_mm: [Option<f64>; 2],
    lateral_supports: bool,
}

#[derive(Clone, Copy)]
struct Actions {
    compression_n: f64,
    moments_nmm: [f64; 2],
    end_moments_nmm: [[f64; 2]; 2],
    kappa: [f64; 2],
}

impl ColumnGeometry {
    pub(super) fn new(model: &Model, elem: &ElementData, length_mm: f64) -> Self {
        let attrs = model
            .steel_design_attrs
            .iter()
            .find(|attr| attr.elem == elem.id);
        let prescribed = attrs.map_or([None; 2], |attr| [attr.lk_y_direct, attr.lk_z_direct]);
        let ideal = ideal_buckling_conditions(model, elem);
        let measured_lateral_support = attrs
            .and_then(|attr| attr.column_lateral_buckling_end_supports.as_ref())
            .is_some_and(|recorded| model.column_end_supports(elem).as_ref() == Some(recorded));
        Self {
            length_mm,
            buckling_lengths_mm: prescribed.map(|input| {
                input
                    .or_else(|| ideal.map(|(k, _)| k * length_mm))
                    .filter(|v| v.is_finite() && *v > 0.0)
            }),
            lateral_supports: measured_lateral_support || ideal.is_some_and(|(_, lateral)| lateral),
        }
    }

    pub(super) fn check(
        &self,
        member: &Member,
        section: &Section,
        response: &LoadedFrameSection,
        checks: &mut Vec<SteelLimitCheck>,
    ) {
        use SteelLimitKind::*;
        let bounds = [0.0, self.length_mm];
        let ranges = match response.section_force_ranges_mm(bounds, self.length_mm) {
            Ok(ranges) => ranges,
            Err(reason) => {
                member.unavailable(&reason, checks);
                return;
            }
        };
        let [ny_n, mp_strong_nmm, mp_weak_nmm] = section.yield_surface.capacities();
        let compression_n = -ranges[0][0];
        if compression_n <= 1e-12 * ny_n {
            return;
        }

        let width_passed = member
            .variable_width(response, bounds, self.length_mm, checks)
            .unwrap_or_else(|| {
                let (width_ratio, width_formula) = plate_width_thickness(
                    section,
                    HSection::from_shape(&section.shape),
                    compression_n / ny_n,
                );
                checks.push(member.entry(
                    ColumnWidthThickness,
                    Some(bounds),
                    Some(width_ratio),
                    width_formula,
                ));
                width_ratio <= 1.0
            });
        let mut strength = member.entry(ColumnStrength, Some(bounds), None, "");
        let mut rotation = member.entry(ColumnPlasticRotation, Some(bounds), None, "");
        let mut add_unverified = |reason: String| {
            strength.detail.clone_from(&reason);
            rotation.detail = format!("{reason}。新たな塑性回転を加える前に打ち切ります");
            rotation.ends = [true; 2];
            checks.extend([strength.clone(), rotation.clone()]);
        };
        if !width_passed {
            add_unverified("第4章の幅厚比限度を超えるため、6章の適用条件を満たしません".into());
            return;
        }

        let actions = (|| {
            let (profile, _) = response.section_force_profile_mm(bounds, self.length_mm)?;
            if !is_constant(&profile, 0) {
                return Err("柱材長内の圧縮軸力が一定ではありません".into());
            }

            let mut moments = [0.0; 2];
            let mut kappa = [0.0; 2];
            let end = end_forces(response, bounds, self.length_mm)?;
            for (axis, (component, scale)) in [(5, mp_strong_nmm), (4, mp_weak_nmm)]
                .into_iter()
                .enumerate()
            {
                let moment = end.map(|force| force[component]);
                let absolute = max_abs(ranges[component]);
                if absolute <= 1e-12 * scale {
                    continue;
                }
                if !is_constant(&profile, [1, 2][axis]) {
                    return Err("柱材長内の曲げが直線分布ではありません".into());
                }
                moments[axis] = max_abs(moment);
                kappa[axis] = end_moment_ratio(moment);
            }
            if max_abs(ranges[3]) > 1e-12 * mp_strong_nmm {
                return Err("ねじりを伴う鋼柱の第6章の適用条件を確認できません".into());
            }
            Ok(Actions {
                compression_n,
                moments_nmm: moments,
                end_moments_nmm: end.map(|force| [force[5], force[4]]),
                kappa,
            })
        })();
        let actions = match actions {
            Ok(actions) => actions,
            Err(reason) => {
                add_unverified(reason);
                return;
            }
        };
        let surfaces = member
            .end_sections()
            .map_or([section.yield_surface; 2], |ends| {
                ends.each_ref().map(|s| s.yield_surface)
            });
        let check = self.column_conditions(section, surfaces, actions);
        rotation.ratio = check.rotation_ratio;
        rotation.detail = check.rotation_detail.into();
        rotation.ends = [check.rotation_ratio.is_none_or(|r| r > 1.0); 2];
        if rotation.ends[0] {
            rotation
                .detail
                .push_str("。新たな塑性回転を加える前に打ち切ります");
        }
        match check.strength {
            Ok((utilization, plastic_precedes, detail)) => {
                strength.ratio = Some(utilization);
                strength.stop_at_capacity = !plastic_precedes;
                strength.detail = detail.into();
                match self.global_buckling_n(section) {
                    Ok(ncr_n) => {
                        let axial_ratio = ratio(compression_n, ncr_n);
                        if ncr_n < ny_n && axial_ratio >= utilization {
                            strength.ratio = Some(axial_ratio);
                            strength.stop_at_capacity = true;
                            strength.detail = "式(6.2.14)、曲げ座屈耐力が支配".into();
                        }
                    }
                    Err(reason) => {
                        strength.detail = format!("{reason}。{detail}の判定値は{utilization:.6}");
                        if !strength.stop_at_capacity || utilization < 1.0 {
                            strength.ratio = None;
                        }
                    }
                }
            }
            Err(reason) => strength.detail = reason.into(),
        }
        checks.extend([strength, rotation]);
    }

    fn column_conditions(
        &self,
        section: &Section,
        surfaces: [SteelYieldSurface; 2],
        actions: Actions,
    ) -> ColumnConditions {
        let [ny_n, mp_strong_nmm, mp_weak_nmm] = section.yield_surface.capacities();
        let compression_n = actions.compression_n;
        let n = compression_n / ny_n;
        let [strong_nmm, weak_nmm] = actions.moments_nmm;
        let [mpc_strong_nmm, mpc_weak_nmm] = section.yield_surface.moment_limits(-compression_n);
        let n0_n = [section.iy_mm4, section.iz_mm4]
            .map(|inertia| euler_n(section.e_mpa, inertia, self.length_mm));
        let [eta_strong, eta_weak] = n0_n.map(|euler| compression_n / euler);
        let plastic_ratio = [eta_strong, eta_weak]
            .into_iter()
            .zip(actions.kappa)
            .map(|(eta, k)| ratio(eta, 0.1 * (1.0 + k).powi(2)))
            .zip(actions.moments_nmm)
            .filter_map(|(r, m)| (m != 0.0).then_some(r))
            .fold(0.0, f64::max);
        let h = HSection::from_shape(&section.shape);
        let section_utilization = section_utilization(surfaces, actions, 1.0);
        if strong_nmm == 0.0 && weak_nmm == 0.0 {
            return ColumnConditions {
                rotation_ratio: Some(0.0),
                rotation_detail: "曲げの作用なし",
                strength: self.global_buckling_n(section).map(|ncr_n| {
                    (
                        ratio(compression_n, ncr_n),
                        ncr_n >= ny_n,
                        "式(6.2.14)、圧縮のみ",
                    )
                }),
            };
        }

        let [phi_strong, phi_weak] = [
            amplification(eta_strong, actions.kappa[0]),
            amplification(eta_weak, actions.kappa[1]),
        ];
        if let Some(h) = h {
            if strong_nmm != 0.0 {
                if !self.lateral_supports {
                    return ColumnConditions::unverified(
                        "H形柱の両実材端の横・ねじり支持を確認できません",
                    );
                }
                let kappa = actions.kappa[0];
                let me_nmm = elastic_lateral_moment_nmm(section, h, self.length_mm, kappa);
                let lambda = (mp_strong_nmm / me_nmm).sqrt();
                let plastic_lateral = plastic_lateral_limit(kappa);
                let mcr_nmm = lateral_capacity_nmm(mp_strong_nmm, lambda, plastic_lateral);

                if weak_nmm != 0.0 {
                    let strength = self.global_buckling_n(section).map(|ncr_n| {
                        linear_interaction(
                            ratio(compression_n, ncr_n),
                            (0.85 * ratio(strong_nmm, mcr_nmm)
                                + 0.85 * phi_weak * ratio(weak_nmm, mp_weak_nmm))
                            .min(f64::MAX),
                            [ratio(strong_nmm, mcr_nmm), ratio(weak_nmm, mpc_weak_nmm)],
                            surfaces,
                            actions,
                            "式(6.2.12.a)〜(6.2.12.c)、H形二軸曲げ",
                        )
                    });
                    return ColumnConditions {
                        strength,
                        rotation_ratio: None,
                        rotation_detail:
                            "圧縮と二軸曲げを受けるH形柱の塑性ヒンジ条件は6.3節に規定されていません",
                    };
                }
                let polar_radius_sq_mm2 = (section.iy_mm4 + section.iz_mm4) * section.fy_mpa / ny_n;
                let torsion_stiffness_nmm2 = section.g_mpa * section.j_mm4
                    + euler_n(section.e_mpa, h.warping_mm6(section.iz_mm4), self.length_mm);
                let nz_n = torsion_stiffness_nmm2 / polar_radius_sq_mm2;
                let men_nmm = moment_coefficient(kappa)
                    * (n0_n[1] - compression_n).max(0.0).sqrt()
                    * (torsion_stiffness_nmm2 - compression_n * polar_radius_sq_mm2)
                        .max(0.0)
                        .sqrt();
                let lambda_n = ratio(mpc_strong_nmm, men_nmm).sqrt();
                let web_modulus_ratio = h.web_modulus_mm3() * section.fy_mpa / mp_strong_nmm;
                let sp = 3.0 * (-12.5 * web_modulus_ratio).exp();
                let spd = 0.25 * sp * (1.0 + 5.0 * web_modulus_ratio);
                let curvature_limit = 0.1 * (1.0 + kappa).powi(2);
                let coupled = eta_strong * lambda_n;
                let section_limit_ratio =
                    ratio(coupled, curvature_limit * sp).max(lambda / plastic_lateral);
                let rotation_ratio =
                    ratio(coupled, curvature_limit * spd).max(lambda / (0.9 * plastic_lateral));
                let strength = if section_limit_ratio <= 1.0 {
                    Ok((
                        section_utilization,
                        true,
                        "式(6.2.5.a)・(6.2.5.b)、H形強軸の全塑性相関式",
                    ))
                } else {
                    let ncry_n = buckling_strength_n(ny_n, n0_n[1]);
                    let capacity_nmm = mcr_nmm
                        * (1.0 - compression_n / ncry_n).max(0.0).sqrt()
                        * (1.0 - compression_n / nz_n).max(0.0).sqrt();
                    let utilization =
                        ratio(strong_nmm, capacity_nmm).max(ratio(compression_n, ncry_n.min(nz_n)));
                    Ok((
                        utilization,
                        capacity_nmm >= mpc_strong_nmm && compression_n < ncry_n.min(nz_n),
                        "式(6.2.9)・(6.2.10)、H形強軸曲げ",
                    ))
                };
                return ColumnConditions {
                    strength,
                    rotation_ratio: Some(rotation_ratio),
                    rotation_detail: "式(6.3.1.a)・(6.3.1.b)、H形強軸曲げ",
                };
            }
            let strength = if plastic_ratio <= 1.0 {
                Ok((
                    section_utilization,
                    true,
                    "式(6.2.1)、H形弱軸の全塑性相関式",
                ))
            } else {
                let nwy_n = section.fy_mpa * h.web_area_mm2();
                self.global_buckling_n(section).map(|ncr_n| {
                    let axial_term = ((compression_n - nwy_n) / (ny_n - nwy_n)).powi(2);
                    let bending_term = (phi_weak * ratio(weak_nmm, mp_weak_nmm)).min(f64::MAX);
                    let utilization = (axial_term + bending_term)
                        .min(f64::MAX)
                        .max(ratio(compression_n, ncr_n));
                    let plastic_precedes = compression_n < ncr_n
                        && axial_term + phi_weak * ratio(mpc_weak_nmm, mp_weak_nmm) <= 1.0;
                    (
                        utilization,
                        plastic_precedes,
                        "式(6.2.11.a)・(6.2.11.b)、H形弱軸曲げ",
                    )
                })
            };
            return ColumnConditions {
                strength,
                rotation_ratio: Some(plastic_ratio),
                rotation_detail: "式(6.2.1)、H形弱軸曲げ",
            };
        }

        let strength = if plastic_ratio <= 1.0 {
            Ok((
                section_utilization,
                true,
                "式(6.2.1)、中空断面の全塑性相関式",
            ))
        } else {
            let rho = if matches!(section.shape, SectionShape::SteelPipe { .. }) {
                0.80
            } else {
                0.85
            };
            self.global_buckling_n(section).map(|ncr_n| {
                let axial_utilization = ratio(compression_n, ncr_n);
                let mut result = linear_interaction(
                    n,
                    (rho * (phi_strong * ratio(strong_nmm, mp_strong_nmm)
                        + phi_weak * ratio(weak_nmm, mp_weak_nmm)))
                    .min(f64::MAX),
                    [
                        ratio(strong_nmm, mpc_strong_nmm),
                        ratio(weak_nmm, mpc_weak_nmm),
                    ],
                    surfaces,
                    actions,
                    "式(6.2.4.a)〜(6.2.4.d)、中空断面",
                );
                result.0 = result.0.max(axial_utilization);
                result.1 &= axial_utilization < 1.0;
                result
            })
        };
        ColumnConditions {
            strength,
            rotation_ratio: Some(plastic_ratio),
            rotation_detail: "式(6.2.1)、作用する各曲げ面",
        }
    }

    fn global_buckling_n(&self, section: &Section) -> Result<f64, &'static str> {
        let [ny_n, _, _] = section.yield_surface.capacities();
        let [strong_euler_n, weak_euler_n] = std::array::from_fn::<_, 2, _>(|axis| {
            self.buckling_lengths_mm[axis].map(|length_mm| {
                euler_n(
                    section.e_mpa,
                    [section.iy_mm4, section.iz_mm4][axis],
                    length_mm,
                )
            })
        });
        let exceeds_limit = |critical_n: Option<f64>| {
            critical_n.is_some_and(|critical_n| (ny_n / critical_n).sqrt() > 2.0)
        };
        match (exceeds_limit(strong_euler_n), exceeds_limit(weak_euler_n)) {
            (true, true) => {
                return Err("6.2.3項の曲げ座屈細長比が強軸・弱軸で2.0を超えています");
            }
            (true, false) => {
                return Err("6.2.3項の曲げ座屈細長比が強軸で2.0を超えています");
            }
            (false, true) => {
                return Err("6.2.3項の曲げ座屈細長比が弱軸で2.0を超えています");
            }
            (false, false) => {}
        }
        let (Some(strong_euler_n), Some(weak_euler_n)) = (strong_euler_n, weak_euler_n) else {
            return Err("式(6.2.14)の強軸・弱軸の座屈長さを確認できません");
        };
        Ok(buckling_strength_n(ny_n, strong_euler_n.min(weak_euler_n)))
    }
}

struct ColumnConditions {
    strength: Result<(f64, bool, &'static str), &'static str>,
    rotation_ratio: Option<f64>,
    rotation_detail: &'static str,
}

impl ColumnConditions {
    fn unverified(reason: &'static str) -> Self {
        Self {
            strength: Err(reason),
            rotation_ratio: None,
            rotation_detail: reason,
        }
    }
}

fn ideal_buckling_conditions(model: &Model, elem: &ElementData) -> Option<(f64, bool)> {
    let [i_id, j_id] = *elem.nodes.as_slice() else {
        return None;
    };
    let i = model.node(i_id)?;
    let j = model.node(j_id)?;
    let fixed_translations = |mask: Dof6Mask| mask.0 & Dof6Mask::PINNED.0 == Dof6Mask::PINNED.0;
    let restrained = [i, j].map(|node| fixed_translations(node.restraint));
    let rigid_connections = elem.end_cond == [EndCondition::Fixed; 2];
    if elem.end_offsets_mm != [[0.0; 3]; 2]
        || model.analysis_rigid_zone(elem).panel_offset_i != 0.0
        || model.analysis_rigid_zone(elem).panel_offset_j != 0.0
    {
        return None;
    }
    if restrained == [true; 2] {
        let fully_fixed =
            i.restraint == Dof6Mask::FIXED && j.restraint == Dof6Mask::FIXED && rigid_connections;
        return Some((if fully_fixed { 0.5 } else { 1.0 }, fully_fixed));
    }
    if !rigid_connections {
        return None;
    }
    let free_end = |id: NodeId| {
        let node = model.node(id).expect("柱の節点を確認済み");
        node.restraint.0 & Dof6Mask::PINNED.0 == 0
            && node.support_spring.is_none()
            && !model
                .elements
                .iter()
                .any(|other| other.id != elem.id && other.nodes.contains(&id))
            && !model.constraints.iter().any(|constraint| match constraint {
                Constraint::RigidDiaphragm { master, slaves, .. }
                | Constraint::RigidLink { master, slaves, .. } => {
                    *master == id || slaves.contains(&id)
                }
                Constraint::Mpc { master, terms } => {
                    *master == id || terms.iter().any(|term| term.0 == id)
                }
            })
    };
    if (i.restraint == Dof6Mask::FIXED && free_end(j_id))
        || (j.restraint == Dof6Mask::FIXED && free_end(i_id))
    {
        return Some((2.0, false));
    }
    None
}

fn amplification(eta: f64, kappa: f64) -> f64 {
    if eta <= 0.25 * (1.0 + kappa) {
        1.0
    } else if eta >= 1.0 {
        f64::MAX
    } else {
        ((1.0 - 0.5 * (1.0 + kappa) * eta.sqrt()) / (1.0 - eta)).max(1.0)
    }
}

fn buckling_strength_n(ny_n: f64, euler_n: f64) -> f64 {
    let lambda = (ny_n / euler_n).sqrt();
    if lambda <= 0.15 {
        ny_n
    } else if lambda <= elastic_limit() {
        (1.0 - 0.5 * (lambda - 0.15) / (elastic_limit() - 0.15)) * ny_n
    } else {
        euler_n / 1.2
    }
}

fn linear_interaction(
    axial_term: f64,
    bending_term: f64,
    individual_bending: [f64; 2],
    surfaces: [SteelYieldSurface; 2],
    actions: Actions,
    formula: &'static str,
) -> (f64, bool, &'static str) {
    let utilization = (axial_term + bending_term)
        .min(f64::MAX)
        .max(max_abs(individual_bending));
    let cap = (1.0 - axial_term).max(0.0);
    let relative = [
        ratio(bending_term, cap),
        individual_bending[0],
        individual_bending[1],
    ]
    .into_iter()
    .fold(0.0, f64::max);
    let strength_precedes = axial_term >= 1.0 || at_member_limit(surfaces, actions, relative);
    (utilization, !strength_precedes, formula)
}

fn at_member_limit(surfaces: [SteelYieldSurface; 2], actions: Actions, relative: f64) -> bool {
    if relative == 0.0 {
        return false;
    }
    section_utilization(surfaces, actions, relative) < 1.0 - 1e-12
}

fn section_utilization(surfaces: [SteelYieldSurface; 2], actions: Actions, divisor: f64) -> f64 {
    actions
        .end_moments_nmm
        .into_iter()
        .zip(surfaces)
        .map(|([strong, weak], surface)| {
            surface.utilization(
                [-actions.compression_n, strong / divisor, weak / divisor],
                [1.0; 2],
            )
        })
        .fold(0.0, f64::max)
        .min(f64::MAX)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::common::constraint::Reducer;
    use crate::nonlinear::pushover::{
        pushover_analysis_recording, DuctilityMethod, PushoverTarget,
    };
    use crate::statics::analysis::SeismicDir;
    use sepika_core::dof::DofMap;
    use sepika_core::ids::{MaterialId, SectionId};
    use sepika_core::model::{ForceRegime, NodalLoad, SteelDesignAttr};

    fn section(shape: SectionShape, fy_mpa: f64) -> Section {
        let props = shape.to_section(SectionId(0), "検証断面".into());
        Section {
            yield_surface: SteelYieldSurface::new(&shape, fy_mpa).unwrap(),
            shape,
            fy_mpa,
            e_mpa: 205_000.0,
            g_mpa: 205_000.0 / 2.6,
            iy_mm4: props.iy,
            iz_mm4: props.iz,
            j_mm4: props.j,
        }
    }

    fn h_example() -> Section {
        let mut section = section(
            SectionShape::SteelH {
                height: 250.0,
                width: 250.0,
                web_thick: 9.0,
                flange_thick: 14.0,
                root_r: Some(13.0),
            },
            235.0,
        );
        section.iy_mm4 = 108.0e6;
        section.iz_mm4 = 36.5e6;
        section
    }

    fn example_column(length_mm: f64) -> ColumnGeometry {
        ColumnGeometry {
            length_mm,
            buckling_lengths_mm: [Some(1.44 * length_mm), Some(length_mm)],
            lateral_supports: true,
        }
    }

    #[test]
    fn 柱の座屈細長比を変えずに各端の軸力曲げ相関を評価する() {
        let center = section(
            SectionShape::SteelPipe {
                outer_dia: 200.,
                thick: 8.,
            },
            235.,
        );
        let weak = section(
            SectionShape::SteelPipe {
                outer_dia: 160.,
                thick: 6.,
            },
            325.,
        )
        .yield_surface;
        let column = example_column(2500.);
        let actions = Actions {
            compression_n: 50_000.,
            moments_nmm: [37_015_680., 0.],
            end_moments_nmm: [[37_015_680., 0.], [-18_507_840., 0.]],
            kappa: [0.5, 0.],
        };
        let i = column.column_conditions(&center, [weak, center.yield_surface], actions);
        let j = column.column_conditions(&center, [center.yield_surface, weak], actions);
        assert_eq!(i.rotation_ratio, j.rotation_ratio);
        assert!((i.strength.unwrap().0 - 0.8).abs() < 1e-8);
        assert!((j.strength.unwrap().0 - 37_015_680. / 69_344_426.666_667).abs() < 1e-8);
    }

    #[test]
    fn chapter_6_h_example_accepts_strong_axis_plastic_rotation() {
        let section = h_example();
        let [ny_n, mp_nmm, _] = section.yield_surface.capacities();
        let column = example_column(3000.0);
        let actions = Actions {
            compression_n: 0.30 * ny_n,
            moments_nmm: [0.5 * mp_nmm, 0.0],
            end_moments_nmm: [[0.5 * mp_nmm, 0.0], [-mp_nmm / 3.0, 0.0]],
            kappa: [2.0 / 3.0, 0.0],
        };
        let check = column.column_conditions(&section, [section.yield_surface; 2], actions);
        let (_, plastic_precedes, formula) = check.strength.unwrap();
        assert!(plastic_precedes);
        assert!(formula.contains("(6.2.5.a)"));
        assert!((check.rotation_ratio.unwrap() - 0.406).abs() < 0.010);
        assert!((column.global_buckling_n(&section).unwrap() / ny_n - 0.84).abs() < 0.005);
    }

    #[test]
    fn chapter_6_rhs_example_accepts_plastic_rotation_in_the_loaded_plane() {
        let mut section = section(
            SectionShape::SteelBox {
                height: 200.0,
                width: 200.0,
                thick: 9.0,
                horizontal_thick: 9.0,
                corner_r: Some(13.5),
            },
            295.0,
        );
        let [ny_n, mp_nmm, _] = section.yield_surface.capacities();
        section.iy_mm4 = ny_n / 295.0 * 77.1_f64.powi(2);
        section.iz_mm4 = section.iy_mm4;
        let column = example_column(3000.0);
        let actions = Actions {
            compression_n: 0.45 * ny_n,
            moments_nmm: [0.5 * mp_nmm, 0.0],
            end_moments_nmm: [[0.5 * mp_nmm, 0.0], [-mp_nmm / 3.0, 0.0]],
            kappa: [2.0 / 3.0, 0.0],
        };
        let check = column.column_conditions(&section, [section.yield_surface; 2], actions);
        assert!(check.strength.unwrap().1);
        assert!((check.rotation_ratio.unwrap() - 0.3576).abs() < 0.005);
        assert!((column.global_buckling_n(&section).unwrap() / ny_n - 0.77).abs() < 0.005);
    }

    #[test]
    fn slender_chs_requires_amplification_and_cannot_form_a_plastic_hinge() {
        let section = section(
            SectionShape::SteelPipe {
                outer_dia: 200.0,
                thick: 10.0,
            },
            235.0,
        );
        let [ny_n, mp_nmm, _] = section.yield_surface.capacities();
        let column = ColumnGeometry {
            length_mm: 10000.0,
            buckling_lengths_mm: [Some(10000.0); 2],
            lateral_supports: true,
        };
        let actions = Actions {
            compression_n: 0.20 * ny_n,
            moments_nmm: [0.5 * mp_nmm, 0.0],
            end_moments_nmm: [[0.5 * mp_nmm, 0.0], [0.0; 2]],
            kappa: [0.0; 2],
        };
        let check = column.column_conditions(&section, [section.yield_surface; 2], actions);
        let (utilization, plastic_precedes, formula) = check.strength.unwrap();
        assert!(!plastic_precedes);
        assert!(formula.contains("(6.2.4.a)"));
        assert!((utilization - 0.727_501_602_073_354_9).abs() < 1e-12);
        assert!((check.rotation_ratio.unwrap() - 5.133_643_046_694_381).abs() < 1e-12);
    }

    #[test]
    fn h_biaxial_bending_returns_strength_without_a_plastic_rotation_condition() {
        let section = h_example();
        let [ny_n, mp_strong_nmm, mp_weak_nmm] = section.yield_surface.capacities();
        let column = example_column(3000.0);
        let actions = Actions {
            compression_n: 0.30 * ny_n,
            moments_nmm: [0.5 * mp_strong_nmm, 0.25 * mp_weak_nmm],
            end_moments_nmm: [
                [0.5 * mp_strong_nmm, 0.25 * mp_weak_nmm],
                [-mp_strong_nmm / 3.0, 0.0],
            ],
            kappa: [2.0 / 3.0, 0.0],
        };
        let check = column.column_conditions(&section, [section.yield_surface; 2], actions);
        let (utilization, _, formula) = check.strength.unwrap();
        assert!(formula.contains("(6.2.12.a)"));
        assert!((utilization - 0.9944).abs() < 0.001);
        assert!(check.rotation_ratio.is_none());
    }

    #[test]
    fn h_weak_axis_bending_uses_the_weak_axis_euler_length() {
        let section = h_example();
        let [ny_n, _, mp_nmm] = section.yield_surface.capacities();
        let column = example_column(6000.0);
        let actions = Actions {
            compression_n: 0.20 * ny_n,
            moments_nmm: [0.0, 0.5 * mp_nmm],
            end_moments_nmm: [[0.0, 0.5 * mp_nmm], [0.0; 2]],
            kappa: [0.0; 2],
        };
        let check = column.column_conditions(&section, [section.yield_surface; 2], actions);
        assert!(check.strength.unwrap().2.contains("(6.2.11.a)"));
        assert!((check.rotation_ratio.unwrap() - 2.094_816_435_103_546).abs() < 1e-10);
    }

    #[test]
    fn slender_h_column_reaches_flexural_torsional_strength_before_section_yield() {
        let section = h_example();
        let [ny_n, mp_nmm, _] = section.yield_surface.capacities();
        let column = example_column(9000.0);
        let actions = Actions {
            compression_n: 0.30 * ny_n,
            moments_nmm: [0.5 * mp_nmm, 0.0],
            end_moments_nmm: [[0.5 * mp_nmm, 0.0], [0.0; 2]],
            kappa: [0.0; 2],
        };
        let check = column.column_conditions(&section, [section.yield_surface; 2], actions);
        let (utilization, plastic_precedes, formula) = check.strength.unwrap();
        assert!(!plastic_precedes);
        assert!(formula.contains("(6.2.9)"));
        assert!((utilization - 1.575_534_733_770_834_7).abs() < 1e-10);
        assert!(check.rotation_ratio.unwrap() > 1.0);
    }

    #[test]
    fn compressive_column_with_either_buckling_slenderness_above_two_is_unavailable_for_design() {
        let mut model = super::super::super::tests::single_column_model(235.0, 80_000.0);
        let mut pipe = SectionShape::SteelPipe {
            outer_dia: 200.0,
            thick: 10.0,
        }
        .to_section(SectionId(0), "200×10".into());
        pipe.frame_use = Some(FrameSectionUse::Column);
        pipe.material = Some(MaterialId(0));
        model.sections[0] = pipe;
        model.elements[0].force_regime = ForceRegime::ConcentratedSpring;
        model.nodes[1].coord[2] = 8000.0;
        model.stories[1].elevation = Some(8000.0);
        model.load_cases[0].nodal = vec![NodalLoad::manual(
            NodeId(1),
            [0.0, 0.0, -50_000.0, 0.0, 0.0, 0.0],
        )];

        for (lengths, out_of_range) in [
            ([8000.0, 8000.0], None),
            ([16000.0, 8000.0], Some("強軸")),
            ([8000.0, 16000.0], Some("弱軸")),
            ([16000.0, 16000.0], Some("強軸・弱軸")),
        ] {
            let [strong, weak] = lengths;
            model.steel_design_attrs = vec![SteelDesignAttr {
                elem: ElemId(0),
                lb_direct: None,
                lateral_brace_count: None,
                lk_y_direct: Some(strong),
                lk_z_direct: Some(weak),
                column_lateral_buckling_end_supports: None,
            }];
            let map = DofMap::build(&model);
            let reducer = Reducer::build(&model, &map);
            let result = pushover_analysis_recording(
                &model,
                &map,
                &reducer,
                SeismicDir::X,
                20,
                PushoverTarget::from_max_disp(1.0),
                &model.combinations[0].terms,
                DuctilityMethod::default(),
            )
            .unwrap();
            assert_eq!(result.steps[0].load_factor, 0.0);
            let strength = &result
                .steel_limit_checks
                .iter()
                .find(|record| {
                    record.step == 0 && record.check.kind == SteelLimitKind::ColumnStrength
                })
                .unwrap()
                .check;
            if let Some(axis) = out_of_range {
                assert_eq!(strength.ratio, None);
                let reason = result.member_design_unavailable_at(0).unwrap();
                assert!(reason.contains(&format!("曲げ座屈細長比が{axis}で2.0を超え")));
            } else {
                assert!(strength.ratio.is_some_and(|ratio| ratio < 1.0));
                assert!(result.member_design_unavailable_at(0).is_none());
            }
        }
    }
}
