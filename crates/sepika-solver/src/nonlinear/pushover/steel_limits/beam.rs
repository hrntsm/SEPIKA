use super::*;
use sepika_element::frame::member_load::FrameForceExtrema;

pub(super) struct BeamGeometry {
    pub(super) uniform_bracing_verified: bool,
    pub(super) length_mm: f64,
    pub(super) flex_ends_mm: [f64; 2],
    pub(super) boundaries_mm: Result<Vec<f64>, String>,
    pub(super) column_faces_mm: Option<Result<[f64; 2], String>>,
}

impl BeamGeometry {
    pub(super) fn check(
        &self,
        member: &Member,
        section: &Section,
        response: &LoadedFrameSection,
        checks: &mut Vec<SteelLimitCheck>,
    ) {
        let h = HSection::from_shape(&section.shape).expect("鋼梁の幅厚比はH形断面を対象とする");
        let bounds = self
            .column_faces_mm
            .as_ref()
            .and_then(|f| f.as_ref().ok())
            .copied();
        let width_passed = member
            .variable_width(
                response,
                bounds.unwrap_or([0.0, self.length_mm]),
                self.length_mm,
                checks,
            )
            .unwrap_or_else(|| {
                let (width_ratio, width_detail) = match self.width_thickness(section, h, response) {
                    Ok((ratio, detail)) => (Some(ratio), detail),
                    Err(reason) => (None, reason),
                };
                checks.push(member.entry(
                    SteelLimitKind::BeamWidthThickness,
                    bounds,
                    width_ratio,
                    width_detail,
                ));
                width_ratio.is_some_and(|r| r <= 1.0)
            });
        let boundaries = match &self.boundaries_mm {
            Ok(boundaries) => boundaries,
            Err(reason) => {
                checks.extend(unverified(member, None, [true; 2], reason));
                return;
            }
        };
        let my_nmm = section.fy_mpa * section.iy_mm4 / (h.height_mm / 2.0);
        for bounds in boundaries.windows(2) {
            let interval_mm = [bounds[0], bounds[1]];
            let adjacent_ends = self
                .flex_ends_mm
                .map(|x| (bounds[0]..=bounds[1]).contains(&x));
            let extrema =
                match response.section_force_extrema_mm(interval_mm, self.length_mm, |_| false) {
                    Ok(extrema) => extrema,
                    Err(reason) => {
                        checks.extend(unverified(member, Some(interval_mm), [true; 2], &reason));
                        continue;
                    }
                };
            // 均等配置で確認した区間には、材端曲げのみを対象とする式を適用しない。
            if self.uniform_bracing_verified
                && response.has_transverse_member_load_on_interval(interval_mm)
            {
                let demand_nmm = max_abs(extrema.values[5]);
                let demand_at_mm = peak_position_mm(&extrema);
                checks.push(member.entry(
                    SteelLimitKind::BeamBracedByLayout,
                    Some(interval_mm),
                    None,
                    format!("保有耐力横補剛の均等配置を適用。最大 |M| = {demand_nmm:.6e} N·mm（{demand_at_mm:.3} mm）。部材荷重の作用高さは未確認、区間の横座屈耐力と塑性回転用の補剛間隔は未算定"),
                ));
                continue;
            }
            let above_yield = max_abs(extrema.values[5]) > my_nmm;
            let candidates = self.interval(member, section, h, response, interval_mm, extrema);
            match candidates {
                Ok(mut confirmed) => {
                    let strength_precedes = confirmed[0].stop_at_capacity;
                    confirmed[0].stop_at_capacity = false;
                    let bracing = &mut confirmed[1];
                    bracing.ends = [above_yield
                        && !strength_precedes
                        && bracing.ratio.is_none_or(|ratio| ratio > 1.0);
                        2];
                    if !above_yield {
                        bracing
                            .detail
                            .push_str("。区間の曲げは降伏モーメント以下です");
                    }
                    if !width_passed {
                        confirmed[0]
                            .detail
                            .push_str("。第4章の幅厚比条件を確認できないため、第5章の耐力は参考値");
                    }
                    checks.extend(confirmed);
                }
                Err(reason) => {
                    let ends = if above_yield {
                        [true; 2]
                    } else {
                        adjacent_ends
                    };
                    checks.extend(unverified(member, Some(interval_mm), ends, &reason));
                }
            }
        }
    }

    fn width_thickness(
        &self,
        section: &Section,
        h: HSection,
        response: &LoadedFrameSection,
    ) -> Result<(f64, String), String> {
        let [ny_n, _, _] = section.yield_surface.capacities();
        let mut evaluation_mm = [0.0, self.length_mm];
        let coupled = (|| {
            let faces = self
                .column_faces_mm
                .as_ref()
                .ok_or("両実柱面を規定する鋼大梁ではありません")?;
            let interval = *faces.as_ref().map_err(String::as_str)?;
            evaluation_mm = interval;
            let (profile, _) = response.section_force_profile_mm(interval, self.length_mm)?;
            if !is_constant(&profile, 0) {
                return Err("実柱面間で軸力が一定ではありません".into());
            }
            if !is_constant(&profile, 1) {
                return Err("実柱面間で強軸曲げが直線分布ではありません".into());
            }
            let forces = end_forces(response, interval, self.length_mm)?;
            let axial_ratio = (-forces[0][0]) / ny_n;
            let moment = forces.map(|force| force[5]);
            if moment == [0.0; 2] {
                return Err("非零の強軸曲げがなく材端曲げ比を確認できません".into());
            }
            coupled_width_ratio(
                section.e_mpa,
                section.fy_mpa,
                h,
                interval[1] - interval[0],
                axial_ratio,
                end_moment_ratio(moment),
            )
            .map_err(str::to_owned)
        })();
        let reason = match coupled {
            Ok(utilization) => {
                return Ok((
                    utilization,
                    width_detail("式(4.2.4)、両実柱面間", utilization),
                ));
            }
            Err(reason) => reason,
        };
        let ranges = response.section_force_ranges_mm(evaluation_mm, self.length_mm)?;
        let (utilization, formula) =
            h.individual_width_thickness(section, (-ranges[0][0] / ny_n).max(0.0));
        let detail = format!("{formula}、個別照査への切替理由は{reason}");
        Ok((utilization, width_detail(&detail, utilization)))
    }

    fn interval(
        &self,
        member: &Member,
        section: &Section,
        h: HSection,
        response: &LoadedFrameSection,
        interval_mm: [f64; 2],
        extrema: FrameForceExtrema,
    ) -> Result<[SteelLimitCheck; 2], String> {
        let (profile, _) = response.section_force_profile_mm(interval_mm, self.length_mm)?;
        let demand_nmm = max_abs(extrema.values[5]);
        let demand_at_mm = peak_position_mm(&extrema);
        if response.has_transverse_member_load_on_interval(interval_mm) || !is_constant(&profile, 1)
        {
            return Err(format!(
                "補剛区間に横方向の部材荷重が作用するか、強軸曲げが直線分布ではありません。最大 |M| = {demand_nmm:.6e} N·mm（{demand_at_mm:.3} mm）。部材荷重の作用高さと全塑性モーメントに達する条件は未確認です"
            ));
        }
        let [ny_n, mp_nmm, mp_weak_nmm] = section.yield_surface.capacities();
        if max_abs(extrema.values[0]) > 1e-12 * ny_n
            || max_abs(extrema.values[4]) > 1e-12 * mp_weak_nmm
            || max_abs(extrema.values[3]) > 1e-12 * mp_nmm
        {
            return Err(
                "軸力・弱軸曲げ・ねじりを伴うH形梁の第5章の適用条件を確認できません".into(),
            );
        }

        let ends = end_forces(response, interval_mm, self.length_mm)?;
        let q_n = ends[0][1].abs().max(ends[1][1].abs());
        let shear_yield_n = h.web_area_mm2() * section.fy_mpa / 3.0_f64.sqrt();
        if q_n > 0.0
            && (q_n >= shear_yield_n
                || demand_nmm / q_n
                    < sepika_element::frame::steel_shear::minimum_shear_span_mm(
                        h.clear_web_mm(),
                        h.flange_area_mm2() / h.web_area_mm2(),
                    ))
        {
            return Err(
                "式(C3.6.7)のシアスパン比またはウェブせん断降伏の条件を満たしません".into(),
            );
        }

        let moments = ends.map(|force| force[5]);
        let length_mm = interval_mm[1] - interval_mm[0];
        let kappa = end_moment_ratio(moments);
        let me_nmm = elastic_lateral_moment_nmm(section, h, length_mm, kappa);
        let lambda = (mp_nmm / me_nmm).sqrt();
        let plastic_limit = plastic_lateral_limit(kappa);
        let capacity_nmm = lateral_capacity_nmm(mp_nmm, lambda, plastic_limit);
        if ![capacity_nmm, me_nmm, lambda]
            .into_iter()
            .all(|v| v.is_finite() && v > 0.0)
        {
            return Err("横座屈曲げ耐力を有限な正値として算定できません".into());
        }
        let formula = if lambda <= plastic_limit {
            "式(5.2.1.a)"
        } else if lambda <= elastic_limit() {
            "式(5.2.1.b)"
        } else {
            "式(5.2.1.c)"
        };
        let mut lateral = member.entry(
            SteelLimitKind::BeamLateralBuckling,
            Some(interval_mm),
            Some(ratio(demand_nmm, capacity_nmm)),
            format!(
                "{formula}、最大 |M| = {demand_nmm:.6e} N·mm（{demand_at_mm:.3} mm）、Mcr = {capacity_nmm:.6e} N·mm、Mp = {mp_nmm:.6e} N·mm"
            ),
        );
        lateral.stop_at_capacity = lambda > plastic_limit;
        let smaller_moment_nmm = moments
            .into_iter()
            .map(f64::abs)
            .fold(f64::INFINITY, f64::min);
        let signed_moment_ratio = smaller_moment_nmm.copysign(kappa) / mp_nmm;
        let slenderness_radius_mm = (section.iz_mm4 * section.fy_mpa / ny_n).sqrt();
        let mut bracing = member.entry(
            SteelLimitKind::BeamPlasticBracing,
            Some(interval_mm),
            None,
            "式(5.3.1)の補剛端曲げ比の適用範囲外です",
        );
        if (-1.0..=1.0).contains(&signed_moment_ratio) {
            let (utilization, formula) = plastic_bracing_ratio(
                section.e_mpa,
                section.fy_mpa,
                h,
                length_mm,
                slenderness_radius_mm,
                signed_moment_ratio,
            );
            bracing.ratio = Some(utilization);
            bracing.detail =
                format!("{formula}、補剛端の小さい曲げと Mp の符号付き比 {signed_moment_ratio:.6}");
        }
        if lateral.stop_at_capacity {
            bracing.ratio = None;
            bracing.detail =
                "横座屈曲げ耐力が全塑性モーメント未満のため、十分な横補剛を仮定した解析結果と別に耐力比を確認します".into();
        }
        Ok([lateral, bracing])
    }
}

fn peak_position_mm(extrema: &FrameForceExtrema) -> f64 {
    let [lo, hi] = extrema.values[5];
    extrema.positions_mm[5][usize::from(hi.abs() > lo.abs())]
}

fn width_detail(description: &str, ratio: f64) -> String {
    if ratio > 1.0 {
        format!("{description}。幅厚比超過。局部座屈限界耐力は別途照査")
    } else {
        description.to_owned()
    }
}

fn unverified(
    member: &Member,
    interval_mm: Option<[f64; 2]>,
    ends: [bool; 2],
    reason: &str,
) -> [SteelLimitCheck; 2] {
    let lateral = member.entry(
        SteelLimitKind::BeamLateralBuckling,
        interval_mm,
        None,
        reason,
    );
    let mut rotation = member.entry(
        SteelLimitKind::BeamPlasticBracing,
        interval_mm,
        None,
        reason,
    );
    rotation.ends = ends;
    [lateral, rotation]
}

fn coupled_width_ratio(
    e_mpa: f64,
    fy_mpa: f64,
    h: HSection,
    web_panel_mm: f64,
    axial_ratio: f64,
    kappa: f64,
) -> Result<f64, &'static str> {
    if !(0.0..=0.6).contains(&axial_ratio) {
        return Err("圧縮軸力比が式(4.2.4)の適用範囲外です");
    }
    let area_ratio = h.flange_area_mm2() / h.web_area_mm2();
    let aspect = web_panel_mm / h.clear_web_mm();
    if aspect <= 2.0 * area_ratio + 0.33 {
        return Err("実柱面間のウェブ辺長比が式(4.2.4)の適用範囲外です");
    }
    let alpha = (1.0 / 6.0 + area_ratio) * (1.0 + kappa) / aspect;
    let k = if alpha < 1.0 / 6.0 {
        4.4_f64
    } else if alpha < 0.5 {
        5.18 - 4.6 * alpha
    } else {
        return Err("曲げ勾配係数が式(4.2.5)の適用範囲外です");
    };
    let scale = (e_mpa / fy_mpa).sqrt() * (0.7 - 0.6 * axial_ratio.min(0.3));
    let web_ratio = h.clear_web_mm() / (h.web_mm * scale);
    let flange_ratio = h.width_mm / (2.0 * h.flange_mm * scale);
    Ok(web_ratio.powi(2) / k.powi(2) + (3.43 - 25.0 / k.powi(2)) * flange_ratio.powi(2))
}

fn plastic_bracing_ratio(
    e_mpa: f64,
    fy_mpa: f64,
    h: HSection,
    length_mm: f64,
    radius_mm: f64,
    signed_moment_ratio: f64,
) -> (f64, &'static str) {
    let (a, b, formula) = if signed_moment_ratio <= -0.5 {
        (0.29, 2.0, "式(5.3.1.a)")
    } else {
        (0.43, 3.0, "式(5.3.1.b)")
    };
    let strain = fy_mpa / e_mpa;
    let flange_ratio = length_mm * h.height_mm / h.flange_area_mm2() * strain / a;
    let weak_slenderness_ratio = length_mm / radius_mm * strain.sqrt() / b;
    (flange_ratio.max(weak_slenderness_ratio), formula)
}

#[cfg(test)]
mod tests {
    use super::*;
    use sepika_core::ids::SectionId;
    use sepika_core::model::{MemberLoad, MemberLoadKind};
    use sepika_element::frame::beam::MemberForces;
    use sepika_element::frame::member_load::verified_frame_strong_section_response;
    use sepika_element::transform::LocalFrame;

    fn h_section(shape: SectionShape, fy_mpa: f64) -> Section {
        let props = shape.to_section(SectionId(0), "H形試験断面".into());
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

    #[test]
    fn chapter_4_example_reproduces_the_published_width_thickness_ratio() {
        let h = HSection {
            height_mm: 500.0,
            width_mm: 200.0,
            web_mm: 10.0,
            flange_mm: 16.0,
        };
        let utilization = coupled_width_ratio(205_000.0, 325.0, h, 6000.0, 0.0, 1.0).unwrap();
        assert!((utilization - 0.636).abs() < 0.0005);
        assert!(coupled_width_ratio(205_000.0, 325.0, h, 700.0, 0.0, 1.0).is_err());
        assert!(coupled_width_ratio(205_000.0, 325.0, h, 6000.0, 0.601, 1.0).is_err());
    }

    #[test]
    fn plastic_bracing_distinguishes_equal_moments_and_double_curvature() {
        let h = HSection {
            height_mm: 500.0,
            width_mm: 200.0,
            web_mm: 10.0,
            flange_mm: 16.0,
        };
        let [single, double] = [-0.5, 0.5]
            .map(|moment| plastic_bracing_ratio(200_000.0, 200.0, h, 2000.0, 35.0, moment).0);
        assert!((single - 1.077_586_206_896_551_8).abs() < 1e-12);
        assert!((double - 0.726_744_186_046_511_6).abs() < 1e-12);
    }

    #[test]
    fn chapter_5_example_accepts_1100_mm_between_lateral_braces() {
        let h = HSection {
            height_mm: 300.0,
            width_mm: 150.0,
            web_mm: 6.5,
            flange_mm: 9.0,
        };
        let (utilization, formula) =
            plastic_bracing_ratio(205_000.0, 235.0, h, 1100.0, 32.9, -100.0 / 127.0);
        assert_eq!(formula, "式(5.3.1.a)");
        assert!((utilization - 0.966_264_835_062_143_8).abs() < 1e-12);
    }

    #[test]
    fn lateral_strength_matches_plastic_inelastic_and_elastic_values() {
        for (lambda, expected_nmm) in [(0.30, 1_000.0), (0.8, 798.182_522_359_094_4), (2.0, 250.0)]
        {
            let actual_nmm = lateral_capacity_nmm(1000.0, lambda, 0.30);
            assert!((actual_nmm - expected_nmm).abs() < 1e-6, "{actual_nmm}");
        }
    }

    #[test]
    fn uniform_load_switches_width_check_and_reports_the_actual_braced_span_peak() {
        let length_mm = 6000.0;
        let id = ElemId(0);
        let shape = SectionShape::SteelH {
            height: 500.0,
            width: 200.0,
            web_thick: 10.0,
            flange_thick: 16.0,
            root_r: Some(0.0),
        };
        let props = shape.to_section(SectionId(0), "H-500×200×10×16".into());
        let section = Section {
            yield_surface: SteelYieldSurface::new(&shape, 325.0).unwrap(),
            shape,
            fy_mpa: 325.0,
            e_mpa: 205_000.0,
            g_mpa: 205_000.0 / 2.6,
            iy_mm4: props.iy,
            iz_mm4: props.iz,
            j_mm4: props.j,
        };
        let frame =
            LocalFrame::from_nodes([0.0; 3], [length_mm, 0.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
        let load = MemberLoad::manual(
            id,
            frame.rot[1],
            MemberLoadKind::Distributed {
                a: 0.0,
                b: length_mm,
                w1: 10.0,
                w2: 10.0,
            },
        );
        let forces = MemberForces {
            at: vec![
                (0.0, [0.0, -30_000.0, 0.0, 0.0, 0.0, 0.0]),
                (1.0, [0.0, 30_000.0, 0.0, 0.0, 0.0, 0.0]),
            ],
        };
        let response =
            verified_frame_strong_section_response(&frame, length_mm, &[(1.0, &load)], &forces)
                .unwrap();
        let mut geometry = BeamGeometry {
            uniform_bracing_verified: false,
            length_mm,
            flex_ends_mm: [150.0, 5850.0],
            boundaries_mm: Ok(vec![0.0, 2000.0, 6000.0]),
            column_faces_mm: Some(Ok([180.0, 5830.0])),
        };
        let member = Member {
            index: 0,
            id,
            geometry: Err("試験では確認済み応答を直接照査".into()),
            role: Some(FrameSectionUse::Girder),
        };
        let mut checks = Vec::new();
        geometry.check(&member, &section, &response, &mut checks);
        assert!(checks[0].detail.contains("式(4.2.1)・(4.2.2)"));
        assert!(checks[0]
            .detail
            .contains("実柱面間で強軸曲げが直線分布ではありません"));
        assert_eq!(checks[0].interval_mm, Some([180.0, 5830.0]));
        assert_eq!(checks[1].interval_mm, Some([0.0, 2000.0]));
        assert!(checks[1].detail.contains("4.000000e7 N·mm（2000.000 mm）"));
        assert_eq!(checks[3].interval_mm, Some([2000.0, 6000.0]));
        assert!(checks[3].detail.contains("4.500000e7 N·mm（3000.000 mm）"));
        assert!(checks[3].ratio.is_none());
        assert_eq!(checks[4].ends, [false, true]);

        assert!(checks[3].prevents_design_adoption());
        geometry.uniform_bracing_verified = true;
        checks.clear();
        geometry.check(&member, &section, &response, &mut checks);
        assert_eq!(checks.len(), 3);
        assert_eq!(checks[0].kind, SteelLimitKind::BeamWidthThickness);
        assert_eq!(checks[2].kind, SteelLimitKind::BeamBracedByLayout);
        assert!(checks[2].detail.contains("4.500000e7 N·mm（3000.000 mm）"));
        assert!(checks[2].ratio.is_none());
        assert!(!checks[2].prevents_design_adoption());
        geometry.uniform_bracing_verified = false;
        let linear_end_forces = MemberForces {
            at: vec![
                (0.0, [0.0, 10_000.0, 0.0, 0.0, 0.0, -30e6]),
                (1.0, [0.0, 10_000.0, 0.0, 0.0, 0.0, 30e6]),
            ],
        };
        let linear_response =
            verified_frame_strong_section_response(&frame, length_mm, &[], &linear_end_forces)
                .unwrap();
        geometry.column_faces_mm = Some(Ok([2100.0, 3900.0]));
        checks.clear();
        geometry.check(&member, &section, &linear_response, &mut checks);
        assert_eq!(checks[0].interval_mm, Some([2100.0, 3900.0]));
        assert!(checks[0].detail.contains("式(4.2.4)"));
        assert!((checks[0].ratio.unwrap() - 0.830_306_677_483_412_6).abs() < 1e-12);
        assert_eq!(checks[1].interval_mm, Some([0.0, 2000.0]));
        assert_eq!(checks[3].interval_mm, Some([2000.0, 6000.0]));

        let canceled = verified_frame_strong_section_response(
            &frame,
            length_mm,
            &[(1.0, &load), (-1.0, &load)],
            &linear_end_forces,
        )
        .unwrap();
        checks.clear();
        geometry.check(&member, &section, &canceled, &mut checks);
        assert!((checks[0].ratio.unwrap() - 0.830_306_677_483_412_6).abs() < 1e-12);
        assert!(checks[1].ratio.is_none());
        assert!(checks[3].ratio.is_none());
        assert!(checks[3].detail.contains("作用高さ"));
    }

    #[test]
    fn a_bracing_span_above_yield_away_from_both_ends_restricts_both_hinges() {
        let length_mm = 1500.0;
        let shape = SectionShape::SteelH {
            height: 300.0,
            width: 150.0,
            web_thick: 6.5,
            flange_thick: 9.0,
            root_r: Some(13.0),
        };
        let props = shape.to_section(SectionId(0), "H-300×150×6.5×9".into());
        let section = Section {
            yield_surface: SteelYieldSurface::new(&shape, 235.0).unwrap(),
            shape,
            fy_mpa: 235.0,
            e_mpa: 205_000.0,
            g_mpa: 205_000.0 / 2.6,
            iy_mm4: props.iy,
            iz_mm4: props.iz,
            j_mm4: props.j,
        };
        let frame =
            LocalFrame::from_nodes([0.0; 3], [length_mm, 0.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
        let [_, mp_nmm, _] = section.yield_surface.capacities();
        let shear_n = -0.00009 * mp_nmm;
        let forces = MemberForces {
            at: vec![
                (0.0, [0.0, shear_n, 0.0, 0.0, 0.0, mp_nmm]),
                (1.0, [0.0, shear_n, 0.0, 0.0, 0.0, 0.865 * mp_nmm]),
            ],
        };
        let response =
            verified_frame_strong_section_response(&frame, length_mm, &[], &forces).unwrap();
        let geometry = BeamGeometry {
            uniform_bracing_verified: false,
            length_mm,
            flex_ends_mm: [0.0, length_mm],
            boundaries_mm: Ok(vec![0.0, 50.0, 1200.0, length_mm]),
            column_faces_mm: None,
        };
        let member = Member {
            index: 0,
            id: ElemId(0),
            geometry: Err("試験では確認済み応答を直接照査".into()),
            role: Some(FrameSectionUse::Girder),
        };
        let mut checks = Vec::new();
        geometry.check(&member, &section, &response, &mut checks);
        assert_eq!(checks[3].interval_mm, Some([50.0, 1200.0]));
        assert!((checks[3].ratio.unwrap() - 0.9955).abs() < 1e-12);
        assert!(!checks[3].stop_at_capacity);
        assert_eq!(checks[4].kind, SteelLimitKind::BeamPlasticBracing);
        assert!((checks[4].ratio.unwrap() - 1.0102).abs() < 0.001);
        assert_eq!(checks[4].ends, [true; 2]);
        assert_eq!(checks[2].ends, [false; 2]);
        assert_eq!(checks[6].ends, [false; 2]);
    }

    #[test]
    fn lateral_check_uses_shear_inside_the_bracing_end_with_a_point_load() {
        let length_mm = 6000.0;
        let id = ElemId(0);
        let section = h_section(
            SectionShape::SteelH {
                height: 500.0,
                width: 200.0,
                web_thick: 10.0,
                flange_thick: 16.0,
                root_r: Some(0.0),
            },
            325.0,
        );
        let frame =
            LocalFrame::from_nodes([0.0; 3], [length_mm, 0.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
        let load = MemberLoad::manual(
            id,
            frame.rot[1],
            MemberLoadKind::Point {
                a: 500.0,
                p: 60_000.0,
            },
        );
        let forces = MemberForces {
            at: vec![
                (0.0, [0.0, -55_000.0, 0.0, 0.0, 0.0, 0.0]),
                (1.0, [0.0, 5_000.0, 0.0, 0.0, 0.0, 0.0]),
            ],
        };
        let response =
            verified_frame_strong_section_response(&frame, length_mm, &[(1.0, &load)], &forces)
                .unwrap();
        let geometry = BeamGeometry {
            uniform_bracing_verified: false,
            length_mm,
            flex_ends_mm: [0.0, length_mm],
            boundaries_mm: Ok(vec![0.0, 500.0, length_mm]),
            column_faces_mm: None,
        };
        let member = Member {
            index: 0,
            id,
            geometry: Err("試験では確認済み応答を直接照査".into()),
            role: Some(FrameSectionUse::Girder),
        };
        let mut checks = Vec::new();
        geometry.check(&member, &section, &response, &mut checks);
        assert_eq!(checks[1].interval_mm, Some([0.0, 500.0]));
        assert!(checks[1].ratio.is_none());
        assert!(checks[1].detail.contains("シアスパン比"));
        assert_eq!(checks[3].interval_mm, Some([500.0, 6000.0]));
        assert!(checks[3].ratio.is_some());
        assert!(checks[3].detail.contains("2.750000e7 N·mm（500.000 mm）"));
    }

    #[test]
    fn below_plastic_buckling_capacity_does_not_block_another_intervals_hinge_early() {
        let length_mm = 4000.0;
        let section = h_section(
            SectionShape::SteelH {
                height: 300.0,
                width: 150.0,
                web_thick: 6.5,
                flange_thick: 9.0,
                root_r: Some(13.0),
            },
            235.0,
        );
        let frame =
            LocalFrame::from_nodes([0.0; 3], [length_mm, 0.0, 0.0], [0.0, 1.0, 0.0]).unwrap();
        let [_, mp_nmm, _] = section.yield_surface.capacities();
        let shear_n = -mp_nmm / length_mm;
        let forces = MemberForces {
            at: vec![
                (0.0, [0.0, shear_n, 0.0, 0.0, 0.0, mp_nmm]),
                (1.0, [0.0, shear_n, 0.0, 0.0, 0.0, 0.0]),
            ],
        };
        let response =
            verified_frame_strong_section_response(&frame, length_mm, &[], &forces).unwrap();
        let geometry = BeamGeometry {
            uniform_bracing_verified: false,
            length_mm,
            flex_ends_mm: [0.0, length_mm],
            boundaries_mm: Ok(vec![0.0, 400.0, length_mm]),
            column_faces_mm: None,
        };
        let mut checks = Vec::new();
        let member = Member {
            index: 0,
            id: ElemId(0),
            geometry: Err("試験では確認済み応答を直接照査".into()),
            role: Some(FrameSectionUse::Girder),
        };
        geometry.check(&member, &section, &response, &mut checks);
        assert_eq!(checks[3].interval_mm, Some([400.0, 4000.0]));
        assert!(!checks[3].stop_at_capacity);
        assert!((checks[3].ratio.unwrap() - 0.9 / 0.937).abs() < 0.02);
        assert!(checks[4].ratio.is_none());
        assert_eq!(checks[4].ends, [false; 2]);
        assert_eq!(checks[2].ends, [false; 2]);
    }
}
