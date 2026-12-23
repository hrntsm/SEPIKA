use super::*;

fn h_section(width: f64, frame_use: FrameSectionUse) -> SteelShear {
    SteelShear::new(
        &SectionShape::SteelH {
            height: 320.0,
            width,
            web_thick: 10.0,
            flange_thick: 10.0,
            root_r: None,
        },
        Some(frame_use),
        235.0,
        |_| Ok(235.0),
    )
    .unwrap()
    .unwrap()
}

fn cantilever_demand(axis: usize, shear_n: f64, span_mm: f64, axial_n: f64) -> SteelShearDemand {
    let mut demand = SteelShearDemand {
        axial_compression_n: [axial_n; 2],
        moments_nmm: [[0.0; 2]; 2],
        shear_n: [[0.0; 2]; 2],
        flexible_length_mm: [span_mm; 2],
        interior_load: [false; 3],
    };
    demand.moments_nmm[0][axis] = -shear_n * span_mm;
    for q in &mut demand.shear_n {
        q[axis] = shear_n;
    }
    demand
}

fn assert_reduced(end: SteelShearAssessment, expected_axis: usize, expected_factor: f64) {
    let SteelShearBending::Reduced { axis, factor } = end.bending else {
        panic!("{end:?}");
    };
    assert_eq!(axis, expected_axis);
    assert!(
        (factor - expected_factor).abs() < 1e-8,
        "{factor} != {expected_factor}"
    );
}

#[test]
fn pipe_checks_the_resultant_before_shear_yield() {
    let pipe = SteelShear::new(
        &SectionShape::SteelPipe {
            outer_dia: 400.0,
            thick: 12.0,
        },
        Some(FrameSectionUse::Column),
        235.0,
        |_| Ok(235.0),
    )
    .unwrap()
    .unwrap();
    let mut demand = cantilever_demand(0, 0.0, 400.0, 0.0);
    demand.shear_n = [[-480_000.0, 640_000.0], [180_000.0, -240_000.0]];
    let [i, j] = pipe.assess(demand).unwrap();
    assert!((i.guideline_ratio[0].unwrap() - 1.130_290_891_663_879).abs() < 1e-9);
    assert_eq!(i.guideline_ratio[1], None);
    assert!(matches!(i.bending, SteelShearBending::Unsupported(_)));
    assert_eq!(j.bending, SteelShearBending::Negligible);
}

#[test]
fn unequal_thickness_box_uses_both_resisting_walls_in_each_axis() {
    let shape = SectionShape::SteelBox {
        height: 320.0,
        width: 200.0,
        thick: 8.0,
        horizontal_thick: 12.0,
        corner_r: Some(0.0),
    };
    let section = SteelShear::new(&shape, Some(FrameSectionUse::Column), 200.0, |t| {
        Ok(if t == 8.0 { 250.0 } else { 200.0 })
    })
    .unwrap()
    .unwrap();
    let mut demand = cantilever_demand(0, 0.0, 1_000.0, 0.0);
    demand.shear_n = [[-600_000.0, 500_000.0], [-500_000.0, -600_000.0]];
    let [i, j] = section.assess(demand).unwrap();
    assert!(matches!(i.bending, SteelShearBending::Unsupported(_)));
    assert!(matches!(j.bending, SteelShearBending::Unsupported(_)));
    assert!((i.guideline_ratio[0].unwrap() - 0.877_728_449_781_526).abs() < 1e-9);
    assert!((j.guideline_ratio[1].unwrap() - 1.176_664_950_794_074).abs() < 1e-9);
}

#[test]
fn box_shear_can_be_ignored_only_within_one_principal_bending_plane() {
    let section = SteelShear::new(
        &SectionShape::SteelBox {
            height: 400.0,
            width: 400.0,
            thick: 10.0,
            horizontal_thick: 10.0,
            corner_r: Some(0.0),
        },
        Some(FrameSectionUse::Column),
        235.0,
        |_| Ok(235.0),
    )
    .unwrap()
    .unwrap();
    let q_n = 0.65 * 2.0 * 380.0 * 10.0 * 235.0 / 3.0_f64.sqrt();
    let n_n = 0.82 * (400.0_f64.powi(2) - 380.0_f64.powi(2)) * 235.0;
    let moments = [-q_n * 100.0, q_n * 100.0];
    for (shear, mz, my) in [
        ([q_n, q_n], moments, moments),
        ([q_n, q_n], [0.0; 2], [0.0; 2]),
        ([q_n, 0.0], moments, moments),
        ([q_n, 0.0], [0.0; 2], moments),
    ] {
        let checked = section
            .assess(SteelShearDemand {
                axial_compression_n: [n_n; 2],
                moments_nmm: [[mz[0], my[0]], [mz[1], my[1]]],
                shear_n: [shear; 2],
                flexible_length_mm: [200.0; 2],
                interior_load: [false; 3],
            })
            .unwrap();
        for end in checked {
            assert!((end.guideline_ratio[0].unwrap() - 0.65).abs() < 1e-12);
            let qz_ratio = if shear[1] == 0.0 { 0.0 } else { 0.65 };
            assert!((end.guideline_ratio[1].unwrap() - qz_ratio).abs() < 1e-12);
            assert!(matches!(end.bending, SteelShearBending::Unsupported(_)));
        }
    }

    let mut demand = cantilever_demand(0, q_n, 200.0, n_n);
    demand.shear_n[0][1] = 1e-16 * q_n;
    demand.moments_nmm[0][1] = 1e-16 * demand.moments_nmm[0][0];
    let checked = section.assess(demand).unwrap();
    assert!(checked
        .into_iter()
        .all(|end| end.bending == SteelShearBending::Negligible));

    let no_shear = section
        .assess(SteelShearDemand {
            axial_compression_n: [n_n; 2],
            moments_nmm: [[moments[0]; 2]; 2],
            shear_n: [[0.0; 2]; 2],
            flexible_length_mm: [200.0; 2],
            interior_load: [false; 3],
        })
        .unwrap();
    assert!(no_shear
        .into_iter()
        .all(|end| end.bending == SteelShearBending::Negligible));
}

#[test]
fn strong_axis_web_yield_and_short_span_bending_are_separate_checks() {
    let section = h_section(150.0, FrameSectionUse::Girder);
    let [q_web_n, _] = section.h_shape_yield_n().unwrap();
    let [i, j] = section
        .assess(cantilever_demand(
            0,
            q_web_n,
            300.0 * 3.0_f64.sqrt() / 2.0,
            0.0,
        ))
        .unwrap();
    assert_eq!(i.guideline_ratio, [Some(1.0), None]);
    assert_reduced(i, 0, 0.652_173_913_043_478);
    assert_eq!(j.bending, SteelShearBending::Negligible);

    let [i, _] = section
        .assess(cantilever_demand(0, 1.01 * q_web_n, 600.0, 0.0))
        .unwrap();
    assert!(i.guideline_ratio[0].unwrap() > 1.0);
    assert!(matches!(i.bending, SteelShearBending::Unsupported(_)));
}

#[test]
fn strong_axis_curves_match_the_cantilever_reference() {
    let Section::H(h) = h_section(150.0, FrameSectionUse::Girder).0 else {
        panic!();
    };
    let Section::H(wide) = h_section(600.0, FrameSectionUse::Girder).0 else {
        panic!();
    };
    // 図C3.6.5の曲線を読み取り、板の応力度の中点積分で各点の読取り値を確認した。
    for (web, span_mm, read_ratio) in [
        (h.bending[0], 450.0, 0.895),
        (h.bending[0], 600.0, 0.942),
        (wide.bending[0], 1_200.0, 0.937),
    ] {
        assert!((web.ratio_at_span(span_mm) - read_ratio).abs() < 0.012);
    }
}

#[test]
fn strong_axis_column_uses_reference_with_same_shear_span() {
    let section = h_section(300.0, FrameSectionUse::Column);
    let [q_web_n, _] = section.h_shape_yield_n().unwrap();
    let [i, _] = section
        .assess(cantilever_demand(0, q_web_n / 2.0, 600.0, 200_000.0))
        .unwrap();
    assert_reduced(i, 0, 0.873_680_564_393_769);
    let [i, _] = section
        .assess(cantilever_demand(0, q_web_n / 2.0, 480.0, 200_000.0))
        .unwrap();
    assert!(matches!(i.bending, SteelShearBending::Unsupported(_)));
}

#[test]
fn short_uniaxial_span_can_restart_a_shear_overload_trial_without_accepting_it() {
    let section = h_section(300.0, FrameSectionUse::Column);
    let [q_web_n, _] = section.h_shape_yield_n().unwrap();
    for (axial_n, expected_factor) in [
        (0.0, 0.850_987_562_721_204),
        (200_000.0, 0.873_680_564_393_769),
    ] {
        let [i, j] = section
            .assess(cantilever_demand(0, 1.01 * q_web_n, 600.0, axial_n))
            .unwrap();
        assert!(matches!(i.bending, SteelShearBending::Unsupported(_)));
        let [strong, weak] = i.restart_reduction.unwrap();
        assert!((strong - expected_factor).abs() < 1e-8);
        assert_eq!(weak, 1.0);
        assert_eq!(j.restart_reduction, None);
    }
    let [i, _] = section
        .assess(cantilever_demand(0, 1.01 * q_web_n, 450.0, 200_000.0))
        .unwrap();
    assert_eq!(i.restart_reduction, None);
}

#[test]
fn weak_axis_beam_uses_the_flange_capacity_including_full_shear_yield() {
    let section = h_section(150.0, FrameSectionUse::Girder);
    let [_, q_flange_n] = section.h_shape_yield_n().unwrap();
    assert!((q_flange_n - 407_031.939_778_686_15).abs() < 1e-6);
    let [i, _] = section
        .assess(cantilever_demand(1, q_flange_n, 120.0, 0.0))
        .unwrap();
    assert_reduced(i, 1, 0.0);
    let [i, _] = section
        .assess(cantilever_demand(
            1,
            0.670_450_587_079 * q_flange_n,
            75.0,
            0.0,
        ))
        .unwrap();
    assert_reduced(i, 1, 0.725_784_050_473);
}

#[test]
fn weak_axis_beam_removes_the_fillet_contribution_when_applying_flange_capacity() {
    let section = SteelShear::new(
        &SectionShape::SteelH {
            height: 320.0,
            width: 150.0,
            web_thick: 10.0,
            flange_thick: 10.0,
            root_r: Some(12.0),
        },
        Some(FrameSectionUse::Girder),
        235.0,
        |_| Ok(235.0),
    )
    .unwrap()
    .unwrap();
    let [_, q_flange_n] = section.h_shape_yield_n().unwrap();
    let [i, _] = section
        .assess(cantilever_demand(
            1,
            0.670_450_587_079 * q_flange_n,
            75.0,
            0.0,
        ))
        .unwrap();
    assert_reduced(i, 1, 0.720_087_074_480);
}

#[test]
fn weaker_web_material_keeps_the_weak_axis_reduction_below_the_pure_bending_limit() {
    let section = SteelShear::new(
        &SectionShape::SteelH {
            height: 400.0,
            width: 400.0,
            web_thick: 42.0,
            flange_thick: 25.0,
            root_r: Some(0.0),
        },
        Some(FrameSectionUse::Girder),
        215.0,
        |thickness_mm| Ok(if thickness_mm > 40.0 { 215.0 } else { 235.0 }),
    )
    .unwrap()
    .unwrap();
    let [_, q_flange_n] = section.h_shape_yield_n().unwrap();
    let [i, _] = section
        .assess(cantilever_demand(1, 0.0001 * q_flange_n, 10_000.0, 0.0))
        .unwrap();
    assert_eq!(i.bending, SteelShearBending::Negligible);
}

#[test]
fn weak_axis_column_span_uses_flange_width_and_the_two_flange_reference() {
    let section = h_section(150.0, FrameSectionUse::Column);
    let [_, q_flange_n] = section.h_shape_yield_n().unwrap();
    let [i, _] = section
        .assess(cantilever_demand(1, q_flange_n / 2.0, 375.0, 200_000.0))
        .unwrap();
    assert_reduced(i, 1, 0.990_039_914_398);
    let [i, _] = section
        .assess(cantilever_demand(1, q_flange_n / 2.0, 225.0, 200_000.0))
        .unwrap();
    assert!(matches!(i.bending, SteelShearBending::Unsupported(_)));
}

#[test]
fn bending_reduction_requires_a_supported_combination_and_a_zero_moment_location() {
    let section = h_section(300.0, FrameSectionUse::Girder);
    let [q_web_n, q_flange_n] = section.h_shape_yield_n().unwrap();
    let make_unsupported: [fn(&mut SteelShearDemand); 5] = [
        |demand: &mut SteelShearDemand| demand.interior_load = [true, false, false],
        |demand: &mut SteelShearDemand| demand.interior_load = [false, true, true],
        |demand: &mut SteelShearDemand| demand.axial_compression_n = [-100_000.0; 2],
        |demand: &mut SteelShearDemand| demand.moments_nmm[1][0] = -1_000_000.0,
        |demand: &mut SteelShearDemand| demand.moments_nmm[1][1] = 1_000_000.0,
    ];
    for unsupported in make_unsupported {
        let mut demand = cantilever_demand(0, q_web_n / 2.0, 600.0, 0.0);
        unsupported(&mut demand);
        let [i, _] = section.assess(demand).unwrap();
        assert!(matches!(i.bending, SteelShearBending::Unsupported(_)));
    }
    let mut demand = cantilever_demand(0, q_web_n / 2.0, 600.0, 0.0);
    demand.shear_n[0][1] = q_flange_n / 2.0;
    let [i, _] = section.assess(demand).unwrap();
    assert!(matches!(i.bending, SteelShearBending::Unsupported(_)));
}

#[test]
fn intermediate_load_allows_only_strong_axis_girder_bending_up_to_web_yield() {
    let girder = h_section(300.0, FrameSectionUse::Girder);
    let column = h_section(300.0, FrameSectionUse::Column);
    let [q_web_n, _] = girder.h_shape_yield_n().unwrap();
    assert!((q_web_n - 407_031.94).abs() < 0.01);
    let loaded = |axis, shear_n| {
        let mut demand = cantilever_demand(axis, shear_n, 600.0, 0.0);
        demand.interior_load[axis + 1] = true;
        demand.shear_n[1][axis] = -0.5 * shear_n;
        demand
    };
    for q_n in [30_000.0, -q_web_n] {
        let [i, j] = girder.assess(loaded(0, q_n)).unwrap();
        assert_eq!(i.bending, SteelShearBending::ShortSpanWarning);
        assert_eq!(j.bending, SteelShearBending::Negligible);
    }
    let mut biaxial = loaded(0, 30_000.0);
    biaxial.moments_nmm[1][1] = 1_000_000.0;
    let mut two_shears = loaded(0, 30_000.0);
    two_shears.shear_n[0][1] = 1_000.0;
    for (section, demand) in [
        (&girder, loaded(0, q_web_n + 1.0)),
        (&girder, loaded(1, 30_000.0)),
        (&girder, biaxial),
        (&girder, two_shears),
        (&column, loaded(0, 30_000.0)),
    ] {
        let [i, _] = section.assess(demand).unwrap();
        assert!(matches!(i.bending, SteelShearBending::Unsupported(_)));
    }
}
