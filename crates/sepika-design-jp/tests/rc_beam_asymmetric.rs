use sepika_core::ids::ElemId;
use sepika_core::model::MaterialCategory;
use sepika_core::section_shape::SectionShape;
use sepika_design_jp::design_load::MemberLoadSource;
use sepika_design_jp::{
    run_member_design_checks, CheckComponent, LoadTerm, MemberDesignCheckOptions, QdMethod,
    SeismicQd,
};
use sepika_element::frame::beam::MemberForces;
use std::collections::HashMap;

#[path = "fixtures/rc_beam_asymmetric_model.rs"]
mod input;
use input::{material, section};
use sepika_design_jp::{CheckKind, CheckOutcome, DesignCheck, DesignCtx, MemberForcesAt, RcDesign};

#[allow(dead_code)]
#[path = "fixtures/rc_beam_qd1_model.rs"]
mod slab_input;
use input as asymmetric;

struct Case {
    name: &'static str,
    top: &'static [u32],
    bottom: &'static [u32],
    negative: bool,
    main_dia_mm: f64,
    width_mm: f64,
    depth_mm: f64,
    ma_t: f64,
    expected: [[f64; 3]; 3],
}

// 固定値は二次方程式の正根から独立に算定した。試験側は各位置の軸力を二分法で釣り合わせる。
const CASES: &[Case] = &[
    Case {
        name: "two_one_shallow",
        top: &[3, 3],
        bottom: &[3],
        negative: false,
        main_dia_mm: 19.0,
        width_mm: 250.0,
        depth_mm: 350.0,
        ma_t: 46484802.2371241,
        expected: [
            [103.48303967, 584663953.776134, 45198823.354266],
            [112.382567651, 543277485.024749, 38673434.5997672],
            [112.382567651, 556711430.99409, 39629735.6525128],
        ],
    },
    Case {
        name: "two_one_shallow",
        top: &[3, 3],
        bottom: &[3],
        negative: true,
        main_dia_mm: 19.0,
        width_mm: 250.0,
        depth_mm: 350.0,
        ma_t: 85368819.2547529,
        expected: [
            [141.495101422, 676809717.007614, 38266185.0597119],
            [137.58392331, 715368773.152387, 41596067.676612],
            [137.58392331, 729762286.690966, 42432997.6429797],
        ],
    },
    Case {
        name: "single",
        top: &[4],
        bottom: &[4],
        negative: false,
        main_dia_mm: 20.0,
        width_mm: 300.0,
        depth_mm: 600.0,
        ma_t: 127658617.478621,
        expected: [
            [177.944061522, 3279059927.29792, 147419808.191124],
            [177.944061522, 3279059927.29792, 147419808.191124],
            [177.944061522, 3279059927.29792, 147419808.191124],
        ],
    },
    Case {
        name: "single",
        top: &[4],
        bottom: &[4],
        negative: true,
        main_dia_mm: 20.0,
        width_mm: 300.0,
        depth_mm: 600.0,
        ma_t: 127658617.478621,
        expected: [
            [177.944061522, 3279059927.29792, 147419808.191124],
            [177.944061522, 3279059927.29792, 147419808.191124],
            [177.944061522, 3279059927.29792, 147419808.191124],
        ],
    },
    Case {
        name: "two_one",
        top: &[4, 4],
        bottom: &[4],
        negative: false,
        main_dia_mm: 20.0,
        width_mm: 300.0,
        depth_mm: 600.0,
        ma_t: 127658617.478621,
        expected: [
            [158.076081897, 3482957996.51718, 176267425.392532],
            [166.637740659, 3324842082.26811, 159620122.98648],
            [166.637740659, 3346833230.84324, 160675881.351334],
        ],
    },
    Case {
        name: "two_one",
        top: &[4, 4],
        bottom: &[4],
        negative: true,
        main_dia_mm: 20.0,
        width_mm: 300.0,
        depth_mm: 600.0,
        ma_t: 243496992.598111,
        expected: [
            [232.072773136, 4648165690.55175, 160231314.608298],
            [228.53674853, 4786980218.83426, 167569732.207394],
            [228.53674853, 4810542163.73618, 168394525.420862],
        ],
    },
    Case {
        name: "three_two",
        top: &[4, 4, 4],
        bottom: &[4, 4],
        negative: false,
        main_dia_mm: 20.0,
        width_mm: 300.0,
        depth_mm: 600.0,
        ma_t: 243496992.598111,
        expected: [
            [198.706868948, 5238442233.60197, 210901304.473084],
            [207.422147254, 4959830960.85667, 191294170.907986],
            [207.422147254, 5071357500.0591, 195595603.158266],
        ],
    },
    Case {
        name: "three_two",
        top: &[4, 4, 4],
        bottom: &[4, 4],
        negative: true,
        main_dia_mm: 20.0,
        width_mm: 300.0,
        depth_mm: 600.0,
        ma_t: 347515125.358469,
        expected: [
            [245.608407946, 5506146966.73783, 179347181.565587],
            [240.264767522, 5762020004.71412, 191855678.688035],
            [240.264767522, 5878258932.89694, 195726039.852738],
        ],
    },
    Case {
        name: "unequal_counts",
        top: &[4, 2],
        bottom: &[4, 4],
        negative: false,
        main_dia_mm: 20.0,
        width_mm: 300.0,
        depth_mm: 600.0,
        ma_t: 243496992.598111,
        expected: [
            [222.289867461, 4825827108.01521, 173676908.017047],
            [220.605015341, 4887672662.00247, 177246112.177158],
            [220.605015341, 4925895372.62115, 178632217.041893],
        ],
    },
    Case {
        name: "unequal_counts",
        top: &[4, 2],
        bottom: &[4, 4],
        negative: true,
        main_dia_mm: 20.0,
        width_mm: 300.0,
        depth_mm: 600.0,
        ma_t: 185577805.038366,
        expected: [
            [190.183003743, 4279431155.93674, 180013190.315365],
            [192.608697964, 4214593195.64182, 175053078.711212],
            [192.608697964, 4252292307.4849, 176618910.877323],
        ],
    },
];

fn beam_check(case: &Case, pos: f64, slab: bool, demand_nmm: f64, shear_n: f64) -> CheckOutcome {
    beam_checks(case, pos, slab, demand_nmm, shear_n)
        .pop()
        .expect("RC梁の検定結果")
}

fn beam_checks(
    case: &Case,
    pos: f64,
    slab: bool,
    demand_nmm: f64,
    shear_n: f64,
) -> Vec<CheckOutcome> {
    let ctx = DesignCtx {
        rebar_material: Some(material("SD345", MaterialCategory::Rebar)),
        shear_rebar_material: Some(material("SD345", MaterialCategory::Rebar)),
        beam_has_slab: slab,
        clear_length: Some(3_000.0),
        ..Default::default()
    };
    RcDesign
        .check_outcomes(
            &MemberForcesAt::from_local(
                pos,
                [
                    0.0,
                    shear_n,
                    0.0,
                    0.0,
                    0.0,
                    if case.negative {
                        -demand_nmm
                    } else {
                        demand_nmm
                    },
                ],
            )
            .unwrap(),
            &section(
                case.width_mm,
                case.depth_mm,
                case.main_dia_mm,
                case.top,
                case.bottom,
            ),
            &material("FC24", MaterialCategory::Concrete),
            &ctx,
        )
        .collect()
}

fn bending(outcome: CheckOutcome) -> CheckComponent {
    let CheckOutcome::Checked(result) = outcome else {
        panic!("{outcome:?}")
    };
    result
        .components
        .into_iter()
        .find(|c| c.kind == CheckKind::Bending)
        .unwrap()
}

fn layers(counts: &[u32], tension: bool, depth_mm: f64, dia_mm: f64) -> Vec<(f64, f64)> {
    counts
        .iter()
        .enumerate()
        .map(|(i, &count)| {
            let from_edge_mm =
                40.0 + 10.0 + dia_mm / 2.0 + (dia_mm + (1.5 * dia_mm).max(25.0)) * i as f64;
            let y_mm = if tension {
                depth_mm - from_edge_mm
            } else {
                from_edge_mm
            };
            (
                y_mm,
                count as f64 * std::f64::consts::PI * dia_mm.powi(2) / 4.0,
            )
        })
        .collect()
}

fn centroid(layers: &[(f64, f64)]) -> (f64, f64) {
    let area_mm2: f64 = layers.iter().map(|&(_, a)| a).sum();
    (
        layers.iter().map(|&(y, a)| y * a).sum::<f64>() / area_mm2,
        area_mm2,
    )
}

fn equilibrium(layers: &[(f64, f64)], width_mm: f64, depth_mm: f64) -> [f64; 3] {
    let transformed_area = |x_mm: f64, y_mm: f64, a_mm2: f64| {
        if y_mm < x_mm {
            14.0 * a_mm2
        } else {
            15.0 * a_mm2
        }
    };
    let residual = |x_mm: f64| {
        width_mm * x_mm * x_mm / 2.0
            + layers
                .iter()
                .map(|&(y, a)| transformed_area(x_mm, y, a) * (x_mm - y))
                .sum::<f64>()
    };
    let (mut lo, mut hi) = (0.0, depth_mm);
    assert!(residual(lo) < 0.0 && residual(hi) > 0.0);
    for _ in 0..100 {
        let mid = (lo + hi) / 2.0;
        if residual(mid) > 0.0 {
            hi = mid;
        } else {
            lo = mid;
        }
    }
    let x_mm = (lo + hi) / 2.0;
    assert!(residual(x_mm).abs() < 1e-6);
    let icr_mm4 = width_mm * x_mm.powi(3) / 3.0
        + layers
            .iter()
            .map(|&(y, a)| transformed_area(x_mm, y, a) * (x_mm - y).powi(2))
            .sum::<f64>();
    [x_mm, icr_mm4, 8.0 * icr_mm4 / x_mm]
}

fn close(actual: f64, expected: f64) {
    assert!(
        (actual - expected).abs() <= 1e-8 * expected.abs().max(1.0),
        "{actual} != {expected}"
    );
}

#[test]
fn asymmetric_beams_compare_virtual_position_real_centroids_and_each_layer() {
    for case in CASES {
        let (tension, compression) = if case.negative {
            (case.top, case.bottom)
        } else {
            (case.bottom, case.top)
        };
        let t_layers = layers(tension, true, case.depth_mm, case.main_dia_mm);
        let c_layers = layers(compression, false, case.depth_mm, case.main_dia_mm);
        let (d_mm, at_mm2) = centroid(&t_layers);
        let (dc_mm, ac_mm2) = centroid(&c_layers);
        let virtual_layers = [(case.depth_mm - d_mm, ac_mm2), (d_mm, at_mm2)];
        let real_centroids = [(dc_mm, ac_mm2), (d_mm, at_mm2)];
        let real_layers: Vec<_> = c_layers.iter().chain(&t_layers).copied().collect();
        let values = [
            equilibrium(&virtual_layers, case.width_mm, case.depth_mm),
            equilibrium(&real_centroids, case.width_mm, case.depth_mm),
            equilibrium(&real_layers, case.width_mm, case.depth_mm),
        ];
        for (actual, expected) in values.iter().zip(case.expected) {
            for (&a, e) in actual.iter().zip(expected) {
                close(a, e);
            }
        }
        let x_mm = values[2][0];
        assert!(c_layers.iter().all(|&(y, _)| y < x_mm));
        assert!(t_layers.iter().all(|&(y, _)| y > x_mm));
        close(values[1][0], values[2][0]);
        let dispersion_mm4 = c_layers
            .iter()
            .map(|&(y, a)| 14.0 * a * (y - dc_mm).powi(2))
            .sum::<f64>()
            + t_layers
                .iter()
                .map(|&(y, a)| 15.0 * a * (y - d_mm).powi(2))
                .sum::<f64>();
        close(values[2][1] - values[1][1], dispersion_mm4);
        close(at_mm2 * 215.0 * 7.0 * d_mm / 8.0, case.ma_t);
        let outer_tension_mm = t_layers.iter().map(|&(y, _)| y).fold(0.0, f64::max);
        let tensile_limit = 215.0 * values[2][1] / (15.0 * (outer_tension_mm - x_mm));
        let ma_c = case.expected[2][2];
        let ma_t = if tensile_limit <= ma_c {
            case.ma_t
        } else {
            tensile_limit
        };
        let demand_nmm = 1.1 * ma_t.min(ma_c);
        for (pos, slab) in [(0.0, false), (0.5, false), (1.0, true), (0.5, true)] {
            let outcomes = beam_checks(case, pos, slab, demand_nmm, 0.0);
            let component = bending(outcomes.into_iter().next().expect("RC梁の検定結果"));
            check_capacity(&component, demand_nmm, ma_t, Some(ma_c));
            assert_eq!(
                component
                    .detail
                    .contains("スラブの取付き・一体性を確認できない"),
                slab && !case.negative,
            );
        }
    }
}

#[test]
fn standard_asymmetric_beam_fails_at_the_previous_passing_moment() {
    let case = CASES
        .iter()
        .find(|c| c.name == "two_one_shallow" && !c.negative)
        .unwrap();
    assert!(sepika_core::section_shape::StandardRebar::ALL
        .iter()
        .any(|size| size.designation_number() == case.main_dia_mm));
    assert_eq!(
        sepika_core::material_grade::standard_deformed_rebar_strength("SD345"),
        Some(345.0)
    );
    assert!(45e6 / case.ma_t.min(case.expected[0][2]) < 1.0);
    let check = bending(beam_check(case, 0.0, false, 45e6, 0.0));
    close(check.ratio, 45e6 / case.expected[2][2]);
    assert!(check.ratio > 1.0);
    assert!(45e6 / case.ma_t.min(case.expected[1][2]) > 1.0);
    assert!(45e6 / case.ma_t.min(case.expected[2][2]) > 1.0);
    let reverse = CASES
        .iter()
        .find(|c| c.name == "two_one_shallow" && c.negative)
        .unwrap();
    assert!(reverse.expected[0][2] < reverse.expected[1][2]);
    let masked = CASES
        .iter()
        .find(|c| c.name == "two_one" && !c.negative)
        .unwrap();
    assert!(masked.expected.iter().all(|v| v[2] > masked.ma_t));
}

fn check_capacity(
    component: &CheckComponent,
    demand_nmm: f64,
    ma_t_nmm: f64,
    ma_c_nmm: Option<f64>,
) {
    let ma_nmm = ma_c_nmm.map_or(ma_t_nmm, |ma_c_nmm| ma_t_nmm.min(ma_c_nmm));
    close(component.ratio, demand_nmm / ma_nmm);
    let shown = |key: &str| {
        component.detail.split(key).nth(1).map(|value| {
            value
                .split_whitespace()
                .next()
                .unwrap()
                .parse::<f64>()
                .unwrap()
        })
    };
    for (key, expected) in [
        ("MA_t=", Some(ma_t_nmm)),
        ("MA_c=", ma_c_nmm),
        ("MA=", Some(ma_nmm)),
    ] {
        match expected {
            Some(expected) => assert!(
                (shown(key).unwrap() - expected).abs() <= 0.051,
                "{}",
                component.detail
            ),
            None => assert!(shown(key).is_none(), "{}", component.detail),
        }
    }
}

#[test]
fn equal_centroid_beams_keep_tension_and_compression_controlled_capacities() {
    // 圧縮縁を基準にした独立釣合いから求めた固定期待値。
    for (top, bottom, signed_expected) in [
        (
            &[3, 3][..],
            &[3, 3][..],
            [(165_377_084.723_124_9, 175_844_238.964_191_5); 2],
        ),
        (
            &[2, 2][..],
            &[3, 3][..],
            [
                (165_377_084.723_124_9, 166_031_587.902_304_77),
                (110_251_389.815_416_6, 151_421_342.155_107_1),
            ],
        ),
        (
            &[2, 6][..],
            &[2, 1, 1][..],
            [
                (107_717_794.742_251_49, 147_326_424.565_059_72),
                (189_869_398.491_856_93, 172_886_255.340_759_5),
            ],
        ),
    ] {
        for (negative, (ma_t, ma_c)) in [false, true].into_iter().zip(signed_expected) {
            let case = Case {
                name: "same_centroid",
                top,
                bottom,
                negative,
                main_dia_mm: 19.0,
                width_mm: 400.0,
                depth_mm: 600.0,
                ma_t,
                expected: [[0.0; 3]; 3],
            };
            let outcome = beam_check(&case, 0.0, false, 150e6, 0.0);
            check_capacity(&bending(outcome), 150e6, ma_t, Some(ma_c));
        }
    }
}

#[test]
fn equal_centroids_with_bars_crossing_the_neutral_axis_use_layer_stress() {
    // 圧縮側2段目・3段目は中立軸102.341048 mmより引張側になる。
    for negative in [false, true] {
        let case = Case {
            name: "crosses_neutral_axis",
            top: &[1, 1, 1],
            bottom: &[1, 1, 1],
            negative,
            main_dia_mm: 19.0,
            width_mm: 600.0,
            depth_mm: 450.0,
            ma_t: 54_885_670.111_303_18,
            expected: [[0.0; 3]; 3],
        };
        let check = bending(beam_check(&case, 0.0, false, 45e6, 0.0));
        assert!(check.detail.contains("段別応力度"));
        check_capacity(
            &check,
            45e6,
            49_316_503.045_816_97,
            Some(77_502_785.903_179_1),
        );
    }
}

#[test]
fn 柱幅が異なる大梁の両実柱面と内法中央で床板条件に応じて曲げと付着を検定する() {
    use sepika_core::ids::SectionId;
    use sepika_core::model::PlateAssignment;
    let mut model = slab_input::beam_with_recorded_continuous_slab_rebar();
    let mut column = model.sections[1].shape.clone().unwrap();
    let SectionShape::RcColumnRect { b, d, .. } = &mut column else {
        unreachable!()
    };
    *b = 800.;
    *d = 800.;
    let id = SectionId(model.sections.len() as u32);
    let mut wide = column.to_section(id, "幅800".into());
    wide.frame_use = model.sections[1].frame_use;
    wide.material = model.sections[1].material;
    model.sections.push(wide);
    model.elements[2].section = Some(id);
    let mut end = model.sections[0].clone();
    end.id = SectionId(model.sections.len() as u32);
    model.set_member_end_sections(ElemId(0), [Some(end.id), None]);
    model.sections.push(end);
    let positions = [250. / 6500., 3175. / 6500., 6100. / 6500.];
    let forces = [(
        ElemId(0),
        MemberForces {
            at: positions
                .map(|xi| (xi, [0., 10000., 0., 0., 0., 20e6]))
                .to_vec(),
        },
    )];
    for slab in [true, false] {
        if !slab {
            for region in &mut model.floor_assignment_regions.regions {
                region.assignment = PlateAssignment::NoPlate;
            }
        }
        let report = run_member_design_checks(&model, &forces, &[], &Default::default()).unwrap();
        for position in positions {
            let components: Vec<_> = report
                .member_checks
                .iter()
                .filter(|(id, xi, _)| *id == ElemId(0) && *xi == position)
                .filter_map(|(_, _, row)| {
                    if let CheckOutcome::Checked(result) = row {
                        Some(&result.components)
                    } else {
                        None
                    }
                })
                .flatten()
                .collect();
            assert!(
                components.iter().any(|c| c.kind == CheckKind::Bond),
                "{position} {:?}",
                report.member_checks
            );
            let bending = components
                .iter()
                .find(|c| c.kind == CheckKind::Bending)
                .unwrap();
            assert_eq!(
                bending.detail.contains("T形断面"),
                slab,
                "{}",
                bending.detail
            );
        }
    }
}

#[test]
fn verified_slab_uses_the_effective_width_for_its_support_conditions() {
    use sepika_core::model::EndCondition;

    let mut model = slab_input::beam_with_recorded_continuous_slab_rebar();
    model.sections[0] = section(350.0, 600.0, 25.0, &[4, 4], &[4, 4]);
    let ends = [250.0 / 6500.0, 1.0 - 250.0 / 6500.0];
    let forces = [(
        ElemId(0),
        MemberForces {
            at: [ends[0], 0.5, ends[1]]
                .map(|xi| (xi, [0.0, 10_000.0, 0.0, 0.0, 0.0, 100e6]))
                .to_vec(),
        },
    )];
    let check_at = |model: &sepika_core::model::Model, options, xi: f64| {
        let report = run_member_design_checks(model, &forces, &[], options).unwrap();
        report
            .member_checks
            .iter()
            .filter(|(_, position, _)| (*position - xi).abs() < 1e-12)
            .flat_map(|(_, _, outcome)| match outcome {
                CheckOutcome::Checked(result) => result.components.clone(),
                CheckOutcome::Skipped { .. } => Vec::new(),
            })
            .find(|component| component.kind == CheckKind::Bending)
            .unwrap_or_else(|| panic!("{xi}: {:?}", report.member_checks))
    };
    let long = MemberDesignCheckOptions::default();
    // 片側有効幅573.692308 mm、スラブ厚150 mm、中立軸179.125577 mmの断面の手計算値。
    let t = check_at(&model, &long, 0.5);
    assert!(t.detail.contains("T形断面") && t.detail.contains("573.7 mm"));
    check_capacity(
        &t,
        100e6,
        373_999_855.894_398_2,
        Some(383_206_892.359_878_7),
    );
    let mut without_pour = model.clone();
    for slab in &mut without_pour.slabs {
        slab.plate.top_reinforcement = None;
    }
    let t_without_pour = check_at(&without_pour, &long, 0.5);
    assert_eq!(t_without_pour, t);

    for (ends, effective_width) in [
        ([EndCondition::Pinned; 2], "699.3 mm"),
        ([EndCondition::Pinned, EndCondition::Fixed], "645.5 mm"),
    ] {
        model.elements[0].end_cond = ends;
        let mid = check_at(&model, &long, 0.5);
        assert!(
            mid.detail.contains("T形断面") && mid.detail.contains(effective_width),
            "{}",
            mid.detail,
        );
    }
}

#[test]
fn short_bending_at_slab_beam_ends_requires_confirmed_load_provenance() {
    use sepika_core::dof::{Dof, Dof6Mask};
    use sepika_core::ids::{LoadCaseId, MaterialId, StoryId};
    use sepika_core::model::{LoadCaseKind, MemberLoad, MemberLoadKind, Story};
    use sepika_design_jp::{
        run_confirmed_static_member_design_checks, run_member_design_checks_from_saved_response,
    };
    use sepika_solver::statics::analysis::Analysis;

    let mut model = slab_input::beam_with_recorded_continuous_slab_rebar();
    model.sections[0] = section(350.0, 600.0, 25.0, &[4, 4], &[4, 4]);
    model.sections[1].rebar_material = Some(MaterialId(1));
    model.sections[1].shear_rebar_material = Some(MaterialId(1));
    model.stories = vec![
        Story::new(StoryId(0), "基礎".into(), Some(-3000.0), Some(0.0)),
        Story::new(StoryId(1), "2F".into(), Some(300.0), Some(-300.0)),
    ];
    for slab in &mut model.slabs {
        slab.reference_story = Some(StoryId(1));
    }
    for node in &mut model.nodes {
        node.restraint = Dof6Mask::FIXED;
        node.story = Some(StoryId(u32::from(node.coord[2] >= 0.0)));
    }
    model.nodes.last_mut().unwrap().restraint.set_free(Dof::Ux);
    model.load_cases[0].nodal.clear();
    model.load_cases[0].member.push(MemberLoad::manual(
        ElemId(0),
        [0.0, 0.0, 1.0],
        MemberLoadKind::Distributed {
            a: 0.0,
            b: 6500.0,
            w1: 200.0,
            w2: 200.0,
        },
    ));
    let terms = [(LoadCaseId(0), 1.0)];
    let options = MemberDesignCheckOptions {
        term: LoadTerm::Short,
        rc_damage_control: true,
        ..Default::default()
    };
    for kind in [LoadCaseKind::Wind, LoadCaseKind::Seismic] {
        model.load_cases[0].kind = kind;
        let solved = Analysis::prepare(&model)
            .unwrap()
            .confirmed_linear_static(LoadCaseId(0))
            .unwrap();
        let report = run_confirmed_static_member_design_checks(&solved, &options).unwrap();
        let end = 250.0 / 6500.0;
        let bending_at_end = report
            .member_checks
            .iter()
            .find_map(|(elem, xi, outcome)| {
                if *elem != ElemId(0) || (*xi - end).abs() > 1e-12 {
                    return None;
                }
                match outcome {
                    CheckOutcome::Checked(result) => result
                        .components
                        .iter()
                        .find(|c| c.kind == CheckKind::Bending),
                    CheckOutcome::Skipped { .. } => None,
                }
            })
            .unwrap_or_else(|| panic!("{:?}", report.member_checks));
        if kind == LoadCaseKind::Seismic {
            assert!(bending_at_end
                .detail
                .contains("スラブの圧縮寄与を見込まず、梁本体の矩形断面で検定"));
            assert!(bending_at_end.ratio > 1.0);
        } else {
            assert!(bending_at_end.detail.contains("T形断面"));
            assert!(bending_at_end.ratio < 1.0);
        }
        for load in [
            MemberLoadSource::Selected(&terms),
            MemberLoadSource::RecordedSteelBeam(&terms),
            MemberLoadSource::Response(&terms),
            MemberLoadSource::Saved(&terms),
        ] {
            let saved = run_member_design_checks_from_saved_response(
                &model,
                &solved.result().member_forces,
                &[],
                &MemberDesignCheckOptions {
                    load,
                    ..options.clone()
                },
            )
            .unwrap();
            let mut at_end = saved
                .member_checks
                .iter()
                .filter(|(elem, xi, _)| *elem == ElemId(0) && (*xi - end).abs() < 1e-12);
            if matches!(load, MemberLoadSource::Saved(_)) {
                let bending = at_end
                    .find_map(|(_, _, outcome)| match outcome {
                        CheckOutcome::Checked(result) => result
                            .components
                            .iter()
                            .find(|c| c.kind == CheckKind::Bending),
                        CheckOutcome::Skipped { .. } => None,
                    })
                    .unwrap_or_else(|| panic!("{:?}", saved.member_checks));
                close(bending.ratio, bending_at_end.ratio);
            } else {
                assert!(at_end.any(|(_, _, outcome)| matches!(outcome,
                    CheckOutcome::Skipped {reason} if reason.contains("短期地震荷重を含むか確認できない")
                )), "{:?}", saved.member_checks);
            }
        }
    }
}

fn beam_with_slab_transition(opposite_sides: bool) -> sepika_core::model::Model {
    use sepika_core::dof::Dof6Mask;
    use sepika_core::ids::{
        FloorPlateAssignmentRegionId, MaterialId, NodeId, SectionId, SlabId, StoryId,
    };
    use sepika_core::model::{
        FloorPlateAssignmentRegion, FrameSectionUse, PlateAssignment, Slab, SlabPlate, Story,
        SupportBoundary, SupportMemberId,
    };

    let mut model = input::model(false);
    model.nodes[1].coord[0] = 6500.0;
    model.nodes[1].restraint = Dof6Mask::FIXED;
    model.elements[0].local_axis.ref_vector = [0.0, 0.0, 1.0];
    model.elements[0].rigid_zone.face_i = Some(250.0);
    model.elements[0].rigid_zone.face_j = Some(250.0);
    model.sections[0] = section(350.0, 600.0, 25.0, &[2], &[4, 4, 4]);
    let mut slab_section =
        SectionShape::RcSlab { thickness: 150.0 }.to_section(SectionId(1), "S1".into());
    slab_section.frame_use = Some(FrameSectionUse::Slab);
    slab_section.material = Some(MaterialId(0));
    model.sections.push(slab_section);
    model
        .stories
        .push(Story::new(StoryId(0), "2F".into(), Some(300.0), Some(0.0)));

    let mut middle = model.nodes[0].clone();
    middle.id = NodeId(2);
    middle.coord[0] = 3250.0;
    model.nodes.push(middle);
    for (index, (nodes, span, y)) in [
        ([NodeId(0), NodeId(2)], [0.0, 0.5], 2000.0),
        (
            [NodeId(2), NodeId(1)],
            [0.5, 1.0],
            if opposite_sides { -2000.0 } else { 2000.0 },
        ),
    ]
    .into_iter()
    .enumerate()
    {
        let [far_i, far_j] = nodes.map(|id| {
            let mut node = model.nodes[id.index()].clone();
            node.id = NodeId(model.nodes.len() as u32);
            node.coord[1] = y;
            let id = node.id;
            model.nodes.push(node);
            id
        });
        let mut boundary = vec![SupportBoundary {
            support: SupportMemberId::Primary(ElemId(0)),
            span,
        }];
        for corners in [[nodes[1], far_j], [far_j, far_i], [far_i, nodes[0]]] {
            let mut beam = model.elements[0].clone();
            beam.id = ElemId(model.elements.len() as u32);
            beam.nodes = corners.into_iter().collect();
            boundary.push(SupportBoundary {
                support: SupportMemberId::Primary(beam.id),
                span: [0.0, 1.0],
            });
            model.elements.push(beam);
        }
        let slab = SlabId(index as u32);
        model.slabs.push(Slab {
            id: slab,
            plate: SlabPlate {
                section: Some(SectionId(1)),
                ..Default::default()
            },
            reference_story: Some(StoryId(0)),
            vertical_eccentricity_mm: Some(0.0),
        });
        model
            .floor_assignment_regions
            .regions
            .push(FloorPlateAssignmentRegion {
                id: FloorPlateAssignmentRegionId(index as u32),
                boundary,
                assignment: PlateAssignment::Plate(slab),
            });
    }
    model
}

#[test]
fn slab_transition_does_not_combine_flanges_from_different_sections() {
    use sepika_core::model::PlateAssignment;
    let forces = [(
        ElemId(0),
        MemberForces {
            at: vec![
                (250.0 / 6500.0, [0.0, 0.0, 0.0, 0.0, 0.0, 400e6]),
                (0.5, [0.0, 800e3, 0.0, 0.0, 0.0, 400e6]),
            ],
        },
    )];
    let run = |model: &sepika_core::model::Model| {
        run_member_design_checks(model, &forces, &[], &MemberDesignCheckOptions::default())
            .unwrap()
            .member_checks
    };
    let check = run(&beam_with_slab_transition(true));
    // 片側だけでは349.970 kN·m。互いに届かない左右の床板を合成すると483.612 kN·mになる。
    assert!(
        check.iter().any(|(_, xi, outcome)| *xi == 0.5
            && matches!(outcome,
        CheckOutcome::Skipped {reason} if reason.contains("前後で床板が異なり"))),
        "{check:?}"
    );
    assert!(
        check.iter().any(|(_, xi, outcome)| *xi == 0.5
            && matches!(outcome,
        CheckOutcome::Checked(result) if result.components.iter().any(|c| c.kind == CheckKind::Shear
            && c.ratio > 1.0) && result.components.iter().all(|c| c.kind != CheckKind::Bending))),
        "{check:?}"
    );
    let mut model = beam_with_slab_transition(false);
    for assignment in [PlateAssignment::NoPlate, PlateAssignment::Unset] {
        model.floor_assignment_regions.regions[1].assignment = assignment;
        let check = run(&model);
        assert!(check.iter().any(|(_, xi, outcome)| *xi < 0.5 && matches!(outcome,
            CheckOutcome::Checked(result) if result.components.iter().any(|c| c.kind == CheckKind::Bending
                && c.detail.contains("T形断面") && c.ratio > 1.0))), "{check:?}");
    }
}

#[test]
fn 平行な鉄骨小梁が床板下面を支えるときだけ上フランジ側面までの内法で曲げと付着を検定する() {
    use sepika_core::ids::{MaterialId, SecondaryMemberId, SectionId};
    use sepika_core::model::{
        FrameSectionUse, SecondaryMember, SecondaryMemberAnchor, SecondaryMemberEnds,
        SupportMemberId,
    };
    let mut model = slab_input::beam_with_recorded_continuous_slab_rebar();
    let mut steel = material("SN400", MaterialCategory::Steel);
    steel.id = MaterialId(model.materials.len() as u32);
    let mut h = SectionShape::SteelH {
        height: 300.,
        width: 150.,
        web_thick: 6.5,
        flange_thick: 9.,
        root_r: None,
    }
    .to_section(SectionId(model.sections.len() as u32), "SB1".into());
    h.frame_use = Some(FrameSectionUse::Beam);
    h.material = Some(steel.id);
    model.materials.push(steel);
    let supports = [0., 6500.].map(|x| {
        let beam = model
            .elements
            .iter()
            .find(|e| {
                e.nodes
                    .iter()
                    .map(|&id| model.node(id).unwrap().coord)
                    .eq([[x, 0., 0.], [x, 2000., 0.]])
            })
            .unwrap();
        SecondaryMemberAnchor {
            support: SupportMemberId::Primary(beam.id),
            position: 0.5,
        }
    });
    let id = SecondaryMemberId(0);
    model.unassigned_beams.push(SecondaryMember {
        id,
        section: Some(h.id),
        ends: SecondaryMemberEnds::Supported(supports),
        ..Default::default()
    });
    model.sections.push(h);
    let girder = SupportMemberId::Primary(ElemId(0));
    let region = model
        .floor_assignment_regions
        .regions
        .iter_mut()
        .find(|r| r.boundary.iter().any(|e| e.support == girder))
        .unwrap();
    for edge in &mut region.boundary {
        if supports.iter().any(|s| s.support == edge.support) {
            edge.span = edge.span.map(|v| v * 0.5);
        } else if edge.support != girder {
            edge.support = SupportMemberId::Secondary(id);
        }
    }
    let forces = [(
        ElemId(0),
        MemberForces {
            at: vec![(0.5, [0., 10000., 0., 0., 0., 20e6])],
        },
    )];
    for dz in [[0., 0.], [-1., -1.], [1., 1.], [0., -1.]] {
        model.unassigned_beams[0].end_offsets_mm = dz.map(|z| [0., 0., z]);
        let checks = run_member_design_checks(&model, &forces, &[], &Default::default())
            .unwrap()
            .member_checks;
        let components: Vec<_> = checks
            .iter()
            .filter_map(|(_, _, row)| match row {
                CheckOutcome::Checked(r) => Some(&r.components),
                _ => None,
            })
            .flatten()
            .collect();
        if dz == [0., 0.] {
            // 芯間1000、梁幅350、フランジ幅150より内法750 mm。連続梁のスパンは6500 mm。
            assert!(
                components
                    .iter()
                    .any(|c| c.kind == CheckKind::Bending
                        && c.detail.contains("有効幅の和=323.1 mm")),
                "{checks:?}"
            );
            assert!(
                components.iter().any(|c| c.kind == CheckKind::Bond),
                "{checks:?}"
            );
        } else {
            assert!(
                checks
                    .iter()
                    .any(|(_, _, row)| matches!(row, CheckOutcome::Skipped { reason }
                if reason.contains("上フランジ上面と床板下面"))),
                "{checks:?}"
            );
            assert!(components
                .iter()
                .all(|c| !matches!(c.kind, CheckKind::Bending | CheckKind::Bond)));
        }
    }
}

#[test]
fn an_opposing_beam_separated_from_the_slab_cannot_define_t_section_width() {
    use sepika_element::frame::beam::{rc_girder_gross_inertia, stiffness_breakdown};

    let mut model = slab_input::beam_with_recorded_continuous_slab_rebar();
    let opposite = model
        .elements
        .iter()
        .position(|elem| {
            elem.nodes
                .iter()
                .map(|&id| model.node(id).unwrap().coord)
                .eq([[0.0, 2000.0, 0.0], [6500.0, 2000.0, 0.0]])
        })
        .unwrap();
    let slab_factor =
        |m: &sepika_core::model::Model| stiffness_breakdown(m, &m.elements[0]).unwrap().slab;
    assert_eq!(slab_factor(&model), 1.0);
    model
        .girder_slabs
        .push(sepika_core::model::GirderSlabSetting {
            bending_factor: None,
            elem: ElemId(0),
            sides: Some(sepika_core::model::SlabAttachment::OneSide),
            perimeter: Default::default(),
        });
    assert_eq!(slab_factor(&model), 1.5);
    assert!(rc_girder_gross_inertia(&model, &model.elements[0], 350.0, 600.0).is_ok());
    for (offset_mm, expected_reason) in [
        ([0.0, 0.0, -500.0], "対向梁と床板の取付き高さ"),
        ([0.0, 500.0, 0.0], "対向梁側面またはスラブ自由縁までの幅"),
        ([500.0, 0.0, 0.0], "対向梁側面またはスラブ自由縁までの幅"),
    ] {
        model.elements[opposite].end_offsets_mm = [offset_mm; 2];
        let report = run_member_design_checks(
            &model,
            &[(
                ElemId(0),
                MemberForces {
                    at: vec![(0.5, [0.0, 800e3, 0.0, 0.0, 0.0, 400e6])],
                },
            )],
            &[],
            &MemberDesignCheckOptions::default(),
        )
        .unwrap();
        assert!(report.member_checks.iter().any(|(id, xi, outcome)| {
            *id == ElemId(0) && *xi == 0.5
                && matches!(outcome, CheckOutcome::Skipped { reason } if reason.contains(expected_reason))
        }), "{offset_mm:?}: {:?}", report.member_checks);
        if offset_mm[2] == 0.0 {
            assert!(matches!(
                rc_girder_gross_inertia(&model, &model.elements[0], 350.0, 600.0),
                Err(reason) if reason.contains("対向大梁の幅を確認できません")
            ));
        }
        assert_eq!(slab_factor(&model), 1.5);
    }
}

#[test]
fn a_cross_girder_with_retained_torsion_does_not_confirm_pin_supported_effective_width() {
    use sepika_core::dof::Dof6Mask;
    use sepika_core::model::GirderTorsionMode;

    let mut model = beam_with_slab_transition(false);
    model.girder_torsion = GirderTorsionMode::Keep;
    for node in model.nodes.iter_mut().take(2) {
        node.restraint = Dof6Mask::PINNED;
    }
    let end = 250.0 / 6500.0;
    let report = run_member_design_checks(
        &model,
        &[(
            ElemId(0),
            MemberForces {
                at: vec![(end, [0.0, 0.0, 0.0, 0.0, 0.0, 400e6])],
            },
        )],
        &[],
        &MemberDesignCheckOptions::default(),
    )
    .unwrap();
    assert!(
        report
            .member_checks
            .iter()
            .any(|(elem, xi, outcome)| *elem == ElemId(0)
                && (*xi - end).abs() < 1e-12
                && matches!(outcome,
            CheckOutcome::Skipped {reason} if reason.contains("有効幅を定める支持条件"))),
        "{:?}",
        report.member_checks
    );
}

#[test]
fn identified_slab_with_missing_dimensions_holds_bending_and_keeps_shear_failure() {
    let mut model = slab_input::beam_with_recorded_continuous_slab_rebar();
    for slab in &mut model.slabs {
        slab.plate.section = None;
    }
    let report = run_member_design_checks(
        &model,
        &[(
            ElemId(0),
            MemberForces {
                at: vec![(0.5, [0.0, 700e3, 0.0, 0.0, 0.0, 100e6])],
            },
        )],
        &[],
        &MemberDesignCheckOptions::default(),
    )
    .unwrap();
    assert!(
        report
            .member_checks
            .iter()
            .any(|(_, xi, outcome)| *xi == 0.5
                && matches!(outcome, CheckOutcome::Skipped { reason }
            if reason.contains("T形梁") && reason.contains("実厚"))),
        "{:?}",
        report.member_checks
    );
    assert!(
        report
            .member_checks
            .iter()
            .any(|(_, xi, outcome)| *xi == 0.5
                && matches!(outcome, CheckOutcome::Checked(result)
            if result.components.iter().any(|c| c.kind == CheckKind::Shear && c.ratio > 1.0)
            && result.components.iter().all(|c| c.kind != CheckKind::Bending))),
        "{:?}",
        report.member_checks
    );
}

#[test]
fn singly_reinforced_beams_require_steel_on_the_tension_side() {
    // 単筋の独立釣合いは中立軸128.564449 mm、コンクリート支配のMA 31.838367 kN·m。
    for negative in [false, true] {
        let (top, bottom): (&[u32], &[u32]) = if negative { (&[3], &[]) } else { (&[], &[3]) };
        let case = Case {
            name: "singly_reinforced",
            top,
            bottom,
            negative,
            main_dia_mm: 19.0,
            width_mm: 250.0,
            depth_mm: 350.0,
            ma_t: 46_484_802.237_124_13,
            expected: [[0.0; 3]; 3],
        };
        check_capacity(
            &bending(beam_check(&case, 0.0, false, 45e6, 0.0)),
            45e6,
            45_288_369.353_398_11,
            Some(31_838_366.621_351_764),
        );
        let opposite = Case {
            negative: !negative,
            ..case
        };
        for (pos, slab) in [(0.0, false), (0.5, true)] {
            assert!(matches!(beam_check(&opposite, pos, slab, 45e6, 0.0),
                CheckOutcome::Skipped { reason } if reason.contains("引張側の主筋がありません")));
        }
    }
}

#[test]
fn singly_reinforced_beam_with_tension_layers_crossing_the_neutral_axis_uses_layer_stress() {
    // 引張縁側の最内段は圧縮縁から174 mmで、中立軸176.287143 mmより圧縮側になる。
    let case = Case {
        name: "tension_layers_cross_neutral_axis",
        top: &[],
        bottom: &[2, 2],
        negative: false,
        main_dia_mm: 41.0,
        width_mm: 250.0,
        depth_mm: 347.0,
        ma_t: 0.0,
        expected: [[0.0; 3]; 3],
    };
    let check = bending(beam_check(&case, 0.0, false, 45e6, 0.0));
    assert!(check.detail.contains("段別応力度"));
    check_capacity(
        &check,
        45e6,
        110_848_991.529_932_98,
        Some(38_777_623.071_436_23),
    );
}

#[test]
fn without_bending_demand_asymmetric_beam_retains_shear_check_without_capacity() {
    let CheckOutcome::Checked(result) = beam_check(&CASES[0], 0.0, false, 0.0, 20_000.0) else {
        panic!("零曲げはせん断検定を妨げない")
    };
    assert!(result
        .components
        .iter()
        .any(|c| c.kind == CheckKind::Shear && c.ratio > 0.0));
    let bending = result
        .components
        .iter()
        .find(|c| c.kind == CheckKind::Bending)
        .unwrap();
    assert_eq!(bending.ratio, 0.0);
    assert!(!bending.detail.contains("MA"));
}

#[test]
fn common_member_check_runner_checks_asymmetric_sections_with_zero_bending_at_one_end() {
    let model = input::model(true);
    let forces = MemberForces {
        at: vec![
            (0.0, [0.0, 20_000.0, 0.0, 0.0, 0.0, 45e6]),
            (0.5, [0.0, 20_000.0, 0.0, 0.0, 0.0, 45e6]),
            (1.0, [0.0, 20_000.0, 0.0, 0.0, 0.0, 0.0]),
        ],
    };
    let report = run_member_design_checks(
        &model,
        &[(ElemId(0), forces)],
        &[],
        &MemberDesignCheckOptions::default(),
    )
    .unwrap();
    for (pos, expected) in [
        (0.0, 45e6 / CASES[0].expected[2][2]),
        (0.5, 45e6 / CASES[0].expected[2][2]),
        (1.0, 0.0),
    ] {
        let result = report
            .member_checks
            .iter()
            .find_map(|(_, xi, outcome)| match outcome {
                CheckOutcome::Checked(result)
                    if *xi == pos
                        && result
                            .components
                            .iter()
                            .any(|c| c.kind == CheckKind::Bending) =>
                {
                    Some(result)
                }
                _ => None,
            })
            .unwrap();
        let bending = result
            .components
            .iter()
            .find(|c| c.kind == CheckKind::Bending)
            .unwrap();
        close(bending.ratio, expected);
        assert!(result
            .components
            .iter()
            .any(|c| c.kind == CheckKind::Shear && c.ratio > 0.0));
    }
}

#[test]
fn common_member_check_retains_independent_bending_and_shear_results() {
    let mut model = input::model(true);
    let Some(SectionShape::RcBeamRect { rebar, .. }) = model.sections[0].shape.as_mut() else {
        unreachable!()
    };
    rebar.stirrup.pitch = 350.0;
    let at = [0.0, 0.5, 1.0];
    let forces = [(
        ElemId(0),
        MemberForces {
            at: at
                .map(|pos| (pos, [0.0, 150_000.0, 0.0, 0.0, 0.0, 45e6]))
                .to_vec(),
        },
    )];
    let gravity = [(
        ElemId(0),
        MemberForces {
            at: at
                .map(|pos| (pos, [0.0, -20_000.0, 0.0, 0.0, 0.0, 0.0]))
                .to_vec(),
        },
    )];
    let other_member_gravity = [(ElemId(1), gravity[0].1.clone())];
    let other_station_gravity = [(
        ElemId(0),
        MemberForces {
            at: vec![(0.2, [0.0; 6])],
        },
    )];
    let q0 = HashMap::from([(ElemId(0), 20_000.0)]);
    for (term, method, long, q0, expected, reference_reason) in [
        (
            LoadTerm::Long,
            QdMethod::Min,
            None,
            None,
            Some(1.643_190_723),
            None,
        ),
        (
            LoadTerm::Short,
            QdMethod::Qd2,
            None,
            None,
            Some(1.095_460_482),
            None,
        ),
        (
            LoadTerm::Short,
            QdMethod::Qd2,
            Some(gravity.as_slice()),
            None,
            Some(1.716_221_422),
            None,
        ),
        (
            LoadTerm::Short,
            QdMethod::Qd1,
            Some(gravity.as_slice()),
            Some(&q0),
            None,
            None,
        ),
        (
            LoadTerm::Short,
            QdMethod::Min,
            Some(gravity.as_slice()),
            Some(&q0),
            None,
            None,
        ),
        (
            LoadTerm::Short,
            QdMethod::Qd2,
            Some(other_member_gravity.as_slice()),
            None,
            None,
            Some("重力参照"),
        ),
        (
            LoadTerm::Short,
            QdMethod::Qd2,
            Some(other_station_gravity.as_slice()),
            None,
            None,
            Some("重力参照"),
        ),
        (
            LoadTerm::Short,
            QdMethod::Qd1,
            Some(gravity.as_slice()),
            None,
            None,
            Some("Q0"),
        ),
        (
            LoadTerm::Short,
            QdMethod::Min,
            Some(gravity.as_slice()),
            None,
            None,
            Some("Q0"),
        ),
    ] {
        let report = run_member_design_checks(
            &model,
            &forces,
            &[],
            &MemberDesignCheckOptions {
                term,
                qd_method: method,
                long_member_forces: long,
                q_simple_by_elem: q0,
                rc_damage_control: false,
                ..Default::default()
            },
        )
        .unwrap();
        for pos in at {
            let mut components = vec![];
            let mut reasons = vec![];
            for (_, _, outcome) in report.member_checks.iter().filter(|(_, p, _)| *p == pos) {
                match outcome {
                    CheckOutcome::Checked(result) => components.extend(&result.components),
                    CheckOutcome::Skipped { reason } => reasons.push(reason),
                }
            }
            if let Some(reference) = reference_reason {
                assert!(
                    reasons.iter().any(|reason| reason.contains(reference)),
                    "{reasons:?}"
                );
            }
            let expected_bend = match term {
                LoadTerm::Long => 45e6 / CASES[0].expected[2][2],
                LoadTerm::Short => 0.603_282_727_068_874_6,
            };
            if expected.is_some() || term == LoadTerm::Long {
                let bending = components
                    .iter()
                    .find(|component| component.kind == CheckKind::Bending);
                assert!(
                    bending.is_some_and(|component| (component.ratio - expected_bend).abs() < 1e-8),
                    "{term:?} {method:?} {pos}: {components:?} {reasons:?}"
                );
            }
            if let Some(shear) = expected {
                assert!(
                    components
                        .iter()
                        .any(|component| component.kind == CheckKind::Shear
                            && (component.ratio - shear).abs() < 1e-8),
                    "{components:?}"
                );
            }
            if pos == 0.5 {
                assert!(
                    components
                        .iter()
                        .any(|component| component.kind == CheckKind::Provision
                            && component.ratio > 1.0
                            && component.detail.contains("350.0 mm")),
                    "{components:?}"
                );
            }
        }
    }
}

#[test]
fn direct_beam_check_reports_bending_and_reference_issues() {
    let model = input::model(true);
    let section = &model.sections[0];
    let concrete = &model.materials[0];
    let rebar = &model.materials[1];
    let forces = MemberForcesAt::from_local(0.5, [0.0, 150_000.0, 0.0, 10.0, 0.0, 300e6]).unwrap();
    let mut ctx = DesignCtx {
        length: 3000.0,
        clear_length: Some(3000.0),
        term: LoadTerm::Short,
        rebar_material: Some(rebar.clone()),
        shear_rebar_material: Some(rebar.clone()),
        rc_damage_control: false,
        seismic_qd: Some(SeismicQd {
            method: QdMethod::Min,
            long_at: vec![(0.5, [Some(0.0); 6])],
            n_factor: 1.5,
            n_mechanism: 1.0,
            clear_length: 3000.0,
            q_simple: None,
        }),
        ..Default::default()
    };
    let outcomes = RcDesign
        .check_outcomes(&forces, section, concrete, &ctx)
        .collect::<Vec<_>>();
    assert!(
        outcomes.iter().any(|outcome| matches!(outcome,
        CheckOutcome::Skipped{reason} if reason.contains("Q0"))),
        "{outcomes:?}"
    );
    assert!(
        outcomes.iter().any(|outcome| matches!(outcome,
        CheckOutcome::Checked(result) if result.components.iter().any(|c|
            c.kind == CheckKind::Bending && c.ratio > 1.0))),
        "{outcomes:?}"
    );
    for (mz, length) in [(f64::NAN, 3000.0), (f64::INFINITY, 3000.0)] {
        let mut values = forces.components();
        values[5] = mz.is_finite().then_some(mz);
        let forces = MemberForcesAt::from_components(0.5, values).unwrap();
        ctx.length = length;
        let outcome = RcDesign.check(&forces, section, concrete, &ctx);
        assert!(
            matches!(outcome, CheckOutcome::Skipped { .. }),
            "{outcome:?}"
        );
    }
}

#[test]
fn direct_beam_check_does_not_infer_shear_failure_without_tension_bars() {
    let model = input::model(true);
    let section = section(250.0, 350.0, 19.0, &[3], &[]);
    let concrete = &model.materials[0];
    let rebar = &model.materials[1];
    let forces = MemberForcesAt::from_local(0.0, [0.0, 1e6, 0.0, 0.0, 0.0, 45e6]).unwrap();
    let ctx = DesignCtx {
        length: 3000.0,
        clear_length: Some(3000.0),
        rebar_material: Some(rebar.clone()),
        shear_rebar_material: Some(rebar.clone()),
        ..Default::default()
    };
    let outcome = RcDesign.check(&forces, &section, concrete, &ctx);
    assert!(
        matches!(&outcome, CheckOutcome::Skipped { reason } if reason.contains("引張側の主筋がありません")),
        "{outcome:?}"
    );
}

#[test]
fn common_member_check_with_invalid_stirrup_spacing_keeps_independent_long_term_failures() {
    let mut model = input::model(true);
    let forces = [(
        ElemId(0),
        MemberForces {
            at: vec![(0.5, [0.0, 300_000.0, 0.0, 0.0, 0.0, 300e6])],
        },
    )];
    for pitch in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        let Some(SectionShape::RcBeamRect { rebar, .. }) = model.sections[0].shape.as_mut() else {
            unreachable!()
        };
        rebar.stirrup.pitch = pitch;
        for term in [LoadTerm::Long, LoadTerm::Short] {
            let report = run_member_design_checks(
                &model,
                &forces,
                &[],
                &MemberDesignCheckOptions {
                    term,
                    ..Default::default()
                },
            )
            .unwrap();
            let (unrated, checked): (Vec<_>, Vec<_>) = report
                .member_checks
                .iter()
                .map(|(_, _, outcome)| outcome)
                .partition(|outcome| matches!(outcome, CheckOutcome::Skipped { .. }));
            assert!(
                unrated.iter().any(|outcome| matches!(outcome,
                    CheckOutcome::Skipped { reason } if reason.contains("あばら筋間隔が非有限"))),
                "{unrated:?}"
            );
            if term == LoadTerm::Long {
                assert!(
                    matches!(checked.as_slice(),
                    [CheckOutcome::Checked(result)] if
                        result.components.iter().any(|c| c.kind == CheckKind::Shear && c.ratio > 1.0)
                        && result.components.iter().any(|c| c.kind == CheckKind::Bond && c.ratio > 1.0)
                        && result.components.iter().any(|c| c.kind == CheckKind::Bending && c.ratio > 1.0)),
                    "{checked:?}"
                );
            } else {
                assert!(
                    matches!(checked.as_slice(),
                    [CheckOutcome::Checked(result)] if result.components.iter().map(|c|c.kind).eq([CheckKind::Bending,CheckKind::FlexuralBond])
                        && result.components.iter().all(|c|c.ratio>1.)),
                    "{checked:?}"
                );
            }
        }
    }
}

const NONFINITE_STIRRUP_PITCHES: [f64; 3] = [f64::NAN, f64::INFINITY, f64::NEG_INFINITY];

fn symmetric_beam_outcomes(
    pitch_mm: f64,
    legs: u32,
    mz_nmm: f64,
    qy_n: f64,
    options: &MemberDesignCheckOptions<'_>,
) -> Vec<CheckOutcome> {
    let mut model = input::model(false);
    model.nodes[1].restraint = sepika_core::dof::Dof6Mask::FIXED;
    model.elements[0].rigid_zone.face_i = Some(0.0);
    model.elements[0].rigid_zone.face_j = Some(0.0);
    let Some(SectionShape::RcBeamRect { rebar, .. }) = model.sections[0].shape.as_mut() else {
        unreachable!()
    };
    rebar.stirrup.pitch = pitch_mm;
    rebar.stirrup.legs = legs;
    let report = run_member_design_checks(
        &model,
        &[(
            ElemId(0),
            MemberForces {
                at: vec![(0.5, [0.0, qy_n, 0.0, 0.0, 0.0, mz_nmm])],
            },
        )],
        &[],
        options,
    )
    .unwrap();
    report
        .member_checks
        .into_iter()
        .map(|(member, pos, outcome)| {
            assert_eq!(member, ElemId(0));
            assert_eq!(pos, 0.5);
            outcome
        })
        .filter(|outcome| {
            !matches!(outcome,
            CheckOutcome::Skipped { reason } if reason.starts_with("RC梁の構造規定")
                || reason.starts_with("RC梁の長期の最小引張鉄筋量"))
        })
        .collect()
}

fn assert_components(components: &[CheckComponent], expected: &[(CheckKind, f64)]) {
    assert_eq!(components.len(), expected.len(), "{components:?}");
    for (component, &(kind, ratio)) in components.iter().zip(expected) {
        assert_eq!(component.kind, kind);
        assert!((component.ratio - ratio).abs() < 1e-8, "{component:?}");
    }
}

#[test]
fn verified_saved_beam_section_only_requires_components_used_by_each_check() {
    let mut model = input::model(false);
    model.elements[0].rigid_zone.face_i = Some(0.0);
    model.elements[0].rigid_zone.face_j = Some(0.0);
    let terms = [(sepika_core::ids::LoadCaseId(0), 1.0)];
    let options = MemberDesignCheckOptions {
        term: LoadTerm::Short,
        load: MemberLoadSource::Response(&terms),
        ..Default::default()
    };
    let run = |forces| {
        sepika_design_jp::run_member_design_checks_from_saved_response(
            &model,
            &[(
                ElemId(0),
                MemberForces {
                    at: vec![
                        (0.0, [f64::NAN, 20_000.0, 0.0, 0.0, 0.0, 90e6]),
                        (0.5, forces),
                        (1.0, [f64::NAN, 20_000.0, 0.0, 0.0, 0.0, 150e6]),
                    ],
                },
            )],
            &[],
            &options,
        )
        .unwrap()
        .member_checks
        .into_iter()
        .filter_map(|(_, pos, outcome)| {
            (pos == 0.5
                && !matches!(&outcome,
            CheckOutcome::Skipped { reason } if reason.starts_with("RC梁の構造規定")))
            .then_some(outcome)
        })
        .collect::<Vec<_>>()
    };
    let reference = run([0.0, 20_000.0, 0.0, 0.0, 0.0, 120e6]);
    let missing_axial = run([f64::NAN, 20_000.0, 0.0, 0.0, 0.0, 120e6]);
    let [CheckOutcome::Checked(actual)] = missing_axial.as_slice() else {
        panic!("{missing_axial:?}");
    };
    let [CheckOutcome::Checked(expected)] = reference.as_slice() else {
        panic!("{reference:?}");
    };
    assert_eq!(actual.components.len(), expected.components.len());
    for (a, b) in actual.components.iter().zip(&expected.components) {
        assert_eq!((a.kind, a.ratio), (b.kind, b.ratio));
        let a = a.section.as_ref().unwrap();
        let b = b.section.as_ref().unwrap();
        assert_eq!(a.forces[0], None);
        assert_eq!(b.forces[0], Some(0.0));
        assert_eq!(a.forces[1..], b.forces[1..]);
        assert_eq!(a.comparison, b.comparison);
    }

    let partial = run([0.0, f64::NAN, 0.0, 0.0, 0.0, 120e6]);
    let [CheckOutcome::Checked(result), CheckOutcome::Skipped { reason }] = partial.as_slice()
    else {
        panic!("{partial:?}");
    };
    assert!(reason.contains("Qy") && reason.contains("欠落"), "{reason}");
    assert!(result
        .components
        .iter()
        .any(|c| c.kind == CheckKind::Bending && c.ratio > 1.0));
    assert!(!result.components.iter().any(|c| c.kind == CheckKind::Shear));
}

#[test]
fn symmetric_beam_with_nonfinite_stirrup_spacing_is_unchecked_with_only_independent_ng() {
    let options = MemberDesignCheckOptions {
        term: LoadTerm::Short,
        rc_damage_control: true,
        ..Default::default()
    };

    // 強軸許容曲げ 74.591892 kN·m、許容せん断 139.730012 kN（間隔100 mm）／92.778438 kN（0 mm）。
    for (pitch_mm, shear, bond) in [
        (100.0, 1.431_331_730, 0.135_755_538),
        (0.0, 2.155_673_294, 0.135_755_538),
    ] {
        let outcomes = symmetric_beam_outcomes(pitch_mm, 2, 45e6, 200_000.0, &options);
        let [CheckOutcome::Checked(result)] = outcomes.as_slice() else {
            panic!("{pitch_mm}: {outcomes:?}")
        };
        assert_components(
            &result.components,
            &[
                (CheckKind::Bending, 0.603_282_727),
                (CheckKind::Shear, shear),
                (CheckKind::FlexuralBond, 1.268083462),
                (CheckKind::Bond, bond),
            ],
        );
    }

    for pitch_mm in NONFINITE_STIRRUP_PITCHES {
        let outcomes = symmetric_beam_outcomes(pitch_mm, 2, 45e6, 200_000.0, &options);
        assert!(
            matches!(outcomes.as_slice(), [CheckOutcome::Checked(ng),CheckOutcome::Skipped { reason }]
                if reason.contains("あばら筋間隔が非有限") && ng.components.len()==1 && ng.components[0].kind==CheckKind::FlexuralBond && ng.components[0].ratio>1.),
            "{pitch_mm}: {outcomes:?}"
        );
        let outcomes = symmetric_beam_outcomes(pitch_mm, 2, 300e6, 300_000.0, &options);
        let [CheckOutcome::Checked(ng), CheckOutcome::Skipped { reason }] = outcomes.as_slice()
        else {
            panic!("{pitch_mm}: {outcomes:?}")
        };
        assert!(reason.contains("あばら筋間隔が非有限"), "{reason}");
        assert!(!ng.ok() && !ng.detail.contains("あばら間隔"), "{ng:?}");
        assert_components(
            &ng.components,
            &[
                (CheckKind::Bending, 4.021_884_847),
                (CheckKind::FlexuralBond, 1.902125193),
            ],
        );
    }
}

#[test]
fn symmetric_beam_with_nonfinite_stirrup_spacing_keeps_an_independent_average_bond_failure() {
    for term in [LoadTerm::Long, LoadTerm::Short] {
        let options = MemberDesignCheckOptions {
            term,
            ..Default::default()
        };
        let baseline = symmetric_beam_outcomes(100.0, 2, 900e6, 300_000.0, &options);
        let bond = |outcomes: &[CheckOutcome]| {
            outcomes
                .iter()
                .find_map(|outcome| match outcome {
                    CheckOutcome::Checked(result) => result
                        .components
                        .iter()
                        .find(|c| c.kind == CheckKind::Bond)
                        .cloned(),
                    CheckOutcome::Skipped { .. } => None,
                })
                .expect("平均付着の不適合")
        };
        let expected = bond(&baseline);
        assert!(expected.ratio > 1.0);
        for pitch_mm in NONFINITE_STIRRUP_PITCHES {
            let outcomes = symmetric_beam_outcomes(pitch_mm, 2, 900e6, 300_000.0, &options);
            assert_eq!(bond(&outcomes), expected);
            assert!(outcomes
                .iter()
                .any(|outcome| matches!(outcome, CheckOutcome::Skipped { reason }
                if reason.contains("あばら筋間隔が非有限"))));
        }
    }
}

#[test]
fn symmetric_beam_without_stirrups_retains_concrete_shear_and_average_bond() {
    let options = MemberDesignCheckOptions {
        term: LoadTerm::Short,
        rc_damage_control: true,
        ..Default::default()
    };
    for pitch_mm in [100.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        let outcomes = symmetric_beam_outcomes(pitch_mm, 0, 450e6, 300_000.0, &options);
        let result = match (pitch_mm.is_finite(), outcomes.as_slice()) {
            (true, [CheckOutcome::Checked(result)]) => result,
            (false, [CheckOutcome::Checked(result), CheckOutcome::Skipped { reason }])
                if reason.contains("あばら筋間隔が非有限") =>
            {
                result
            }
            _ => panic!("{pitch_mm}: {outcomes:?}"),
        };
        assert!(!result.ok(), "{result:?}");
        let independent = result
            .components
            .iter()
            .filter(|c| c.kind != CheckKind::Provision)
            .cloned()
            .collect::<Vec<_>>();
        assert_components(
            &independent,
            &[
                (CheckKind::Bending, 6.032_827_271),
                (CheckKind::Shear, 6.467_019_883),
                (CheckKind::FlexuralBond, 1.902125193),
                (CheckKind::Bond, 1.357_555_376),
            ],
        );
    }
}

#[test]
fn direct_zero_bending_beam_reports_unavailable_shear_instead_of_a_pass() {
    let model = input::model(true);
    let section = section(250.0, 350.0, 19.0, &[3], &[]);
    let concrete = &model.materials[0];
    let rebar = &model.materials[1];
    let mut ctx = DesignCtx {
        length: 3000.0,
        clear_length: Some(3000.0),
        rebar_material: Some(rebar.clone()),
        shear_rebar_material: Some(rebar.clone()),
        ..Default::default()
    };
    for (qy, reason) in [
        (None, "解析せん断力Qyが欠落"),
        (Some(1e6), "引張側に主筋がなく"),
    ] {
        let forces = MemberForcesAt::from_components(
            0.0,
            [Some(0.0), qy, Some(0.0), Some(0.0), Some(0.0), Some(0.0)],
        )
        .unwrap();
        let outcome = RcDesign.check(&forces, &section, concrete, &ctx);
        assert!(
            matches!(&outcome, CheckOutcome::Skipped { reason: actual } if actual.contains(reason)),
            "{outcome:?}"
        );
    }

    let zero = MemberForcesAt::from_local(0.0, [0.0; 6]).unwrap();
    assert!(matches!(RcDesign.check(&zero, &section, concrete, &ctx),
        CheckOutcome::Checked(result) if result.ok()));
    ctx.term = LoadTerm::Short;
    ctx.rc_damage_control = false;
    ctx.seismic_qd = Some(SeismicQd {
        method: QdMethod::Qd2,
        long_at: vec![(
            0.0,
            [
                Some(0.0),
                Some(-20_000.0),
                Some(0.0),
                Some(0.0),
                Some(0.0),
                Some(0.0),
            ],
        )],
        n_factor: 1.5,
        n_mechanism: 1.0,
        clear_length: 3000.0,
        q_simple: None,
    });
    assert!(matches!(RcDesign.check(&zero, &section, concrete, &ctx),
        CheckOutcome::Skipped { reason } if reason.contains("引張側に主筋がなく")));
}

#[test]
fn round_main_rebar_is_out_of_scope_for_both_terms() {
    let mut model = input::model(false);
    model.nodes[1].coord[0] = 1500.0;
    model.nodes[1].restraint = sepika_core::dof::Dof6Mask::FIXED;
    model.elements[0].rigid_zone.face_i = Some(250.0);
    model.elements[0].rigid_zone.face_j = Some(250.0);
    model.sections[0] = section(400.0, 600.0, 20.0, &[4], &[4]);
    let mut main = material("SD295", MaterialCategory::Rebar);
    main.id = sepika_core::ids::MaterialId(2);
    model.sections[0].rebar_material = Some(main.id);
    model.materials.push(main);

    let face_i = 250.0 / 1500.0;
    for (term, mz, qy) in [
        (LoadTerm::Long, 90e6, 240_000.0),
        (LoadTerm::Short, 136e6, 240_000.0),
    ] {
        let options = MemberDesignCheckOptions {
            term,
            rc_damage_control: true,
            ..Default::default()
        };
        let outcomes = |model: &sepika_core::model::Model, mz, qy| {
            run_member_design_checks(
                model,
                &[(
                    ElemId(0),
                    MemberForces {
                        at: vec![(face_i, [0.0, qy, 0.0, 0.0, 0.0, mz])],
                    },
                )],
                &[],
                &options,
            )
            .unwrap()
            .member_checks
            .into_iter()
            .filter_map(|(_, pos, outcome)| (pos == face_i).then_some(outcome))
            .collect::<Vec<_>>()
        };
        for grade in ["SR235", "SR295"] {
            model.materials[2].name = grade.into();
            model.materials[2].fy = Some(if grade == "SR295" { 295.0 } else { 235.0 });
            let reference = outcomes(&model, mz, qy);
            assert!(
                matches!(reference.as_slice(), [CheckOutcome::Skipped{reason}] if reason.contains(grade) && reason.contains("対象外")),
                "{reference:?}"
            );
        }

        let mut deformed = model.clone();
        deformed.sections[0].rebar_material = Some(deformed.materials[1].id);
        let control = outcomes(&deformed, mz, qy);
        assert!(
            matches!(control.as_slice(), [CheckOutcome::Checked(result)]
             if result.components.iter().any(|c| c.kind == CheckKind::Bond && c.ratio > 0.0)),
            "{term:?}: {control:?}"
        );
    }
}
