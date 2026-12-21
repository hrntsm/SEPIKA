use super::*;
use sepika_design_jp::secondary::{
    holding_capacity::MemberRank, rc_column_ds::*, rc_column_shape::ColumnRankWalls,
};
use sepika_solver::statics::linear::{superpose_static, StaticOnce};

#[test]
fn 正加力の柱44件で終局せん断耐力とfd要因を分離する() {
    let m = prepared_rc_check_model();
    let [dl, ll, ex, ey] = [DL_CASE_NAME, LL_FRAME_CASE_NAME, EX_CASE_NAME, EY_CASE_NAME]
        .map(|name| m.load_cases.iter().find(|c| c.name == name).unwrap().id);
    let [g, p, x, y] = [dl, ll, ex, ey].map(|id| linear_static_once(&m, id).unwrap());
    let gravity = superpose_static(&[(&g, 1.), (&p, 1.)]).unwrap();
    let walls = ColumnRankWalls::new(&m);
    let adj = sepika_core::adjacency::NodeAdjacency::primary_frame(&m);
    // 計算書 pp.30–44。節点、方向、NL+NC、最大|M|、Q、QC、破壊step（0は記号なし）、余裕度、両端ヒンジ、同一応力での付式・照合式の手計算。kN・kN·m。
    let cases = [
        (0, 0, 34., 286., 213., 457., 0, 2.150, false, 489.7, 489.7),
        (0, 1, 1., 362., 247., 472., 0, 1.912, false, 483.2, 483.2),
        (1, 0, 366., 338., 162., 463., 0, 2.852, false, 481.5, 481.5),
        (1, 1, 540., 597., 479., 514., 0, 1.072, false, 575.0, 575.0),
        (2, 0, 31., 288., 214., 457., 0, 2.131, false, 488.9, 488.9),
        (2, 1, 636., 527., 320., 503., 0, 1.572, false, 515.3, 515.3),
        (3, 0, 415., 437., 342., 482., 0, 1.409, true, 530.0, 530.0),
        (3, 1, 238., 212., 128., 480., 0, 3.737, false, 495.1, 495.1),
        (4, 0, 662., 430., 256., 496., 0, 1.934, true, 504.5, 504.5),
        (4, 1, 642., 427., 262., 501., 0, 1.910, true, 502.9, 502.9),
        (5, 0, 440., 445., 349., 479., 0, 1.374, true, 532.4, 532.4),
        (5, 1, 618., 551., 254., 532., 0, 2.099, false, 524.5, 524.5),
        (6, 0, 281., 412., 318., 477., 0, 1.497, true, 516.5, 516.5),
        (6, 1, 222., 354., 171., 477., 0, 2.799, false, 493.8, 493.8),
        (7, 1, 173., 590., 506., 508., 59, 1.005, false, 576.2, 576.2),
        (8, 0, -262., 309., 498., 482., 34, 0.969, true, 436.3, 509.0),
        (8, 1, 1093., 728., 450., 541., 0, 1.203, false, 561.4, 561.4),
        (9, 0, 775., 491., 291., 496., 0, 1.706, false, 513.3, 513.3),
        (9, 1, -13., 353., 241., 469., 0, 1.943, false, 345.2, 386.0),
        (10, 1, 144., 518., 427., 492., 0, 1.152, true, 412.5, 463.6),
        (
            11, 0, 1430., 453., 504., 480., 33, 0.953, false, 539.6, 591.3,
        ),
        (11, 1, 970., 586., 353., 530., 0, 1.503, false, 515.3, 569.0),
        (13, 0, 35., 184., 56., 444., 0, 7.976, false, 455.8, 455.8),
        (13, 1, 44., 201., 67., 428., 0, 6.400, false, 469.4, 469.4),
        (14, 0, 185., 200., 11., 461., 0, 9.999, false, 467.5, 467.5),
        (14, 1, 263., 594., 364., 440., 0, 1.207, false, 473.5, 473.5),
        (15, 0, 35., 183., 55., 444., 0, 8.062, false, 455.8, 455.8),
        (15, 1, 249., 299., 150., 482., 0, 3.209, false, 485.3, 485.3),
        (16, 0, 206., 453., 216., 466., 0, 2.157, false, 469.1, 469.1),
        (16, 1, 141., 166., 51., 467., 0, 9.245, false, 476.9, 476.9),
        (17, 0, 333., 321., 72., 473., 0, 6.542, false, 479.0, 479.0),
        (17, 1, 329., 341., 155., 476., 0, 3.074, false, 478.7, 478.7),
        (18, 0, 233., 448., 211., 465., 0, 2.204, false, 471.2, 471.2),
        (18, 1, 281., 251., 29., 487., 0, 9.999, false, 487.8, 487.8),
        (19, 0, 148., 436., 227., 462., 0, 2.039, false, 464.6, 464.6),
        (19, 1, 121., 185., 8., 467., 0, 9.999, false, 475.4, 475.4),
        (20, 1, 101., 658., 199., 349., 0, 1.752, false, 461.0, 461.0),
        (
            21, 0, -44., 230., 344., 325., 30, 0.944, false, 443.1, 511.1,
        ),
        (21, 1, 435., 466., 372., 489., 0, 1.313, false, 552.2, 552.2),
        (22, 0, 300., 302., 38., 474., 0, 9.999, false, 476.4, 476.4),
        (22, 1, 54., 162., 117., 384., 0, 3.291, false, 499.5, 499.5),
        (23, 1, 62., 434., 372., 372., 51, 1.000, false, 386.5, 432.0),
        (24, 0, 492., 305., 248., 459., 0, 1.853, false, 422.0, 466.1),
        (24, 1, 336., 568., 351., 489., 0, 1.393, false, 451.9, 505.6),
    ];
    let mut paired = [0; 4];
    let mut counts = [0; 5];
    for (id, axis, n, moment, q, qc, step, margin, both, expected, comparison) in cases {
        let elem = member_at(&m, id, id + 13);
        let shape = m.element_section(elem).unwrap().shape.as_ref().unwrap();
        let section = walls.evaluate(&m, elem, &adj, axis).unwrap();
        let faces = |r: &StaticOnce| {
            r.rc_column_face_forces
                .iter()
                .find(|(k, _)| *k == elem.id)
                .unwrap()
                .1
                .clone()
        };
        let ends = faces(&gravity).map(|f| f.unwrap().unwrap());
        let positions = ends.each_ref().map(|f| f.face.position_mm);
        let axial = ends.map(|f| -f.forces.unwrap()[0].clone().unwrap());
        let action = faces([&x, &y][axis]);
        let primary = |sign| {
            sepika_job::holding::rc_column::primary_column_faces(
                &action, positions, axial, axis, sign,
            )
            .unwrap()
        };
        let [i, j] = primary(1.);
        let reverse = primary(-1.);
        assert_eq!(reverse[0].seismic_axial_n, -i.seismic_axial_n);
        assert_eq!(reverse[1].gravity_axial_n, j.gravity_axial_n);
        assert_eq!(reverse[1].moment_nmm, -j.moment_nmm);
        let sec = [RcColumnDsShearSection {
            axial_n: n * 1000.,
            total_shear_n: q * 1000.,
            gravity_shear_n: 0.,
        }];
        let material = m.element_rebar_material(elem).unwrap();
        let strength = sepika_core::material_grade::rc_standard_deformed_rebar_fy(
            material,
            shape.rect_column_rebar().unwrap().main_dia,
        )
        .unwrap()
            * sepika_core::material_grade::material_strength_factor_main_rebar(material);
        let input = |basis| RcColumnDsInput {
            strong_axis: axis == 0,
            height_ratio: section.ratio().ok(),
            shear_section: section.shear_section(),
            wing_shear_method: Default::default(),
            shear_conditions: ColumnShearConditions {
                basis,
                ..Default::default()
            },
            fc_mpa: m.element_material(elem).unwrap().fc.unwrap(),
            hoop_yield_mpa: sepika_core::material_grade::arakawa_shear_rebar_strength_mpa(
                m.element_shear_rebar_material(elem).unwrap(),
            )
            .ok(),
            max_compression_n: None,
            table_shear_n: Some(q * 1000.),
            shear_actions: Some(RcColumnDsShearActions {
                max_moment_nmm: moment * 1e6,
                max_shear_n: q * 1000.,
                sections: &sec,
                intervals: &[],
                both_ends_hinged: both,
                circular_spiral_applicable: false,
            }),
            bond_confirmed: false,
            continuous_main_bars_without_hinges: false,
            detailed_bond_confirmed: false,
            compression_confirmed: false,
            brittle_confirmed: false,
        };
        let evaluate = |basis| evaluate_rc_column_direction(shape, input(basis)).unwrap();
        let base = evaluate(ColumnShearBasis::Evaluation);
        let shared = evaluate(ColumnShearBasis::CommonActions);
        let first = evaluate(ColumnShearBasis::PrimaryYield {
            faces: [i, j],
            main_strength_mpa: strength,
        });
        let value = |r: RcColumnDsResult| {
            r.shear.unwrap_or_else(|e| {
                r.shear_reference
                    .unwrap_or_else(|| panic!("{id} {axis} {e}"))
            })
        };
        use sepika_design_jp::secondary::rc_column_ds_bond::*;
        use sepika_design_jp::ultimate::RcUltimateBondAxis;
        let concrete = m.element_material(elem).unwrap();
        // 正加力のヒンジ図 pp.39–41。片端の●は他端弾性を仮定。印なしは付着を両端降伏で検討。
        let one = matches!(
            (id, axis),
            (0, 0)
                | (0, 1)
                | (1, 1)
                | (2, 0)
                | (2, 1)
                | (6, 1)
                | (8, 1)
                | (9, 0)
                | (9, 1)
                | (11, 1)
                | (14, 1)
                | (16, 1)
                | (17, 1)
                | (19, 0)
                | (20, 1)
                | (23, 1)
        );
        let span_mm = positions[1] - positions[0];
        let sepika_core::section_shape::SectionShape::RcColumnRect { b, d, rebar } = shape else {
            panic!("例題は矩形柱");
        };
        let bond = automatic_column_bond(
            RcColumnDsBondSection {
                clear_span_mm: span_mm.min(*section.column_side_mm.as_ref().unwrap()),
                rebar,
                width_mm: *b,
                depth_mm: *d,
                axis: if axis == 0 {
                    RcUltimateBondAxis::Strong
                } else {
                    RcUltimateBondAxis::Weak
                },
                fc_mpa: concrete.fc.unwrap(),
                concrete_class: concrete.concrete_class,
                main_rebar_material: Some(material),
            },
            one,
        )
        .unwrap();
        let layer = bond.controlling_layer.unwrap();
        let stress = layer.stress;
        let failed = bond.status == RcColumnDsBondStatus::Unsatisfied;
        let compression = check_column_compression(
            shape,
            concrete,
            material,
            axis == 0,
            &section,
            span_mm.max(section.envelope_mm),
            1000. * f64::max(n, 0.),
        );
        let mut full = input(ColumnShearBasis::Evaluation);
        full.max_compression_n = Some(1000. * f64::max(n, 0.));
        full.detailed_bond_confirmed = bond.status == RcColumnDsBondStatus::DetailedSatisfied;
        full.compression_confirmed = compression.is_ok();
        full.brittle_confirmed = failed || compression.is_err();
        let scored = evaluate_rc_column_direction(shape, full).unwrap();
        let final_rank = scored.confirmed.unwrap();
        let loc = (id, axis);
        assert_eq!(
            failed,
            matches!(loc, (8 | 11 | 21 | 24, 0) | (7 | 9 | 10 | 11 | 23 | 24, 1)),
            "付着 {loc:?}"
        );
        assert_eq!(
            compression.is_err(),
            matches!(loc, (11 | 24, 0) | (11, 1)),
            "袖壁圧縮 {loc:?}"
        );
        if loc == (9, 1) {
            assert!((stress.capacity_mpa - 2.1375).abs() < 1e-6);
            assert!((stress.demand_mpa - 3.12463).abs() < 1e-5);
            assert_eq!(scored.tension_reference_rank, Some(MemberRank::FC));
        }
        if loc == (21, 1) {
            assert!((stress.demand_mpa / stress.capacity_mpa - 0.99778).abs() < 1e-5);
        }
        // 計算書 pp.42–44。柱単独と、同じFD梁を両者に与えた比較。破壊stepは使わない。
        use MemberRank::{FA, FC, FD};
        let individual = match loc {
            (8 | 11 | 21, 0) | (1 | 7 | 8 | 14 | 23, 1) => FD,
            (24, 0) => FC,
            _ => FA,
        };
        let joint = match loc {
            (8 | 11 | 21 | 24, 0) | (1 | 7 | 8 | 10 | 11 | 14 | 20 | 21 | 23 | 24, 1) => FD,
            _ => FA,
        };
        let with_beams = match loc {
            (8 | 11 | 21 | 24, 0) | (7 | 8 | 10 | 11 | 20 | 21 | 23 | 24, 1) => FD,
            _ => final_rank,
        };
        assert_eq!(
            with_beams != joint,
            matches!(loc, (9 | 14, 1)),
            "接続梁反映後 {loc:?}"
        );
        paired[0] += usize::from(final_rank == individual);
        paired[1] += usize::from(final_rank == FD);
        paired[2] += usize::from(with_beams == joint);
        paired[3] += usize::from(with_beams == FD);
        println!(
            "FINAL,{id},{axis},{final_rank:?},{failed},{},{},{:?},{:?},{:?}",
            stress.demand_mpa,
            stress.capacity_mpa,
            layer.edge,
            scored.tension_reference_rank,
            compression
        );
        let a = value(base);
        let b = value(shared);
        let c = value(first);
        let outside = n < 0.;
        let default_fd = matches!(
            (id, axis),
            (1, 1) | (7, 1) | (8, 1) | (10, 1) | (11, 0) | (23, 1)
        );
        let primary_fd = default_fd && id != 10;
        assert_eq!(
            base.confirmed == Some(MemberRank::FD),
            default_fd || outside
        );
        assert_eq!(
            first.confirmed == Some(MemberRank::FD),
            primary_fd || outside || (id, axis) == (2, 0)
        );
        assert_eq!(first.shear.is_err(), outside || (id, axis) == (2, 0));
        if (id, axis) == (1, 1) {
            assert!((c.capacity_n / 1000. - qc).abs() < 5.);
        }
        if (id, axis) == (14, 1) {
            assert!((c.capacity_n / 1000. - qc).abs() > 30.);
        }
        assert_eq!(base.shear.is_err(), outside);
        assert_eq!(shared.confirmed, None);
        assert!(
            (a.capacity_n / 1000. - expected).abs() < 0.051,
            "{id} {axis} {a:?} {expected}"
        );
        assert!(
            (b.capacity_n / 1000. - comparison).abs() < 0.051,
            "{id} {axis} {b:?} {comparison}"
        );
        assert_eq!(
            base.confirmed == Some(MemberRank::FD),
            outside || !a.passes()
        );
        assert!(margin == 9.999 || (qc - q * margin).abs() <= 0.51 * (1. + margin));
        counts[0] += usize::from(step > 0);
        counts[1] += usize::from(step == 0 && margin < if both { 1.10 } else { 1.25 });
        counts[2] += usize::from(base.confirmed == Some(MemberRank::FD));
        counts[3] += usize::from(first.confirmed == Some(MemberRank::FD));
        counts[4] += usize::from(first.shear.is_err());
        println!(
            "COLUMN,{id},{axis},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{}",
            a.capacity_n / 1000.,
            b.capacity_n / 1000.,
            c.capacity_n / 1000.,
            a.required_n / 1000.,
            i.gravity_axial_n / 1000.,
            j.gravity_axial_n / 1000.,
            i.seismic_axial_n / 1000.,
            j.seismic_axial_n / 1000.,
            i.moment_nmm / 1e6,
            j.moment_nmm / 1e6,
            i.shear_n / 1000.,
            j.shear_n / 1000.,
            c.yield_axial_n.unwrap()[0] / 1000.,
            c.yield_axial_n.unwrap()[1] / 1000.,
            first.shear.is_err(),
            a.shear_span_ratio,
            c.shear_span_ratio
        );
    }
    assert_eq!(paired, [38, 12, 42, 14]);
    println!("COUNTS {counts:?}");
    assert_eq!(counts, [5, 3, 9, 9, 4]);
}
