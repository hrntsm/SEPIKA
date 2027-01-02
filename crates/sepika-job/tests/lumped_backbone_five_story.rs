use sepika_core::{
    dof::{Dof, Dof6Mask},
    ids::*,
    model::*,
    units::GRAVITY_MM_S2,
};
use sepika_job::{compute::*, AnalysisSettings};

use std::f64::consts::PI;
const M: f64 = 40.;
fn building() -> Model {
    let mut m = Model {
        mass_method: MassMethod::LumpedOnly,
        girder_torsion: GirderTorsionMode::Keep,
        ..Default::default()
    };
    m.materials.push(Material {
        id: MaterialId(0),
        name: "鋼".into(),
        category: MaterialCategory::Steel,
        young: 205000.,
        poisson: 0.3,
        density: 0.,
        shear: None,
        fc: None,
        fy: Some(235.),
        approved_rebar: Default::default(),
        strength_factor: None,
        concrete_class: Default::default(),
    });
    for (i, b, kind) in [
        (0, 400_f64, FrameSectionUse::Column),
        (1, 450_f64, FrameSectionUse::Girder),
    ] {
        let mut s = Section::zero(SectionId(i), format!("□{b}×16"));
        s.shape = Some(sepika_core::section_shape::SectionShape::SteelBox {
            height: b,
            width: b,
            thick: 16.,
            horizontal_thick: 16.,
            corner_r: Some(0.),
        });
        s.frame_use = Some(kind);
        s.material = Some(MaterialId(0));
        s.width = b;
        s.depth = b;
        s.area = b * b - (b - 32.).powi(2);
        s.iy = (b.powi(4) - (b - 32.).powi(4)) / 12.;
        s.iz = s.iy;
        s.as_y = s.area / 2.;
        s.as_z = s.area / 2.;
        s.j = (b - 16.).powi(3) * 16.;
        m.sections.push(s);
    }
    for l in 0..=5u32 {
        let z = 3000. * l as f64;
        let sid = StoryId(l);
        let mut s = Story::new(sid, format!("L{l}"), Some(z), Some(0.));
        s.structure = StoryStructure::S;
        let master = NodeId(l * 5 + 4);
        let j = M * 3000. * 3000.;
        if l > 0 {
            s.seismic_weight = Some(M * GRAVITY_MM_S2);
            s.dynamic_mass = Some(StoryDynamicMass {
                mass_equiv_weight_n: M * GRAVITY_MM_S2,
                center_xy_mm: [0.; 2],
                inertia_t_mm2: 2. * j,
                horizontal_inertia_t_mm2: [j, j, 0.],
                lumped_mass: None,
            });
        }
        for (i, [x, y]) in [
            [-3000., -3000.],
            [3000., -3000.],
            [3000., 3000.],
            [-3000., 3000.],
            [0., 0.],
        ]
        .into_iter()
        .enumerate()
        {
            let id = NodeId(l * 5 + i as u32);
            let mut r = if l == 0 {
                Dof6Mask::FIXED
            } else {
                Dof6Mask::FREE
            };
            if id == master {
                for d in [Dof::Uz, Dof::Rx, Dof::Ry] {
                    r.set_fixed(d);
                }
            }
            let mass = if l > 0 && id == master {
                Some([M, M, 0., 0., 0., 2. * j])
            } else if l > 0 {
                Some([0., 0., M / 4., 0., 0., 0.])
            } else {
                None
            };
            m.nodes.push(Node {
                id,
                coord: [x, y, z],
                restraint: r,
                mass,
                story: Some(sid),
                support_spring: None,
            });
            s.node_ids.push(id);
        }
        m.constraints.push(Constraint::rigid_diaphragm(
            sid,
            master,
            s.node_ids[..4].to_vec(),
        ));
        m.stories.push(s);
        if l > 0 {
            for k in 0..4 {
                let n = 5 * l + k;
                for (a, b, sec, axis) in [
                    (n - 5, n, 0, [0., 1., 0.]),
                    (n, 5 * l + (k + 1) % 4, 1, [0., 0., 1.]),
                ] {
                    m.elements.push(ElementData {
                        id: ElemId(m.elements.len() as u32),
                        kind: ElementKind::Beam,
                        nodes: [NodeId(a), NodeId(b)].into_iter().collect(),
                        section: Some(SectionId(sec)),
                        local_axis: LocalAxis { ref_vector: axis },
                        end_cond: [EndCondition::Fixed; 2],
                        force_regime: ForceRegime::ConcentratedSpring,
                        rigid_zone: Default::default(),
                        end_offsets_mm: [[0.; 3]; 2],
                        plastic_zone: None,
                        spring: None,
                    });
                }
            }
        }
    }
    m
}
fn wave(t: f64) -> f64 {
    if t >= 6. {
        return 0.;
    }
    (PI * t / 6.).sin().powi(2)
        * (800. * (2. * PI * (0.5 * t + 0.55 * t * t)).sin() + 200. * (2. * PI * 8. * t).sin())
}
use sepika_solver::{
    dynamic::lumped_mass::{LumpedMassType::*, StoryFitMethod, ThirdStiffness},
    dynamic::{
        story_ductility::{FirstYieldDuctility, StoryYieldBasis, YieldLocation},
        timehistory::GroundMotion,
    },
    nonlinear::pushover::{PushoverSign, PushoverTermination},
    statics::analysis::SeismicCfg,
};

#[test]
fn five_story_steel_frame_identifies_both_springs_and_computes_peak_responses() {
    compare_five_story(false);
}

#[test]
#[ignore = "正負の増分解析を実効800分割で行う長時間の照合"]
fn fine_increments_verify_first_yield_in_both_directions() {
    compare_five_story(true);
}

fn compare_five_story(refine: bool) {
    let m = building();
    let cfg = AnalysisSettings {
        push_apply_long_term: false,
        push_drift_denom: 50.0,
        push_steps: 50,
        push_load_factor_limit: 10,
        lumped_nonlinear: true,
        lumped_th_dt: 0.005,
        lumped_th_damping: 0.02,
        th_substeps: std::num::NonZeroU16::new(2).unwrap(),
        ..Default::default()
    };
    let x = compute_seismic(m.clone(), SeismicCfg::default(), 0.45).unwrap();
    let po = compute_pushover(m.clone(), cfg).unwrap();
    assert_eq!(po.termination, PushoverTermination::TargetReached);
    let accel: Vec<_> = (0..=1600).map(|i| 8.0 * wave(i as f64 * 0.005)).collect();
    let frame = compute_time_history(
        m.clone(),
        AnalysisSettings {
            th_nonlinear: true,
            th_apply_long_term: false,
            th_record_every: 37,
            th_tol: 1e-8,
            ..cfg
        },
        GroundMotion {
            dt: 0.005,
            accel_x: accel.clone(),
            accel_y: None,
        },
    )
    .unwrap();
    assert_eq!(frame.non_converged_steps, 0);
    assert_eq!(frame.time.len(), 3201);
    let coarse = StoryYieldBasis::new(&m, &po).unwrap();
    let refined = refine.then(|| {
        // 水平荷重を1/8にして100分割し、骨格同定に用いた履歴の16倍の分解能で初降伏を照合する。
        let mut fine_model = m.clone();
        let loads = sepika_job::compute_seismic_auto_load_cases(&m, &cfg, None);
        assert_eq!(loads.cases.len(), 2);
        sepika_job::apply_auto_load_cases(&mut fine_model, &loads.cases);
        for case in &mut fine_model.load_cases {
            for load in &mut case.nodal {
                load.scale(0.125);
            }
        }
        let dofs = sepika_core::dof::DofMap::build(&fine_model);
        let reducer = sepika_solver::common::constraint::Reducer::build(&fine_model, &dofs);
        let fine = |sign| {
            let p = sepika_solver::nonlinear::pushover::pushover_with_brittle_check::<
                sepika_design_jp::steel::limits::SteelLimits,
            >(
                &fine_model,
                &dofs,
                &reducer,
                cfg.push_dir,
                sign,
                100,
                90,
                po.target.unwrap(),
                &[],
                false,
                cfg.ductility_method,
                None,
                None,
            )
            .unwrap();
            assert_eq!(p.termination, PushoverTermination::TargetReached);
            let basis = StoryYieldBasis::new(&m, &p).unwrap();
            assert_eq!(basis.sign, sign);
            basis
        };
        let refined = fine(PushoverSign::Positive);
        let negative = fine(PushoverSign::Negative);
        for i in 0..4 {
            let f = refined.first_yield(i).unwrap();
            let n = negative.first_yield(i).unwrap();
            assert!((f.drift_mm - n.drift_mm).abs() < 1e-6);
            assert!(
                (f.drift_mm - [16.101, 27.761, 25.792, 24.205][i]).abs() < 0.002,
                "{f:?}"
            );
        }
        assert!(negative.first_yield(4).is_none());
        refined
    });
    let basis = refined.as_ref().unwrap_or(&coarse);
    for i in 0..4 {
        let f = basis.first_yield(i).unwrap();
        let location = if i == 0 {
            YieldLocation::ColumnBase
        } else {
            YieldLocation::LowerGirder
        };
        assert_eq!(f.ends.len(), 4);
        assert!(f.ends.iter().all(|e| e.location == location));
        assert!(
            (coarse.first_yield(i).unwrap().drift_mm - [16.246, 28.195, 25.793, 24.630][i]).abs()
                < 0.002
        );
    }
    assert!(basis.first_yield(4).is_none());
    let report = |name: &str, values: Vec<FirstYieldDuctility>, expected: [f64; 4]| {
        assert_eq!(values.len(), 5);
        for (i, r) in values.iter().enumerate() {
            if i == 4 {
                assert_eq!(r.ductility, None);
            } else {
                assert!(
                    (r.ductility.unwrap() - expected[i]).abs() < 0.001,
                    "{name} 第{}層 {r:?}",
                    i + 1
                );
            }
            let val = |v: Option<f64>| v.map_or(String::new(), |p| format!("{p:.7}"));
            println!(
                "初降伏,{},{name},{},{:.7},{},{}",
                if refine { 800 } else { 50 },
                i + 1,
                r.peak_mm,
                val(basis.first_yield(i).map(|f| f.drift_mm)),
                val(r.ductility)
            );
        }
    };
    report(
        "立体",
        basis.for_frame(&frame).unwrap(),
        if refine {
            [1.504, 1.106, 1.139, 1.009]
        } else {
            [1.490, 1.089, 1.139, 0.992]
        },
    );
    let fixed = |secant_ratio| StoryFitMethod::FixedThird {
        third: ThirdStiffness::EndFraction(0.1),
        secant_ratio,
    };
    for typ in [EquivalentShear, EquivalentBendingShear] {
        let run = |method, accel: Option<&[f64]>| {
            compute_lumped_mass(
                m.clone(),
                AnalysisSettings {
                    lumped_mass_type: typ,
                    lumped_fit_method: method,
                    ..cfg
                },
                Some(x.clone()),
                None,
                Some(po.clone()),
                None,
                accel,
            )
        };
        for ratio in [0.75, 0.95] {
            let error = run(fixed(Some(ratio)), None).unwrap_err();
            println!("{typ:?} 割線比 {ratio} {error}");
            assert!(error.to_string().contains("等価降伏未同定"));
        }
        // 第2層のばね降伏変位 [mm]。B探索は第1折点側から探索した独立値。
        for (name, method, second_story_mm) in [
            ("C", cfg.lumped_fit_method, [28.37, 27.28]),
            ("B割線", fixed(Some(0.99)), [30.98, 29.90]),
            ("B探索", fixed(None), [47.94, 46.96]),
        ] {
            let result = run(method, Some(&accel)).unwrap_or_else(|e| panic!("{typ:?} {name} {e}"));
            let expected = match (typ, name, refine) {
                (EquivalentShear, "C", false) => [1.208, 1.154, 1.348, 1.004],
                (EquivalentShear, "B割線", false) => [1.204, 1.166, 1.338, 0.999],
                (EquivalentShear, "B探索", false) => [1.220, 1.145, 1.345, 0.998],
                (EquivalentBendingShear, "C", false) => [1.211, 1.155, 1.333, 0.995],
                (EquivalentBendingShear, "B割線", false) => [1.207, 1.168, 1.322, 0.990],
                (EquivalentBendingShear, "B探索", false) => [1.223, 1.145, 1.331, 0.989],
                (EquivalentShear, "C", true) => [1.219, 1.172, 1.348, 1.022],
                (EquivalentShear, "B割線", true) => [1.215, 1.185, 1.338, 1.017],
                (EquivalentShear, "B探索", true) => [1.231, 1.163, 1.345, 1.015],
                (EquivalentBendingShear, "C", true) => [1.222, 1.173, 1.333, 1.012],
                (EquivalentBendingShear, "B割線", true) => [1.218, 1.186, 1.322, 1.008],
                (EquivalentBendingShear, "B探索", true) => [1.234, 1.163, 1.331, 1.007],
                _ => unreachable!(),
            };
            report(
                &format!("{typ:?}_{name}"),
                basis.for_lumped(&result).unwrap(),
                expected,
            );
            let r = result.response.unwrap();
            assert_eq!(r.non_converged_steps, 0);
            assert_eq!(r.time.len(), 3201);
            assert_eq!(result.model.identifications.len(), 5);
            for (i, id) in result.model.identifications.iter().enumerate() {
                let f = id.fit;
                let s = f.skeleton;
                let v = &r.directional[0][i];
                let total_mm = s.d2 + id.bending_yield_drift;
                let drift_mm = r.story_peak_drift[i];
                let mu = drift_mm / total_mm;
                let shear_kn = v.inertia_shear_n.magnitude / 1000.0;
                let accel_gal = v.absolute_accel_mm_s2.magnitude / 10.0;
                println!("比較,{typ:?},{name},{},{:.5},{:.5},{:.5},{:.5},{:.5},{:.5},{:.5},{},{:.5},{:.5},{:.5},{:.5},{:.5}",i+1,s.d1,s.d2,total_mm,f.normalized_rmse*100.0,f.yield_range_mm[0],f.yield_range_mm[1],s.k3()/s.k1,f.unstable_yield,drift_mm,r.story_ductility[i],mu,shear_kn,accel_gal);
                assert_eq!(f.options.method, method);
                assert!(shear_kn > 0.0 && accel_gal > 0.0 && mu > 0.0);
                let reported = r
                    .story_total_ductility
                    .as_ref()
                    .unwrap_or(&r.story_ductility);
                assert!((reported[i] - mu).abs() < 1e-8);
                if i == 1 {
                    let expected_mm = second_story_mm[usize::from(typ == EquivalentBendingShear)];
                    assert!((s.d2 - expected_mm).abs() < 0.02);
                }
                if method == StoryFitMethod::Joint {
                    // 製品外の区分積分・両折点格子探索で得た全層間降伏変位 [mm]。
                    let expected = [24.59, 28.37, 25.53, 20.30, 13.36];
                    assert!((total_mm - expected[i]).abs() < 0.02);
                    assert_eq!(f.unstable_yield, i == 3);
                }
            }
        }
    }
}

#[test]
fn shared_girder_and_reversed_column_base_use_each_layers_own_gravity_relative_drift() {
    use sepika_solver::nonlinear::pushover::{HingeEvent, HingeLevel::*};
    let mut m = building();
    m.elements[0].nodes.reverse();
    let mut po = compute_pushover(
        m.clone(),
        AnalysisSettings {
            push_apply_long_term: false,
            push_steps: 5,
            push_load_factor_limit: 2,
            ..Default::default()
        },
    )
    .unwrap();
    // 荷重ゼロ時の初期変位を含む負加力の記録。ステップ番号と配列添字は異なる。
    po.steps.truncate(3);
    po.capacity_curve.truncate(3);
    let history = po.confirmed_history.as_mut().unwrap();
    history.truncate(3);
    for (i, d) in [[2., 3.], [-2., -6.], [-9., -12.]].into_iter().enumerate() {
        let step = [0, 7, 9][i];
        po.steps[i].load_factor = i as f64;
        po.capacity_curve[i].step = step;
        po.capacity_curve[i].story_drift[..2].copy_from_slice(&d);
        history[i].step = step;
        history[i].sign = PushoverSign::Negative;
    }
    let hinge = |elem, pos, step, level| HingeEvent {
        elem: ElemId(elem),
        pos,
        step,
        level,
        ductility: 1.0,
    };
    po.hinges = vec![
        hinge(1, 0., 9, Yield),
        hinge(1, 0., 0, Crack),
        hinge(0, 0., 0, Yield),
        hinge(8, 0., 0, Yield),
        hinge(1, 0., 7, Ultimate),
        hinge(1, 0., 7, Yield),
        hinge(0, 1., 9, Yield),
    ];
    let shared = StoryYieldBasis::new(&m, &po).unwrap();
    for (i, loc, mm) in [
        (0, YieldLocation::UpperGirder, 4.),
        (1, YieldLocation::LowerGirder, 9.),
    ] {
        let y = shared.first_yield(i).unwrap();
        assert_eq!(y.step, 7);
        assert_eq!(y.ends.len(), 1);
        assert_eq!(y.ends[0].location, loc);
        assert_eq!(y.drift_mm, mm);
    }
    po.hinges.push(hinge(0, 1., 7, Yield));
    let tied = StoryYieldBasis::new(&m, &po).unwrap();
    let ends = &tied.first_yield(0).unwrap().ends;
    assert_eq!(ends.len(), 2);
    assert!(ends
        .iter()
        .any(|e| e.location == YieldLocation::ColumnBase && e.end == 1));
    po.hinges.push(hinge(0, 1., 0, Yield));
    assert_eq!(
        StoryYieldBasis::new(&m, &po)
            .unwrap()
            .first_yield(0)
            .unwrap()
            .drift_mm,
        0.
    );
    use sepika_solver::dynamic::lumped_mass::{
        LumpedMassModel, LumpedMassResult, StickDim, StickResponse, StorySpatial, StoryStick,
        StoryTrilinear,
    };
    let k = StoryTrilinear {
        k1: 1.,
        d1: 1.,
        q1: 1.,
        d2: 2.,
        q2: 2.,
        d3: 3.,
        q3: 3.,
    };
    let mut model = LumpedMassModel::from_stories(
        EquivalentShear,
        (0..5)
            .map(|i| StoryStick {
                story: StoryId(i),
                mass: 40.,
                height: 3000.,
                skeleton: k,
            })
            .collect(),
    );
    model.dim = StickDim::Spatial;
    model.spatial = vec![
        StorySpatial {
            j: 1.,
            mass_xy: [0., 1000.],
            rigidity_xy: [0., -500.],
            k1_x: 1.,
            k1_y: 1.,
            kr: 1.,
            skeleton_x: k,
            skeleton_y: k
        };
        5
    ];
    // 代表節点の変位は下から 6 mm、-12 mm。剛心や重心の値とは異なる。
    let mut u = vec![[0.; 3]; 5];
    u[0] = [4., 0., 0.002];
    u[1] = [-10., 0., -0.002];
    let spatial = LumpedMassResult {
        model,
        modal: Default::default(),
        response: Some(StickResponse {
            time: vec![0.],
            floor_disp: vec![u],
            ..Default::default()
        }),
    };
    let ratios = shared.for_lumped(&spatial).unwrap();
    assert_eq!(ratios[0].ductility, Some(1.5));
    assert_eq!(ratios[1].ductility, Some(2.0));
    let at_zero = StoryYieldBasis::new(&m, &po).unwrap();
    assert_eq!(at_zero.for_lumped(&spatial).unwrap()[0].ductility, None);
    po.capacity_curve.pop();
    assert!(StoryYieldBasis::new(&m, &po).is_err());
}
