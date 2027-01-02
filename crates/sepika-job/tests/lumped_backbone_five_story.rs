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
    nonlinear::pushover::PushoverTermination,
    statics::analysis::SeismicCfg,
};

#[test]
fn five_story_steel_frame_identifies_both_springs_and_computes_peak_responses() {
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
