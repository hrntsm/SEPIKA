use super::*;
use crate::behavior::{Ctx, ElementBehavior, LocalVec, MassOption};
use crate::factory::{build_nonlinear_behavior, StrengthBasis};
use sepika_core::model::{FrameSectionUse, HysteresisModel, MemberLoad, MemberLoadKind};
use sepika_core::section_shape::{RcRectColumnRebar, RebarSize, RectColumnHoop, StandardRebar};

fn fixture(rc: bool, column: bool, regime: ForceRegime) -> Model {
    let mut m = if rc {
        let mut m = explicit_rc_reference_fixture();
        if column {
            let mut s = SectionShape::RcColumnRect {
                b: 500.,
                d: 600.,
                rebar: RcRectColumnRebar {
                    main_dia: RebarSize::Standard(StandardRebar::D22),
                    x: vec![4],
                    y: vec![4],
                    cover: 40.,
                    hoop: RectColumnHoop {
                        dia: RebarSize::Standard(StandardRebar::D10),
                        pitch: 100.,
                        legs_x: 2,
                        legs_y: 2,
                    },
                },
            }
            .to_section(SectionId(0), "C".into());
            s.material = Some(MaterialId(0));
            s.rebar_material = Some(MaterialId(1));
            s.shear_rebar_material = Some(MaterialId(1));
            m.sections[0] = s;
        }
        if column || regime == ForceRegime::Fiber {
            m.set_member_rc_beam_reference(ElemId(0), None);
        }
        m.set_member_hysteresis(
            ElemId(0),
            if regime == ForceRegime::Fiber {
                HysteresisModel::OriginOriented
            } else {
                HysteresisModel::Takeda
            },
        );
        m
    } else {
        let section = if column {
            SectionShape::SteelPipe {
                outer_dia: 300.,
                thick: 12.,
            }
            .to_section(SectionId(0), "SC".into())
        } else {
            steel_h_section()
        };
        let mut m = beam_model(section, steel_material());
        m.materials[0].density = 7.85e-9;
        m
    };
    m.elements[0].force_regime = regime;
    m.sections[0].frame_use = Some(if column {
        FrameSectionUse::Column
    } else {
        FrameSectionUse::Girder
    });
    if column {
        m.nodes[1].coord = [
            0.,
            0.,
            if rc && regime == ForceRegime::ConcentratedSpring {
                4800.
            } else {
                6000.
            },
        ];
        m.elements[0].local_axis.ref_vector = [1., 0., 0.];
    }
    let zone = &mut m.elements[0].rigid_zone;
    zone.length_i = 200.;
    zone.length_j = 150.;
    zone.local_z_mm = Some([85., 120.]);
    m
}

fn check_all(mut check: impl FnMut(Model)) {
    for rc in [false, true] {
        for column in [true, false] {
            for regime in [ForceRegime::ConcentratedSpring, ForceRegime::Fiber] {
                eprintln!("RC={rc}, 柱={column}, {regime:?}");
                check(fixture(rc, column, regime));
            }
        }
    }
}

fn relative(a: &[f64], b: &[f64]) -> f64 {
    assert_eq!(a.len(), b.len());
    a.iter()
        .zip(b)
        .map(|(&x, &y)| {
            assert!(x.is_finite() && y.is_finite());
            (x - y).abs() / x.abs().max(y.abs()).max(1.)
        })
        .fold(0., f64::max)
}

#[test]
fn unloaded_stiffness_mass_and_loaded_response_match_linear() {
    check_all(|mut model| {
        for end in [
            EndCondition::Fixed,
            EndCondition::Pinned,
            EndCondition::SemiRigid { k_theta: 8e10 },
        ] {
            if model.member_rc_beam_reference(ElemId(0)).is_some()
                && !matches!(end, EndCondition::Fixed)
            {
                continue;
            }
            model.elements[0].end_cond[1] = end;
            let data = &model.elements[0];
            let ctx = Ctx { model: &model };
            let linear = crate::frame::beam::BeamElement::new(data, &model);
            let k = linear.tangent_stiffness(&ctx);
            let mut du = LocalVec {
                data: (0..12).map(|i| ((5 * i) % 7) as f64 * 1e-9).collect(),
            };
            if model.uses_rc_column_springs(data, AnalysisKind::Incremental) {
                du.data[8] = -1e-9;
            }
            let loads = [MemberLoad::manual(
                data.id,
                [0., -1., 0.],
                MemberLoadKind::Distributed {
                    a: 101.,
                    b: 3578.,
                    w1: 0.0001,
                    w2: 0.00003,
                },
            )];
            let reference = linear.loaded_response(&du.data, &loads, None).unwrap();
            for kind in [AnalysisKind::Incremental, AnalysisKind::TimeHistory] {
                let mut b =
                    build_nonlinear_behavior(data, &model, StrengthBasis::Nominal, kind, None);
                let dk = relative(&k.data, &b.tangent_stiffness(&ctx).data);
                assert!(dk < 1e-12, "{kind:?} {end:?} K {dk}");
                for opt in [MassOption::Lumped, MassOption::Consistent] {
                    let m = linear.mass_matrix(opt);
                    assert!(m.data.iter().any(|x| *x > 0.));
                    let dm = relative(&m.data, &b.mass_matrix(opt).data);
                    assert!(dm < 1e-12, "M {dm}");
                }
                b.update_state_with_member_loads(&du, &loads, true, &ctx)
                    .unwrap();
                let actual = b.state_frame_load_response().unwrap().unwrap();
                let df = relative(
                    &reference.flex_face_force_local,
                    &actual.flex_face_force_local,
                );
                eprintln!("{kind:?} {end:?} K={dk:e}, F={df:e}");
                assert!(df < 1e-7);
            }
        }
    });
}

#[test]
fn 時刻歴の主筋ファイバーはrc梁だけ材料強度を使う() {
    for (column, expected_mpa) in [(false, 379.5), (true, 345.)] {
        let model = fixture(true, column, ForceRegime::Fiber);
        let fibers = crate::factory::hinge_view::analysis_plastic_fibers(
            &model.elements[0],
            &model,
            StrengthBasis::Nominal,
            AnalysisKind::TimeHistory,
            0,
        )
        .unwrap()
        .unwrap();
        let bars: Vec<_> = fibers.iter().filter(|f| f.sigma_t > 0.).collect();
        assert!(!bars.is_empty());
        assert!(bars.iter().all(|f| (f.sigma_t - expected_mpa).abs() < 1e-8));
    }
}

#[test]
fn both_factories_follow_the_same_reversal_and_restart() {
    check_all(|mut model| {
        if model.sections[0].frame_use == Some(FrameSectionUse::Girder)
            && model.materials[0].category == MaterialCategory::Concrete
        {
            model.materials[1].strength_factor = Some(1.);
        }
        let data = &model.elements[0];
        let ctx = Ctx { model: &model };
        let linear = crate::frame::beam::BeamElement::new(data, &model);
        let [mut a, mut b] = [AnalysisKind::Incremental, AnalysisKind::TimeHistory]
            .map(|kind| build_nonlinear_behavior(data, &model, StrengthBasis::Nominal, kind, None));
        let separate = model.uses_rc_column_springs(data, AnalysisKind::Incremental);
        assert_eq!(a.rc_column_ends().is_some(), separate);
        assert!(b.rc_column_ends().is_none());
        let mut previous = 0.;
        let mut departure = 0.0_f64;
        let mut max_yield = 0.0_f64;
        let mut max_m = 0.0_f64;
        let mut plastic = false;
        for target in [
            0.0001, 0.001, 0.003, 0.006, 0.01, 0.006, 0., -0.004, -0.008, -0.01, 0., 0.005,
        ] {
            let restart = target == 0.006;
            let target = if data.force_regime == ForceRegime::Fiber
                && model.materials[0].category == MaterialCategory::Concrete
            {
                target * 0.4
            } else {
                target
            };
            let mut v = [0.; 12];
            v[5] = target - previous;
            v[11] = v[5];
            previous = target;
            let inc = LocalVec {
                data: linear.axis.rotate_to_global(&v).into_iter().collect(),
            };
            a.update_state(&inc, true, &ctx).unwrap();
            b.update_state(&inc, true, &ctx).unwrap();
            let f = b.internal_force(&ctx);
            if !separate {
                assert_eq!(f.data, a.internal_force(&ctx).data);
                assert_eq!(
                    a.tangent_stiffness(&ctx).data,
                    b.tangent_stiffness(&ctx).data
                );
            } else {
                plastic |= a.rc_column_ends().unwrap()[0].yielded;
            }
            if let Some(probe) = a.ductility_probe() {
                max_yield = max_yield.max(probe.max_yield_ratio);
            }
            if let Some(ends) = a.steel_end_plasticity() {
                plastic |= ends[0].has_plastic_rotation;
            }
            let m = a
                .state_frame_load_response()
                .unwrap()
                .unwrap()
                .flex_face_force_local[5];
            max_m = max_m.max(m.abs());
            let elastic =
                (linear.local_stiffness().get(5, 5) + linear.local_stiffness().get(5, 11)) * target;
            if target.abs() > 0.001 {
                departure = departure.max((1. - m / elastic).abs());
            }
            if restart {
                let bytes = b.serialize_checkpoint();
                let saved = b.snapshot_state();
                let unload = LocalVec {
                    data: inc.data.iter().map(|x| -x).collect(),
                };
                b.update_state(&unload, false, &ctx).unwrap();
                b.restore_state(saved.as_ref());
                assert_eq!(f.data, b.internal_force(&ctx).data);
                b.update_state(&unload, false, &ctx).unwrap();
                b.revert_state();
                assert_eq!(f.data, b.internal_force(&ctx).data);
                b = build_nonlinear_behavior(
                    data,
                    &model,
                    StrengthBasis::Nominal,
                    AnalysisKind::TimeHistory,
                    None,
                );
                b.deserialize_checkpoint(&bytes).unwrap();
                assert_eq!(f.data, b.internal_force(&ctx).data);
            }
        }
        eprintln!(
            "弾性時との差 {departure} ひずみ比 {max_yield} 最大M {max_m} 鋼材端塑性 {plastic}"
        );
        if data.force_regime == ForceRegime::Fiber {
            assert!(max_yield >= 1.)
        } else if separate || model.uses_steel_nm_end_springs(data) {
            assert!(plastic)
        } else {
            let view = crate::factory::build_hinge_view(
                data,
                &model,
                StrengthBasis::Nominal,
                AnalysisKind::Incremental,
                0.,
                8,
                24,
            )
            .unwrap();
            let my = view.total_backbone.unwrap()[2][1];
            assert!(max_m >= my, "M={max_m}, My={my}");
        }
        assert!(departure > 0.01);
    });
}
