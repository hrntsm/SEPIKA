use super::*;
use crate::behavior::{Ctx, LocalVec};
use crate::factory::{build_nonlinear_behavior, StrengthBasis};
use crate::frame::beam::BeamElement;
use sepika_core::model::{FrameSectionUse, HysteresisModel};

const S_NMM_PER_RAD: f64 = 108e9;

// 6 m 梁の両端に作用する曲げから、骨格総角に加わる他端曲げとせん断の寄与を求める。
fn nodal_angles_rad([ri, rj]: [f64; 2], [mi, mj]: [f64; 2]) -> [f64; 2] {
    let shear_rad = (mi + mj) / (6000. * (20000. / 2.6) * 150000.);
    let bending_rad = (mi - mj) / S_NMM_PER_RAD;
    [ri + shear_rad + bending_rad, rj + shear_rad - bending_rad]
}

fn increment(beam: &BeamElement, angles_rad: [f64; 2]) -> LocalVec {
    let mut local = [0.; 12];
    [local[5], local[11]] = angles_rad;
    LocalVec {
        data: beam.axis.rotate_to_global(&local).into_iter().collect(),
    }
}

#[test]
fn 最大点指向型のrc梁は降伏前後の反転で両端のモーメントと追加角が釣り合う() {
    use AnalysisKind::{Incremental, TimeHistory};
    use StrengthBasis::{MaterialStrength, Nominal};
    // i, j 端の曲げ [N·mm]。0.012 rad からの除荷では、端ごとに選んだ目標への直線上で 0 と −0.003 rad を照合する。
    for (factor, directional, peak, unloaded, yielded, after_yield, at_prior_angle) in [
        (
            None,
            false,
            [145_610_773.348; 2],
            [-30_814_832.987; 2],
            [351_058_752.; 2],
            [-46_276_868.278; 2],
            [-145_610_773.348; 2],
        ),
        (
            Some(1.),
            false,
            [144_306_265.147; 2],
            [-31_040_172.842; 2],
            [319_144_320.; 2],
            [-56_063_071.338; 2],
            [-149_864_919.172; 2],
        ),
        (
            None,
            true,
            [144_770_445.912, 126_168_757.633],
            [-29_226_028.517, -33_472_944.120],
            [351_058_752., 234_039_168.],
            [-30_723_255.706, -96_286_039.473],
            [-126_168_757.633, -178_867_341.341],
        ),
        (
            Some(1.),
            true,
            [143_494_652.230, 124_387_080.961],
            [-29_434_065.538, -33_774_402.894],
            [319_144_320., 212_762_880.],
            [-35_680_800.769, -99_909_946.115],
            [-124_387_080.961, -178_078_152.643],
        ),
    ] {
        let mut model = explicit_rc_reference_fixture();
        model.materials[1].strength_factor = factor;
        model.sections[0].frame_use = Some(FrameSectionUse::Girder);
        if directional {
            let Some(SectionShape::RcBeamRect { rebar, .. }) = model.sections[0].shape.as_mut()
            else {
                unreachable!()
            };
            rebar.bottom = vec![2];
            directional_reference(&mut model, [None; 2]);
        }
        model.set_member_hysteresis(ElemId(0), HysteresisModel::MaxPointOriented);
        model.set_member_hysteresis_th(ElemId(0), Some(HysteresisModel::MaxPointOriented));
        let data = &model.elements[0];
        let ctx = Ctx { model: &model };
        let elastic = BeamElement::new(data, &model);
        for (kind, basis) in [(Incremental, MaterialStrength), (TimeHistory, Nominal)] {
            ensure_nonlinear_input_with_basis(&model, kind, basis).unwrap();
            for sign in [1., -1.] {
                let mut beam = build_nonlinear_behavior(data, &model, basis, kind, None);
                let mut previous = [0.; 2];
                let mut previous_m = [0.; 2];
                let half = (peak[0] - peak[1]) / 2.;
                for (angle, moments) in [
                    (0.003, peak),
                    (0., unloaded),
                    (-0.003, [-peak[1], -peak[0]]),
                    (0., [half, -half]),
                    (0.003, peak),
                    (0.012, yielded),
                    (0., after_yield),
                    (-0.003, at_prior_angle),
                ] {
                    let [mi, mj] = if sign > 0. {
                        moments
                    } else {
                        [-moments[1], -moments[0]]
                    };
                    let rotation = nodal_angles_rad([sign * angle; 2], [mi, mj]);
                    let du = increment(
                        &elastic,
                        [rotation[0] - previous[0], rotation[1] - previous[1]],
                    );
                    beam.update_state(&du, true, &ctx)
                        .unwrap_or_else(|e| panic!("{kind:?} {directional} {sign} {angle} {e}"));
                    let force = beam
                        .state_frame_load_response()
                        .unwrap()
                        .unwrap()
                        .flex_face_force_local;
                    let extra = beam.end_spring_rotations().unwrap();
                    assert!((force[1] - (mi + mj) / 6000.).abs() < 1e-3);
                    assert!((force[1] + force[7]).abs() < 1e-3);
                    let tangent = beam.tangent_stiffness(&ctx);
                    let delta = std::array::from_fn(|i| {
                        (0..12).map(|j| tangent.get(i, j) * du.data[j]).sum::<f64>()
                    });
                    let dm = elastic.axis.rotate_to_local(&delta);
                    for (i, m) in [mi, mj].into_iter().enumerate() {
                        let dof = 5 + 6 * i;
                        assert!(
                            (force[dof] - m).abs() < 1.,
                            "{kind:?} {directional} {sign} {angle} {i} {} {m}",
                            force[dof]
                        );
                        assert!((extra[i] - (sign * angle - m / S_NMM_PER_RAD)).abs() < 1e-11);
                        if angle == 0. {
                            assert!((dm[dof] - (m - previous_m[i])).abs() < 1.);
                        }
                    }
                    previous = rotation;
                    previous_m = [mi, mj];
                }
            }
        }
    }
}

#[test]
fn rc梁のひび割れ後の初回除荷で武田型と最大点指向型は同じ残留曲げになる() {
    use HysteresisModel::{Auto, MaxPointOriented, Retrograde, Takeda};
    for rule in [Auto, Takeda, Retrograde, MaxPointOriented] {
        let mut model = explicit_rc_reference_fixture();
        model.set_member_hysteresis(ElemId(0), rule);
        let data = &model.elements[0];
        let ctx = Ctx { model: &model };
        let elastic = BeamElement::new(data, &model);
        let mut beam = build_nonlinear_behavior(
            data,
            &model,
            StrengthBasis::MaterialStrength,
            AnalysisKind::Incremental,
            None,
        );
        let mut du = increment(&elastic, [0.003_042_065_334_522_725_5; 2]);
        beam.update_state(&du, true, &ctx).unwrap();
        for v in &mut du.data {
            *v = -*v;
        }
        beam.update_state(&du, true, &ctx).unwrap();
        let m = beam
            .state_frame_load_response()
            .unwrap()
            .unwrap()
            .flex_face_force_local;
        let expected_nmm = if rule != Retrograde {
            -30_300_061.234
        } else {
            0.
        };
        for end in [5, 11] {
            assert!(
                (m[end] - expected_nmm).abs() < 1.,
                "{rule:?} {end} {}",
                m[end]
            );
        }
    }
}

#[test]
fn 最大点指向型のrc梁は片端のひび割れ後に両端の曲げがゼロとなる点を通る() {
    let mut model = explicit_rc_reference_fixture();
    model.materials[1].strength_factor = Some(1.);
    model.sections[0].frame_use = Some(FrameSectionUse::Girder);
    directional_reference(&mut model, [None; 2]);
    model.set_member_hysteresis_th(ElemId(0), Some(HysteresisModel::MaxPointOriented));
    let data = &model.elements[0];
    let ctx = Ctx { model: &model };
    let elastic = BeamElement::new(data, &model);
    for end in [0, 1] {
        let mut beam = build_nonlinear_behavior(
            data,
            &model,
            StrengthBasis::Nominal,
            AnalysisKind::TimeHistory,
            None,
        );
        let mut angles = [0.; 2];
        let mut moments = [0.; 2];
        angles[end] = 0.003;
        moments[end] = 144_306_265.147_294_58;
        let loaded = nodal_angles_rad(angles, moments);
        beam.update_state(&increment(&elastic, loaded), true, &ctx)
            .unwrap();
        let saved = beam.serialize_checkpoint();
        beam.update_state(&increment(&elastic, [-0.011; 2]), false, &ctx)
            .unwrap();
        beam.revert_state();
        assert!(saved == beam.serialize_checkpoint());
        let mut residual = [0.; 2];
        residual[end] = 0.000_531_065_926_363_708_8;
        beam.update_state(
            &increment(&elastic, [residual[0] - loaded[0], residual[1] - loaded[1]]),
            true,
            &ctx,
        )
        .unwrap();
        let m = beam
            .state_frame_load_response()
            .unwrap()
            .unwrap()
            .flex_face_force_local;
        assert!(m[5].abs() < 1e-5 && m[11].abs() < 1e-5, "{end} {m:?}");
        let extra = beam.end_spring_rotations().unwrap();
        assert!((extra[end] - residual[end]).abs() < 1e-12 && extra[1 - end].abs() < 1e-12);
    }
}
