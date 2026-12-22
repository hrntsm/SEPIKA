use super::{Fiber, FiberSection, Material, UniaxialMaterial};
use crate::{factory::StrengthBasis, frame::beam::RcAttachedStrip};
use sepika_core::{material_grade, model::MaterialCategory};

// 梁主筋の全数降伏の対象には壁筋を含めない。
pub(crate) const WALL_BAR: usize = 3;
pub(super) const WALL_CONCRETE: usize = 4;

pub(super) fn wall_yield_mpa(mat: Option<&Material>, basis: StrengthBasis) -> Result<f64, String> {
    let mat = mat
        .filter(|m| {
            m.category == MaterialCategory::Rebar
                && sepika_core::standard_material::rebar_grade_strength(&m.name).is_some()
        })
        .ok_or("壁筋の鉄筋材料を確認できません")?;
    if basis == StrengthBasis::MaterialStrength {
        if let Some(reason) = material_grade::rebar_material_strength_issue(mat) {
            return Err(reason.to_string());
        }
    }
    mat.fy
        .map(|fy| fy * basis.main_rebar_factor(Some(mat)))
        .filter(|fy| fy.is_finite() && *fy > 0.)
        .ok_or_else(|| "降伏強度が正の有限値ではありません".into())
}

pub(super) fn integrate_strip(
    section: &mut FiberSection,
    mats: &mut Vec<Box<dyn UniaxialMaterial>>,
    wall: &RcAttachedStrip<'_>,
    ratio: f64,
    concrete: &dyn UniaxialMaterial,
    rebar: &dyn UniaxialMaterial,
) {
    // 壁端での圧縮ひずみも追跡できるよう、両縁を含む複合 Simpson 積分とする。
    let span_mm = wall.end_mm - wall.start_mm;
    const N: usize = 20;
    for i in 0..=N {
        let x = wall.start_mm + span_mm * (i as f64 / N as f64);
        let weight = if i == 0 || i == N {
            1.
        } else if i % 2 == 0 {
            2.
        } else {
            4.
        };
        let area = span_mm.abs() * wall.thickness_mm * weight / (3. * N as f64);
        let mut add = |cross_mm, area, material, law: &dyn UniaxialMaterial| {
            let [y, z] = if wall.plane == 0 {
                [x, cross_mm]
            } else {
                [cross_mm, x]
            };
            section.fibers.push(Fiber {
                y,
                z,
                area,
                material,
            });
            mats.push(law.clone_box());
        };
        for (position, w) in [(-0.5, 1.), (0., 4.), (0.5, 1.)] {
            add(
                position * wall.thickness_mm,
                area * w / 6.,
                WALL_CONCRETE,
                concrete,
            );
        }
        add(0., area * ratio, WALL_BAR, rebar);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::frame::fiber::{
        concrete_fiber_material, steel_fiber_material, FiberBeam, GaussPoint,
    };
    use sepika_core::{
        ids::{MaterialId, SectionId, WallPlateId},
        model::{AnalysisKind, ForceRegime, HysteresisModel},
        section_shape::{
            BeamStirrup, RcBeamRebar, RebarSize, SectionShape, StandardRebar, WallBar,
        },
    };

    fn strip(start_mm: f64, end_mm: f64, thickness_mm: f64) -> RcAttachedStrip<'static> {
        let bar = WallBar::single(StandardRebar::D10, 150.);
        RcAttachedStrip {
            plate: WallPlateId(0),
            plane: 0,
            start_mm,
            end_mm,
            thickness_mm,
            axial: bar,
            transverse: bar,
            axial_material: None,
            transverse_material: None,
        }
    }

    #[test]
    fn 直交する壁の面積と一次二次モーメントを本体中心で積分する() {
        let mut sec = FiberSection { fibers: vec![] };
        let mut mats = vec![];
        let law = steel_fiber_material(1., Some(1.));
        let mut side = strip(-100., -400., 100.);
        side.plane = 1;
        for wall in [strip(200., 800., 100.), side] {
            integrate_strip(&mut sec, &mut mats, &wall, 0.01, law.as_ref(), law.as_ref());
        }
        let gp = GaussPoint::new(0., sec, mats);
        let d = gp.cached_stiff;
        let expected = [
            [90900., -7575000., -30300000.],
            [-7575000., 2171000000., 0.],
            [-30300000., 0., 16993000000.],
        ];
        for a in 0..3 {
            for b in 0..3 {
                assert!((d[a][b] - expected[a][b]).abs() < 1e-5, "{d:?}")
            }
        }
    }

    // 正の曲率で指定位置のひずみを固定し、軸力を満たす曲率を探す。引張正。
    fn bending_state(
        gp: &mut GaussPoint,
        axial_n: f64,
        y_mm: f64,
        strain: f64,
        upper: f64,
    ) -> (f64, f64, f64) {
        let (mut lo, mut hi) = (0., upper);
        for _ in 0..65 {
            let k = (lo + hi) / 2.;
            let e = strain + k * y_mm;
            let n: f64 = gp
                .section
                .fibers
                .iter()
                .zip(&gp.mats)
                .map(|(f, m)| m.probe(e - k * f.y).0 * f.area)
                .sum();
            if n.is_finite() && (n - axial_n).abs() < 1e-4 {
                gp.update_trial(&[e, 0., k], 0).unwrap();
                assert!((gp.cached_force[0] - axial_n).abs() < 1e-3);
                return (gp.cached_force[2] / 1e6, e, k);
            }
            if !n.is_finite() || (n > axial_n) == (y_mm > 0.) {
                hi = k;
            } else {
                lo = k;
            }
        }
        panic!("軸力が釣り合わない");
    }

    #[test]
    fn 片側の壁の弾性図心と正負断面係数は付十の矩形合成値と一致する() {
        let law = steel_fiber_material(1., Some(1.));
        let mut sec = FiberSection { fibers: vec![] };
        let mut mats = vec![];
        integrate_strip(
            &mut sec,
            &mut mats,
            &strip(375., 1625., 150.),
            0.,
            law.as_ref(),
            law.as_ref(),
        );
        let d = GaussPoint::new(0., sec, mats).cached_stiff;
        let area = 262500. + d[0][0];
        let center = -d[0][2] / area;
        let inertia = 12304687500. + d[2][2] - area * center * center;
        assert!((center - 416.666666667).abs() < 1e-6);
        assert!((inertia - 146093750000.).abs() < 0.001);
        assert!((inertia / (1625. - center) - 120905172.).abs() < 1.);
        assert!((inertia / (375. + center) - 184539474.).abs() < 1.);
    }

    #[test]
    fn 壁なし矩形柱梁の主筋降伏ひずみ時曲げと集中ばねの比較() {
        for beam in [false, true] {
            let mut m = super::super::tests::rc_fiber_model();
            if beam {
                m.nodes[1].coord = [5000., 0., 0.];
                m.elements[0].local_axis.ref_vector = [0., 0., 1.];
                let shape = SectionShape::RcBeamRect {
                    b: 350.,
                    d: 600.,
                    rebar: RcBeamRebar {
                        main_dia: RebarSize::Standard(StandardRebar::D25),
                        top: vec![4],
                        bottom: vec![4],
                        cover: 40.,
                        stirrup: BeamStirrup {
                            dia: RebarSize::DiameterMm(10.),
                            pitch: 100.,
                            legs: 2,
                        },
                    },
                };
                let mut sec = shape.to_section(SectionId(0), "G".into());
                sec.material = Some(MaterialId(0));
                sec.rebar_material = Some(MaterialId(1));
                sec.shear_rebar_material = Some(MaterialId(1));
                m.sections[0] = sec;
            }
            let kind = AnalysisKind::Incremental;
            let basis = StrengthBasis::Nominal;
            let mut fiber = FiberBeam::try_for_member(&m.elements[0], &m, basis, kind).unwrap();
            if beam {
                let beam = crate::frame::beam::BeamElement::try_new(&m.elements[0], &m).unwrap();
                let k = beam.local_stiffness_raw();
                let tangent = fiber.hinge_tangent(&fiber.hinge).unwrap();
                // 内法5 mの逆対称曲げ。曲げ柔性と長方形のせん断柔性を足した初期勾配。
                for value in [k.get(1, 1), tangent.get(1, 1)] {
                    assert!((value / 1000. - 14.517913108).abs() < 1e-8, "{value}");
                }
                let mut disp = [0.; 12];
                disp[7] = 0.0001;
                fiber.solve_hinges(&disp).unwrap();
                let force = FiberBeam::hinge_internal_force(&fiber.hinge, &disp);
                assert!((force[7] - 1.45179131).abs() < 1e-5, "{force:?}");
                fiber = FiberBeam::try_for_member(&m.elements[0], &m, basis, kind).unwrap();
            }
            let gp = &mut fiber.gauss_points[0];
            let edge = gp
                .section
                .fibers
                .iter()
                .filter(|f| f.material == 1)
                .map(|f| f.y)
                .reduce(f64::min)
                .unwrap();
            let (my, eps, k) = bending_state(gp, 0., edge, 345. / 205000., 0.00002);
            m.elements[0].force_regime = ForceRegime::ConcentratedSpring;
            if beam {
                use sepika_core::model::RcBeamReference::AntisymmetricHalfMemberWithoutAxialForce;
                m.set_member_rc_beam_reference(
                    m.elements[0].id,
                    Some(AntisymmetricHalfMemberWithoutAxialForce),
                );
            }
            let spring =
                crate::factory::build_hinge_view(&m.elements[0], &m, basis, kind, 0., 8, 8)
                    .unwrap();
            let h = &fiber.hinge;
            let lp = h.lp_mm[0][0];
            let elastic_rad = my * 1e6 / (h.k_el.get(5, 5) + h.k_el.get(5, 11));
            let extra_rad = lp * (k - my * 1e6 / h.d0[0][2][2]);
            let theta = elastic_rad + extra_rad;
            let mut u = [0.; 12];
            u[5] = -theta;
            u[11] = -theta;
            u[6] = 2. * eps * lp;
            fiber.solve_hinges(&u).unwrap();
            let gp = &mut fiber.gauss_points[0];
            assert!(gp.cached_force[0].abs() < 1e-3);
            assert!((gp.cached_force[2] / 1e6 - my).abs() < 1e-5);
            let point = spring.backbone.expect("軸力ゼロの逆対称基準")[2];
            let spring_my = point[1] / 1e6;
            eprintln!("梁={beam} ファイバー M={my} kN·m 弾性角={elastic_rad} 追加角={extra_rad} 集中ばね M={spring_my} kN·m 追加角={}",point[0]);
            if beam {
                let total = spring.total_backbone.unwrap()[2][0];
                assert!((elastic_rad / (total - point[0]) - 1.).abs() < 0.03);
                assert!(theta < total && extra_rad > 0.);
            } else {
                for f in &mut gp.section.fibers {
                    if f.material == 1 && f.y.abs() < edge.abs() - 1e-6 {
                        f.area = 0.;
                    }
                }
                let (edge_only, _, _) = bending_state(gp, 0., edge, 345. / 205000., 0.00002);
                eprintln!("柱の中間筋除外時 {edge_only} kN·m");
                assert!((edge_only / spring_my - 1.).abs() < 0.05 && edge_only < my);
            }
            assert!((my / spring_my - 1.).abs() < if beam { 0.03 } else { 0.2 });
        }
    }

    #[test]
    fn 両側袖壁付き柱と上下壁付き梁の壁端圧縮強度時の曲げ() {
        for column in [true, false] {
            let (b, d, fc, e, t, h, fy, fs, ratio, axial) = if column {
                (
                    250., 250., 48.1, 31000., 125., 250., 389., 403., 0.0051, -162000.,
                )
            } else {
                (200., 300., 34.8, 26000., 80., 350., 365., 295., 0.0023, 0.)
            };
            let law = concrete_fiber_material(Some(fc), e, HysteresisModel::Retrograde);
            let main = steel_fiber_material(205000., Some(fy));
            let bar = steel_fiber_material(205000., Some(fs));
            let mut sec = sepika_section::fiber::rect_fiber_section(d, b, 40, 10, 0);
            let mut mats: Vec<_> = sec.fibers.iter().map(|_| law.clone_box()).collect();
            let layers = if column {
                vec![(-84., 4.), (0., 2.), (84., 4.)]
            } else {
                vec![(-120., 3.), (120., 3.)]
            };
            for (y, n) in layers {
                sec.fibers.push(Fiber {
                    y,
                    z: 0.,
                    area: n * if column { 198.6 } else { 126.7 },
                    material: 1,
                });
                mats.push(main.clone_box());
            }
            for sign in [-1., 1.] {
                integrate_strip(
                    &mut sec,
                    &mut mats,
                    &strip(sign * d / 2., sign * (d / 2. + h), t),
                    ratio,
                    law.as_ref(),
                    bar.as_ref(),
                );
            }
            let mut gp = GaussPoint::new(0., sec, mats);
            let (moment, _, _) =
                bending_state(&mut gp, axial, d / 2. + h, -law.reference_strain(), 0.00008);
            eprintln!(
                "column {column} M {moment} Q {}",
                moment / if column { 1.6 } else { 1.14 }
            );
            // CWJ2A 実験最大199.8 kN、SP-J1 北側は表3の全断面平均応力度比から換算。
            let (span_m, q_kn) = if column { (1.6, 199.8) } else { (1.14, 149.36) };
            assert!((moment / span_m / q_kn - 1.).abs() < 0.20);
            // 試験体図の実配筋。縮小模型の細径筋・端部補強を製品の等分布筋と区別する。
            let mut section = gp.section.clone();
            let mut materials = gp.mats;
            for f in &mut section.fibers {
                if f.material == WALL_BAR {
                    f.area = 0.;
                }
            }
            let rows: &[(f64, f64, f64)] = if column {
                &[
                    (140., 31.67, 403.),
                    (240., 31.67, 403.),
                    (340., 31.67, 403.),
                ]
            } else {
                &[
                    (175., 14.05, 295.),
                    (325., 14.05, 295.),
                    (425., 31.67, 345.),
                    (475., 31.67, 345.),
                ]
            };
            for &(position, area, strength) in rows {
                for sign in [-1., 1.] {
                    section.fibers.push(Fiber {
                        y: sign * position,
                        z: 0.,
                        area: 2. * area,
                        material: WALL_BAR,
                    });
                    materials.push(steel_fiber_material(205000., Some(strength)));
                }
            }
            let mut measured = GaussPoint::new(0., section, materials);
            let equivalent = bending_state(
                &mut measured,
                axial,
                d / 2. + h,
                -law.reference_strain(),
                0.00008,
            )
            .0 / span_m;
            eprintln!("column {column} 実配筋 Q {equivalent}");
            assert!((equivalent - q_kn).abs() < (moment / span_m - q_kn).abs());
            let error = measured
                .update_trial(&[0., 0., 1.01 * law.reference_strain() / (d / 2. + h)], 0)
                .unwrap_err();
            assert!(
                matches!(error,crate::behavior::ElementUpdateError::ConcreteCompressionLimit(s) if s.contains("付帯壁"))
            );
        }
    }
}
