use super::{Fiber, FiberBeam, FiberSection, GaussPoint, RcBeamEndState};

/// 架構と独立にRC矩形梁の実柱面を追跡する検定用断面。端ごとに初期荷重から履歴を与える。
pub struct RcBeamFaceSection {
    point: GaussPoint,
    strain: Option<[f64; 3]>,
}

impl RcBeamFaceSection {
    pub(super) fn new(source: &GaussPoint) -> Self {
        let fibers = source
            .section
            .fibers
            .iter()
            .map(|f| Fiber {
                y: f.y,
                z: f.z,
                area: f.area,
                material: f.material,
            })
            .collect();
        let mats = source.mats.iter().map(|m| m.clone_box()).collect();
        Self {
            point: GaussPoint::new(source.xi, FiberSection { fibers }, mats),
            strain: Some([0.0; 3]),
        }
    }

    /// 確定した総断面力（引張正のN [N]、局所My・Mz [N·mm]）と幅・せい [mm] から応答を確定する。
    /// 釣合いまたは材料状態を確認できないステップ以降は `None`。
    pub fn advance(
        &mut self,
        actions: [f64; 3],
        width_mm: f64,
        depth_mm: f64,
    ) -> Option<RcBeamEndState> {
        let mut eta = self.strain.take()?;
        if !actions.iter().all(|v| v.is_finite()) {
            return None;
        }
        let gp = &mut self.point;
        let end = usize::from(gp.xi > 0.0);
        gp.update_trial(&eta, end).ok()?;
        for _ in 0..80 {
            let (scales, lu) = FiberBeam::section_lu(&gp.cached_stiff).ok()?;
            let residual: [f64; 3] = std::array::from_fn(|i| actions[i] - gp.cached_force[i]);
            if (0..3).all(|i| {
                let scale = gp.force_scale(i);
                scale.is_finite()
                    && residual[i].abs() <= 1e-10 * scale.max(actions[i].abs()).max(1.0)
            }) {
                let state = gp.rc_beam_state(eta, width_mm, depth_mm);
                if state == RcBeamEndState::Unavailable {
                    return None;
                }
                for material in &mut gp.mats {
                    material.commit();
                }
                self.strain = Some(eta);
                return Some(state);
            }
            let rhs: [f64; 3] = std::array::from_fn(|i| residual[i] / scales[i]);
            let delta = lu.solve(&rhs, 1).ok()?;
            // ひび割れで応力が不連続に変わるので、残差の単調減少は求めず圧縮域の逸脱を避ける。
            eta = (0..30).find_map(|cut| {
                let step = 0.5_f64.powi(cut);
                let trial = std::array::from_fn(|i| eta[i] + step * delta[i] / scales[i]);
                gp.update_trial(&trial, end).ok().map(|()| trial)
            })?;
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::behavior::{Ctx, ElementBehavior, LocalVec};
    use crate::factory::StrengthBasis;
    use sepika_core::ids::{MaterialId, SectionId};
    use sepika_core::model::{AnalysisKind, Model};
    use sepika_core::section_shape::{BeamStirrup, RcBeamRebar, RebarSize, SectionShape};
    use sepika_section::fiber::{section_response, SectionStrain};

    fn beam() -> (Model, FiberBeam) {
        let mut model = super::super::tests::rc_fiber_model();
        let shape = SectionShape::RcBeamRect {
            b: 500.0,
            d: 500.0,
            rebar: RcBeamRebar {
                main_dia: RebarSize::DiameterMm(25.0),
                top: vec![4],
                bottom: vec![3],
                cover: 40.0,
                stirrup: BeamStirrup {
                    dia: RebarSize::DiameterMm(10.0),
                    pitch: 100.0,
                    legs: 2,
                },
            },
        };
        let mut section = shape.to_section(SectionId(0), "上下非対称RC梁".into());
        section.material = Some(MaterialId(0));
        section.rebar_material = Some(MaterialId(1));
        section.shear_rebar_material = Some(MaterialId(1));
        model.sections[0] = section;
        let beam = FiberBeam::with_plastic_zone(
            &model.elements[0],
            &model,
            250.0,
            StrengthBasis::MaterialStrength,
            AnalysisKind::Incremental,
        );
        (model, beam)
    }

    #[test]
    fn rc_beam_face_follows_biaxial_loading_unloading_and_reloading() {
        use RcBeamEndState::*;
        let (_, mut beam) = beam();
        let mut face = beam.rc_beam_face_section(1).unwrap();
        let reference = &mut beam.gauss_points[0];
        for (step, (eps0, ky, kz, expected)) in [
            (0.00001, 0.1e-6, -0.15e-6, BeforeYield),
            (0.00045, 0.3e-6, -5e-6, BeforeYield),
            (0.00100, 0.4e-6, -10e-6, TopYield),
            (0.00070, 0.3e-6, -7e-6, BeforeYield),
            (0.00100, 0.4e-6, -10e-6, BeforeYield),
            (0.00095, 0.8e-6, -12e-6, CompressionLimit),
        ]
        .into_iter()
        .enumerate()
        {
            let (force, _) = section_response(
                &reference.section,
                SectionStrain { eps0, ky, kz },
                &mut reference.mats,
            );
            for material in &mut reference.mats {
                material.commit();
            }
            let actions = [force.n, force.my, force.mz];
            let state = face.advance(actions, 500.0, 500.0);
            assert_eq!(state, Some(expected), "step={step}");
            for (actual, target) in face.point.cached_force.into_iter().zip(actions) {
                approx::assert_relative_eq!(actual, target, max_relative = 1e-8, epsilon = 1e-5);
            }
            for (actual, target) in face.strain.unwrap().into_iter().zip([eps0, ky, kz]) {
                approx::assert_relative_eq!(actual, target, epsilon = 1e-11);
            }
        }
    }

    #[test]
    fn rc_beam_face_cannot_resume_after_no_equilibrium_or_start_after_loading() {
        let (model, mut beam) = beam();
        let before = beam.serialize_checkpoint();
        let mut face = beam.rc_beam_face_section(0).unwrap();
        assert_eq!(face.advance([-100e6, 0.0, 0.0], 500.0, 500.0), None);
        assert_eq!(face.advance([0.0; 3], 500.0, 500.0), None);
        assert_eq!(beam.serialize_checkpoint(), before);
        let du = LocalVec {
            data: smallvec::smallvec![0.0; 12],
        };
        beam.update_state(&du, true, &Ctx { model: &model })
            .unwrap();
        assert!(beam.rc_beam_face_section(0).is_none());
    }
}
