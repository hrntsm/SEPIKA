use super::*;
use sepika_solver::dynamic::lumped_mass::{reduction::IdentificationSource, StoryIdentification};

pub(super) fn fit(
    inp: &LumpedMassBuildInput<'_>,
    dir: SeismicDir,
    base: &LumpedMassModel,
    bending: Option<(&[f64], &[f64])>,
) -> JobResult<Vec<StoryIdentification>> {
    fit_inner(inp, dir, base, bending).map_err(|error| super::identification_error(inp, dir, error))
}

fn fit_inner(
    inp: &LumpedMassBuildInput<'_>,
    dir: SeismicDir,
    base: &LumpedMassModel,
    bending: Option<(&[f64], &[f64])>,
) -> JobResult<Vec<StoryIdentification>> {
    let po = pushover_of(inp, dir)?;
    let source = IdentificationSource::new(inp.model, po).map_err(|e| {
        JobError::InvalidInput(format!(
            "{dir:?}方向全層: {}",
            JobError::InvalidInput(e.to_string())
        ))
    })?;
    let elastic = static_of(inp, dir)?;
    source
        .identify(
            elastic,
            dir,
            base,
            bending,
            inp.target_drift_angle,
            inp.secant_ratio,
        )
        .map_err(|error| JobError::InvalidInput(error.to_string()))
}

#[cfg(test)]
mod tests {
    use super::*;
    use sepika_core::ids::ElemId;
    use sepika_solver::nonlinear::pushover::{
        CapacityPoint, MemberShearDiagnostic, MemberShearYield, PushoverStep, PushoverTarget,
        ShearYieldEvent,
    };

    fn source_limit(po: &PushoverResult) -> Result<(usize, f64), sepika_math::solver::SolveError> {
        let mut model = super::super::bending_shear_model::two_story_column_model();
        model.stories[2].elevation = Some(7000.0);
        model.nodes[2].coord[2] = 7000.0;
        IdentificationSource::new(&model, po).map(|source| source.limit())
    }

    fn three_step_source() -> PushoverResult {
        let mut po = super::super::tests::empty_pushover();
        for i in 0..3 {
            let d = 10.0 * i as f64;
            po.capacity_curve.push(CapacityPoint {
                step: i,
                roof_disp: 2.0 * d,
                base_shear: 0.0,
                story_drift: vec![d, d],
                story_shear: vec![0.0; 2],
            });
            po.steps.push(PushoverStep {
                load_factor: [0.0, 0.5, 1.5][i as usize],
                top_disp: 2.0 * d,
                base_shear: 0.0,
                story_drifts: vec![d, d],
                floor_disp: Vec::new(),
            });
        }
        po
    }

    #[test]
    fn source_target_first_arrival_interpolates_each_criterion_and_ignores_later_data() {
        let mut po = three_step_source();
        for (target, expected) in [
            (
                PushoverTarget {
                    max_disp: Some(30.0),
                    max_drift_angle: None,
                    min_stiffness_ratio: None,
                },
                0.5,
            ),
            (
                PushoverTarget {
                    max_disp: Some(25.0),
                    max_drift_angle: Some(0.004),
                    min_stiffness_ratio: None,
                },
                0.2,
            ),
            (
                PushoverTarget {
                    max_disp: Some(22.0),
                    max_drift_angle: Some(0.004),
                    min_stiffness_ratio: None,
                },
                0.1,
            ),
            (
                PushoverTarget {
                    max_disp: None,
                    max_drift_angle: None,
                    min_stiffness_ratio: None,
                },
                0.5,
            ),
        ] {
            po.target = Some(target);
            let (index, fraction) = source_limit(&po).unwrap();
            assert_eq!(index, 2);
            assert!((fraction - expected).abs() < 1e-12);
        }
        po.target = Some(PushoverTarget {
            max_disp: Some(100.0),
            max_drift_angle: None,
            min_stiffness_ratio: None,
        });
        assert!(source_limit(&po)
            .unwrap_err()
            .to_string()
            .contains("未到達"));
        po.target = None;
        assert!(source_limit(&po)
            .unwrap_err()
            .to_string()
            .contains("未記録"));
    }

    #[test]
    fn source_target_excludes_interpolation_from_an_rc_reference_step() {
        let mut po = three_step_source();
        po.shear_yields.push(ShearYieldEvent {
            step: 2,
            elem: ElemId(4),
            detail: Some(MemberShearYield {
                at_i: true,
                is_rc: true,
                shear_n: [120.0, 0.0],
                limit_n: 100.0,
                governing_axis: Some(0),
                exactly_at_limit: false,
            }),
        });
        let target = |max_disp| PushoverTarget {
            max_disp: Some(max_disp),
            max_drift_angle: None,
            min_stiffness_ratio: None,
        };
        po.target = Some(target(20.0));
        assert_eq!(source_limit(&po).unwrap(), (1, 1.0));
        po.target = Some(target(30.0));
        let failure = source_limit(&po).unwrap_err().to_string();
        assert!(failure.contains("部材ID 4 i端 step 2"));
        assert!(failure.contains("参考結果"));

        let detail = po.shear_yields[0].detail.as_mut().unwrap();
        detail.shear_n = [100.0, 0.0];
        detail.exactly_at_limit = true;
        assert_eq!(source_limit(&po).unwrap(), (2, 0.5));

        po.shear_diagnostics.push(MemberShearDiagnostic {
            step: 0,
            elem: ElemId(9),
            at_i: None,
            is_rc: true,
            reason: "内点のせん断耐力が未確認".into(),
        });
        let failure = source_limit(&po).unwrap_err().to_string();
        assert!(failure.contains("部材ID 9 可撓部区間 step 0"));
        assert!(failure.contains("内点のせん断耐力が未確認"));
    }
}
