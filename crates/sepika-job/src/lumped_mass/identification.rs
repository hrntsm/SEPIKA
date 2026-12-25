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
    check_source_design(po, dir, &source).map_err(JobError::InvalidInput)?;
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

fn check_source_design(
    po: &PushoverResult,
    dir: SeismicDir,
    source: &IdentificationSource<'_>,
) -> Result<(), String> {
    let (last, _) = source.limit();
    let limit_step = po.capacity_curve[last].step;
    if let Some(reason) =
        sepika_design_jp::secondary::holding_capacity::design_unavailable_at(po, limit_step)
    {
        return Err(format!(
            "{dir:?}方向全層: 同定上限step {limit_step}の応答は骨格曲線の参照に採用できません。{reason}"
        ));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use sepika_core::ids::ElemId;
    use sepika_design_jp::steel::limits::SteelLimitCriteria;
    use sepika_solver::nonlinear::pushover::{
        CapacityPoint, MemberShearYield, PushoverStep, PushoverTarget, ShearYieldEvent,
        SteelLimitCheck, SteelLimitKind, SteelLimitRecord,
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
    fn source_target_retains_rc_reference_step_as_mechanical_response() {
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
        po.target = Some(PushoverTarget {
            max_disp: Some(20.0),
            max_drift_angle: None,
            min_stiffness_ratio: None,
        });
        assert_eq!(source_limit(&po).unwrap(), (1, 1.0));
    }

    #[test]
    fn source_limit_accepts_width_warning_and_rejects_uncomputed_steel() {
        let mut model = super::super::bending_shear_model::two_story_column_model();
        model.stories[2].elevation = Some(7000.0);
        model.nodes[2].coord[2] = 7000.0;
        let mut po = three_step_source();
        po.target = Some(PushoverTarget::from_max_disp(20.0));
        let check = SteelLimitCheck {
            at_i: None,
            member: ElemId(2),
            interval_mm: None,
            kind: SteelLimitKind::BeamWidthThickness,
            ratio: Some(1.2),
            detail: "幅厚比超過の警告".into(),
            stop_at_capacity: false,
            ends: [false; 2],
        };
        assert!(!check.prevents_design_adoption());
        po.steel_limit_checks = vec![SteelLimitRecord { step: 1, check }];
        let source = IdentificationSource::new(&model, &po).unwrap();
        assert_eq!(source.limit().0, 1);
        assert!(check_source_design(&po, SeismicDir::X, &source).is_ok());

        let mut rejected = po.clone();
        rejected.steel_limit_checks[0].check.ratio = None;
        let source = IdentificationSource::new(&model, &rejected).unwrap();
        let reason = check_source_design(&rejected, SeismicDir::X, &source).unwrap_err();
        assert!(reason.contains("鋼部材の別途照査"), "{reason}");
        assert!(reason.contains("部材ID 2"), "{reason}");
        assert!(reason.contains("同定上限step 1"), "{reason}");
    }
}
