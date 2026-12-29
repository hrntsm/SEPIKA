use super::*;
fn damper_and_fiber_model(
    kind: sepika_core::model::ElementKind,
    damper_kind: sepika_core::model::DamperKind,
) -> Model {
    use sepika_core::dof::Dof6Mask;
    use sepika_core::ids::{ElemId, MaterialId, NodeId, SectionId};
    use sepika_core::model::{
        DamperAttr, DamperProps, ElementData, ElementKind, EndCondition, ForceRegime, LocalAxis,
        Material, MaterialCategory, Node, Section,
    };
    let nodes = [
        [0.0, 0.0, 0.0],
        [0.0, 0.0, 1000.0],
        [2000.0, 0.0, 0.0],
        [5000.0, 0.0, 0.0],
    ]
    .into_iter()
    .enumerate()
    .map(|(i, coord)| Node {
        id: NodeId(i as u32),
        coord,
        restraint: if i % 2 == 0 {
            Dof6Mask::FIXED
        } else {
            Dof6Mask::FREE
        },
        mass: None,
        story: None,
        support_spring: None,
    })
    .collect();
    let element = |id, kind, nodes, section, reference| ElementData {
        id: ElemId(id),
        kind,
        nodes,
        section,
        local_axis: LocalAxis {
            ref_vector: reference,
        },
        end_cond: [EndCondition::Fixed; 2],
        force_regime: ForceRegime::Fiber,
        rigid_zone: Default::default(),
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        plastic_zone: Some(300.0),
        spring: None,
    };
    let section = Section {
        material: Some(MaterialId(0)),
        area: 20000.0,
        iy: 66666666.66666667,
        iz: 16666666.66666667,
        j: 1e6,
        depth: 200.0,
        width: 100.0,
        ..Section::zero(SectionId(0), "batch Fiber".into())
    };
    Model {
        nodes,
        elements: vec![
            element(
                0,
                ElementKind::Damper,
                smallvec::smallvec![NodeId(0), NodeId(1)],
                None,
                [1.0, 0.0, 0.0],
            ),
            element(
                1,
                kind,
                smallvec::smallvec![NodeId(2), NodeId(3)],
                Some(SectionId(0)),
                [0.0, 1.0, 0.0],
            ),
        ],
        sections: vec![section],
        materials: vec![Material {
            id: MaterialId(0),
            name: "steel".into(),
            category: MaterialCategory::Steel,
            young: 205000.0,
            poisson: 0.3,
            density: 0.0,
            shear: Some(78846.15),
            fc: None,
            fy: Some(235.0),
            approved_rebar: Default::default(),
            strength_factor: None,
            concrete_class: Default::default(),
        }],
        damper_attrs: vec![DamperAttr {
            elem: ElemId(0),
            props: DamperProps {
                kind: damper_kind,
                kd: 10.0,
                c0: 5.0,
                qy: 100.0,
                k2_ratio: 0.1,
                ..Default::default()
            },
        }],
        ..Default::default()
    }
}

fn real_batch(model: &Model) -> Vec<Box<dyn ElementBehavior>> {
    use sepika_element::factory::{build_nonlinear_behavior, StrengthBasis};
    model
        .elements
        .iter()
        .map(|e| {
            let mut behavior = build_nonlinear_behavior(
                e,
                model,
                StrengthBasis::Nominal,
                sepika_core::model::AnalysisKind::Incremental,
                None,
            );
            behavior.set_time_step(0.1);
            behavior
        })
        .collect()
}

#[test]
fn failed_fiber_batch_restores_uncommitted_damper_state_with_and_without_load_table() {
    use sepika_core::model::{DamperKind, ElementKind};
    for parallel in [false, true] {
        for damper_kind in [DamperKind::Maxwell, DamperKind::HystereticBilinear] {
            let kind = ElementKind::Beam;
            for trial_displacement in [1.0, 20.0] {
                let model = damper_and_fiber_model(kind, damper_kind);
                let dofmap = DofMap::build(&model);
                let ctx = Ctx { model: &model };
                let mut behaviors = real_batch(&model);
                let mut du = LocalVec {
                    data: smallvec::smallvec![0.0;12],
                };
                du.data[8] = 1.0;
                behaviors[0].update_state(&du, true, &ctx).unwrap();
                du.data[8] = trial_displacement - 1.0;
                behaviors[0].update_state(&du, false, &ctx).unwrap();
                let checkpoints: Vec<_> =
                    behaviors.iter().map(|b| b.serialize_checkpoint()).collect();
                let forces: Vec<_> = behaviors
                    .iter()
                    .map(|b| b.internal_force(&ctx).data)
                    .collect();
                let tangents: Vec<_> = behaviors
                    .iter()
                    .map(|b| b.tangent_stiffness(&ctx).data)
                    .collect();
                let mut bad = vec![0.0; dofmap.n_active()];
                bad[dofmap.active(8).unwrap() as usize] = 30.0;
                bad[dofmap.active(3 * 6 + 3).unwrap() as usize] = f64::MAX;
                for loaded in [false, true] {
                    let (error, element_label) = if loaded {
                        let error = apply_loaded_trial_mode(
                            &model,
                            &dofmap,
                            &mut behaviors,
                            &bad,
                            &[vec![], vec![]],
                            parallel,
                        )
                        .unwrap_err();
                        (error.to_string(), "要素 ID 1")
                    } else {
                        let error =
                            apply_du_trial_mode(&model, &dofmap, &mut behaviors, &bad, parallel)
                                .unwrap_err();
                        (error, "ElemId(1)")
                    };
                    assert!(
                        error.contains(element_label) && error.contains("構成則"),
                        "{error}"
                    );
                    for (i, b) in behaviors.iter().enumerate() {
                        assert_eq!(b.serialize_checkpoint(), checkpoints[i]);
                        assert_eq!(b.internal_force(&ctx).data, forces[i]);
                        assert_eq!(b.tangent_stiffness(&ctx).data, tangents[i]);
                    }
                }
                let mut control = real_batch(&model);
                for (b, cp) in control.iter_mut().zip(&checkpoints) {
                    b.deserialize_checkpoint(cp).unwrap();
                }
                for batch in [&mut behaviors, &mut control] {
                    for b in batch.iter_mut() {
                        b.commit_state();
                    }
                    let committed: Vec<_> =
                        batch.iter().map(|b| b.serialize_checkpoint()).collect();
                    let committed_forces: Vec<_> =
                        batch.iter().map(|b| b.internal_force(&ctx).data).collect();
                    let committed_tangents: Vec<_> = batch
                        .iter()
                        .map(|b| b.tangent_stiffness(&ctx).data)
                        .collect();
                    let mut good = vec![0.0; dofmap.n_active()];
                    good[dofmap.active(8).unwrap() as usize] = 5.0;
                    apply_du_trial_mode(&model, &dofmap, batch, &good, parallel).unwrap();
                    for (i, b) in batch.iter_mut().enumerate() {
                        b.revert_state();
                        assert_eq!(b.serialize_checkpoint(), committed[i]);
                        assert_eq!(b.internal_force(&ctx).data, committed_forces[i]);
                        assert_eq!(b.tangent_stiffness(&ctx).data, committed_tangents[i]);
                    }
                    apply_du_trial_mode(&model, &dofmap, batch, &good, parallel).unwrap();
                }
                for (b, c) in behaviors.iter().zip(&control) {
                    assert_eq!(b.serialize_checkpoint(), c.serialize_checkpoint());
                    assert_eq!(b.internal_force(&ctx).data, c.internal_force(&ctx).data);
                    assert_eq!(
                        b.tangent_stiffness(&ctx).data,
                        c.tangent_stiffness(&ctx).data
                    );
                }
            }
        }
    }
}
