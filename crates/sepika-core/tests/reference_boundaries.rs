#[path = "support/reference_model.rs"]
mod reference_model;

use reference_model::{baseline, record, NODE_REFERENCES, STORY_REFERENCES};
use sepika_core::{dof::Dof6Mask, error::CoreError, ids::*, model::*};

#[test]
fn typed_references_require_existing_targets() {
    baseline().validate_reference_ids().unwrap();
    for (targets, kind, valid_ids, missing_ids) in [
        (NODE_REFERENCES, "Node", &[0, 2][..], &[3, u32::MAX][..]),
        (STORY_REFERENCES, "Story", &[0][..], &[1, 3, u32::MAX][..]),
    ] {
        for &(target, attach) in targets {
            for &id in valid_ids {
                let mut model = baseline();
                attach(&mut model, id);
                assert_eq!(model.validate_reference_ids(), Ok(()), "{target}: {id}");
            }
            for &missing in missing_ids {
                let mut model = baseline();
                attach(&mut model, missing);
                let error = model.validate_reference_ids().unwrap_err();
                assert!(
                    matches!(&error, CoreError::DanglingRef(reason) if reason.ends_with(&format!(" -> {kind} {missing}"))),
                    "{target}: {error}"
                );
                assert_eq!(model.validate(), Err(error), "{target}");
            }
        }
    }
}

#[test]
fn stale_generation_values_and_inactive_owners_are_valid() {
    let mut model = baseline();
    model.generated_masters = vec![NodeId(2)];
    model.nodes[2].restraint = Dof6Mask::FREE;
    let record = record(&mut model);
    record.input_key = vec![255];
    record.output_key = vec![254];
    record.calculated_weights = vec![(StoryId(0), 999.)];
    record.automatic_diaphragms = vec![Constraint::rigid_diaphragm(
        StoryId(0),
        NodeId(2),
        vec![NodeId(1)],
    )];
    record.automatic_master_restraints = vec![(NodeId(2), Dof6Mask::FIXED)];
    assert!(model.validate_reference_ids().is_ok());
    assert!(!model.is_automatic_seismic_master_restraint(NodeId(2)));
    model
        .constraints
        .push(Constraint::rigid_diaphragm(StoryId(0), NodeId(0), vec![]));
    assert!(model.validate_reference_ids().is_ok());
    assert!(Model::default().validate_reference_ids().is_ok());
}
