#[path = "support/secondary_materialization_model.rs"]
mod fixture;

use sepika_core::{ids::*, model::*};

#[test]
fn complete_overlap_uses_actual_primary_position_and_not_display_position() {
    let mut model = fixture::model();
    model.unassigned_beams[0].end_offsets_mm = [[0.0, 0.0, -300.0]; 2];
    assert_eq!(
        model.secondary_primary_overlap(&model.unassigned_beams[0]),
        None
    );
    model.elements[0].end_offsets_mm = [[0.0; 3]; 2];
    model.elements[0].nodes.reverse();
    assert_eq!(
        model.secondary_primary_overlap(&model.unassigned_beams[0]),
        Some(ElemId(0))
    );
    assert_eq!(
        model.secondary_boundary_overlap(&model.unassigned_beams[0]),
        None
    );
    assert_eq!(model.secondary_beam_axes().len(), 1);
}

#[test]
fn touching_at_one_end_or_covering_only_part_of_the_axis_is_not_complete_overlap() {
    let mut model = fixture::model();
    model.elements[0].end_offsets_mm = [[0.0; 3]; 2];
    for end in [3000.0, 9000.0] {
        model.unassigned_beams[0].ends =
            SecondaryMemberEnds::Detached([[0.0, 0.0, 3000.0], [end, 0.0, 3000.0]]);
        assert_eq!(
            model.secondary_primary_overlap(&model.unassigned_beams[0]),
            None
        );
    }
}

#[test]
fn complete_overlap_of_a_post_does_not_depend_on_registration_or_offset_display() {
    let mut model = fixture::model();
    model.elements[0].end_offsets_mm = [[0.0; 3]; 2];
    model.nodes[1].coord = [0., 0., 6000.];
    model.elements[0].section = None;
    let mut post = model.unassigned_beams.remove(0);
    post.kind = SecondaryMemberKind::Post;
    post.section = None;
    post.end_offsets_mm = [[100.0, 200.0, 300.0], [-400.0, 500.0, -600.0]];
    assert_eq!(model.secondary_primary_overlap(&post), Some(ElemId(0)));
    model.elements[0].kind = ElementKind::Brace {
        tension_only: false,
    };
    assert_eq!(model.secondary_primary_overlap(&post), None);
}
