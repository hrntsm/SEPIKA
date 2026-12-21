use sepika_core::{
    frame_gen::{frame_model, FrameSpec},
    ids::{ElemId, StoryId},
    model::{AdditionalWall, WallStiffnessBasis},
};
use sepika_edit::{AddStory, DeleteMember, DeleteStory, UndoStack};

#[test]
fn 方立て壁と明示区間は階と柱の再採番に追従し削除した基準柱を別の柱に置換しない() {
    let mut m = frame_model(&FrameSpec::default()).unwrap();
    let mut undo = UndoStack::default();
    let column = |id| WallStiffnessBasis::Column {
        element: ElemId(id),
        factor: 1.,
    };
    let cfg = &mut m.stress_cfg.irregularity;
    cfg.opening_piers.insert(StoryId(1), column(0));
    cfg.walls.push(AdditionalWall {
        story: StoryId(1),
        start_mm: [0., 0.],
        end_mm: [500., 0.],
        thickness_mm: 150.,
        stiffness: column(1),
    });
    let original = cfg.clone();
    assert!(undo.run(
        &mut m,
        Box::new(AddStory {
            name: "中間階".into(),
            elevation: Some(2000.),
            sl_offset_mm: Some(0.)
        })
    ));
    let cfg = &m.stress_cfg.irregularity;
    assert_eq!(cfg.opening_piers[&StoryId(2)], column(0));
    assert_eq!(cfg.walls[0].story, StoryId(2));
    undo.undo(&mut m);
    assert!(undo.run(&mut m, Box::new(DeleteStory { story: StoryId(1) })));
    assert!(m.stress_cfg.irregularity.opening_piers.is_empty());
    assert!(m.stress_cfg.irregularity.walls.is_empty());
    undo.undo(&mut m);
    assert_eq!(m.stress_cfg.irregularity, original);
    assert!(undo.run(&mut m, Box::new(DeleteMember { id: ElemId(0) })));
    let cfg = &m.stress_cfg.irregularity;
    assert_eq!(cfg.opening_piers[&StoryId(1)], column(u32::MAX));
    assert_eq!(cfg.walls[0].stiffness, column(0));
    undo.undo(&mut m);
    assert_eq!(m.stress_cfg.irregularity, original);
}
