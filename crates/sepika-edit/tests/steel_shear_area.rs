use sepika_core::ids::SectionId;
use sepika_core::model::{FrameSectionUse, Model, PropertyBasis, SectionPropertyBasis};
use sepika_core::section_shape::SectionShape;
use sepika_edit::{
    EditSectionShape, ResetSectionShearArea, SectionField, SetSectionField, UndoStack,
};

const ID: SectionId = SectionId(0);

fn model_with_section(shape: &SectionShape) -> Model {
    let mut model = Model::default();
    let mut section = shape.to_section(ID, "S1".into());
    section.frame_use = Some(FrameSectionUse::Girder);
    model.sections.push(section);
    model
}

fn change_shape(new_shape: SectionShape) -> Box<EditSectionShape> {
    Box::new(EditSectionShape {
        section: ID,
        new_shape,
        frame_use: Some(FrameSectionUse::Girder),
    })
}

fn supply(field: SectionField, value: f64) -> Box<SetSectionField> {
    Box::new(SetSectionField {
        id: ID,
        field,
        value,
    })
}

#[test]
fn invalid_values_leave_section_and_history_intact() {
    let mut model = model_with_section(&SectionShape::SteelRoundBar { dia: 40.0 });
    let before = model.sections.clone();
    let mut history = UndoStack::new();
    assert!(history.run(&mut model, supply(SectionField::AsY, 950.0)));
    history.undo(&mut model);
    let revision = history.revision();
    for field in [SectionField::AsY, SectionField::AsZ] {
        for value in [0.0, -1.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            assert!(!history.run(&mut model, supply(field, value)));
            assert!(history.last_error().unwrap().contains("正の有限値"));
            assert_eq!(model.sections, before);
            assert_eq!(history.revision(), revision);
        }
    }
    history.redo(&mut model);
    assert_eq!(model.sections[0].as_y, 950.0);
}

#[test]
fn catalog_and_direct_inputs_survive_radius_but_not_dimension_changes() {
    let shape = |height, radius| SectionShape::SteelH {
        height,
        width: 200.0,
        web_thick: 9.0,
        flange_thick: 12.0,
        root_r: Some(radius),
    };
    let mut model = model_with_section(&shape(400.0, 13.0));
    model.sections[0].property_basis = SectionPropertyBasis::default();
    model.sections[0].as_y = 4000.0;
    model.sections[0].as_z = 3290.892368;
    let mut history = UndoStack::new();
    assert!(history.run(&mut model, supply(SectionField::AsZ, 2800.0)));
    assert!(history.run(&mut model, change_shape(shape(400.0, 10.0))));
    let edited = model.sections[0].clone();
    assert_eq!((edited.as_y, edited.as_z), (4000.0, 2800.0));
    assert_eq!(edited.property_basis, SectionPropertyBasis::default());
    assert!(history.run(
        &mut model,
        Box::new(ResetSectionShearArea {
            id: ID,
            field: SectionField::AsY
        })
    ));
    let mut expected = edited;
    expected.as_y = 4800.0;
    expected.property_basis.as_y = PropertyBasis::Shape;
    assert_eq!(model.sections[0], expected);
    assert!(history.run(&mut model, change_shape(shape(500.0, 10.0))));
    let resized = &model.sections[0];
    assert_eq!((resized.as_y, resized.as_z), (4800.0, 4500.0));
    assert_eq!(resized.property_basis, SectionPropertyBasis::SHAPE);
    history.undo(&mut model);
    assert_eq!(model.sections[0], expected);
}

#[test]
fn round_bar_same_shape_reedit_retains_both_inputs_until_reset() {
    let shape = SectionShape::SteelRoundBar { dia: 40.0 };
    let mut model = model_with_section(&shape);
    let mut history = UndoStack::new();
    assert!(history.run(&mut model, supply(SectionField::AsY, 990.0)));
    assert!(history.run(&mut model, supply(SectionField::AsZ, 950.0)));
    let manual = model.sections[0].clone();
    assert!(history.run(&mut model, change_shape(shape)));
    assert_eq!(model.sections[0], manual);
    assert!(history.run(
        &mut model,
        Box::new(ResetSectionShearArea {
            id: ID,
            field: SectionField::AsZ
        })
    ));
    let reset = model.sections[0].clone();
    assert_eq!(reset.as_y, 990.0);
    assert_eq!(reset.property_basis.as_y, PropertyBasis::Supplied);
    assert!((reset.as_z - 1130.9733552923256).abs() < 1e-9);
    assert_eq!(reset.property_basis.as_z, PropertyBasis::Shape);
    history.undo(&mut model);
    assert_eq!(model.sections[0], manual);
    history.redo(&mut model);
    assert_eq!(model.sections[0], reset);
}
