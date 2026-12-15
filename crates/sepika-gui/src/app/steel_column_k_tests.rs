use super::*;
use sepika_core::ids::ElemId;
use sepika_design_jp::CheckOutcome;
use sepika_edit::AddMember;
#[path = "../../../sepika-design-jp/tests/fixtures/steel_column_k_model.rs"]
pub(crate) mod input;

#[test]
fn steel_design_attrs_stay_with_their_members_across_load_delete_undo_and_redo() {
    let mut model = input::portal(1.0);
    model.panel_zone = sepika_core::model::PanelZoneMode::None;
    model.steel_design_attrs[0].lk_y_direct = Some(1000.0);
    let mut duplicate = model.steel_design_attrs[0].clone();
    duplicate.lk_y_direct = Some(1300.0);
    model.steel_design_attrs.push(duplicate);
    let original_attrs = model.steel_design_attrs.clone();
    let mut replacement = model.elements[0].clone();
    replacement.id = ElemId(2);
    let path = std::env::temp_dir().join(format!("sepika1751-attrs-{}.ovika", std::process::id()));
    sepika_io::ovika::save_ovika(&path, &model, Default::default()).unwrap();
    let mut app = App::default();
    app.open_project_from(path.clone());
    std::fs::remove_file(path).unwrap();
    assert_eq!(app.session.core.model.steel_design_attrs, original_attrs);
    assert_steel_column_lengths(&mut app, &[(ElemId(0), "強軸 1000 ／ 弱軸 3000")]);
    assert!(app.apply_model_edit(Box::new(sepika_edit::DeleteMember { id: ElemId(0) })));
    let mut shifted_attr = original_attrs[1].clone();
    shifted_attr.elem = ElemId(0);
    assert_eq!(
        app.session.core.model.steel_design_attrs,
        [shifted_attr.clone()]
    );

    app.undo_action();
    assert_eq!(app.session.core.model.steel_design_attrs, original_attrs);
    assert_steel_column_lengths(&mut app, &[(ElemId(0), "強軸 1000 ／ 弱軸 3000")]);

    app.redo_action();
    assert_eq!(app.session.core.model.steel_design_attrs, [shifted_attr]);
    assert!(app.apply_model_edit(Box::new(AddMember { elem: replacement })));
    assert_steel_column_lengths(
        &mut app,
        &[
            (ElemId(0), "強軸 3600 ／ 弱軸 3000"),
            (ElemId(2), "強軸 3600 ／ 弱軸 3600"),
        ],
    );
}

include!("../../../sepika-app/tests/support/steel_column_k_fixtures.rs");
