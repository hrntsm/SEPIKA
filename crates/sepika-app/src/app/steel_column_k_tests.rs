use super::*;
use sepika_core::ids::ElemId;
use sepika_core::model::ElementKind;
use sepika_design_jp::CheckOutcome;
use sepika_edit::{AddDamper, AddMember, EditCommand};
#[path = "../../../sepika-design-jp/tests/fixtures/steel_column_k_model.rs"]
pub(crate) mod input;

#[test]
fn steel_column_gui_keeps_resolved_lengths_and_invalidates_old_design_contract() {
    let mut app = App::default();
    let mut model = input::portal(1.0);
    model.steel_design_attrs[0].lk_y_direct = Some(3600.0);
    model.steel_design_attrs[1].lk_y_direct = Some(3600.0);
    model.steel_design_attrs[1].lk_z_direct = Some(3600.0);
    assert!(app.load_model(model));
    app.run_linear_static(LoadCaseId(0));
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    let expected = app.current_design_results().unwrap().member_checks.clone();
    let columns: Vec<_> = expected.iter().filter(|member| member.elem.0 < 2).collect();
    assert_eq!(columns.len(), 2);
    for (column, lengths) in columns
        .into_iter()
        .zip(["強軸 3600 ／ 弱軸 3000", "強軸 3600 ／ 弱軸 3600"])
    {
        assert_eq!(column.positions.len(), 3);
        assert!(column.positions.iter().all(|position| matches!(&position.outcome, CheckOutcome::Checked(result) if result.detail.contains(lengths))));
    }
    for version in [60, sepika_core::result_contract::DESIGN_CONTRACT_VERSION] {
        let (mut loaded, path) = super::result_contract_tests::restore(
            &app,
            Some(sepika_core::result_contract::ANALYSIS_CONTRACT_VERSION),
            Some(version),
            &format!("steel-buckling-length-{version}"),
        );
        std::fs::remove_file(path).unwrap();
        assert!(loaded
            .core
            .scoped
            .results
            .as_ref()
            .unwrap()
            .has_analysis_results());
        if version == 60 {
            assert!(loaded.current_design_results().is_none());
            loaded.run_design_check();
        }
        assert_eq!(
            serde_json::to_value(&loaded.current_design_results().unwrap().member_checks).unwrap(),
            serde_json::to_value(&expected).unwrap()
        );
    }
}

#[test]
fn steel_design_attr_without_a_member_is_rejected_before_addition_and_check() {
    let mut model = input::portal(1.0);
    let members = std::mem::take(&mut model.elements);
    model.steel_design_attrs.truncate(1);
    model.steel_design_attrs[0].lk_y_direct = Some(1000.0);
    let diagnosis = "鉄骨部材の検定属性 -> 部材 0";

    let mut app = App::default();
    assert!(!app.load_model(model.clone()));
    assert!(app
        .core
        .scoped
        .last_error
        .as_deref()
        .unwrap()
        .contains(diagnosis));
    let error = sepika_design_jp::run_member_design_checks(&model, &[], &[], &Default::default())
        .err()
        .unwrap();
    assert!(error.contains(diagnosis), "{error}");

    let mut damper = members[0].clone();
    damper.kind = ElementKind::Damper;
    damper.section = None;
    let attempts: [Box<dyn EditCommand>; 2] = [
        Box::new(AddMember {
            elem: members[0].clone(),
        }),
        Box::new(AddDamper {
            elem: damper,
            props: Default::default(),
        }),
    ];
    let before = model.clone();
    for attempt in attempts {
        let rejected = attempt.apply(&mut model);
        assert!(rejected.rejection().unwrap().contains(diagnosis));
        assert!(model.eq_ignoring_dofmap(&before));
    }

    model.steel_design_attrs.clear();
    for elem in members {
        let inverse = AddMember { elem }.apply(&mut model);
        assert!(!inverse.is_noop(), "{:?}", inverse.rejection());
    }
    assert!(app.load_model(model));
    assert_steel_column_lengths(&mut app, &[(ElemId(0), "強軸 3600 ／ 弱軸 3600")]);
}

include!("../../tests/support/steel_column_k_fixtures.rs");
