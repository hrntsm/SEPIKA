use super::*;
use result_validity::ResultInputKey;

include!("../../tests/support/design_input_fixtures.rs");

#[test]
fn steel_shear_combination_is_undoable_and_restored_per_project() {
    use sepika_core::model::SteelShearCombination::{AbsoluteSum, Vector};
    use sepika_edit::SetSteelShearCombination;
    let mut app = App::default();
    let method = |app: &App| app.core.model.stress_cfg.steel_shear_combination;
    assert_eq!(method(&app), Vector);
    assert!(app.apply_model_edit(Box::new(SetSteelShearCombination(AbsoluteSum))));
    app.undo_action();
    assert_eq!(method(&app), Vector);
    app.redo_action();
    assert_eq!(method(&app), AbsoluteSum);
    let path =
        std::env::temp_dir().join(format!("sepika-shear-method-{}.ovika", std::process::id()));
    for _ in 0..2 {
        app.save_project_to(path.clone());
        assert!(app.core.scoped.last_error.is_none());
        assert!(app.load_model(sepika_core::model::Model::default()));
        assert_eq!(method(&app), Vector);
        app.open_project_from(path.clone());
        assert!(app.core.scoped.last_error.is_none());
        assert_eq!(method(&app), AbsoluteSum);
    }
    std::fs::remove_file(path).unwrap();
}

#[test]
fn steel_compression_method_is_restored_per_project_and_defaults_on_model_replacement() {
    use sepika_design_jp::SteelCompressionMethod;
    let mut app = App::default();
    app.core.analysis_cfg.steel_compression_method = SteelCompressionMethod::Notice1024;
    let path = std::env::temp_dir().join(format!(
        "sepika-steel-compression-method-{}.ovika",
        std::process::id()
    ));
    app.save_project_to(path.clone());
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );

    assert!(app.load_model(sepika_core::model::Model::default()));
    assert_eq!(
        app.core.analysis_cfg.steel_compression_method,
        SteelCompressionMethod::Aij
    );
    app.open_project_from(path.clone());
    std::fs::remove_file(&path).unwrap();
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    assert_eq!(
        app.core.analysis_cfg.steel_compression_method,
        SteelCompressionMethod::Notice1024
    );
}

#[test]
fn design602_missing_or_mismatched_design_and_source_proof_stays_unavailable() {
    for mismatch in 0..5 {
        let mut app = pure_bending();
        let bundle = app.core.scoped.results.as_mut().unwrap();
        let key = if mismatch % 2 == 0 {
            ResultInputKey::Design
        } else {
            ResultInputKey::Static(StaticCaseKey::User(LoadCaseId(0)))
        };
        match mismatch {
            0 | 1 => bundle.input_records.retain(|(saved, _)| *saved != key),
            2 | 3 => std::sync::Arc::make_mut(
                &mut bundle
                    .input_records
                    .iter_mut()
                    .find(|(saved, _)| *saved == key)
                    .unwrap()
                    .1,
            )
            .push(0),
            _ => bundle.design_rows.clear(),
        }
        app.core.scoped.staleness.mark_fresh();
        assert!(app.require_design_input().is_err(), "mismatch={mismatch}");
        assert!(!crate::summary::build_report_csv(&app).contains("[部材検定]"));
    }
}
