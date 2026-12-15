use super::*;

#[test]
fn main_equality_includes_dynamic_inputs_and_non_static_settings_but_ignores_display() {
    use sepika_core::model::{
        LumpedVibrationCase, LumpedVibrationDim, LumpedVibrationDir, VibrationCase, VibrationThDir,
    };
    let mut app = super::study::tests::app();
    app.create_study("入力照合".into(), vec![ElemId(2)])
        .unwrap();
    let baseline = app.session.core.model.clone();
    app.session.core.model.vibration_cases.push(VibrationCase {
        id: sepika_core::ids::VibrationCaseId(0),
        name: "動的".into(),
        wave_name: "波形".into(),
        input_identity: Some("波形条件".into()),
        dir: VibrationThDir::X,
        nonlinear: false,
    });
    assert!(app.study_main_changed(0));
    app.session.core.model = baseline.clone();
    app.session
        .core
        .model
        .lumped_vibration_cases
        .push(LumpedVibrationCase {
            id: sepika_core::ids::LumpedVibrationCaseId(0),
            name: "質点系".into(),
            wave_name: "波形".into(),
            input_identity: Some("条件".into()),
            dir: LumpedVibrationDir::Y,
            nonlinear: false,
            dim: LumpedVibrationDim::Planar,
        });
    assert!(app.study_main_changed(0));
    app.session.core.model = baseline;
    app.session.core.ultimate_include_bond = !app.session.core.ultimate_include_bond;
    assert!(app.study_main_changed(0));
    app.session.core.ultimate_include_bond = !app.session.core.ultimate_include_bond;
    assert!(!app.study_main_changed(0));
    app.ui
        .scoped
        .selection
        .select_members(vec![ElemId(0)], Some(ElemId(0)));
    assert!(!app.study_main_changed(0));
}
