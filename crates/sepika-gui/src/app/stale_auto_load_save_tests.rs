use super::*;
use sepika_core::model::*;
use sepika_edit::{AddMemberLoad, AddNodalLoad, SetElementSection, SetNodeCoord};

fn app(prepared: bool) -> App {
    let mut model = crate::sample::portal_frame();
    model.load_cases.clear();
    model.panel_zone = PanelZoneMode::None;
    let mut app = App::default();
    assert!(app.load_model(model));
    if prepared {
        app.run_preparation();
        assert!(app.session.core.scoped.last_error.is_none());
        assert!(app.session.core.scoped.preparation.is_some());
        let case = app
            .session
            .core
            .model
            .load_cases
            .iter()
            .find(|c| c.name == "DL")
            .unwrap();
        assert!(case.member.iter().any(|load| {
            load.elem == ElemId(2)
                && load.source == LoadSource::Auto
                && matches!(
                    load.kind,
                    MemberLoadKind::Distributed {
                        a: 0.,
                        b: 6000.,
                        ..
                    }
                )
        }));
    }
    app
}

fn shorten(app: &mut App) {
    assert!(
        app.apply_model_edit(Box::new(SetNodeCoord {
            node: NodeId(3),
            coord: [3000., 0., 3500.],
        })),
        "{:?}",
        app.session.core.scoped.last_error
    );
}

fn path(name: &str) -> std::path::PathBuf {
    std::env::temp_dir().join(format!("sepika-816-{name}-{}.ovika", std::process::id()))
}

fn save_and_open(app: &mut App, path: &std::path::Path) -> App {
    app.save_project_to(path.to_path_buf());
    assert!(
        app.session.core.scoped.last_error.is_none(),
        "{:?}",
        app.session.core.scoped.last_error
    );
    let mut opened = App::default();
    opened.open_project_from(path.to_path_buf());
    assert!(
        opened.core.scoped.last_error.is_none(),
        "{:?}",
        opened.core.scoped.last_error
    );
    opened
}

#[test]
fn saved_preparation_requires_current_generated_seismic_weights() {
    use sepika_io::ovika::{save_ovika, OvikaExtras};
    use sepika_job::weight_preparation::require_current_generated_mass;

    let mut app = app(true);
    app.run_linear_static(LoadCaseId(0));
    assert!(app.session.core.scoped.last_error.is_none());
    let prepared =
        rmp_serde::to_vec_named(app.session.core.scoped.preparation.as_ref().unwrap()).unwrap();
    assert!(app.session.core.model.seismic_weight_generation.is_some());
    require_current_generated_mass(&app.session.core.model).unwrap();

    let last_static = app.session.core.scoped.last_static.unwrap();
    let mut bundle = app.session.core.scoped.results.clone().unwrap();
    for (key, input) in bundle.input_records.iter_mut() {
        if matches!(key, ResultInputKey::Static(_)) {
            *input = b"old-static-input".to_vec().into();
        }
    }
    let old_results = rmp_serde::to_vec_named(&SavedResults {
        bundle,
        last_static: Some(last_static),
        pushover_view_dir: None,
        view_vibration_case: None,
        view_lumped_vibration_case: None,
        last_run: app.session.core.scoped.staleness.last_run,
    })
    .unwrap();

    for (name, stale) in [
        ("weights-old", true),
        ("weights-current", false),
        ("weights-none", false),
    ] {
        let mut model = app.session.core.model.clone();
        if stale {
            model.seismic_weight_generation.as_mut().unwrap().input_key =
                b"old-weight-input".to_vec();
        } else if name == "weights-none" {
            model.seismic_weight_generation = None;
        }
        let path = path(name);
        save_ovika(
            &path,
            &model,
            OvikaExtras {
                preparation: Some(&prepared),
                results: stale.then_some(old_results.as_slice()),
                ..Default::default()
            },
        )
        .unwrap();
        let mut opened = App::default();
        opened.open_project_from(path.clone());
        std::fs::remove_file(path).unwrap();
        assert!(
            opened.core.scoped.last_error.is_none(),
            "{:?}",
            opened.core.scoped.last_error
        );
        assert_eq!(opened.core.scoped.preparation.is_none(), stale, "{name}");
        assert_eq!(
            opened.core.scoped.staleness.preparation_stale, stale,
            "{name}"
        );

        if stale {
            assert!(opened.core.scoped.last_static.is_none());
            assert!(opened.core.scoped.staleness.results_stale);
            let static_notice = opened
                .core
                .scoped
                .result_contract_notice
                .as_deref()
                .unwrap();
            assert!(opened
                .core
                .log
                .entries
                .iter()
                .any(|entry| entry.message == static_notice));
            let notice = opened.core.scoped.last_notice.as_deref().unwrap();
            assert!(notice.contains("地震用重量") && notice.contains("準備計算を再実行"));
            opened.run_preparation();
            assert!(opened.core.scoped.preparation.is_some());
            assert!(!opened.core.scoped.staleness.preparation_stale);
            require_current_generated_mass(&opened.core.model).unwrap();
        }
    }
}

#[test]
fn shortened_beam_normal_save_preserves_inputs_without_repreparation_and_supports_undo_redo() {
    let mut app = app(true);
    app.run_linear_static(LoadCaseId(0));
    assert!(app.session.core.scoped.last_error.is_none());
    assert!(app.session.core.scoped.results.is_some());
    assert!(app.apply_model_edit(Box::new(AddMemberLoad {
        lc: LoadCaseId(0),
        load: MemberLoad::manual(
            ElemId(2),
            [0., 0., -1.],
            MemberLoadKind::Point { a: 1000., p: 123. }
        ),
    })));
    assert!(app.apply_model_edit(Box::new(AddNodalLoad {
        lc: LoadCaseId(0),
        load: NodalLoad::manual(NodeId(2), [0., 0., -456., 0., 0., 0.]),
    })));
    shorten(&mut app);
    let model_before = format!("{:?}", app.session.core.model);
    let revision_before = app.session.core.scoped.undo.revision();
    let path = path("immediate");
    assert!(
        sepika_io::ovika::save_ovika(&path, &app.session.core.model, Default::default()).is_err()
    );
    let mut opened = save_and_open(&mut app, &path);
    assert_eq!(
        opened.core.model.node(NodeId(3)).unwrap().coord,
        [3000., 0., 3500.]
    );
    let dl = &opened.core.model.load_cases[0];
    assert_eq!(dl.name, "DL");
    assert_eq!(dl.member.len(), 1);
    assert_eq!(dl.member[0].source, LoadSource::Manual);
    assert!(matches!(
        dl.member[0].kind,
        MemberLoadKind::Point { a: 1000., p: 123. }
    ));
    assert_eq!(
        dl.nodal,
        vec![NodalLoad::manual(NodeId(2), [0., 0., -456., 0., 0., 0.])]
    );
    assert!(opened.core.model.load_cases.iter().all(|case| {
        case.nodal.iter().all(|l| !l.source.is_auto())
            && case.member.iter().all(|l| !l.source.is_auto())
    }));
    assert!(opened.core.scoped.preparation.is_none());
    assert!(opened.core.scoped.results.is_none());
    assert!(opened.core.scoped.staleness.preparation_stale);
    assert_eq!(format!("{:?}", app.session.core.model), model_before);
    assert_eq!(app.session.core.scoped.undo.revision(), revision_before);
    app.undo_action();
    assert_eq!(
        app.session.core.model.node(NodeId(3)).unwrap().coord[0],
        6000.
    );
    app.redo_action();
    assert_eq!(
        app.session.core.model.node(NodeId(3)).unwrap().coord[0],
        3000.
    );
    opened.run_preparation();
    assert!(
        opened.core.scoped.last_error.is_none(),
        "{:?}",
        opened.core.scoped.last_error
    );
    assert!(opened.core.model.load_cases[0].member.iter().any(|load| {
        load.source.is_auto()
            && matches!(
                load.kind,
                MemberLoadKind::Distributed {
                    a: 0.,
                    b: 3000.,
                    ..
                }
            )
    }));
    let regenerated = save_and_open(&mut opened, &path);
    assert!(regenerated.core.scoped.preparation.is_some());
    assert_eq!(
        regenerated.core.model.load_cases,
        opened.core.model.load_cases
    );
    std::fs::remove_file(path).unwrap();
}

#[test]
fn candidate_write_failure_keeps_existing_file_and_in_memory_derived_data() {
    let mut app = app(true);
    app.run_linear_static(LoadCaseId(0));
    let path = path("write-failure");
    save_and_open(&mut app, &path);
    let bytes = std::fs::read(&path).unwrap();
    shorten(&mut app);
    let model_before = format!("{:?}", app.session.core.model);
    let prep_before = rmp_serde::to_vec_named(&app.session.core.scoped.preparation).unwrap();
    let results_before = rmp_serde::to_vec_named(&app.session.core.scoped.results).unwrap();
    let revision = app.session.core.scoped.undo.revision();
    let previous_path = app.session.core.scoped.project_path.clone();
    let tmp_path = path.with_extension("ovika.tmp");
    std::fs::create_dir(&tmp_path).unwrap();
    app.save_project_to(path.clone());
    assert!(app
        .session
        .core
        .scoped
        .last_error
        .as_ref()
        .unwrap()
        .contains("保存エラー"));
    assert_eq!(std::fs::read(&path).unwrap(), bytes);
    assert_eq!(format!("{:?}", app.session.core.model), model_before);
    assert_eq!(
        rmp_serde::to_vec_named(&app.session.core.scoped.preparation).unwrap(),
        prep_before
    );
    assert_eq!(
        rmp_serde::to_vec_named(&app.session.core.scoped.results).unwrap(),
        results_before
    );
    assert_eq!(app.session.core.scoped.undo.revision(), revision);
    assert_eq!(app.session.core.scoped.project_path, previous_path);
    assert!(app.session.core.scoped.staleness.unsaved_changes);
    std::fs::remove_dir(tmp_path).unwrap();
    std::fs::remove_file(path).unwrap();
}

#[test]
fn unprepared_reprepared_and_unfinished_models_keep_normal_save_available() {
    for (name, prepare, reprepare, unfinished) in [
        ("unprepared", false, false, false),
        ("reprepared", true, true, false),
        ("unfinished", true, false, true),
    ] {
        let mut app = app(prepare);
        shorten(&mut app);
        if reprepare {
            app.run_preparation();
            assert!(app.session.core.scoped.last_error.is_none());
        }
        if unfinished {
            assert!(app.apply_model_edit(Box::new(SetElementSection {
                elem: ElemId(2),
                section: None
            })));
        }
        let path = path(name);
        let opened = save_and_open(&mut app, &path);
        assert_eq!(opened.core.model.node(NodeId(3)).unwrap().coord[0], 3000.);
        assert_eq!(
            opened
                .core
                .model
                .element(ElemId(2))
                .unwrap()
                .section
                .is_none(),
            unfinished
        );
        assert_eq!(opened.core.scoped.preparation.is_some(), reprepare);
        if reprepare {
            assert_eq!(
                opened.core.model.load_cases,
                app.session.core.model.load_cases
            );
        }
        std::fs::remove_file(path).unwrap();
    }
}

#[test]
fn manual_out_of_range_load_still_rejects_edit_and_save_without_changing_file_or_app() {
    for with_auto in [false, true] {
        let mut app = app(true);
        if !with_auto {
            for case in &mut app.session.core.model.load_cases {
                case.nodal.clear();
                case.member.clear();
            }
        }
        let path = path("manual-rejection");
        save_and_open(&mut app, &path);
        let bytes = std::fs::read(&path).unwrap();
        let manual = MemberLoad::manual(
            ElemId(2),
            [0., 0., -1.],
            MemberLoadKind::Point { a: 5000., p: 12. },
        );
        assert!(app.apply_model_edit(Box::new(AddMemberLoad {
            lc: LoadCaseId(0),
            load: manual.clone()
        })));
        let before_edit = format!("{:?}", app.session.core.model);
        assert!(!app.apply_model_edit(Box::new(SetNodeCoord {
            node: NodeId(3),
            coord: [3000., 0., 3500.]
        })));
        assert_eq!(format!("{:?}", app.session.core.model), before_edit);
        app.undo_action();
        shorten(&mut app);
        app.session.core.model.load_cases[0].member.push(manual);
        let before_save = format!("{:?}", app.session.core.model);
        let revision = app.session.core.scoped.undo.revision();
        let previous_path = app.session.core.scoped.project_path.clone();
        app.save_project_to(path.clone());
        let error = app.session.core.scoped.last_error.as_ref().unwrap();
        assert!(error.contains("5000") && error.contains("3000"), "{error}");
        assert_eq!(std::fs::read(&path).unwrap(), bytes);
        assert_eq!(format!("{:?}", app.session.core.model), before_save);
        assert_eq!(app.session.core.scoped.undo.revision(), revision);
        assert_eq!(app.session.core.scoped.project_path, previous_path);
        assert!(app.session.core.scoped.staleness.unsaved_changes);
        assert!(
            sepika_io::ovika::save_ovika(&path, &app.session.core.model, Default::default())
                .is_err()
        );
        assert_eq!(std::fs::read(&path).unwrap(), bytes);
        std::fs::remove_file(path).unwrap();
    }
}

#[test]
fn valid_generated_loads_keep_direct_design_input_identical_when_preparation_is_stale() {
    let mut app = super::result_contract_tests::direct_secondary_beam_app();
    app.sync_gravity_load_cases_action();
    assert!(app
        .session
        .core
        .model
        .load_cases
        .iter()
        .any(|case| { case.member.iter().any(|load| load.source.is_auto()) }));
    assert!(app
        .session
        .core
        .model
        .validate_member_load_extents()
        .is_ok());
    app.session.core.scoped.staleness.mark_edited();
    app.run_design_check();
    assert!(
        app.session.core.scoped.last_error.is_none(),
        "{:?}",
        app.session.core.scoped.last_error
    );
    assert!(app.session.core.scoped.staleness.preparation_stale);
    assert!(app.session.core.scoped.staleness.results_stale);
    assert!(app.require_design_input().is_ok());
    let before = app.current_design_results().unwrap();
    assert!(before.design_source().is_none());
    let input = before.input_records.clone();
    let loads = app.session.core.model.load_cases.clone();
    let path = path("direct-design");
    let opened = save_and_open(&mut app, &path);
    assert_eq!(opened.core.model.load_cases, loads);
    let design = opened
        .current_design_results()
        .expect("直接検定の生成入力を保持");
    assert_eq!(design.input_records, input);
    assert_eq!((design.beam_checks.len(), design.slab_checks.len()), (1, 2));
    std::fs::remove_file(path).unwrap();
}
