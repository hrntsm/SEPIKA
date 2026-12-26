fn calculated() -> App {
    let mut app = App::default();
    let mut model = crate::sample::portal_frame();
    model.panel_zone = sepika_core::model::PanelZoneMode::None;
    app.load_model(crate::app::tests::with_explicit_pushover_gravity(model));
    app.session_mut().core.analysis_cfg.threads = 1;
    app.run_linear_static(LoadCaseId(0));
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    assert!(!app
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .member_checks
        .is_empty());
    assert!(!app
        .core
        .model
        .elements
        .iter()
        .any(|element| matches!(element.kind, sepika_core::model::ElementKind::PanelZone)));
    assert!(app
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .statics[0].1.panel_moments
        .is_empty());
    app
}

pub(super) fn restore(
    app: &App,
    analysis: Option<u32>,
    design: Option<u32>,
    name: &str,
) -> (App, std::path::PathBuf) {
    let mut bundle = app.core.scoped.results.clone().unwrap();
    bundle.analysis_contract_version = analysis;
    bundle.design_contract_version = design;
    let saved = SavedResults {
        bundle,
        last_static: app.core.scoped.last_static,
        pushover_view_dir: None,
        view_vibration_case: None,
        view_lumped_vibration_case: None,
        last_run: app.core.scoped.staleness.last_run,
    };
    let results = rmp_serde::to_vec_named(&ContractFixture(&saved)).unwrap();
    let settings = rmp_serde::to_vec_named(&SavedAnalysisSettings {
        design_settings: None,
        references: None,
        cfg: app.core.analysis_cfg,
        wave_name: None,
        wave_sha256: None,
        lumped_wave_name: None,
        lumped_wave_sha256: None,
    })
    .unwrap();
    let path = std::env::temp_dir().join(format!("sepika-587-{}-{name}.ovika", std::process::id()));
    sepika_io::ovika::save_ovika(
        &path,
        &app.core.model,
        sepika_io::ovika::OvikaExtras {
            results: Some(&results),
            analysis_settings: Some(&settings),
            ..Default::default()
        },
    )
    .unwrap();
    let mut loaded = App::default();
    loaded.open_project_from(path.clone());
    assert!(
        loaded.core.scoped.last_error.is_none(),
        "{:?}",
        loaded.core.scoped.last_error
    );
    (loaded, path)
}

pub(super) fn direct_secondary_beam_app() -> App {
    let mut model = super::tests::make_floor_secondary_beam_test_model();
    let material_id = sepika_core::ids::MaterialId(model.materials.len() as u32);
    let mut concrete = crate::sample::portal_frame().materials[0].clone();
    concrete.id = material_id;
    concrete.category = sepika_core::model::MaterialCategory::Concrete;
    concrete.fc = Some(24.0);
    concrete.density = 2.4e-9;
    model.materials.push(concrete);
    let section_id = SectionId(model.sections.len() as u32);
    let mut slab_section = sepika_core::section_shape::SectionShape::RcSlab { thickness: 100.0 }
        .to_section(section_id, "床検定用スラブ".into());
    slab_section.frame_use = Some(sepika_core::model::FrameSectionUse::Slab);
    slab_section.material = Some(material_id);
    model.sections.push(slab_section);
    for slab in &mut model.slabs {
        slab.plate.section = Some(section_id);
    }
    let mut app = App::default();
    app.load_model(model);
    app
}

fn issue901_calculated() -> App {
    let mut model = crate::sample::portal_frame();
    model.panel_zone = sepika_core::model::PanelZoneMode::None;
    model.steel_design_attrs = model
        .elements
        .iter()
        .map(|e| sepika_core::model::SteelDesignAttr {
            elem: e.id,
            lb_direct: None,
            lateral_brace_count: None,
            column_lateral_buckling_end_supports: None,
            lk_y_direct: Some(1000000.0),
            lk_z_direct: Some(1000000.0),
            shear_areas_mm2: [None; 2],
        })
        .collect();
    let mut app = App::default();
    app.load_model(model);
    app.session_mut().core.analysis_cfg.threads = 1;
    app.run_linear_static(LoadCaseId(0));
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    app
}
