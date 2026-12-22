use super::wall_material_tests::rc_wall_model as fixture;
use super::*;
use sepika_core::ids::WallPlateId;
use sepika_core::model::{ElementKind, MaterialCategory, Model};
use sepika_core::section_shape::SectionShape;
use sepika_element::factory::StrengthBasis;
use sepika_element::wall::wall_element::WallElement;

fn capacity(model: &Model) -> [f64; 2] {
    let (expanded, _, _) = sepika_core::wall_expand::expand_wall_elements(model);
    let wall = expanded
        .elements
        .iter()
        .find(|e| e.kind == ElementKind::Wall)
        .unwrap();
    WallElement::directional_shear_capacity_at_reference(
        wall,
        &expanded,
        StrengthBasis::MaterialStrength,
        0.0,
        [1.0; 2],
    )
    .unwrap()
}

#[test]
fn gui_direction_edit_save_undo_and_material_edit_invalidate_previous_analysis() {
    let mut app = App::default();
    app.load_model(fixture());
    app.session.core.analysis_cfg.push_apply_long_term = false;
    app.session.core.analysis_cfg.push_steps = 3;
    app.session.core.analysis_cfg.push_max_disp = 1.0;
    app.session.core.analysis_cfg.push_use_max_disp = true;
    app.session.core.analysis_cfg.push_use_drift_angle = false;
    app.run_preparation();
    app.run_pushover();
    assert!(
        app.session.core.scoped.last_error.is_none(),
        "{:?}",
        app.session.core.scoped.last_error
    );
    assert!(!app.displayed_pushover().unwrap().steps.is_empty());
    let before = app.session.core.model.sections[2].shape.clone().unwrap();
    let qu = capacity(&app.session.core.model);
    let weight = app
        .session
        .core
        .model
        .wall_weight(&app.session.core.model.wall_plates[0])
        .unwrap()
        .totals;
    let edited = SectionShape::RcWall {
        thickness: 200.0,
        bars: {
            use sepika_core::section_shape::{StandardRebar, WallBar, WallBars};
            WallBars {
                vertical: WallBar::single(StandardRebar::D10, 60.0),
                horizontal: WallBar::single(StandardRebar::D10, 180.0),
            }
        },
    };
    assert!(
        app.apply_model_edit(Box::new(sepika_edit::EditSectionShape {
            section: SectionId(2),
            new_shape: edited.clone(),
            frame_use: Some(sepika_core::model::FrameSectionUse::Wall)
        }))
    );
    assert!(
        app.session.core.scoped.staleness.results_stale
            && app.session.core.scoped.staleness.preparation_stale
    );
    assert!(capacity(&app.session.core.model)[0] < qu[0]);
    assert_eq!(
        app.session
            .core
            .model
            .wall_weight(&app.session.core.model.wall_plates[0])
            .unwrap()
            .totals,
        weight
    );
    app.undo_action();
    assert_eq!(
        app.session.core.model.sections[2].shape.as_ref(),
        Some(&before)
    );
    assert_eq!(capacity(&app.session.core.model), qu);
    app.redo_action();
    assert_eq!(
        app.session.core.model.sections[2].shape.as_ref(),
        Some(&edited)
    );
    let path = std::env::temp_dir().join(format!(
        "sepika535-direction-gui-{}.ovika",
        std::process::id()
    ));
    app.save_project_to(path.clone());
    let mut loaded = App::default();
    loaded.open_project_from(path.clone());
    std::fs::remove_file(path).unwrap();
    assert_eq!(
        loaded.session.core.model.sections[2].shape.as_ref(),
        Some(&edited)
    );
    loaded.run_preparation();
    loaded.run_pushover();
    assert!(
        loaded.session.core.scoped.last_error.is_none(),
        "{:?}",
        loaded.session.core.scoped.last_error
    );
    let before = capacity(&loaded.session.core.model);
    assert!(
        loaded.apply_model_edit(Box::new(sepika_edit::SetMaterialField {
            id: MaterialId(2),
            field: sepika_edit::MaterialField::Fy,
            value: Some(345.0)
        }))
    );
    assert!(
        loaded.session.core.scoped.staleness.results_stale
            && loaded.session.core.scoped.staleness.preparation_stale
    );
    assert!(capacity(&loaded.session.core.model)[0] > before[0]);
    assert!(loaded.apply_model_edit(Box::new(sepika_edit::AddMaterial {
        name: "SD295A".into(),
        category: MaterialCategory::Rebar,
        young: 205000.0,
        poisson: 0.3,
        density: 7.85e-9,
        fc: None,
        fy: Some(295.0),
        strength_factor: Some(1.0),
        concrete_class: Default::default(),
    })));
    let replacement = MaterialId(loaded.session.core.model.materials.len() as u32 - 1);
    assert!(
        loaded.apply_model_edit(Box::new(sepika_edit::SetSectionMaterial {
            section: SectionId(2),
            role: sepika_edit::SectionMaterialRole::ShearRebar,
            material: Some(replacement),
        }))
    );
    loaded.run_preparation();
    loaded.run_pushover();
    assert!(
        loaded.session.core.scoped.last_error.is_none(),
        "{:?}",
        loaded.session.core.scoped.last_error
    );
    assert!(
        !loaded.apply_model_edit(Box::new(sepika_edit::SetSectionMaterial {
            section: SectionId(2),
            role: sepika_edit::SectionMaterialRole::ShearRebar,
            material: None,
        }))
    );
    assert_eq!(
        loaded.session.core.model.sections[2].shear_rebar_material,
        Some(replacement)
    );
    assert!(
        loaded.apply_model_edit(Box::new(sepika_edit::SetSectionMaterial {
            section: SectionId(2),
            role: sepika_edit::SectionMaterialRole::ShearRebar,
            material: Some(MaterialId(2)),
        }))
    );
    assert!(
        loaded.session.core.scoped.staleness.results_stale
            && loaded.session.core.scoped.staleness.preparation_stale
    );
    assert!(loaded.apply_model_edit(Box::new(sepika_edit::DeleteMaterial { id: replacement })));
    loaded.undo_action();
    assert!(
        loaded.apply_model_edit(Box::new(sepika_edit::SetSectionMaterial {
            section: SectionId(2),
            role: sepika_edit::SectionMaterialRole::ShearRebar,
            material: Some(replacement),
        }))
    );
    loaded.run_preparation();
    loaded.run_pushover();
    assert!(
        loaded.session.core.scoped.last_error.is_none(),
        "{:?}",
        loaded.session.core.scoped.last_error
    );
}

#[test]
fn preparation_and_pushover_report_the_same_missing_wall_direction() {
    let mut model = fixture();
    if let Some(SectionShape::RcWall { bars, .. }) = &mut model.sections[2].shape {
        bars.vertical.pitch_mm = 0.;
    }
    let mut app = App::default();
    app.load_model(model);
    app.run_preparation();
    let (expanded, _, _) = sepika_core::wall_expand::expand_wall_elements(&app.session.core.model);
    let wall = expanded
        .elements
        .iter()
        .find(|e| e.kind == ElementKind::Wall)
        .unwrap();
    let capacity_reason = WallElement::directional_shear_capacity_at_reference(
        wall,
        &expanded,
        StrengthBasis::MaterialStrength,
        0.0,
        [1.0; 2],
    )
    .unwrap_err();
    assert!(capacity_reason.contains("縦筋比"));
    let reason =
        WallElement::wall_shear_capacity_issue(wall, &expanded, StrengthBasis::MaterialStrength)
            .unwrap();
    assert_eq!(capacity_reason, reason);
    assert!(app
        .session
        .core
        .log
        .entries
        .iter()
        .any(|entry| entry.message.contains(&reason)));
    app.run_pushover();
    assert!(app
        .session
        .core
        .scoped
        .last_error
        .as_ref()
        .is_some_and(|e| e.contains(&reason)));
    assert!(app.displayed_pushover().is_none());
}

#[test]
fn wall_section_fc_and_direction_materials_survive_expansion_and_renumbering() {
    let mut model = fixture();
    let original_nodes = model.nodes.clone();
    let node_offset = original_nodes.len() as u32;
    for mut node in original_nodes {
        node.id.0 += node_offset;
        node.coord[0] += 8000.0;
        model.nodes.push(node);
    }
    let original_elements = model.elements.clone();
    for mut element in original_elements {
        element.id = ElemId(model.elements.len() as u32);
        for node in &mut element.nodes {
            node.0 += node_offset;
        }
        model.elements.push(element);
    }
    let plate = model.wall_plates[0].clone();
    let second = model.add_enclosed_wall_plate_from_nodes(
        &[
            NodeId(node_offset),
            NodeId(node_offset + 1),
            NodeId(node_offset + 3),
            NodeId(node_offset + 2),
        ],
        plate,
    );
    let mut fc30 = model.materials[0].clone();
    fc30.id = MaterialId(3);
    fc30.name = "Fc30".into();
    fc30.fc = Some(30.0);
    model.materials.push(fc30);
    let mut alternate = model
        .wall_plate_section(&model.wall_plates[0])
        .unwrap()
        .clone();
    alternate.id = SectionId(model.sections.len() as u32);
    alternate.material = Some(MaterialId(3));
    model.wall_plates[0].section = Some(alternate.id);
    model.sections.push(alternate);
    sepika_core::wall_region_rebuild::rebuild_wall_regions(&mut model);
    for reverse in [false, true] {
        if reverse {
            let count = model.elements.len() as u32;
            model.visit_elem_ids(|id| id.0 = count - 1 - id.0);
            model.elements.reverse();
        }
        let (expanded, _, _) = sepika_core::wall_expand::expand_wall_elements(&model);
        let mut capacities = Vec::new();
        for (plate, fc) in [(WallPlateId(0), 30.0), (second, 24.0)] {
            let elem = expanded
                .generated_wall_origins
                .iter()
                .find(|(_, origin)| **origin == plate)
                .map(|(id, _)| expanded.element(*id).unwrap())
                .unwrap();
            assert_eq!(expanded.element_material(elem).unwrap().fc, Some(fc));
            assert_eq!(
                expanded.element_rebar_material(elem).unwrap().fy,
                Some(345.0)
            );
            assert_eq!(
                expanded.element_shear_rebar_material(elem).unwrap().fy,
                Some(295.0)
            );
            capacities.push(
                WallElement::directional_shear_capacity_at_reference(
                    elem,
                    &expanded,
                    StrengthBasis::Nominal,
                    0.0,
                    [1.0; 2],
                )
                .unwrap(),
            );
        }
        assert!(capacities[0][0] > capacities[1][0]);
    }
}

#[test]
fn explicitly_nonseismic_rc_wall_keeps_elastic_mode_without_directional_inputs() {
    let mut model = fixture();
    model.wall_plates[0].slit.column_face[0] = true;
    model.sections[2].shape = Some(SectionShape::RcWall {
        thickness: 200.0,
        bars: {
            use sepika_core::section_shape::{StandardRebar, WallBar, WallBars};
            WallBars {
                vertical: WallBar::single(StandardRebar::D10, 60.0),
                horizontal: WallBar::single(StandardRebar::D10, 180.0),
            }
        },
    });
    model.sections[2].rebar_material = None;
    model.sections[2].shear_rebar_material = None;
    let mut app = App::default();
    app.load_model(model);
    app.session.core.analysis_cfg.push_apply_long_term = false;
    app.session.core.analysis_cfg.push_steps = 3;
    app.session.core.analysis_cfg.push_use_drift_angle = false;
    app.run_preparation();
    let (expanded, _, _) = sepika_core::wall_expand::expand_wall_elements(&app.session.core.model);
    let wall = expanded
        .elements
        .iter()
        .find(|e| e.kind == ElementKind::Wall)
        .unwrap();
    assert!(!sepika_element::wall::misc_wall::wall_is_seismic(
        wall, &expanded
    ));
    assert!(WallElement::wall_shear_capacity_issue(
        wall,
        &expanded,
        StrengthBasis::MaterialStrength
    )
    .is_none());
    let linear = sepika_element::factory::build_behavior(wall, &expanded);
    let nonlinear = sepika_element::factory::build_nonlinear_behavior(
        wall,
        &expanded,
        StrengthBasis::MaterialStrength,
        sepika_core::model::AnalysisKind::Incremental,
        None,
    );
    let ctx = sepika_element::behavior::Ctx { model: &expanded };
    let expected = linear.tangent_stiffness(&ctx);
    let actual = nonlinear.tangent_stiffness(&ctx);
    for row in 0..24 {
        for col in 0..24 {
            assert_eq!(expected.get(row, col), actual.get(row, col));
        }
    }
    app.run_pushover();
    assert!(app
        .session
        .core
        .scoped
        .last_error
        .as_deref()
        .is_some_and(|error| error.contains("壁筋の鉄筋材料")));
    // 壁要素を弾性にしても、剛接側の柱梁のファイバーには壁筋が残る。
    let mut with_bars = app.session.core.model.clone();
    with_bars.sections[2].rebar_material = Some(sepika_core::ids::MaterialId(1));
    with_bars.sections[2].shear_rebar_material = Some(sepika_core::ids::MaterialId(2));
    assert!(app.load_model(with_bars));
    app.session.core.analysis_cfg.push_apply_long_term = false;
    app.session.core.analysis_cfg.push_steps = 3;
    app.session.core.analysis_cfg.push_use_drift_angle = false;
    app.run_preparation();
    app.run_pushover();
    assert!(
        app.session.core.scoped.last_error.is_none(),
        "{:?}",
        app.session.core.scoped.last_error
    );
    assert!(!app.displayed_pushover().unwrap().steps.is_empty());
}

#[test]
fn wall_model_requires_bar_sizes_and_spacing_on_load() {
    let mut value = serde_json::to_value(fixture()).unwrap();
    let wall = value["sections"][2]["shape"]["RcWall"]
        .as_object_mut()
        .unwrap();
    wall.remove("bars");
    wall.insert("ps".into(), serde_json::json!(0.0025));
    assert!(serde_json::from_value::<Model>(value)
        .unwrap_err()
        .to_string()
        .contains("bars"));
}
