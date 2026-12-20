fn reopen(mut app: App) -> App {
    let path = std::env::temp_dir().join(format!("bond-{}.ovika", uuid::Uuid::new_v4()));
    app.save_project_to(path.clone());
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    let mut loaded = App::default();
    loaded.open_project_from(path.clone());
    std::fs::remove_file(path).unwrap();
    assert!(
        loaded.core.scoped.last_error.is_none(),
        "{:?}",
        loaded.core.scoped.last_error
    );
    loaded
}

fn beam_app() -> App {
    use sepika_core::model::{FrameSectionUse, ZoneSource};
    use sepika_core::section_shape::{RebarSize, StandardRebar};
    let mut model = crate::app::rc_wall_side_column_tests::fixture::expanded_model();
    model.elements.pop();
    for node in &mut model.nodes {
        if node.coord[0] > 0. {
            node.coord[0] = 2400.;
        }
    }
    for elem in &mut model.elements {
        elem.rigid_zone.source_i = ZoneSource::Manual;
        elem.rigid_zone.source_j = ZoneSource::Manual;
    }
    let section = &mut model.sections[1];
    let Some(SectionShape::RcBeamRect { rebar, .. }) = &mut section.shape else {
        unreachable!()
    };
    rebar.top = vec![2, 2];
    rebar.bottom = vec![2, 2];
    rebar.main_dia = RebarSize::Standard(StandardRebar::D19);
    rebar.cover = 37.5;
    rebar.stirrup.dia = RebarSize::Standard(StandardRebar::D10);
    let mut beam = SectionShape::RcBeamRect {
        b: 460.,
        d: 350.,
        rebar: rebar.clone(),
    }
    .to_section(section.id, section.name.clone());
    beam.material = section.material;
    beam.rebar_material = section.rebar_material;
    beam.shear_rebar_material = section.shear_rebar_material;
    beam.frame_use = Some(FrameSectionUse::Girder);
    *section = beam;
    let mut app = wall_app(model);
    app.session_mut().core.ultimate_include_bond = true;
    app.session_mut().core.ultimate_use_pushover = false;
    app
}

fn through() -> BeamInput {
    BeamInput {
        through: true,
        cutoff: None,
        both_ends: Some(true),
        top: Some(false),
        distance_mm: 0.,
        mz_kn_m: 49.5,
        fy_mpa: 380.,
        representative: true,
        basis: "配筋図S-21・終局応力表B1".into(),
        layers: [Layer {
            plane: Plane::Unreinforced,
            clear_mm: 321.9,
            cover_mm: 49.95,
            count: 2,
            ..Default::default()
        }; 2],
    }
}

fn slab_frame(two_layers: bool) -> App {
    use sepika_core::ids::{MaterialId, NodeId, SectionId};
    use sepika_core::model::{FrameSectionUse, SlabPlate};
    use sepika_design_jp::secondary::holding_capacity::FrameType;

    let mut app = beam_app();
    let m = &mut app.session_mut().core.model;
    let Some(SectionShape::RcBeamRect { rebar, .. }) = &mut m.sections[1].shape else {
        unreachable!()
    };
    if !two_layers {
        rebar.top = vec![2];
        rebar.bottom = vec![2];
    }
    crate::app::rc_wall_side_column_tests::add_parallel_columns(m);
    for nodes in [[3, 7], [7, 6], [6, 2]] {
        let mut beam = m.elements[BEAM.index()].clone();
        beam.id = ElemId(m.elements.len() as u32);
        beam.nodes = nodes.map(NodeId).into_iter().collect();
        m.elements.push(beam);
    }
    let id = SectionId(m.sections.len() as u32);
    let mut slab = SectionShape::RcSlab { thickness: 150. }.to_section(id, "S15".into());
    slab.frame_use = Some(FrameSectionUse::Slab);
    slab.material = Some(MaterialId(0));
    m.sections.push(slab);
    m.add_enclosed_slab_from_nodes(
        &[NodeId(2), NodeId(3), NodeId(7), NodeId(6)],
        SlabPlate {
            section: Some(id),
            ..Default::default()
        },
    );
    m.slabs[0].reference_story = Some(m.stories[1].id);
    m.slabs[0].vertical_eccentricity_mm = Some(175.);
    app.session_mut().core.design_frame = FrameType::RcFrame;
    app.session_mut().core.analysis_cfg.push_apply_long_term = true;
    app.session_mut().core.analysis_cfg.push_use_max_disp = false;
    app.run_preparation();
    assert_eq!(app.core.scoped.last_error, None);
    app.run_seismic(X);
    assert_eq!(app.core.scoped.last_error, None);
    app.run_seismic(Y);
    assert_eq!(app.core.scoped.last_error, None);
    app.session_mut().core.scoped.pushover_view_dir = X;
    app.run_pushover();
    assert_eq!(app.core.scoped.last_error, None);
    app
}
