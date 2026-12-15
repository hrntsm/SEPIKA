fn cantilever(section: Section, load_n: [f64; 6]) -> App {
    let mut model = crate::sample::portal_frame();
    model.panel_zone = sepika_core::model::PanelZoneMode::None;
    model.stories.clear();
    model.nodes.truncate(2);
    model.nodes[0].coord = [0.0, 0.0, 0.0];
    model.nodes[1].coord = [1000.0, 0.0, 0.0];
    model.nodes[1].restraint = sepika_core::dof::Dof6Mask::FREE;
    let mut beam = model.elements[2].clone();
    beam.id = ElemId(0);
    beam.nodes = [NodeId(0), NodeId(1)].into_iter().collect();
    beam.section = Some(SectionId(0));
    model.elements = vec![beam];
    model.sections = vec![section];
    model.sections[0].frame_use = Some(FrameSectionUse::Girder);
    model.sections[0].material = Some(MaterialId(0));
    model.materials[0].density = 0.0;
    model.load_cases.truncate(1);
    model.load_cases[0].member.clear();
    model.load_cases[0].nodal = vec![NodalLoad::manual(NodeId(1), load_n)];
    let mut app = App::default();
    assert!(app.load_model(model));
    app.session_mut().core.analysis_cfg.threads = 1;
    app.run_linear_static(LoadCaseId(0));
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    assert!(app.require_selected_static_input().is_ok());
    app
}

pub(crate) fn rounded_box_girder() -> App {
    const SUPPLIED_J_MM4: f64 = 400_000_000.0;
    let mut section = SectionShape::SteelBox {
        height: 400.0,
        width: 300.0,
        thick: 12.0,
        horizontal_thick: 12.0,
        corner_r: Some(5.0),
    }
    .input_section(SectionId(0), "丸角BOX".into())
    .unwrap();
    section.j = SUPPLIED_J_MM4;
    section.property_basis.j = PropertyBasis::Supplied;
    cantilever(section, [0.0, 0.0, -100_000.0, 0.0, 0.0, 0.0])
}
