/// 独立 oracle: 板厚40 mmのSM520B、中実矩形 B=100,D=40 の Z=BD²/6。
/// 純曲げ σ=0.8*355/1.5、端モーメント M=σZ。自重は密度0で抑止。
pub(crate) fn pure_bending() -> App {
    let mut model = crate::sample::portal_frame();
    model.panel_zone = sepika_core::model::PanelZoneMode::None;
    model.stories.clear();
    model.nodes.truncate(2);
    model.nodes[0].coord = [0.0, 0.0, 0.0];
    model.nodes[1].coord = [1000.0, 0.0, 0.0];
    model.nodes[1].restraint = sepika_core::dof::Dof6Mask::FREE;
    model.nodes[1].mass = Some([1.0, 1.0, 1.0, 0.0, 0.0, 0.0]);
    let mut beam = model.elements[2].clone();
    beam.id = ElemId(0);
    beam.nodes = [NodeId(0), NodeId(1)].into_iter().collect();
    beam.section = Some(SectionId(0));
    model.elements = vec![beam];
    let mut section = sepika_core::section_shape::SectionShape::SteelFlatBar {
        width: 100.0,
        thick: 40.0,
    }
    .to_section(SectionId(0), "独立矩形大梁".into());
    section.frame_use = Some(sepika_core::model::FrameSectionUse::Girder);
    section.material = Some(sepika_core::ids::MaterialId(0));
    model.sections = vec![section];
    model.materials[0].name = "SM520B".into();
    model.materials[0].density = 0.0;
    model.load_cases.truncate(1);
    model.load_cases[0].member.clear();
    let moment = (0.8 * 355.0 / 1.5) * (100.0 * 40.0_f64.powi(2) / 6.0);
    model.load_cases[0].nodal = vec![sepika_core::model::NodalLoad::manual(
        NodeId(1),
        [0.0, 0.0, 0.0, 0.0, moment, 0.0],
    )];
    let mut app = App::default();
    app.load_model(model);
    app.session_mut().core.analysis_cfg.threads = 1;
    app.session_mut().core.analysis_cfg.th_duration = 0.02;
    app.run_linear_static(LoadCaseId(0));
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    assert!(app.require_design_input().is_ok());
    app
}
