fn portal_with_brace(tension_only: bool) -> Model {
    let mut model = crate::sample::portal_frame();
    let mut section = SectionShape::SteelFlatBar {
        width: 75.0,
        thick: 10.0,
    }
    .to_section(SectionId(2), "筋かい".into());
    section.frame_use = Some(FrameSectionUse::Brace);
    section.material = Some(MaterialId(0));
    model.sections.push(section);
    let mut brace = model.elements[2].clone();
    brace.id = ElemId(3);
    brace.section = Some(SectionId(2));
    brace.kind = ElementKind::Brace { tension_only };
    brace.nodes = [NodeId(0), NodeId(3)].into_iter().collect();
    brace.end_cond = [EndCondition::Pinned; 2];
    model.elements.push(brace);
    model.load_cases.push(LoadCase {
        origin: Default::default(),
        id: LoadCaseId(2),
        name: "P".into(),
        kind: LoadCaseKind::Live,
        member: Vec::new(),
        nodal: Vec::new(),
    });
    model.stress_cfg.tension_only_iteration = tension_only;
    model
}
