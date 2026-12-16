fn portal_with_wall_plate() -> sepika_core::model::Model {
    let mut model =
        crate::app::tests::with_explicit_pushover_gravity(crate::sample::portal_frame());
    model.panel_zone = sepika_core::model::PanelZoneMode::None;
    let mut bottom = model.elements[2].clone();
    bottom.id = ElemId(3);
    bottom.nodes = [NodeId(0), NodeId(1)].into_iter().collect();
    model.elements.push(bottom);
    let mut section = model.sections[1].clone();
    section.id = SectionId(2);
    section.name = "壁".into();
    section.frame_use = Some(sepika_core::model::FrameSectionUse::Wall);
    section.shape = None;
    section.property_basis.area = PropertyBasis::Supplied;
    section.property_basis.j = PropertyBasis::Supplied;
    section.thickness = Some(6.0);
    model.sections.push(section);
    let boundary = vec![NodeId(0), NodeId(1), NodeId(3), NodeId(2)];
    model.add_enclosed_wall_plate_from_nodes(
        &boundary,
        WallPlate {
            opening_height_uses_beam_tops: false,
            id: WallPlateId(0),
            section: Some(SectionId(2)),
            dl_support: Some(sepika_core::model::WallDlSupport::LowerBeam),
            self_weight_shares: Vec::new(),
            opening_weight: 0.0,
            openings: Vec::new(),
            loads: Vec::new(),
            slit: Default::default(),
        },
    );
    model.wall_regions.push(WallRegion {
        id: WallRegionId(0),
        name: "壁構面".into(),
        boundary,
        wall_plate_ids: vec![WallPlateId(0)],
        posts: Vec::new(),
    });
    model.wall_weight_generation =
        Some(sepika_core::model::WallWeightGenerationMode::GravityCasesOnly);
    model
}
