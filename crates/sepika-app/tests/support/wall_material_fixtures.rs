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

pub(super) fn rc_wall_model() -> Model {
    let mut model = portal_with_wall_plate();
    model.panel_zone = sepika_core::model::PanelZoneMode::None;
    model.materials.truncate(1);
    let concrete = &mut model.materials[0];
    concrete.name = "Fc24".into();
    concrete.category = MaterialCategory::Concrete;
    concrete.fc = Some(24.0);
    concrete.fy = None;
    concrete.young = 23000.0;
    concrete.poisson = 0.2;
    concrete.density = 2.4e-9;
    concrete.shear = None;
    let mut vertical = concrete.clone();
    vertical.id = MaterialId(1);
    vertical.name = "SD345".into();
    vertical.category = MaterialCategory::Rebar;
    vertical.fc = None;
    vertical.fy = Some(345.0);
    vertical.young = 205000.0;
    vertical.strength_factor = Some(1.0);
    let mut horizontal = vertical.clone();
    horizontal.id = MaterialId(2);
    horizontal.name = "SD295A".into();
    horizontal.fy = Some(295.0);
    model.materials.extend([vertical, horizontal]);
    let column = SectionShape::RcColumnRect {
        b: 600.0,
        d: 600.0,
        rebar: RcRectColumnRebar {
            main_dia: sepika_core::section_shape::RebarSize::DiameterMm(22.0),
            x: vec![8],
            y: vec![8],
            cover: 50.0,
            hoop: RectColumnHoop {
                dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                pitch: 100.0,
                legs_x: 2,
                legs_y: 2,
            },
        },
    };
    let beam = SectionShape::RcBeamRect {
        b: 600.0,
        d: 600.0,
        rebar: RcBeamRebar {
            main_dia: sepika_core::section_shape::RebarSize::DiameterMm(22.0),
            top: vec![8],
            bottom: vec![8],
            cover: 50.0,
            stirrup: BeamStirrup {
                dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                pitch: 100.0,
                legs: 2,
            },
        },
    };
    for (index, old) in model.sections.iter_mut().enumerate().take(3) {
        let shape = match index {
            0 => column.clone(),
            1 => beam.clone(),
            _ => SectionShape::RcWall {
                thickness: 200.0,
                ps: 0.0025,
                pwh_ratio: Some(0.006),
                pwv_ratio: Some(0.002),
            },
        };
        let mut section = shape.to_section(old.id, old.name.clone());
        section.frame_use = old.frame_use;
        section.material = Some(MaterialId(0));
        section.rebar_material = Some(MaterialId(1));
        section.shear_rebar_material = Some(MaterialId(2));
        *old = section;
    }
    for element in &mut model.elements {
        element.force_regime = sepika_core::model::ForceRegime::Fiber;
    }
    model
}
