fn column() -> App {
    let mut model = crate::sample::portal_frame();
    model
        .nodes
        .retain(|n| n.id == NodeId(0) || n.id == NodeId(2));
    model.nodes[1].id = NodeId(1);
    model.nodes[1].coord = [0.0, 0.0, 3000.0];
    model.elements.truncate(1);
    model.elements[0].nodes = [NodeId(0), NodeId(1)].into_iter().collect();
    model.elements[0].local_axis.ref_vector = [1.0, 0.0, 0.0];
    let shape = SectionShape::RcColumnRect {
        b: 400.0,
        d: 600.0,
        rebar: RcRectColumnRebar {
            main_dia: sepika_core::section_shape::RebarSize::DiameterMm(22.0),
            x: vec![3],
            y: vec![2],
            cover: 40.0,
            hoop: RectColumnHoop {
                dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                pitch: 150.0,
                legs_x: 2,
                legs_y: 2,
            },
        },
    };
    let mut section = shape.to_section(SectionId(0), "実対象柱".into());
    section.frame_use = Some(FrameSectionUse::Column);
    section.material = Some(MaterialId(0));
    section.rebar_material = Some(MaterialId(1));
    section.shear_rebar_material = Some(MaterialId(1));
    model.sections = vec![section];
    let mut steel = model.materials[0].clone();
    steel.id = MaterialId(1);
    steel.category = MaterialCategory::Rebar;
    steel.name = "SD295A".into();
    steel.fy = Some(295.0);
    model.materials[0].category = MaterialCategory::Concrete;
    model.materials[0].name = "Fc24".into();
    model.materials[0].young = 25000.0;
    model.materials[0].density = 2.4e-9;
    model.materials[0].fc = Some(24.0);
    model.materials[0].fy = None;
    model.materials.push(steel);
    model.load_cases = [
        (LoadCaseKind::Dead, 10000.0, -100000.0),
        (LoadCaseKind::Dead, -3000.0, -20000.0),
        (LoadCaseKind::Live, 5000.0, -30000.0),
        (LoadCaseKind::LiveSeismic, 1000.0, -10000.0),
    ]
    .into_iter()
    .enumerate()
    .map(|(i, (kind, x, z))| LoadCase {
        origin: Default::default(),
        id: LoadCaseId(i as u32),
        name: format!("任意名{i}"),
        kind,
        nodal: vec![NodalLoad::manual(NodeId(1), [x, 0.0, z, 0.0, 0.0, 0.0])],
        member: vec![],
    })
    .collect();
    model.combinations = vec![LoadCombination {
        id: sepika_core::ids::LoadCombinationId(0),
        display_only: false,
        name: "保存架構用".into(),
        terms: vec![
            (LoadCaseId(0), 1.0),
            (LoadCaseId(1), 1.0),
            (LoadCaseId(2), 1.0),
        ],
    }];
    model.ultimate_gravity_combination = Some(0);
    let mut app = App::default();
    app.load_model(model);
    app.session_mut().core.analysis_cfg.threads = 1;
    app.session_mut().core.ultimate_upper_factor = 1.0;
    app
}

fn solve_statics(app: &mut App) {
    for i in 0..4 {
        app.run_linear_static(LoadCaseId(i));
        assert!(
            app.core.scoped.last_error.is_none(),
            "{:?}",
            app.core.scoped.last_error
        );
    }
}

fn close(actual: f64, expected: f64) {
    assert!(
        (actual - expected).abs() <= 1e-6 * expected.abs().max(1.0),
        "actual={actual} expected={expected}"
    );
}

fn beam_model(top_bars: &[u32], bottom_bars: &[u32]) -> sepika_core::model::Model {
    use sepika_core::section_shape::{BeamStirrup, RcBeamRebar};
    let mut model = column().core.model.clone();
    let mut base = model.nodes[0].clone();
    base.id = NodeId(2);
    base.coord = [0.0, 6000.0, 3000.0];
    let mut tip = model.nodes[1].clone();
    tip.id = NodeId(3);
    tip.coord = [6000.0, 6000.0, 3000.0];
    model.nodes.extend([base, tip]);
    let mut beam = model.elements[0].clone();
    beam.id = ElemId(1);
    beam.nodes = [NodeId(2), NodeId(3)].into_iter().collect();
    beam.local_axis.ref_vector = [0.0, 0.0, 1.0];
    beam.section = Some(SectionId(1));
    model.elements.push(beam);
    let shape = SectionShape::RcBeamRect {
        b: 400.0,
        d: 600.0,
        rebar: RcBeamRebar {
            main_dia: sepika_core::section_shape::RebarSize::DiameterMm(22.0),
            top: top_bars.to_vec(),
            bottom: bottom_bars.to_vec(),
            cover: 40.0,
            stirrup: BeamStirrup {
                dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                pitch: 100.0,
                legs: 2,
            },
        },
    };
    let mut section = shape.to_section(SectionId(1), "静的終局検定梁".into());
    section.frame_use = Some(FrameSectionUse::Girder);
    section.material = Some(MaterialId(0));
    section.rebar_material = Some(MaterialId(1));
    section.shear_rebar_material = Some(MaterialId(1));
    model.sections.push(section);
    model
}

fn solve_beam_model(model: sepika_core::model::Model) -> App {
    let mut app = App::default();
    assert!(app.load_model(model));
    app.session_mut().core.analysis_cfg.threads = 1;
    app.session_mut().core.ultimate_upper_factor = 1.0;
    app.session_mut().core.ultimate_include_bond = true;
    solve_statics(&mut app);
    app
}

fn static_case_forces(
    app: &App,
    load_case: u32,
) -> &[(ElemId, sepika_element::frame::beam::MemberForces)] {
    &app.core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .statics
        .iter()
        .find(|(key, _)| *key == StaticCaseKey::User(LoadCaseId(load_case)))
        .unwrap()
        .1
        .member_forces
}

fn beam_forces(app: &App, load_case: u32) -> &sepika_element::frame::beam::MemberForces {
    &static_case_forces(app, load_case)
        .iter()
        .find(|(elem, _)| *elem == ElemId(1))
        .unwrap()
        .1
}
