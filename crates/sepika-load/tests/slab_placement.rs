use sepika_core::{frame_gen::*, ids::*, model::*};
use sepika_load::{
    floor::*,
    slab_load::{beam_elem_map, slab_beam_loads_with, slab_load_case_content},
};

#[test]
fn 床荷重は同じ節点対の別材ではなく割当領域が指定する大梁へ伝わる() {
    let mut model = frame_model(&FrameSpec {
        x_spans: vec![4000.],
        y_spans: vec![3000.],
        ..Default::default()
    })
    .unwrap();
    let slab = SlabId(0);
    let region = model.slab_assignment_region(slab).unwrap().id;
    let girder_section = SectionId(model.sections.len() as u32);
    let column_section = SectionId(girder_section.0 + 1);
    for (id, usage) in [
        (girder_section, FrameSectionUse::Girder),
        (column_section, FrameSectionUse::Column),
    ] {
        model.sections.push(Section {
            frame_use: Some(usage),
            ..Section::zero(id, usage.label().into())
        });
    }
    let supports = model.slab_assignment_region(slab).unwrap().boundary.clone();
    for edge in &supports {
        let SupportMemberId::Primary(id) = edge.support else {
            panic!("主架構支持");
        };
        model.elements[id.index()].section = Some(girder_section);
    }
    let SupportMemberId::Primary(earlier) = supports[0].support else {
        unreachable!();
    };
    let later = ElemId(model.elements.len() as u32);
    model.elements.push(ElementData {
        id: later,
        ..model.elements[earlier.index()].clone()
    });
    model.elements[earlier.index()].end_offsets_mm = [[0.0, 0.0, -500.0]; 2];
    model.elements[earlier.index()].section = Some(column_section);
    model
        .floor_assignment_regions
        .regions
        .iter_mut()
        .find(|r| r.id == region)
        .unwrap()
        .boundary[0]
        .support = SupportMemberId::Primary(later);

    let beam_map = beam_elem_map(&model);
    assert!(beam_map.values().any(|&elem| elem == earlier));
    let intensity = |s: &Slab| if s.id == slab { 0.01 } else { 0.0 };
    let br = slab_beam_loads_with(&model, intensity, false, &beam_map).unwrap();
    let (nodal, loads) = slab_load_case_content(&model, &br);
    assert!(nodal.is_empty());
    assert!(loads.iter().any(|l| l.elem == later));
    assert!(loads.iter().all(|l| l.elem != earlier));
    let total: f64 = loads
        .iter()
        .map(|l| match l.kind {
            MemberLoadKind::Distributed { a, b, w1, w2 } => (b - a) * (w1 + w2) / 2.0,
            _ => panic!("分布荷重"),
        })
        .sum();
    assert!((total - 120000.0).abs() < 1e-7, "{total}");
}

#[test]
fn 床上面と梁が離れても明示支持へ同じ平面合力を実材長あたりで渡す() {
    let mut model = frame_model(&FrameSpec {
        x_spans: vec![4000.],
        y_spans: vec![3000.],
        ..Default::default()
    })
    .unwrap();
    let id = SlabId(0);
    let girder = SectionId(model.sections.len() as u32);
    model.sections.push(Section {
        frame_use: Some(FrameSectionUse::Girder),
        ..Section::zero(girder, "G".into())
    });
    for edge in model.slab_assignment_region(id).unwrap().boundary.clone() {
        let SupportMemberId::Primary(id) = edge.support else {
            panic!("主架構支持");
        };
        model.elements[id.index()].section = Some(girder);
    }
    let expected_targets = distribute_slab_resolved(&model, &model.slabs[0], 0.01)
        .unwrap()
        .iter()
        .map(|l| l.target)
        .collect::<Vec<_>>();
    let supports = model.slab_assignment_region(id).unwrap().clone();
    model.slabs[0].vertical_eccentricity_mm = Some(1000.);
    let first = model.slabs[0].boundary_nodes(&model).unwrap()[0];
    model.nodes[first.index()].coord[2] = -3000.;
    for element in &mut model.elements {
        element.end_offsets_mm = [[0.0, 0.0, -500.]; 2];
    }
    model.rebuild_assignment_regions().unwrap();
    assert_eq!(*model.slab_assignment_region(id).unwrap(), supports);
    let placement = model.resolved_slab_placement(id).unwrap();
    assert_eq!((placement.top_z_mm, placement.bottom_z_mm), (1000., 850.));
    let loads = distribute_slab_resolved(&model, &model.slabs[0], 0.01).unwrap();
    assert_eq!(
        loads.iter().map(|l| l.target).collect::<Vec<_>>(),
        expected_targets
    );
    let (nodal, member) = slab_load_case_content(&model, &loads);
    assert!(nodal.is_empty());
    let mut force = 0.;
    let mut first_x = 0.;
    let mut first_y = 0.;
    for load in member {
        let MemberLoadKind::Distributed { a, b, w1, w2 } = load.kind else {
            panic!("分布荷重")
        };
        let e = model.element(load.elem).unwrap();
        let p = model.node(e.nodes[0]).unwrap().coord;
        let q = model.node(e.nodes[1]).unwrap().coord;
        let length = model.member_length(e);
        let total = (b - a) * (w1 + w2) / 2.;
        let first = a * total + (b - a).powi(2) * (w1 + 2. * w2) / 6.;
        force += total;
        first_x += total * p[0] + first * (q[0] - p[0]) / length;
        first_y += total * p[1] + first * (q[1] - p[1]) / length;
    }
    assert!((force - 120000.).abs() < 1e-7);
    assert!((first_x - 240000000.).abs() < 1e-5);
    assert!((first_y - 180000000.).abs() < 1e-5);
}
