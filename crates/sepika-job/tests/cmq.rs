#[path = "fixtures/cmq_model.rs"]
mod fixture;
use fixture::cmq_model;
use sepika_core::ids::ElemId;
use sepika_core::model::{ElementKind, MemberLoad, MemberLoadKind};
use sepika_job::cmq::{cmq_traces, DiagramPlane};

#[test]
fn auto_and_manual_loads_share_a_trace_but_walls_and_hidden_members_are_excluded() {
    let mut model = cmq_model(Vec::new(), false, [0.0, 0.0, 1.0]);
    model.nodes[1].coord[0] = 4000.0;
    let mut wall = model.elements[0].clone();
    wall.id = ElemId(1);
    wall.kind = ElementKind::Wall;
    model.elements.push(wall);
    let dir = [0.0, 0.0, -1.0];
    let uniform = MemberLoadKind::Distributed {
        a: 0.0,
        b: 4000.0,
        w1: 1.0,
        w2: 1.0,
    };
    model.load_cases[0].member = vec![
        MemberLoad::auto(ElemId(0), dir, uniform.clone()),
        MemberLoad::manual(
            ElemId(0),
            dir,
            MemberLoadKind::Point {
                a: 2000.0,
                p: 100.0,
            },
        ),
        MemberLoad::auto(ElemId(1), dir, uniform),
    ];
    let case = &model.load_cases[0];
    let traces = cmq_traces(&model, case, &[DiagramPlane::Ey], |_| true).unwrap();
    assert_eq!(traces.len(), 1);
    assert_eq!(traces[0].elem, ElemId(0));
    assert!((traces[0].max_q - 2050.0).abs() < 1e-6);
    assert!(cmq_traces(&model, case, &[DiagramPlane::Ey], |_| false)
        .unwrap()
        .is_empty());
}

#[test]
fn failure_on_one_included_beam_does_not_return_partial_traces() {
    let mut model = cmq_model(
        vec![MemberLoadKind::Point {
            a: 500.0,
            p: 1000.0,
        }],
        false,
        [0.0, 1.0, 0.0],
    );
    let mut invalid = model.elements[0].clone();
    invalid.id = ElemId(1);
    invalid.nodes[1] = invalid.nodes[0];
    model.elements.push(invalid);
    let mut load = model.load_cases[0].member[0].clone();
    load.elem = ElemId(1);
    model.load_cases[0].member.push(load);
    let case = &model.load_cases[0];
    assert!(cmq_traces(&model, case, &[DiagramPlane::Ey], |_| true).is_err());
    assert_eq!(
        cmq_traces(&model, case, &[DiagramPlane::Ey], |id| id == ElemId(0))
            .unwrap()
            .len(),
        1
    );
}

#[test]
fn cmq_uses_the_actual_load_direction_for_both_axes() {
    let mut model = cmq_model(
        vec![MemberLoadKind::Point {
            a: 500.0,
            p: 1000.0,
        }],
        false,
        [0.0, 1.0, 0.0],
    );
    for (dir, expected) in [
        ([0.0, -0.8, -0.6], [400.0, 300.0]),
        ([0.0, -8.0, -6.0], [400.0, 300.0]),
        ([0.0, -1.0, 0.0], [500.0, 0.0]),
        ([1.0, 0.0, 0.0], [0.0, 0.0]),
    ] {
        model.load_cases[0].member[0].dir = dir;
        let traces = cmq_traces(
            &model,
            &model.load_cases[0],
            &[DiagramPlane::Ey, DiagramPlane::Ez],
            |_| true,
        )
        .unwrap();
        assert_eq!(traces.len(), 2);
        for (trace, q) in traces.iter().zip(expected) {
            assert!((trace.max_q - q).abs() < 1e-6);
            assert!((trace.shears[0].1 - q).abs() < 1e-6);
            assert!((trace.shears.last().unwrap().1 + q).abs() < 1e-6);
        }
    }
    model.load_cases[0].member[0].dir = [0.0; 3];
    assert!(cmq_traces(&model, &model.load_cases[0], &[DiagramPlane::Ey], |_| true).is_err());
}
