use sepika_core::dof::DofMap;
use sepika_core::ids::{ElemId, LoadCaseId, NodeId, SectionId};
use sepika_core::model::*;
use sepika_core::section_shape::SectionShape;
use sepika_element::behavior::{Ctx, LocalVec};
use sepika_element::factory::build_behavior;
use sepika_solver::statics::linear::linear_static_once;

#[path = "../../sepika-core/tests/support/rc_rebar_model.rs"]
mod rc_rebar_model;
#[path = "support/rc_wall_side_column_model.rs"]
mod rc_wall_side_column_model;

fn frame(lengths: &[f64]) -> Model {
    let mut model = rc_wall_side_column_model::expanded_model();
    model.materials[0].young = 25000.0;
    let mut beam = model.sections[1].shape.clone().unwrap();
    if let SectionShape::RcBeamRect { b, d, .. } = &mut beam {
        *b = 400.0;
        *d = 700.0;
    }
    for (i, shape) in [
        (1, beam),
        (
            2,
            SectionShape::RcWall {
                thickness: 200.0,
                bars: {
                    use sepika_core::section_shape::{StandardRebar, WallBar, WallBars};
                    WallBars::both(WallBar::single(StandardRebar::D10, 89.1625))
                },
            },
        ),
    ] {
        let mut s = shape.to_section(SectionId(i as u32), "試験断面".into());
        let previous = &model.sections[i];
        s.material = previous.material;
        s.frame_use = previous.frame_use;
        s.rebar_material = previous.rebar_material;
        s.shear_rebar_material = previous.shear_rebar_material;
        model.sections[i] = s;
    }
    for e in &mut model.elements {
        e.rigid_zone = Default::default();
    }
    let mut left = [1, 3];
    for &length in &lengths[1..] {
        let bottom = model.nodes.len() as u32;
        let top = bottom + 1;
        for (story, source) in left.into_iter().enumerate() {
            let mut node = model.nodes[source as usize].clone();
            node.id = NodeId(model.nodes.len() as u32);
            node.coord[0] += length;
            model.stories[story].node_ids.push(node.id);
            model.nodes.push(node);
        }
        for (i, nodes) in [
            (1, vec![bottom, top]),
            (2, vec![left[1], top]),
            (3, vec![left[0], bottom]),
            (4, vec![left[0], bottom, top, left[1]]),
        ] {
            let mut member = model.elements[i].clone();
            member.id = ElemId(model.elements.len() as u32);
            member.nodes = nodes.into_iter().map(NodeId).collect();
            model.elements.push(member);
        }
        left = [bottom, top];
    }
    model
}

#[test]
fn signed_panel_shear_middle_column_axial_force_and_balance() {
    // 断面を幅1 mmで積分した独立計算。平均変位 [mm]、各壁せん断力・中柱軸力 [kN] の順。
    let reference: &[&[f64]] = &[
        &[0.22259994, 500.00000, 500.00000, 0.00000],
        &[0.22275867, 502.87040, 497.12960, -1.01782],
        &[0.00000000, -118.74513, 118.74513, -360.37057],
        &[0.02225999, -68.74513, 168.74513, -360.37057],
        &[0.16864945, 382.03021, 617.96979, 8.42994],
        &[0.16912204, 386.25343, 613.74657, 7.25459],
        &[-0.00280998, -117.53526, 117.53526, -334.86019],
        &[0.01405496, -79.33224, 179.33224, -334.01720],
        &[
            0.14521951, 325.53103, 348.93795, 325.53103, -3.70086, 3.70086,
        ],
        &[
            0.14546875, 332.05688, 347.96904, 319.97408, -4.90447, 2.97114,
        ],
        &[
            0.00123362, -111.67760, 110.57771, 1.09989, -349.49271, 11.14201,
        ],
        &[
            0.01575557, -79.12450, 145.47151, 33.65299, -349.86279, 11.51210,
        ],
        &[
            0.13229789, 297.03856, 503.53123, 199.43021, -0.17658, -5.76965,
        ],
        &[
            0.13236263, 304.49821, 500.95024, 194.55156, -1.48106, -6.33078,
        ],
        &[
            0.00005886, -107.28149, 116.59619, -9.31471, -325.51731, 40.22451,
        ],
        &[
            0.01328865, -77.57763, 166.94932, 10.62832, -325.53497, 39.64754,
        ],
    ];
    for (index, spans) in [
        vec![4000.0, 4000.0],
        vec![4000.0, 6000.0],
        vec![4000.0, 4000.0, 4000.0],
        vec![4000.0, 6000.0, 3000.0],
    ]
    .into_iter()
    .enumerate()
    {
        let mut model = frame(&spans);
        let top: Vec<_> = model.stories[1].node_ids.clone();
        let full = DofMap::build(&model).including_restrained_node_dofs();
        for case in 0..4 {
            model.load_cases[0].nodal = top
                .iter()
                .enumerate()
                .map(|(i, &id)| {
                    let x = match case {
                        0 => 1e6 / top.len() as f64,
                        1 if i == 0 => 1e6,
                        3 => 1e5 / top.len() as f64,
                        _ => 0.0,
                    };
                    let z = if case >= 2 && i == 1 { -1e6 } else { 0.0 };
                    NodalLoad::manual(id, [x, 0.0, z, 0.0, 0.0, 0.0])
                })
                .collect();
            let result = linear_static_once(&model, LoadCaseId(0)).unwrap();
            let mean =
                top.iter().map(|n| result.disp[n.index()][0]).sum::<f64>() / top.len() as f64;
            let mut shears = Vec::new();
            let mut axial = Vec::new();
            let mut balance = [0.0; 3];
            for load in &model.load_cases[0].nodal {
                let [x, _, z] = model.nodes[load.node.index()].coord;
                balance[0] += load.values[0];
                balance[1] += load.values[2];
                balance[2] += z * load.values[0] - x * load.values[2];
            }
            for e in &model.elements {
                let mut behavior = build_behavior(e, &model);
                let dofs: Vec<_> = behavior
                    .global_dofs(&full)
                    .iter()
                    .map(|&a| full.global(a as u32))
                    .collect();
                let u = LocalVec {
                    data: dofs.iter().map(|g| result.disp[g / 6][g % 6]).collect(),
                };
                behavior
                    .update_state(&u, false, &Ctx { model: &model })
                    .unwrap();
                let f = behavior.internal_force(&Ctx { model: &model });
                let mut force = [0.0; 3];
                for (&g, &v) in dofs.iter().zip(f.data.iter()) {
                    let n = &model.nodes[g / 6];
                    if n.coord[2] != 0.0 {
                        continue;
                    }
                    match g % 6 {
                        0 => force[0] += v,
                        2 => {
                            force[1] += v;
                            force[2] -= n.coord[0] * v
                        }
                        4 => force[2] += v,
                        _ => {}
                    }
                }
                for i in 0..3 {
                    balance[i] += force[i];
                }
                if e.kind == ElementKind::Wall {
                    shears.push(-force[0] / 1000.0)
                }
                if e.section == Some(SectionId(0)) && top[1..top.len() - 1].contains(&e.nodes[1]) {
                    axial.push(-force[1] / 1000.0)
                }
            }
            let expected = reference[index * 4 + case];
            assert!(
                (mean - expected[0]).abs() < 1e-7,
                "{spans:?} 載荷{case} {mean}"
            );
            assert_eq!(shears.len(), spans.len());
            assert_eq!(axial.len(), spans.len() - 1);
            for (actual, want) in shears.iter().chain(&axial).zip(&expected[1..]) {
                assert!(
                    (actual - want).abs() < 1e-4,
                    "{spans:?} 載荷{case} {actual} ≠ {want}"
                );
            }
            assert!(
                balance[0].abs() < 1e-4 && balance[1].abs() < 1e-4 && balance[2].abs() < 0.01,
                "{balance:?}"
            );
        }
    }
}
