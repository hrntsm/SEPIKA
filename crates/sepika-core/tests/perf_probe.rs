//! 1 層の規則格子で壁領域の境界検出と版割当領域の再構築を手動計測する。
//! `cargo test --locked --release -p sepika-core --test perf_probe -- --nocapture --test-threads=1 --ignored`

use std::time::Instant;

use sepika_core::ids::{ElemId, NodeId};
use sepika_core::model::{
    ElementData, ElementKind, EndCondition, ForceRegime, LocalAxis, Model, Node,
};
use sepika_core::region_gen::generate_wall_region_boundaries;

fn node(id: u32, x: f64, y: f64, z: f64) -> Node {
    Node {
        id: NodeId(id),
        coord: [x, y, z],
        restraint: Default::default(),
        mass: None,
        story: None,
        support_spring: None,
    }
}

fn beam(id: u32, i: u32, j: u32) -> ElementData {
    ElementData {
        id: ElemId(id),
        kind: ElementKind::Beam,
        nodes: [NodeId(i), NodeId(j)].into_iter().collect(),
        section: None,
        local_axis: LocalAxis {
            ref_vector: [0.0, 0.0, 1.0],
        },
        end_cond: [EndCondition::Fixed, EndCondition::Fixed],
        force_regime: ForceRegime::default(),
        rigid_zone: Default::default(),
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        plastic_zone: None,
        spring: None,
    }
}

/// 上下に梁のある 1 層の直交格子。領域の検出に断面と材料は使わない。
fn build_grid_model(nx: usize, ny: usize) -> Model {
    let bay_mm = 6000.0;
    let story_height_mm = 3500.0;
    let mut model = Model::default();

    let node_id = |level: usize, i: usize, j: usize| -> u32 { ((level * ny + j) * nx + i) as u32 };
    for level in 0..=1 {
        for j in 0..ny {
            for i in 0..nx {
                model.nodes.push(node(
                    node_id(level, i, j),
                    i as f64 * bay_mm,
                    j as f64 * bay_mm,
                    level as f64 * story_height_mm,
                ));
            }
        }
    }

    let mut eid = 0u32;
    for j in 0..ny {
        for i in 0..nx {
            model
                .elements
                .push(beam(eid, node_id(0, i, j), node_id(1, i, j)));
            eid += 1;
        }
    }
    for level in 0..=1 {
        for j in 0..ny {
            for i in 0..nx - 1 {
                model
                    .elements
                    .push(beam(eid, node_id(level, i, j), node_id(level, i + 1, j)));
                eid += 1;
            }
        }
        for j in 0..ny - 1 {
            for i in 0..nx {
                model
                    .elements
                    .push(beam(eid, node_id(level, i, j), node_id(level, i, j + 1)));
                eid += 1;
            }
        }
    }
    model
}

fn run_case(label: &str, nx: usize, ny: usize) {
    let model = build_grid_model(nx, ny);
    let columns = nx * ny;
    let start = Instant::now();
    let boundaries = generate_wall_region_boundaries(&model);
    let elapsed = start.elapsed();
    assert_eq!(boundaries.len(), nx * (ny - 1) + ny * (nx - 1));
    println!(
        "{label}: {nx}x{ny} 柱={columns:>5} 要素={:>6} -> 壁境界={:>4} 個, {:>8.3}ms",
        model.elements.len(),
        boundaries.len(),
        elapsed.as_secs_f64() * 1000.0
    );
}

#[test]
#[ignore = "壁領域の境界検出を release で手動計測する"]
fn perf_probe_wall_planes() {
    run_case("A  5x5  ", 5, 5);
    run_case("B 10x10 ", 10, 10);
    run_case("C 15x15 ", 15, 15);
    run_case("D 20x20 ", 20, 20);
    run_case("E 30x30 ", 30, 30);
}

#[test]
#[ignore = "割当領域の再構築を release で手動計測する"]
fn perf_probe_assignment_regions() {
    let mut model = build_grid_model(20, 20);
    let start = Instant::now();
    let overlaps = model.same_kind_support_overlaps();
    let overlap_time = start.elapsed();
    assert!(overlaps.is_empty());
    println!(
        "20x20 支持部材の重なり検出 {:.3}ms",
        overlap_time.as_secs_f64() * 1000.0
    );

    model.rebuild_assignment_regions().unwrap();
    let floors = model.floor_assignment_regions.clone();
    let walls = model.wall_assignment_regions.clone();
    assert_eq!(floors.regions.len(), 722);
    assert_eq!(walls.regions.len(), 760);

    for (order, reverse) in [("同順", false), ("逆順", true)] {
        if reverse {
            model.floor_assignment_regions.regions.reverse();
            model.wall_assignment_regions.regions.reverse();
        }
        let start = Instant::now();
        let floor = model.rebuild_floor_assignment_regions();
        let floor_time = start.elapsed();
        let start = Instant::now();
        let wall = model.rebuild_wall_assignment_regions();
        let wall_time = start.elapsed();
        assert!(floor.rejection.is_none() && wall.rejection.is_none());
        assert_eq!((floor.preserved, wall.preserved), (722, 760));
        assert_eq!(model.floor_assignment_regions, floors);
        assert_eq!(model.wall_assignment_regions, walls);
        println!(
            "20x20 {order} 床板 {:.3}ms 壁版 {:.3}ms",
            floor_time.as_secs_f64() * 1000.0,
            wall_time.as_secs_f64() * 1000.0
        );
    }
}

#[test]
#[ignore = "大規模平面の床板割当領域を release で手動計測する"]
fn perf_probe_floor_regions() {
    let mut model = build_grid_model(100, 100);
    let start = Instant::now();
    let report = model.rebuild_floor_assignment_regions();
    let elapsed = start.elapsed();
    assert_eq!(report.rejection, None);
    assert_eq!((report.created_unset, report.unclosed), (19_602, 0));
    println!("100x100 床板初回 {:.3}ms", elapsed.as_secs_f64() * 1000.0);
}
