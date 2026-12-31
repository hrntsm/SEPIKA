//! 大規模な規則架構の準備処理を公開 API で段階別に測る手動診断。
//! 通常のテストでは小規模な入力で両経路の成否を確認し、大規模な計測は明示実行する。
//!
//! 1. 重力荷重ケース同期
//! 2. 階生成
//! 3. 作業コピーへの生成結果反映と `ApplyPreparedModel` の採用
//! 4. 自動剛域
//! 5. 地震荷重ケース同期
//!
//! 壁のない合成モデルを使う。段階別計測では自動剛域を直接設定し、地震荷重の
//! 同期時にも準備処理が走る。各段階の合計と別に、新しい App で一括実行を測る。
//!
//! `cargo test --locked --release -p sepika-app --test perf_probe -- --ignored --nocapture --test-threads=1`

use std::time::Instant;

use sepika_app::app::App;
use sepika_core::dof::Dof6Mask;
use sepika_core::ids::{ElemId, FloorRegionId, MaterialId, NodeId, SectionId, StoryId};
use sepika_core::model::{
    AreaLoad, DistributionMethod, ElementData, ElementKind, EndCondition, FloorRegion, ForceRegime,
    FrameSectionUse, LoadCaseKind, LocalAxis, Material, MaterialCategory, Model, Node,
    PlateAssignment, SlabPlate, Story, DL_CASE_NAME, EX_CASE_NAME, EY_CASE_NAME,
};
use sepika_core::section_shape::{
    BeamStirrup, RcBeamRebar, RcRectColumnRebar, RebarSize, RectColumnHoop, SectionShape,
};
use sepika_element::frame::beam::{apply_auto_rigid_zones, RigidZoneRule};

/// 6 m 格子、階高 3.5 m の RC 造。基部は柱脚固定で、基礎梁・基部の床板は含めない。
fn build_grid_model(nx: usize, ny: usize, n_stories: usize, with_slabs: bool) -> Model {
    let bay_mm = 6000.0;
    let story_height_mm = 3500.0;

    let mut model = Model {
        stories: (0..=n_stories)
            .map(|level| {
                Story::new(
                    StoryId(level as u32),
                    format!("{}F", level + 1),
                    Some(level as f64 * story_height_mm),
                    Some(0.0),
                )
            })
            .collect(),
        ..Default::default()
    };

    let node_id = |level: usize, i: usize, j: usize| -> u32 { ((level * ny + j) * nx + i) as u32 };

    for level in 0..=n_stories {
        for j in 0..ny {
            for i in 0..nx {
                let id = node_id(level, i, j);
                model.nodes.push(Node {
                    id: NodeId(id),
                    coord: [
                        i as f64 * bay_mm,
                        j as f64 * bay_mm,
                        level as f64 * story_height_mm,
                    ],
                    restraint: if level == 0 {
                        Dof6Mask::FIXED
                    } else {
                        Dof6Mask::FREE
                    },
                    mass: None,
                    story: None,
                    support_spring: None,
                });
            }
        }
    }

    let column = SectionShape::RcColumnRect {
        b: 500.0,
        d: 500.0,
        rebar: RcRectColumnRebar {
            main_dia: RebarSize::DiameterMm(22.0),
            x: vec![4],
            y: vec![4],
            cover: 40.0,
            hoop: RectColumnHoop {
                dia: RebarSize::DiameterMm(10.0),
                pitch: 100.0,
                legs_x: 2,
                legs_y: 2,
            },
        },
    };
    let girder = SectionShape::RcBeamRect {
        b: 400.0,
        d: 700.0,
        rebar: RcBeamRebar {
            main_dia: RebarSize::DiameterMm(22.0),
            top: vec![4],
            bottom: vec![4],
            cover: 40.0,
            stirrup: BeamStirrup {
                dia: RebarSize::DiameterMm(10.0),
                pitch: 100.0,
                legs: 2,
            },
        },
    };
    for (id, shape, usage, name) in [
        (0, column, FrameSectionUse::Column, "柱 RC-500x500"),
        (1, girder, FrameSectionUse::Girder, "大梁 RC-400x700"),
    ] {
        let mut section = shape.to_section(SectionId(id), name.into());
        section.frame_use = Some(usage);
        section.material = Some(MaterialId(0));
        section.rebar_material = Some(MaterialId(1));
        section.shear_rebar_material = Some(MaterialId(1));
        model.sections.push(section);
    }
    model.materials.push(Material {
        approved_rebar: Default::default(),
        strength_factor: None,
        concrete_class: Default::default(),
        id: MaterialId(0),
        name: "Fc24".into(),
        category: MaterialCategory::Concrete,
        young: 22000.0,
        poisson: 0.2,
        density: 2.4e-9,
        shear: None,
        fc: Some(24.0),
        fy: None,
    });

    model.materials.push(Material {
        approved_rebar: Default::default(),
        strength_factor: None,
        concrete_class: Default::default(),
        id: MaterialId(1),
        name: "SD345".into(),
        category: MaterialCategory::Rebar,
        young: 205000.0,
        poisson: 0.3,
        density: 7.85e-9,
        shear: None,
        fc: None,
        fy: Some(345.0),
    });

    let push_elem = |model: &mut Model, n0: u32, n1: u32, section: u32, ref_v: [f64; 3]| {
        model.elements.push(ElementData {
            id: ElemId(model.elements.len() as u32),
            kind: ElementKind::Beam,
            nodes: [NodeId(n0), NodeId(n1)].into_iter().collect(),
            section: Some(SectionId(section)),
            local_axis: LocalAxis { ref_vector: ref_v },
            end_cond: [EndCondition::Fixed, EndCondition::Fixed],
            force_regime: ForceRegime::default(),
            rigid_zone: Default::default(),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            plastic_zone: None,
            spring: None,
        });
    };

    for level in 1..=n_stories {
        for j in 0..ny {
            for i in 0..nx {
                let n0 = node_id(level - 1, i, j);
                let n1 = node_id(level, i, j);
                push_elem(&mut model, n0, n1, 0, [1.0, 0.0, 0.0]);
            }
        }
    }
    for level in 1..=n_stories {
        for j in 0..ny {
            for i in 0..nx - 1 {
                let n0 = node_id(level, i, j);
                let n1 = node_id(level, i + 1, j);
                push_elem(&mut model, n0, n1, 1, [0.0, 0.0, 1.0]);
            }
        }
        for j in 0..ny - 1 {
            for i in 0..nx {
                let n0 = node_id(level, i, j);
                let n1 = node_id(level, i, j + 1);
                push_elem(&mut model, n0, n1, 1, [0.0, 0.0, 1.0]);
            }
        }
    }

    if with_slabs {
        let section_id = SectionId(2);
        let mut section =
            SectionShape::RcSlab { thickness: 150.0 }.to_section(section_id, "床板 RC-150".into());
        section.frame_use = Some(FrameSectionUse::Slab);
        section.material = Some(MaterialId(0));
        model.sections.push(section);
        for level in 1..=n_stories {
            for j in 0..ny - 1 {
                for i in 0..nx - 1 {
                    let n00 = node_id(level, i, j);
                    let n10 = node_id(level, i + 1, j);
                    let n11 = node_id(level, i + 1, j + 1);
                    let n01 = node_id(level, i, j + 1);
                    let boundary = vec![NodeId(n00), NodeId(n10), NodeId(n11), NodeId(n01)];
                    let new_slab = model.add_enclosed_slab_from_nodes(
                        &boundary,
                        SlabPlate {
                            datum: Default::default(),
                            fixed_reinforcement: None,
                            top_reinforcement: None,
                            section: Some(section_id),
                            loads: vec![AreaLoad {
                                kind: "DL".into(),
                                value: 0.005,
                            }],
                            usage: None,
                            method: DistributionMethod::TriTrapezoid,
                            one_way: None,
                        },
                    );
                    let slab = &mut model.slabs[new_slab.index()];
                    slab.reference_story = Some(StoryId(level as u32));
                    slab.vertical_eccentricity_mm = Some(0.0);
                    let mut region =
                        FloorRegion::new(FloorRegionId(model.floor_regions.len() as u32), boundary);
                    region.slab_ids.push(new_slab);
                    model.floor_regions.push(region);
                }
            }
        }
    } else {
        let report = model.rebuild_floor_assignment_regions();
        assert!(report.rejection.is_none(), "{report:?}");
        assert_eq!(report.regions, (nx - 1) * (ny - 1) * n_stories);
        for region in &mut model.floor_assignment_regions.regions {
            region.assignment = PlateAssignment::NoPlate;
        }
    }

    model
        .validate()
        .expect("生成したベンチモデルは validate を通るはず");
    model
}

fn timed_generate_stories(app: &mut App) -> [std::time::Duration; 5] {
    let t0 = Instant::now();
    app.sync_gravity_load_cases_action();
    let d1 = t0.elapsed();
    assert!(
        app.core.scoped.last_error.is_none(),
        "重力荷重の同期失敗 {:?}",
        app.core.scoped.last_error
    );

    let gravity_lcs = sepika_job::gravity_case_ids_for_seismic_weight(&app.core.model);
    let include_density = !app
        .core
        .model
        .load_cases
        .iter()
        .any(|lc| lc.kind == LoadCaseKind::Dead && lc.name == DL_CASE_NAME);

    let t0 = Instant::now();
    let mass_method = sepika_core::model::MassMethod::default();
    let gen = sepika_load::story_gen::generate_stories_with_opts(
        &app.core.model,
        &gravity_lcs,
        include_density,
        mass_method,
    )
    .expect("合成モデルの階を生成する");
    let d2 = t0.elapsed();

    let t0 = Instant::now();
    let mut prepared = app.core.model.clone();
    sepika_job::weight_preparation::apply_generated_weights(&mut prepared, gen, mass_method);
    assert!(
        app.core.scoped.undo.run(
            &mut app.core.model,
            Box::new(sepika_edit::ApplyPreparedModel { prepared }),
        ),
        "生成結果の反映失敗 {:?}",
        app.core.scoped.undo.last_error()
    );
    let d3 = t0.elapsed();
    app.core.scoped.staleness.mark_edited();

    let t0 = Instant::now();
    apply_auto_rigid_zones(&mut app.core.model, &RigidZoneRule::default());
    let d4 = t0.elapsed();

    let t0 = Instant::now();
    app.sync_seismic_load_cases_action();
    let d5 = t0.elapsed();
    assert!(
        app.core.scoped.last_error.is_none(),
        "地震荷重の同期失敗 {:?}",
        app.core.scoped.last_error
    );

    [d1, d2, d3, d4, d5]
}

fn fmt_ms(d: std::time::Duration) -> String {
    format!("{:>9.3} ms", d.as_secs_f64() * 1000.0)
}

fn assert_generated_loads(model: &Model) {
    for (name, kind) in [
        (DL_CASE_NAME, LoadCaseKind::Dead),
        (EX_CASE_NAME, LoadCaseKind::Seismic),
        (EY_CASE_NAME, LoadCaseKind::Seismic),
    ] {
        assert!(
            model.load_cases.iter().any(|case| case.name == name
                && case.kind == kind
                && (!case.nodal.is_empty() || !case.member.is_empty())),
            "{name} の荷重がありません"
        );
    }
    assert_eq!(
        model
            .load_cases
            .iter()
            .filter(|case| case.kind == LoadCaseKind::Seismic)
            .count(),
        2
    );
}

fn run_case(label: &str, nx: usize, ny: usize, n_stories: usize, with_slabs: bool) {
    println!(">>> {label} grid {nx}x{ny} x {n_stories} (slabs={with_slabs})");
    let model = build_grid_model(nx, ny, n_stories, with_slabs);
    let model2 = model.clone();
    let n_nodes = model.nodes.len();
    let n_elems = model.elements.len();
    let n_slabs = model.slabs.len();

    let mut app = App::default();
    let t_load0 = Instant::now();
    assert!(
        app.load_model(model),
        "読込失敗 {:?}",
        app.core.scoped.last_error
    );
    let t_load = t_load0.elapsed();

    let stages = timed_generate_stories(&mut app);
    assert_generated_loads(&app.core.model);
    drop(app);

    let mut app2 = App::default();
    assert!(
        app2.load_model(model2),
        "読込失敗 {:?}",
        app2.core.scoped.last_error
    );
    let t_whole0 = Instant::now();
    app2.generate_stories_action();
    let t_whole = t_whole0.elapsed();
    assert!(
        app2.core.scoped.last_error.is_none(),
        "階生成の一括実行失敗 {:?}",
        app2.core.scoped.last_error
    );
    assert_generated_loads(&app2.core.model);

    let sum: std::time::Duration = stages.iter().sum();

    println!(
        "\n=== {label}  grid {nx}x{ny} x {n_stories} stories  (nodes={n_nodes}, elems={n_elems}, slabs={n_slabs}) ==="
    );
    println!(
        "  load_model                              : {}",
        fmt_ms(t_load)
    );
    println!(
        "  [1] sync_gravity_load_cases_action       : {}",
        fmt_ms(stages[0])
    );
    println!(
        "  [2] story_gen::generate_stories_with_opts: {}",
        fmt_ms(stages[1])
    );
    println!(
        "  [3] clone + weights + ApplyPreparedModel : {}",
        fmt_ms(stages[2])
    );
    println!(
        "  [4] apply_auto_rigid_zones                : {}",
        fmt_ms(stages[3])
    );
    println!(
        "  [5] sync_seismic_load_cases_action        : {}",
        fmt_ms(stages[4])
    );
    println!("  ---------------------------------------------------------");
    println!(
        "  sum(1..5) manual replay                   : {}",
        fmt_ms(sum)
    );
    println!(
        "  generate_stories_action (whole, fresh app): {}",
        fmt_ms(t_whole)
    );
}

#[test]
fn 計測用架構は床板の有無によらず段階別と一括の両方で荷重を生成する() {
    run_case("床板あり", 2, 2, 2, true);
    run_case("床板なし", 2, 2, 2, false);
}

#[test]
#[ignore = "規則架構の準備処理を release で手動計測する"]
fn perf_probe_generate_stories_action() {
    run_case("A small     ", 5, 5, 5, true);
    run_case("B medium-w  ", 10, 10, 5, true);
    run_case("C medium-h  ", 10, 10, 10, true);
    run_case("D large     ", 10, 10, 20, true);
    run_case("E wide      ", 15, 15, 10, true);
    run_case("F wide+tall ", 15, 15, 20, true);
    run_case("G large,noSlab", 10, 10, 20, false);
}
