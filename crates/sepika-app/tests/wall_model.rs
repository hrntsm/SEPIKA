//! 開口を持つRC耐震壁とフレーム外雑壁を含む1層の立体架構。
//! 壁の有無による周期差を調べるときは、両モデルに同じ節点質量を与える。

use sepika_app::app::{App, StaticCaseKey};
use sepika_core::dof::Dof6Mask;
use sepika_core::ids::{ElemId, LoadCaseId, MaterialId, NodeId, SectionId, WallPlateId};
use sepika_core::model::{
    ElementData, ElementKind, EndCondition, ForceRegime, FrameSectionUse, LoadCase, LoadCaseKind,
    LocalAxis, Material, MaterialCategory, Model, NodalLoad, Node, RigidZone, Section, WallOpening,
    WallPlate, EX_CASE_NAME,
};
use sepika_core::section_shape::{RcBeamRebar, RcRectColumnRebar, SectionShape};
use sepika_core::wall_region_rebuild::rebuild_wall_regions;
use sepika_solver::statics::analysis::SeismicDir;

#[path = "support/frame_gravity.rs"]
mod frame_gravity;
use frame_gravity::select_frame_gravity;
#[path = "support/holding_column_rank.rs"]
mod holding_column_rank;
use holding_column_rank::give_wall_candidate_fixture_independent_column_ranks;

/// 有効数字 4 桁の指数表記（`full_model.rs::sig4` と同じ丸め規則。両ファイルの
/// スナップショットを比較できるよう合わせている）。
fn sig4(v: f64) -> String {
    if !v.is_finite() {
        return format!("{v}");
    }
    let v = if v == 0.0 { 0.0 } else { v };
    format!("{v:.3e}")
}

#[test]
fn rc_girder_self_weight_uses_columns_not_orthogonal_steel_girders() {
    let mut model = wall_bay_model();
    model.stories =
        sepika_load::story_gen::generate_stories_with_opts(&model, &[], false, model.mass_method)
            .unwrap()
            .stories;
    let (_, loads) =
        sepika_load::self_weight::self_weight_case_content(&model, &Default::default()).unwrap();
    for id in [ElemId(4), ElemId(8)] {
        let element = model.element(id).unwrap();
        let section = model.element_section(element).unwrap();
        let material = model.element_material(element).unwrap();
        let total: f64 = loads
            .iter()
            .filter(|load| {
                load.elem == id && load.source != sepika_core::model::LoadSource::WallSelfWeight
            })
            .map(|load| match load.kind {
                sepika_core::model::MemberLoadKind::Distributed { a, b, w1, w2 } => {
                    (b - a) * (w1 + w2) / 2.0
                }
                sepika_core::model::MemberLoadKind::Point { p, .. } => p,
            })
            .sum();
        let expected = material.design_unit_weight_n_per_mm3() * section.area * 3700.0;
        assert!(
            (total - expected).abs() < 1e-9,
            "{id:?}: {total} != {expected}"
        );
    }
}

/// 指定した静的結果を取り出す（`full_model.rs::static_of` と同じ規則）。
fn static_res_for(app: &App, key: StaticCaseKey) -> &sepika_solver::statics::linear::StaticOnce {
    &app.core
        .scoped
        .results
        .as_ref()
        .expect("解析結果が格納されているはず")
        .statics
        .iter()
        .find(|(k, _)| *k == key)
        .expect("指定した荷重ケースの静的結果")
        .1
}

/// 壁 1 パネル＋雑壁 1 本を含む、柱 4 本・梁 8 本の 1 スパン立体架構。
fn wall_bay_model() -> Model {
    let mut model = Model {
        stories: [0.0, 3000.0]
            .into_iter()
            .enumerate()
            .map(|(i, fl)| {
                sepika_core::model::Story::new(
                    sepika_core::ids::StoryId(i as u32),
                    format!("{}F", i + 1),
                    Some(fl),
                    Some(0.0),
                )
            })
            .collect(),
        ..Default::default()
    };

    let base = [
        [0.0, 0.0, 0.0],
        [4000.0, 0.0, 0.0],
        [4000.0, 3000.0, 0.0],
        [0.0, 3000.0, 0.0],
    ];
    let top = [
        [0.0, 0.0, 3000.0],
        [4000.0, 0.0, 3000.0],
        [4000.0, 3000.0, 3000.0],
        [0.0, 3000.0, 3000.0],
    ];
    for (i, c) in base.iter().enumerate() {
        model.nodes.push(Node {
            id: NodeId(i as u32),
            coord: *c,
            restraint: Dof6Mask::FIXED,
            mass: None,
            story: None,
            support_spring: None,
        });
    }
    for (i, c) in top.iter().enumerate() {
        model.nodes.push(Node {
            id: NodeId(4 + i as u32),
            coord: *c,
            restraint: Dof6Mask::FREE,
            mass: None,
            story: None,
            support_spring: None,
        });
    }

    let col_shape = SectionShape::SteelBox {
        height: 300.0,
        width: 300.0,
        thick: 10.0,
        horizontal_thick: 10.0,
        corner_r: Some(13.0),
    };
    let beam_shape = SectionShape::SteelH {
        root_r: Some(13.0),
        height: 400.0,
        width: 200.0,
        web_thick: 8.0,
        flange_thick: 13.0,
    };
    let mut col_section = col_shape.to_section(SectionId(0), "柱 Box-300x300x10 R13".into());
    col_section.frame_use = Some(FrameSectionUse::Column);
    model.sections.push(col_section);
    let mut beam_section = beam_shape.to_section(SectionId(1), "梁 H-400x200x8x13".into());
    beam_section.frame_use = Some(FrameSectionUse::Girder);
    model.sections.push(beam_section);
    // shapeがなければ壁ランク判定がスキップされ、壁固有のDs経路を検証できない。
    // 壁の面内剛性は板厚・配筋比・節点座標で組み立てるため、線材の断面性能値は使わない。
    model.sections.push(Section {
        frame_use: Some(FrameSectionUse::Wall),
        id: SectionId(2),
        name: "耐震壁 t150".into(),
        area: 150.0 * 3000.0,
        iy: 1.0e9,
        iz: 1.0e9,
        j: 1.0e9,
        depth: 3000.0,
        width: 150.0,
        as_y: 1.0e5,
        as_z: 1.0e5,
        floor: None,
        panel_thickness: None,
        thickness: Some(150.0),
        shape: Some(SectionShape::RcWall {
            thickness: 150.0,
            bars: {
                use sepika_core::section_shape::{StandardRebar, WallBar, WallBars};
                WallBars::both(WallBar::single(StandardRebar::D10, 190.21333333333334))
            },
        }),
        material: Some(MaterialId(1)),
        rebar_material: Some(MaterialId(2)),
        shear_rebar_material: Some(MaterialId(2)),
        property_basis: Default::default(),
    });
    // 壁と四周の構造種別が一致しなければ耐震要素として扱えないため、周辺架構もRCとする。
    // 側柱の主筋がなければ壁の等価引張鉄筋比を算定できないため、RC実配筋断面を使う。
    let side_column_rebar = RcRectColumnRebar {
        main_dia: sepika_core::section_shape::RebarSize::DiameterMm(22.0),
        x: vec![3],
        y: vec![2],
        cover: 40.0,
        hoop: sepika_core::section_shape::RectColumnHoop {
            dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
            pitch: 100.0,
            legs_x: 2,
            legs_y: 2,
        },
    };
    let wall_girder_rebar = RcBeamRebar {
        main_dia: sepika_core::section_shape::RebarSize::DiameterMm(22.0),
        top: vec![3],
        bottom: vec![3],
        cover: 40.0,
        stirrup: sepika_core::section_shape::BeamStirrup {
            dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
            pitch: 100.0,
            legs: 2,
        },
    };
    let mut side_column_section = SectionShape::RcColumnRect {
        b: 300.0,
        d: 300.0,
        rebar: side_column_rebar,
    }
    .to_section(SectionId(3), "側柱 RC 300x300".into());
    side_column_section.frame_use = Some(FrameSectionUse::Column);
    side_column_section.material = Some(MaterialId(1));
    side_column_section.rebar_material = Some(MaterialId(2));
    side_column_section.shear_rebar_material = Some(MaterialId(2));
    model.sections.push(side_column_section);
    let mut wall_girder_section = SectionShape::RcBeamRect {
        b: 300.0,
        d: 400.0,
        rebar: wall_girder_rebar,
    }
    .to_section(SectionId(4), "壁上下大梁 RC 300x400".into());
    wall_girder_section.frame_use = Some(FrameSectionUse::Girder);
    wall_girder_section.material = Some(MaterialId(1));
    wall_girder_section.rebar_material = Some(MaterialId(2));
    wall_girder_section.shear_rebar_material = Some(MaterialId(2));
    model.sections.push(wall_girder_section);

    model.materials.push(Material {
        approved_rebar: Default::default(),
        strength_factor: None,
        concrete_class: Default::default(),
        id: MaterialId(0),
        name: "SN400B".into(),
        category: MaterialCategory::Steel,
        young: 205000.0,
        poisson: 0.3,
        density: 7.85e-9,
        shear: None,
        fc: None,
        fy: Some(235.0),
    });
    model.materials.push(Material {
        approved_rebar: Default::default(),
        strength_factor: None,
        concrete_class: Default::default(),
        id: MaterialId(1),
        name: "Fc24".into(),
        category: MaterialCategory::Concrete,
        young: 23000.0,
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
        id: MaterialId(2),
        name: "SD345".into(),
        category: MaterialCategory::Rebar,
        young: 205000.0,
        poisson: 0.3,
        density: 7.85e-9,
        shear: None,
        fc: None,
        fy: Some(345.0),
    });
    for sec in model.sections.iter_mut().take(2) {
        sec.material = Some(MaterialId(0));
    }

    let beam = |id: u32, i: u32, j: u32, sec: u32, ref_v: [f64; 3]| ElementData {
        id: ElemId(id),
        kind: ElementKind::Beam,
        nodes: [NodeId(i), NodeId(j)].into_iter().collect(),
        section: Some(SectionId(sec)),
        local_axis: LocalAxis { ref_vector: ref_v },
        end_cond: [EndCondition::Fixed, EndCondition::Fixed],
        force_regime: ForceRegime::Fiber,
        rigid_zone: RigidZone::default(),
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        plastic_zone: None,
        spring: None,
    };
    for i in 0..4u32 {
        let sec = if i < 2 { 3 } else { 0 };
        model.elements.push(beam(i, i, 4 + i, sec, [1.0, 0.0, 0.0]));
    }
    let beam_pairs = [(4u32, 5u32), (5, 6), (6, 7), (7, 4)];
    for (k, (i, j)) in beam_pairs.iter().enumerate() {
        let sec = if k == 0 { 4 } else { 1 };
        model
            .elements
            .push(beam(4 + k as u32, *i, *j, sec, [0.0, 0.0, 1.0]));
    }
    // 柱頭梁だけでは開いたU字となり壁境界を検出できないため、固定柱脚間にも梁を置く。
    let base_beam_pairs = [(0u32, 1u32), (1, 2), (2, 3), (3, 0)];
    for (k, (i, j)) in base_beam_pairs.iter().enumerate() {
        let sec = if k == 0 { 4 } else { 1 };
        model
            .elements
            .push(beam(8 + k as u32, *i, *j, sec, [0.0, 0.0, 1.0]));
    }

    // 壁解析要素のIDは先に生成した仕口パネル数に依存するため、固定値では参照できない。
    model.add_enclosed_wall_plate_from_nodes(
        &[NodeId(0), NodeId(1), NodeId(5), NodeId(4)],
        WallPlate {
            opening_height_uses_beam_tops: false,
            dl_support: Some(sepika_core::model::WallDlSupport::HeightMidpoint),
            self_weight_shares: Vec::new(),
            id: WallPlateId(0),
            section: Some(SectionId(2)),
            opening_weight: 0.0,
            openings: vec![WallOpening {
                reinforcement: None,
                width: 900.0,
                height: 1200.0,
                offset: Some([1550.0, 500.0]),
            }],
            loads: vec![],
            slit: Default::default(),
        },
    );

    let report = rebuild_wall_regions(&mut model);
    assert_eq!(report.regions, 4, "1 スパンの 4 鉛直構面すべてが検出される");
    assert_eq!(
        report.wall_plates_assigned, 1,
        "壁版が Y=0 面の壁領域へ帰属する"
    );
    assert_eq!(report.unassigned_wall_plates, 0);

    for id in [ElemId(4), ElemId(8)] {
        model.set_member_hysteresis(id, sepika_core::model::HysteresisModel::Standard);
    }

    let mut vertical = model.materials[2].clone();
    vertical.id = MaterialId(3);
    vertical.strength_factor = Some(1.0);
    let mut horizontal = vertical.clone();
    horizontal.id = MaterialId(4);
    horizontal.name = "SD295A".into();
    horizontal.fy = Some(295.0);
    model.materials.extend([vertical, horizontal]);
    for section in &mut model.sections {
        if matches!(section.shape, Some(SectionShape::RcWall { .. })) {
            section.rebar_material = Some(MaterialId(3));
            section.shear_rebar_material = Some(MaterialId(4));
        }
    }
    model.rebuild_floor_assignment_regions();
    for region in &mut model.floor_assignment_regions.regions {
        region.assignment = sepika_core::model::PlateAssignment::NoPlate;
    }
    model
}

fn wall_bay_app() -> App {
    let mut app = App::default();
    app.core.analysis_cfg.threads = 1;
    app.core.model = wall_bay_model();
    // 既定のSteelFrameではRC壁のDs表を通らないため、架構種別を明示する。
    app.core.design_frame = sepika_design_jp::secondary::holding_capacity::FrameType::RcWall;
    app
}

fn unperforated_wall_bay_app() -> App {
    let mut app = wall_bay_app();
    app.core.model.panel_zone = sepika_core::model::PanelZoneMode::None;
    let plate = &mut app.core.model.wall_plates[0];
    plate.openings.clear();
    assert_eq!(plate.opening_weight, 0.0);
    app
}

#[test]
fn wall_girder_explicit_rc_beam_reference_warns_once_without_stopping_pushover() {
    use sepika_app::app::diagnostics::Stage;
    use sepika_core::diagnostic::{DiagSeverity, DiagTarget};
    use sepika_core::model::RcBeamReference;

    let mut app = unperforated_wall_bay_app();
    app.run_preparation();
    select_frame_gravity(&mut app.core.model);
    for id in [4, 8] {
        app.core.model.elements[id].force_regime = ForceRegime::ByRole;
    }
    let reference = RcBeamReference::DirectionalHalfSpan {
        slab_tension_area_mm2: [None; 2],
    };
    app.core
        .model
        .set_member_rc_beam_reference(ElemId(4), Some(reference));
    app.run_pushover();
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    assert!(app.displayed_pushover().is_some());
    let report = app.diagnostic_report();
    let prep = report
        .iter()
        .find(|s| s.stage == Stage::Preparation)
        .unwrap();
    let mut rows = prep
        .rows
        .iter()
        .filter(|r| matches!(r.diagnostic.code.as_str(), "D03006" | "D03011"));
    let row = rows.next().unwrap();
    assert!(rows.next().is_none());
    assert_eq!(row.occurrences, 1);
    assert_eq!(row.diagnostic.code, "D03011");
    assert_eq!(row.diagnostic.severity, DiagSeverity::Warning);
    assert_eq!(row.diagnostic.target, Some(DiagTarget::Member(ElemId(4))));
    assert_eq!(row.diagnostic.position.as_deref(), Some("非線形解析"));
    assert!(row.diagnostic.message.contains("壁上下の剛梁"));
    assert!(row.diagnostic.message.contains("RC梁基準を適用しません"));
}

#[test]
fn wall_shear_area_edit_updates_preparation_csv_and_undo_restores_default() {
    use sepika_core::model::WallShearAreaMethod;
    let mut app = unperforated_wall_bay_app();
    app.run_preparation();
    let prep = app.core.scoped.preparation.as_ref().unwrap();
    assert_eq!(
        prep.wall_shear_area_method,
        WallShearAreaMethod::StrainEnergy
    );
    let original = prep.wall_shear_areas_mm2.clone();
    assert_eq!(original.len(), 1);
    app.core.scoped.staleness.mark_fresh();
    assert!(
        app.apply_model_edit(Box::new(sepika_app::edit::SetWallShearAreaMethod {
            method: WallShearAreaMethod::RectangularPlate,
        }))
    );
    assert!(app.core.scoped.staleness.preparation_stale);
    assert!(app.core.scoped.staleness.results_stale);
    app.undo_action();
    assert_eq!(
        app.core.model.stress_cfg.wall_shear_area_method,
        WallShearAreaMethod::StrainEnergy
    );
    app.redo_action();
    app.run_preparation();
    let prep = app.core.scoped.preparation.as_ref().unwrap();
    assert_eq!(
        prep.wall_shear_area_method,
        WallShearAreaMethod::RectangularPlate
    );
    assert_eq!(prep.wall_shear_areas_mm2.len(), 1);
    assert!((prep.wall_shear_areas_mm2[0].1 - 500_000.0).abs() < 1e-6);
    assert!(sepika_app::summary::build_preparation_csv(&app)
        .contains("壁板のみ（矩形・κ＝1.2）,500000.000"));
    assert!(original[0].1 > prep.wall_shear_areas_mm2[0].1);
}

#[test]
fn nonlinear_opening_wall_refuses_job_without_publishing_partial_results() {
    for time_history in [false, true] {
        let mut app = wall_bay_app();
        app.core.model.panel_zone = sepika_core::model::PanelZoneMode::None;
        app.run_preparation();
        select_frame_gravity(&mut app.core.model);
        app.run_static_all();
        assert!(
            app.core.scoped.last_error.is_none(),
            "{:?}",
            app.core.scoped.last_error
        );
        let before = serde_json::to_vec(&app.core.scoped.results).unwrap();
        let (expanded, index, _) = sepika_core::wall_expand::expand_wall_elements(&app.core.model);
        let wall = expanded
            .elements
            .iter()
            .find(|element| index.plate_of(element.id) == Some(WallPlateId(0)))
            .unwrap()
            .id
            .0;
        if time_history {
            app.core.analysis_cfg.th_nonlinear = true;
            app.core.analysis_cfg.th_duration = 0.04;
            app.run_time_history_sample();
        } else {
            app.run_pushover();
        }
        let error = app.core.scoped.last_error.as_ref().unwrap();
        if time_history {
            assert!(
                error.contains(&format!("壁 ID [{wall}]")) && error.contains("従属回転の慣性"),
                "{error}"
            );
        } else {
            assert!(
                error.contains(&format!("壁 ID {wall}")) && error.contains("開口壁は未対応"),
                "{error}"
            );
        }
        assert_eq!(
            serde_json::to_vec(&app.core.scoped.results).unwrap(),
            before
        );
    }
}

#[test]
fn test_wall_frame_mismatch_appears_in_gui_diagnostics() {
    let mut model = wall_bay_model();
    model.sections[3].material = Some(MaterialId(0));

    let mut app = App::default();
    app.core.analysis_cfg.threads = 1;
    app.core.model = model;
    app.run_diagnostics();

    assert!(
        app.core
            .scoped
            .diagnostics
            .iter()
            .any(|d| d.message.contains("耐震壁") && d.message.contains("構造種別")),
        "壁展開モデルを経由しないと、model.elements の壁要素が 0 件のため \
         この構造種別食い違いを検知できないはず: {:?}",
        app.core
            .scoped
            .diagnostics
            .iter()
            .map(|d| &d.message)
            .collect::<Vec<_>>()
    );
}

#[test]
fn undefined_side_column_shape_is_an_input_error() {
    use sepika_app::app::DiagSeverity;
    for (mut app, expected) in [
        (unperforated_wall_bay_app(), ["側柱", "断面形状が未定義"]),
        (wall_bay_app(), ["RC規準 r2 は未算定", "実断面形状が未指定"]),
    ] {
        app.core.model.sections[3].shape = None;
        app.core.model.sections[3].property_basis.area =
            sepika_core::model::PropertyBasis::Supplied;
        app.core.model.sections[3].property_basis.j = sepika_core::model::PropertyBasis::Supplied;
        app.run_diagnostics();
        assert!(
            app.core.scoped.diagnostics.iter().any(|d| {
                d.severity == DiagSeverity::Error
                    && expected.iter().all(|token| d.message.contains(token))
            }),
            "{:?}",
            app.core.scoped.diagnostics
        );
    }
}

#[test]
fn wall_analysis_preserves_side_column_shapes_with_long_axial_cut() {
    let mut app = wall_bay_app();
    app.core.model.stress_cfg.no_long_axial_column = true;
    app.run_preparation();
    app.run_static_all();
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    assert!(app.core.scoped.results.is_some());
    assert!(app.core.model.sections[3].shape.is_some());
}

#[test]
fn circular_side_column_shear_section_runs_analysis() {
    let mut app = wall_bay_app();
    let rebar = sepika_core::section_shape::RcCircleColumnRebar {
        main_dia: sepika_core::section_shape::RebarSize::DiameterMm(22.0),
        count: 8,
        cover: 40.0,
        hoop: sepika_core::section_shape::CircleColumnHoop {
            kind: sepika_core::section_shape::CircleColumnHoopKind::Other,
            dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
            pitch: 100.0,
        },
    };
    let old = &app.core.model.sections[3];
    let mut section =
        SectionShape::RcColumnCircle { d: 600.0, rebar }.to_section(old.id, old.name.clone());
    section.floor = old.floor.clone();
    section.frame_use = old.frame_use;
    section.material = old.material;
    section.rebar_material = old.rebar_material;
    section.shear_rebar_material = old.shear_rebar_material;
    app.core.model.sections[3] = section;
    app.run_preparation();
    app.run_static_all();
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    assert!(app.core.scoped.results.is_some());
}

#[test]
fn wall_fixture_weight_change_is_the_independent_fillet_area_increment() {
    let mut actual = wall_bay_app();
    let mut baseline = wall_bay_app();
    let mut area_deltas = std::collections::HashMap::new();
    for section in &mut baseline.core.model.sections {
        if let Some(SectionShape::SteelH {
            height,
            width,
            web_thick,
            flange_thick,
            root_r: Some(r),
        }) = section.shape
        {
            let old_area = 2.0 * width * flange_thick + (height - 2.0 * flange_thick) * web_thick;
            let delta = (4.0 - std::f64::consts::PI) * r * r;
            assert!((section.area - old_area - delta).abs() < 1.0e-8);
            area_deltas.insert(section.id, delta);
            section.area = old_area;
            section.property_basis.area = sepika_core::model::PropertyBasis::Supplied;
        }
    }
    let expected: f64 = actual
        .core
        .model
        .elements
        .iter()
        .filter_map(|elem| {
            let share = elem
                .nodes
                .iter()
                .filter(|id| actual.core.model.nodes[id.index()].coord[2] > 0.0)
                .count() as f64
                / elem.nodes.len() as f64;
            Some(
                area_deltas.get(&elem.section?)?
                    * actual.core.model.member_length(elem)
                    * 78.5e-6
                    * share,
            )
        })
        .sum();
    actual.run_preparation();
    baseline.run_preparation();
    assert!(actual.core.scoped.last_error.is_none());
    assert!(baseline.core.scoped.last_error.is_none());
    let new_weight = actual
        .core
        .scoped
        .preparation
        .as_ref()
        .unwrap()
        .summary
        .total_seismic_weight;
    let old_weight = baseline
        .core
        .scoped
        .preparation
        .as_ref()
        .unwrap()
        .summary
        .total_seismic_weight;
    assert!(
        (new_weight - old_weight - expected).abs() < 1.0e-7,
        "角丸={new_weight}, 直角={old_weight}, 実差={}, 独立差={expected}, cfg={:?}",
        new_weight - old_weight,
        actual.core.model.load_cfg
    );
    eprintln!("壁モデルの総重量: 角丸={new_weight:.12e} N, 直角面積={old_weight:.12e} N, 独立差={expected:.12e} N");
}

#[test]
fn wall_fixture_closed_columns_keep_real_properties_and_four_panel_connections() {
    let mut model = wall_bay_model();
    let section = &model.sections[0];
    let expected_area_mm2 = 300.0_f64.powi(2)
        - 280.0_f64.powi(2)
        - (4.0 - std::f64::consts::PI) * (13.0_f64.powi(2) - 3.0_f64.powi(2));
    assert!((section.area - expected_area_mm2).abs() < 1e-8);
    let mut reference_iy_mm4 = 0.0;
    let mut reference_iz_mm4 = 0.0;
    for (lo_mm, hi_mm) in [(0.0, 137.0), (137.0, 140.0), (140.0, 150.0)] {
        let dz_mm = (hi_mm - lo_mm) / 20_000.0;
        for slice in 0..20_000 {
            let z_mm = lo_mm + (f64::from(slice) + 0.5) * dz_mm;
            let outer_width_mm = if z_mm <= 137.0 {
                300.0
            } else {
                2.0 * (137.0 + (169.0 - (z_mm - 137.0).powi(2)).sqrt())
            };
            let inner_width_mm = if z_mm >= 140.0 {
                0.0
            } else if z_mm <= 137.0 {
                280.0
            } else {
                2.0 * (137.0 + (9.0 - (z_mm - 137.0).powi(2)).sqrt())
            };
            reference_iy_mm4 += 2.0 * (outer_width_mm - inner_width_mm) * z_mm.powi(2) * dz_mm;
            reference_iz_mm4 +=
                2.0 * (outer_width_mm.powi(3) - inner_width_mm.powi(3)) / 12.0 * dz_mm;
        }
    }
    assert!((section.iy / reference_iy_mm4 - 1.0).abs() < 2e-6);
    assert!((section.iz / reference_iz_mm4 - 1.0).abs() < 2e-6);
    let panels = sepika_element::springs::panel_gen::apply_auto_panel_zones(&mut model).unwrap();
    assert_eq!(
        panels.iter().map(|panel| panel.node).collect::<Vec<_>>(),
        vec![NodeId(2), NodeId(3), NodeId(6), NodeId(7)]
    );
    for panel in &panels {
        assert_eq!(panel.ve, [2_244_600.0; 2]);
    }
    for id in [2, 3] {
        assert_eq!(model.elements[id].rigid_zone.panel_offset_i, 200.0);
        assert_eq!(model.elements[id].rigid_zone.panel_offset_j, 200.0);
    }
    for (id, ends) in [
        (5, [0.0, 150.0]),
        (6, [150.0, 150.0]),
        (7, [150.0, 0.0]),
        (9, [0.0, 150.0]),
        (10, [150.0, 150.0]),
        (11, [150.0, 0.0]),
    ] {
        assert_eq!(
            [
                model.elements[id].rigid_zone.panel_offset_i,
                model.elements[id].rigid_zone.panel_offset_j
            ],
            ends
        );
    }
    assert_eq!(model.wall_plates.len(), 1);
    assert_eq!(
        model
            .elements
            .iter()
            .filter(|element| element.kind == ElementKind::Beam)
            .count(),
        12
    );
}

#[test]
fn test_wall_shear_check_appears_after_run_design_check() {
    let mut app = wall_bay_app();
    let wall_section = &mut app.core.model.sections[2];
    wall_section.rebar_material = Some(MaterialId(2));
    wall_section.shear_rebar_material = Some(MaterialId(2));
    if let Some(SectionShape::RcWall { thickness, bars }) = &mut wall_section.shape {
        bars.horizontal.pitch_mm = bars.horizontal.dia.area_mm2() / (*thickness * (0.0025));
    }
    app.run_preparation();
    assert!(
        app.core.scoped.last_error.is_none(),
        "準備計算: {:?}",
        app.core.scoped.last_error
    );
    let live_id = sepika_core::ids::LoadCaseId(
        app.core
            .model
            .load_cases
            .iter()
            .map(|c| c.id.0)
            .max()
            .unwrap()
            + 1,
    );
    app.core
        .model
        .load_cases
        .push(sepika_core::model::LoadCase {
            origin: Default::default(),
            id: live_id,
            name: "無載荷の架構用P".into(),
            kind: sepika_core::model::LoadCaseKind::Live,
            nodal: vec![],
            member: vec![],
        });
    app.auto_generate_combinations_action();
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    app.run_static_all();
    assert!(
        app.core.scoped.last_error.is_none(),
        "静的解析: {:?}",
        app.core.scoped.last_error
    );
    app.select_displayed_result(sepika_app::app::StaticKey::Combo(1));
    assert_eq!(
        app.core.scoped.last_static,
        Some(sepika_app::app::StaticKey::Combo(1))
    );
    app.run_design_check();

    let results = app
        .core
        .scoped
        .results
        .as_ref()
        .expect("解析結果が格納されているはず");
    assert!(
        results
            .wall_checks
            .iter()
            .any(|w| w.plate == Some(WallPlateId(0))
                && w.seismic_target
                && w.elem.is_some()
                && !w.case.is_empty()
                && w.kind == sepika_design_jp::wall_check::WallCheckKind::AllowableShear
                && matches!(w.outcome, sepika_design_jp::CheckOutcome::Checked(_))),
        "{:?}",
        results.wall_checks
    );
}

#[test]
fn snapshot_wall_bay_scalars() {
    let mut app = wall_bay_app();
    app.run_preparation();
    app.core.scoped.last_error = None;
    app.run_static_all();
    app.run_eigen(app.core.analysis_cfg.n_modes);

    let mut out = String::new();
    let mut line = |k: &str, v: String| {
        out.push_str(k);
        out.push_str(" = ");
        out.push_str(&v);
        out.push('\n');
    };

    let prep = app
        .core
        .scoped
        .preparation
        .as_ref()
        .expect("準備計算の結果");
    line(
        "prep.total_seismic_weight",
        sig4(prep.summary.total_seismic_weight),
    );

    let modal = app
        .core
        .scoped
        .results
        .as_ref()
        .expect("解析結果")
        .modal
        .as_ref()
        .expect("固有値");
    for (i, t) in modal.period.iter().enumerate() {
        line(&format!("eigen.T[{i}]"), sig4(*t));
    }

    // 壁要素IDは仕口パネル生成後の要素数に依存するため、実際に壁展開してIDを解決する。
    let (_expanded_for_id, wall_index, wall_expand_report) =
        sepika_core::wall_expand::expand_wall_elements(&app.core.model);
    assert_eq!(wall_expand_report.generated, 1, "壁要素が1件生成されるはず");
    let wall_elem_id = wall_index
        .generated_elem_ids()
        .next()
        .expect("生成された壁要素の ElemId");
    let wall_member_forces = |res: &sepika_solver::statics::linear::StaticOnce| {
        res.member_forces
            .iter()
            .find(|(id, _)| *id == wall_elem_id)
            .expect("耐震壁要素の材端力")
            .1
            .at
            .clone()
    };

    // 対称な架構の鉛直載荷では壁内力がほぼゼロとなるため、面内せん断・開口低減の代表値はEXで確認する。
    let dl_key = app
        .core
        .model
        .load_cases
        .iter()
        .find(|c| c.kind == sepika_core::model::LoadCaseKind::Dead)
        .map(|c| c.id)
        .expect("DL ケース");
    let dl_res = static_res_for(&app, StaticCaseKey::User(dl_key));
    let wall_forces = wall_member_forces(dl_res);
    line("static.DL.wall_forces_len", wall_forces.len().to_string());
    let dl_force_sum: f64 = wall_forces
        .iter()
        .flat_map(|(_, f)| f.iter())
        .map(|v| v.abs())
        .sum();
    line("static.DL.wall_forces_abs_sum", sig4(dl_force_sum));

    let ex_res = static_res_for(&app, StaticCaseKey::Seismic(SeismicDir::X));
    let ex_wall_forces = wall_member_forces(ex_res);
    let ex_force_sum: f64 = ex_wall_forces
        .iter()
        .flat_map(|(_, f)| f.iter())
        .map(|v| v.abs())
        .sum();
    line("static.EX.wall_forces_abs_sum", sig4(ex_force_sum));
    line("static.EX.top_disp_x[node4]", sig4(ex_res.disp[4][0]));

    insta::assert_snapshot!(out);
}

#[test]
fn enclosed_wall_shortens_period_with_equal_x_mass() {
    use sepika_core::dof::{Dof, DofMap, DOF_PER_NODE};
    use sepika_core::ids::StoryId;
    use sepika_core::model::{
        Constraint, LoadCase, LoadCaseKind, MassMethod, NodalLoad, PanelZoneMode, PlateAssignment,
    };
    use sepika_element::behavior::MassOption;
    use sepika_solver::common::{assemble::assemble_global_m, constraint::Reducer};

    const TOP: NodeId = NodeId(4);
    const TOP_SLAVES: [NodeId; 3] = [NodeId(5), NodeId(6), NodeId(7)];
    const LOAD: LoadCaseId = LoadCaseId(0);
    const MASS_T: f64 = 2.0;
    const FORCE_X_N: f64 = 1000.0;

    let mut with_wall = wall_bay_app();
    with_wall.core.analysis_cfg.mass_method = MassMethod::LumpedOnly;
    let model = &mut with_wall.core.model;
    model.mass_method = MassMethod::LumpedOnly;
    model.panel_zone = PanelZoneMode::None;
    for node in &mut model.nodes {
        node.restraint = Dof6Mask::FIXED;
    }
    for node in [TOP].into_iter().chain(TOP_SLAVES) {
        let restraint = &mut model.nodes[node.index()].restraint;
        restraint.set_free(Dof::Ux);
        // 階地震力を伝える剛床では、直交方向の水平拘束も解析前チェックで拒否される。
        restraint.set_free(Dof::Uy);
    }
    // 自動生成した剛床代表節点には壁重量を含む質量が入るため、代表節点を直接指定する。
    model.constraints.push(Constraint::rigid_diaphragm(
        StoryId(1),
        TOP,
        TOP_SLAVES.to_vec(),
    ));
    model.nodes[TOP.index()].mass = Some([MASS_T, 0.0, 0.0, 0.0, 0.0, 0.0]);
    model.load_cases.push(LoadCase {
        id: LOAD,
        name: "周期比較用のX方向節点力".into(),
        // 長期荷重では設定により基準の軸剛性が変わるため、短期の荷重区分を使う。
        kind: LoadCaseKind::Wind,
        nodal: vec![NodalLoad {
            node: TOP,
            values: [FORCE_X_N, 0.0, 0.0, 0.0, 0.0, 0.0],
            name: String::new(),
            source: Default::default(),
        }],
        member: vec![],
        origin: Default::default(),
    });
    assert_eq!(model.wall_plates.len(), 1);
    assert_eq!(model.wall_plates[0].id, WallPlateId(0));

    let mut without_wall = wall_bay_app();
    without_wall.core.analysis_cfg.mass_method = MassMethod::LumpedOnly;
    without_wall.core.model = model.clone();
    without_wall
        .core
        .model
        .retain_wall_plates(|plate| plate.id != WallPlateId(0));
    assert!(without_wall.core.model.wall_plates.is_empty());
    let mut non_wall_input = model.clone();
    non_wall_input.wall_plates.clear();
    for region in &mut non_wall_input.wall_regions {
        region.wall_plate_ids.retain(|&id| id != WallPlateId(0));
    }
    for region in &mut non_wall_input.wall_assignment_regions.regions {
        if region.assignment == PlateAssignment::Plate(WallPlateId(0)) {
            region.assignment = PlateAssignment::Unset;
        }
    }
    assert!(
        non_wall_input.eq_ignoring_dofmap(&without_wall.core.model),
        "耐震壁版とその参照を除いたモデル入力は一致する"
    );

    let observe = |app: &mut App| {
        app.run_preparation();
        assert_eq!(app.core.scoped.last_error, None, "準備計算");
        assert_eq!(app.core.model.mass_method, MassMethod::LumpedOnly);

        let (expanded, _, _) = sepika_core::wall_expand::expand_wall_elements(&app.core.model);
        let dofmap = DofMap::build(&expanded);
        let reducer = Reducer::build(&expanded, &dofmap);
        assert_eq!(reducer.n_indep, 2);
        let [x, y] = [Dof::Ux, Dof::Uy].map(|dof| {
            let active = dofmap
                .active(TOP.index() * DOF_PER_NODE + dof as usize)
                .unwrap();
            let [(independent, coefficient)] = reducer.t_rows[active as usize].as_slice() else {
                panic!("剛床代表節点の {dof:?} が独立していない");
            };
            assert_eq!(*coefficient, 1.0);
            *independent
        });
        assert_ne!(x, y);
        let mass = assemble_global_m(&expanded, &dofmap, MassOption::Consistent).unwrap();
        let mass = reducer.reduce_k(&mass);
        let mass_at = |i, j| mass.get(i, j).copied().unwrap_or(0.0);
        assert_eq!(
            [mass_at(x, x), mass_at(x, y), mass_at(y, x), mass_at(y, y)],
            [MASS_T, 0.0, 0.0, 0.0]
        );

        app.run_linear_static(LOAD);
        assert_eq!(app.core.scoped.last_error, None, "静的解析");
        let disp = &static_res_for(app, StaticCaseKey::User(LOAD)).disp;
        let ux_mm = disp[TOP.index()][0];
        for node in TOP_SLAVES {
            assert_eq!(&disp[node.index()][..2], &disp[TOP.index()][..2]);
        }
        assert!(ux_mm.is_finite() && ux_mm > 0.0, "X方向変位 {ux_mm}");

        app.run_eigen(1);
        assert_eq!(app.core.scoped.last_error, None, "固有値解析");
        let modal = app
            .core
            .scoped
            .results
            .as_ref()
            .unwrap()
            .modal
            .as_ref()
            .unwrap();
        let [period_s] = modal.period.as_slice() else {
            panic!("X方向の1モードが必要: {:?}", modal.period);
        };
        let [[mass_x_t, mass_y_t, mass_z_t]] = modal.effective_mass.as_slice() else {
            panic!("X方向の1モードが必要: {:?}", modal.effective_mass);
        };
        assert!(
            (mass_x_t / MASS_T - 1.0).abs() < 1e-6,
            "X方向の解析質量 {mass_x_t} t"
        );
        assert_eq!([*mass_y_t, *mass_z_t], [0.0; 2]);

        let stiffness_n_per_mm = FORCE_X_N / ux_mm;
        let expected_period_s = std::f64::consts::TAU * (MASS_T / stiffness_n_per_mm).sqrt();
        assert!(
            (period_s / expected_period_s - 1.0).abs() < 1e-6,
            "周期 {period_s} s、静的柔性と節点質量からの期待値 {expected_period_s} s"
        );
        (stiffness_n_per_mm, *period_s)
    };

    let (k_with, t_with) = observe(&mut with_wall);
    let (k_without, t_without) = observe(&mut without_wall);
    assert!(
        k_with > k_without,
        "X方向剛性の増加: {k_with} > {k_without} N/mm"
    );
    assert!(
        t_with < t_without,
        "X方向周期の短縮: {t_with} < {t_without} s"
    );
}

#[test]
fn test_region_gen_wall_finds_all_four_faces() {
    use sepika_core::region_gen::scan_wall_region_boundaries;

    let model = wall_bay_model();
    assert!(model.validate().is_ok(), "{:?}", model.validate());
    assert!(
        model.elements.iter().all(|e| e.kind != ElementKind::Wall),
        "壁要素は準備計算・出力前の生成物（D5）で、入力モデルには含まれない"
    );
    let scan = scan_wall_region_boundaries(&model);
    assert_eq!(scan.unclosed, 0, "半辺の後続は一意に定まるはず");
    assert_eq!(
        scan.boundaries.len(),
        4,
        "4 つの鉛直構面すべてが閉じた矩形になるはず"
    );

    let mut areas: Vec<f64> = scan.boundaries.iter().map(|b| b.area(&model)).collect();
    areas.sort_by(f64::total_cmp);
    // X=0・X=4000 面（3m×3m）が 2 面、Y=0・Y=3000 面（4m×3m）が 2 面。
    let expected = [
        3000.0 * 3000.0,
        3000.0 * 3000.0,
        4000.0 * 3000.0,
        4000.0 * 3000.0,
    ];
    for (a, e) in areas.iter().zip(expected.iter()) {
        assert!(
            (a - e).abs() < 1.0,
            "境界面積 {areas:?}（期待値 {expected:?}）"
        );
    }
}

#[test]
fn wall_bay_separates_rigid_floor_response_and_parallel_re_when_drift_partly_cancels() {
    use sepika_app::summary::seismic_story_metrics;
    use sepika_design_jp::secondary::eccentricity_analysis::column_horizontal_stiffnesses;
    use sepika_element::factory::build_behavior;

    let mut app = unperforated_wall_bay_app();
    app.run_preparation();
    select_frame_gravity(&mut app.core.model);
    app.run_static_all();
    app.run_pushover();
    app.run_seismic(SeismicDir::Y);
    select_holding_points(&mut app);
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );

    let model = &app.core.model;
    let story = model.layers()[0].top;
    let master = model.diaphragms_of(story).next().unwrap().master;
    let x = static_res_for(&app, StaticCaseKey::Seismic(SeismicDir::X));
    let wall_side_mm = x.disp[4][0];
    let far_side_mm = x.disp[7][0];
    let floor_center_mm = (wall_side_mm + far_side_mm) / 2.0;
    let angle_rad = x.disp[master.index()][5];
    let wall_side_rotation_mm = 1500.0 * angle_rad;
    assert!((wall_side_mm - floor_center_mm - wall_side_rotation_mm).abs() < 1e-12);
    assert!(floor_center_mm > 0.0 && wall_side_rotation_mm < 0.0);
    assert!(wall_side_mm.abs() < floor_center_mm.abs().min(wall_side_rotation_mm.abs()));

    let (expanded, _, _) = sepika_core::wall_expand::expand_wall_elements(model);
    let wall_side_forces = |response: &sepika_solver::statics::linear::StaticOnce| {
        [ElemId(0), ElemId(1)].map(|id| {
            let column = expanded.element(id).unwrap();
            let mut disp = [0.0; 12];
            for (six, id) in disp.as_chunks_mut::<6>().0.iter_mut().zip(&column.nodes) {
                *six = response.disp[id.index()];
            }
            let element = build_behavior(column, &expanded)
                .frame_load_response(&disp, &[])
                .unwrap()
                .unwrap();
            let force_n = response
                .column_end_horizontal_forces
                .iter()
                .find(|(id, _)| *id == column.id)
                .unwrap()
                .1
                .as_ref()
                .unwrap()[1][0];
            assert!((force_n - element.nodal_residual.data[6]).abs() < 1e-6);
            force_n
        })
    };
    let original_forces_n = wall_side_forces(x);
    assert!(original_forces_n.iter().all(|q| q.abs() < 1e-6));
    let ex = model
        .load_cases
        .iter()
        .find(|case| case.name == EX_CASE_NAME)
        .unwrap();
    let mut probe = expanded.clone();
    let probe_id = probe.next_load_case_id().unwrap();
    probe.load_cases.push(LoadCase {
        origin: Default::default(),
        id: probe_id,
        name: "剛床応答の検証用水平荷重".into(),
        kind: LoadCaseKind::Seismic,
        nodal: Vec::new(),
        member: Vec::new(),
    });
    let mut solve = |loads| {
        probe.load_cases.last_mut().unwrap().nodal = loads;
        sepika_solver::statics::linear::linear_static_once(&probe, probe_id).unwrap()
    };
    let moment_nmm = 1_000_000.0;
    let torsion = solve(vec![NodalLoad::manual(
        master,
        [0.0, 0.0, 0.0, 0.0, 0.0, moment_nmm],
    )]);
    let [u, v, _, _, _, theta] = torsion.disp[master.index()];
    let balance_nmm = -moment_nmm * angle_rad / theta;
    let balanced = solve(
        ex.nodal
            .iter()
            .map(|load| NodalLoad::manual(load.node, load.values))
            .chain([NodalLoad::manual(
                master,
                [0.0, 0.0, 0.0, 0.0, 0.0, balance_nmm],
            )])
            .collect(),
    );
    assert!(balanced.disp[master.index()][5].abs() < 1e-12);
    assert!((balanced.disp[4][0] - balanced.disp[7][0]).abs() < 1e-10);
    let horizontal_force_n = |result: &sepika_solver::statics::linear::StaticOnce| {
        result.story_shears.as_ref().unwrap()[0][0]
    };
    assert!((horizontal_force_n(x) - horizontal_force_n(&balanced)).abs() < 1e-6);
    let balanced_forces_n = wall_side_forces(&balanced);
    assert!(balanced_forces_n.iter().all(|q| q.abs() < 1e-6));
    println!("壁側X変位={wall_side_mm}, 反対側X変位={far_side_mm}, 図心X変位={floor_center_mm}, 壁側回転変位={wall_side_rotation_mm}, Rz={angle_rad}, Qx={original_forces_n:?}, 並進対照のQx={balanced_forces_n:?}, 層水平力={}", horizontal_force_n(x));

    let reason = column_horizontal_stiffnesses(model, story, x, SeismicDir::X).unwrap_err();
    for expected in ["階1", "X方向", "柱0", "ねじれ", "相殺"] {
        assert!(reason.contains(expected), "{reason}");
    }
    let [(_, Ok(Some(rigidity)))] = x.story_rigidity.as_slice() else {
        panic!("壁展開後の層剛性が記録されていません");
    };
    let [origin_x, origin_y, _] = expanded.nodes[master.index()].coord;
    let cor = [origin_x - v / theta, origin_y + u / theta];
    let kr = moment_nmm / theta;
    for (actual, expected) in rigidity.center_xy_mm.iter().zip(cor) {
        assert!((actual - expected).abs() < 1e-8);
    }
    assert!((rigidity.torsional_stiffness_nmm / kr - 1.0).abs() < 1e-10);
    let force_n = 1000.0;
    let [ux, uy, _, _, _, rx] = solve(vec![NodalLoad::manual(
        master,
        [force_n, 0.0, 0.0, 0.0, 0.0, -force_n * (cor[1] - origin_y)],
    )])
    .disp[master.index()];
    let parallel_y = solve(vec![NodalLoad::manual(
        master,
        [0.0, force_n, 0.0, 0.0, 0.0, force_n * (cor[0] - origin_x)],
    )]);
    let [vx, vy, _, _, _, ry] = parallel_y.disp[master.index()];
    assert!(uy.abs() < 1e-9 && vx.abs() < 1e-9);
    assert!(rx.abs() < 1e-12 && ry.abs() < 1e-12);
    let [kx, kxy, ky] = rigidity.translational_stiffness_n_per_mm;
    assert!(kxy.abs() < 1e-7);
    assert!((kx * ux / force_n - 1.0).abs() < 1e-10);
    assert!((ky * vy / force_n - 1.0).abs() < 1e-10);

    let total_n = ex.nodal.iter().map(|load| load.values[0]).sum::<f64>();
    let moment_nmm = ex
        .nodal
        .iter()
        .map(|load| {
            let y_mm = model.node(load.node).unwrap().coord[1];
            load.values[0] * y_mm
        })
        .sum::<f64>();
    // 純ねじり応答のKRとは別に、回転を打ち消した荷重で2構面のせん断力を直接求める。
    let column_sum =
        |result: &sepika_solver::statics::linear::StaticOnce, axis: usize, ids: &[u32]| {
            result
                .column_end_horizontal_forces
                .iter()
                .filter(|(id, _)| ids.contains(&id.0))
                .map(|(_, f)| f.as_ref().unwrap()[1][axis])
                .sum::<f64>()
        };
    let far_share = column_sum(&balanced, 0, &[2, 3]) / total_n;
    let frame_y = 3000. * far_share;
    // Y方向は左右対称で壁芯の腕は0。X方向の2構面は壁側と反対側。
    let frame_kr = kx * frame_y * (3000. - frame_y)
        + column_sum(&parallel_y, 1, &[0, 1, 2, 3]) / vy * 2000_f64.powi(2);
    let expected_re = (moment_nmm / total_n - frame_y).abs() * (kx / frame_kr).sqrt();
    let metric = seismic_story_metrics(&app).remove(0);
    let re = metric.re.as_ref().copied().unwrap();
    assert!(
        (re - expected_re).abs() < 1e-10,
        "Re={re}, expected={expected_re}"
    );
    let cases = metric.rigidity_cases.as_ref().unwrap();
    assert!((cases.bare.center_mm[1] - frame_y).abs() < 1e-6);
    assert!((cases.bare.eccentricity.kr / frame_kr - 1.).abs() < 1e-9);
    assert_eq!(metric.re_ok, Some(false));
    assert_eq!(metric.fes(), Ok(1.5));
    println!("剛床応答の剛心={cor:?}, KR={kr}, Kxx={kx}, Kxy={kxy}, Kyy={ky}, X偏心率={re}");
    let reason = app.compute_holding_capacity().err().unwrap();
    assert!(
        reason.contains("Ds判定保留") && reason.contains("RC壁版 ID 0"),
        "{reason}"
    );
    assert!(app.core.scoped.holding_capacity_source.is_none());
}

#[test]
fn snapshot_wall_response_and_ds_hold() {
    let mut app = unperforated_wall_bay_app();
    app.run_preparation();
    assert!(
        app.core.scoped.last_error.is_none(),
        "準備計算: {:?}",
        app.core.scoped.last_error
    );
    select_frame_gravity(&mut app.core.model);
    app.run_static_all();
    assert!(
        app.core.scoped.last_error.is_none(),
        "静的解析: {:?}",
        app.core.scoped.last_error
    );
    app.run_eigen(app.core.analysis_cfg.n_modes);
    assert!(
        app.core.scoped.last_error.is_none(),
        "固有値解析: {:?}",
        app.core.scoped.last_error
    );
    app.run_pushover();
    app.run_seismic(SeismicDir::Y);
    select_holding_points(&mut app);
    assert!(
        app.core.scoped.last_error.is_none(),
        "増分解析: {:?}",
        app.core.scoped.last_error
    );

    use sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose;
    let reason = app.compute_holding_capacity().err().unwrap();
    assert!(
        reason.contains("Ds判定保留") && reason.contains("RC壁版 ID 0"),
        "{reason}"
    );
    assert!(app.core.scoped.holding_capacity_source.is_none());
    let mut out = String::new();
    let mut line = |k: &str, v: String| out.push_str(&format!("{k} = {v}\n"));
    let fillet_area_m2 = (4.0 - std::f64::consts::PI) * 0.013_f64.powi(2);
    let wall_upper_weight_kn = 3.7 * 1.3 * 0.15 * 23.53596;
    let columns_upper_weight_kn = 2.0 * 0.3 * 0.3 * 3.0 * 23.53596 / 2.0
        + (0.3_f64.powi(2)
            - 0.28_f64.powi(2)
            - (4.0 - std::f64::consts::PI) * (0.013_f64.powi(2) - 0.003_f64.powi(2)))
            * 3.0
            * 78.5;
    let roof_girders_weight_kn =
        0.3 * 0.4 * 3.7 * 23.53596 + (0.008192 + fillet_area_m2) * 10.0 * 78.5;
    let expected_weight_n =
        (wall_upper_weight_kn + columns_upper_weight_kn + roof_girders_weight_kn) * 1000.0;
    assert!(
        (app.core
            .scoped
            .preparation
            .as_ref()
            .unwrap()
            .summary
            .total_seismic_weight
            - expected_weight_n)
            .abs()
            < 1e-6
    );
    let po = app.displayed_pushover().unwrap();
    assert_eq!(
        po.termination,
        sepika_solver::nonlinear::pushover::PushoverTermination::LambdaCap { lambda: 10.0 }
    );
    assert_eq!(
        po.rc_wall_shear_method,
        sepika_core::model::RcWallShearMethod::ArakawaMean
    );
    assert_eq!(po.wall_capacities.len(), 1);
    let (expanded, _, _) = sepika_core::wall_expand::expand_wall_elements(&app.core.model);
    let wall = expanded.element(po.wall_capacities[0].0).unwrap();
    let face = sepika_element::wall::static_face::StaticWallFace::new(wall, &expanded).unwrap();
    let gravity_name =
        &app.core.model.combinations[app.core.model.ultimate_gravity_combination.unwrap()].name;
    let gravity_index = app
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .combos
        .iter()
        .position(|(name, _)| name == gravity_name)
        .unwrap();
    let gravity_result = app
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .combo_response(gravity_index)
        .unwrap();
    let batch: Vec<_> = gravity_result
        .member_forces
        .iter()
        .map(|(id, forces)| (*id, forces.at.as_slice()))
        .collect();
    let axial_at = |id: ElemId, position: f64| {
        gravity_result
            .member_forces
            .iter()
            .find(|(member, _)| *member == id)
            .unwrap()
            .1
            .at
            .iter()
            .find(|(s, _)| (*s - position).abs() < 1e-12)
            .unwrap()
            .1[0]
    };
    let expected_compression_n = -axial_at(wall.id, 0.0)
        - axial_at(ElemId(0), 200.0 / 3000.0)
        - axial_at(ElemId(1), 200.0 / 3000.0);
    assert!(expected_compression_n > 0.0);
    assert!((face.recover(&batch).unwrap().compression_n - expected_compression_n).abs() < 1e-6);
    // A=735000、D=4300、te=A/D、j=3631.25より軸力項は0.1·N·j/D。
    let expected_wall_capacity_n =
        1_714_717.190_814_330_4 + 0.1 * expected_compression_n * 3631.25 / 4300.0;
    for capacity_n in po.wall_capacities[0].1 {
        assert!((capacity_n - expected_wall_capacity_n).abs() < 1e-6);
    }
    let capacity_forces = po
        .evaluate_stories(
            po.capacity_evaluation.as_ref().unwrap(),
            EvaluationPurpose::HoldingCapacity,
        )
        .unwrap();
    assert_eq!(capacity_forces.len(), 1);
    let capacity_force = &capacity_forces[0];
    let point = po.capacity_evaluation.as_ref().unwrap();
    let step = &po.steps[point.step as usize];
    assert!((capacity_force.reference_n - 0.2 * expected_weight_n).abs() < 1e-6);
    assert!((capacity_force.external_n - step.load_factor * 0.2 * expected_weight_n).abs() < 1e-6);
    let response = po
        .wall_response_at(po.wall_capacities[0].0, point.step)
        .unwrap();

    assert!((capacity_force.wall_n - response.qdir_n).abs() < 1e-6);
    assert!(capacity_force.wall_n > 0.0);
    assert!(capacity_force.wall_n <= expected_wall_capacity_n + 1e-6);
    assert_eq!(capacity_force.brace_n, 0.0);
    assert!(capacity_force.frame_n > 0.0);
    assert!((capacity_force.qu_n - capacity_force.wall_n - capacity_force.frame_n).abs() < 1e-6);
    assert!((capacity_force.qu_n - capacity_force.external_n).abs() <= capacity_force.tolerance_n);
    let ds_point = po.ds_evaluation.as_ref().unwrap();
    let ds_forces = po
        .evaluate_stories(ds_point, EvaluationPurpose::Ds)
        .unwrap();
    assert!(ds_forces[0].beta_u > 0.7);
    let expanded = sepika_core::wall_expand::expand_wall_elements(&app.core.model).0;
    assert!(matches!(
        po.mechanism_for_record(
            po.reference_response(ds_point.direction, ds_point.step)
                .unwrap(),
            &expanded,
        )
        .unwrap(),
        sepika_solver::nonlinear::pushover::MechanismType::Partial
    ));
    let metrics = sepika_app::summary::seismic_story_metrics_for_dir(&app, SeismicDir::X);
    assert_eq!(metrics[0].fes(), Ok(1.5));
    let analysis = sepika_solver::statics::analysis::Analysis::prepare(&app.core.model).unwrap();
    let t = analysis
        .seismic_period(app.core.analysis_cfg.ai_mode)
        .unwrap();
    let qud = sepika_solver::statics::analysis::seismic_distribution_for_model(
        &app.core.model,
        sepika_solver::statics::analysis::SeismicCfg {
            dir: SeismicDir::X,
            mode: app.core.analysis_cfg.ai_mode,
            z: app.core.analysis_cfg.z,
            soil: app.core.analysis_cfg.soil,
            c0: 1.0,
        },
        t,
    )
    .unwrap();
    assert!((qud.qi[0] - expected_weight_n).abs() < 1e-6);
    assert!(capacity_force.qu_n > 0.0 && capacity_force.qu_n.is_finite());
    line("analysis.qu", sig4(capacity_force.qu_n));
    line("analysis.fes", sig4(metrics[0].fes().unwrap()));
    line("ds.status", "保留".into());

    insta::assert_snapshot!(out);
}

#[test]
fn test_holding_capacity_auto_rank_detects_wall_before_ds_hold() {
    let mut app = unperforated_wall_bay_app();
    app.run_preparation();
    assert!(
        app.core.scoped.last_error.is_none(),
        "準備計算: {:?}",
        app.core.scoped.last_error
    );
    select_frame_gravity(&mut app.core.model);
    app.run_static_all();
    assert!(
        app.core.scoped.last_error.is_none(),
        "静的解析: {:?}",
        app.core.scoped.last_error
    );
    app.run_eigen(app.core.analysis_cfg.n_modes);
    assert!(
        app.core.scoped.last_error.is_none(),
        "固有値解析: {:?}",
        app.core.scoped.last_error
    );
    app.run_pushover();
    app.run_seismic(SeismicDir::Y);
    select_holding_points(&mut app);
    give_wall_candidate_fixture_independent_column_ranks(&mut app);
    assert!(
        app.core.scoped.last_error.is_none(),
        "増分解析: {:?}",
        app.core.scoped.last_error
    );

    app.core.design_rank_auto = true;
    let reason = app.compute_holding_capacity().err().unwrap();
    assert!(reason.contains("Ds判定保留"), "{reason}");
    assert!(reason.contains("壁せん断破壊時のβuは採用保留"), "{reason}");
    assert!(reason.contains("RC壁 ID 12 表候補 FA"), "{reason}");
    assert!(reason.contains("急激な耐力低下の防止"), "{reason}");
    assert!(!reason.contains("RC壁版 ID 0"), "{reason}");

    assert!(app.core.scoped.holding_capacity_source.is_none());
}

#[test]
fn wall_committed_results_reach_csv_save_schema_and_reject_unrecorded_design_input() {
    use sepika_solver::nonlinear::pushover::wall_response::WallUnavailableReason;
    let mut app = unperforated_wall_bay_app();
    app.run_preparation();
    select_frame_gravity(&mut app.core.model);
    app.run_static_all();
    app.run_pushover();
    app.run_seismic(SeismicDir::Y);
    select_holding_points(&mut app);
    give_wall_candidate_fixture_independent_column_ranks(&mut app);
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    app.core.design_rank_auto = true;
    let po = app.displayed_pushover().unwrap();
    let records = po.wall_history.as_ref().unwrap();
    assert_eq!(records.len(), po.steps.len());
    assert!(records.iter().all(|r| r.plate == Some(WallPlateId(0))));
    let elem = records[0].elem;
    assert!(po.member_response.iter().all(|r| r.elem != elem));
    assert!(po.wall_run.as_ref().unwrap().input_generation.is_some());
    let bytes = rmp_serde::to_vec_named(po).unwrap();
    let saved: sepika_solver::nonlinear::pushover::PushoverResult =
        rmp_serde::from_slice(&bytes).unwrap();
    assert_eq!(
        saved.wall_run.unwrap().run_id,
        po.wall_run.as_ref().unwrap().run_id
    );
    assert_eq!(saved.wall_history.unwrap().len(), records.len());
    let csv = sepika_app::summary::build_report_csv(&app);
    for label in [
        "Qw[N]",
        "Qdir[N]",
        "R_wall[rad]",
        "O[mm]/F[N]/M_O[Nmm]",
        "仮想壁柱",
        "剛体回転・曲げを除いた材料せん断ひずみを復元していません",
        "線材ヒンジ・せん断降伏イベント",
    ] {
        assert!(csv.contains(label), "{label}");
    }
    assert!(app
        .compute_holding_capacity()
        .err()
        .unwrap()
        .contains("Ds判定保留"));
    let original = app.core.scoped.results.clone();
    for reason in [
        None,
        Some(WallUnavailableReason::InvalidForce),
        Some(WallUnavailableReason::UnsupportedGeometry),
    ] {
        app.core.scoped.results = original.clone();
        let bundle = app.core.scoped.results.as_mut().unwrap();
        let po = bundle.pushover_x.as_mut().unwrap();
        if let Some(reason) = reason {
            let record = po.wall_history.as_mut().unwrap().last_mut().unwrap();
            record.response = None;
            record.unavailable = Some(reason);
        } else {
            po.wall_history = None;
        }
        let error = app
            .compute_holding_capacity()
            .err()
            .expect("壁未記録は設計を拒否");
        assert!(
            error.contains(
                reason
                    .unwrap_or(WallUnavailableReason::LegacyNotRecorded)
                    .description()
            ),
            "{error}"
        );
    }
    app.core.scoped.results = original.clone();
    let bundle = app.core.scoped.results.as_mut().unwrap();
    let po = bundle.pushover_x.as_mut().unwrap();
    po.wall_run = None;
    assert!(app
        .compute_holding_capacity()
        .err()
        .expect("壁未記録は設計を拒否")
        .contains("入力識別情報"));
    for corrupt in 0..3 {
        app.core.scoped.results = original.clone();
        let bundle = app.core.scoped.results.as_mut().unwrap();
        let po = bundle.pushover_x.as_mut().unwrap();
        match corrupt {
            0 => po.wall_run.as_mut().unwrap().input_generation = Some(vec![0]),
            1 => {
                po.wall_history
                    .as_mut()
                    .unwrap()
                    .last_mut()
                    .unwrap()
                    .response
                    .as_mut()
                    .unwrap()
                    .qw_n = f64::NAN
            }
            _ => {
                po.wall_history
                    .as_mut()
                    .unwrap()
                    .last_mut()
                    .unwrap()
                    .response
                    .as_mut()
                    .unwrap()
                    .equilibrium_residual
                    .force_n[0] = 1e12
            }
        }
        let error = app
            .compute_holding_capacity()
            .err()
            .expect("不正壁入力は設計を拒否");
        let expected = match corrupt {
            0 => "生成入力が現在の計算入力と一致しません",
            1 => WallUnavailableReason::InvalidForce.description(),
            _ => WallUnavailableReason::UnbalancedForces.description(),
        };
        assert!(error.contains(expected), "{error}");
        if corrupt > 0 {
            assert!(sepika_app::summary::build_report_csv(&app).contains(expected));
        }
    }
    app.core.scoped.results = original;
    for po in [&mut app.core.scoped.results.as_mut().unwrap().pushover_x]
        .into_iter()
        .flatten()
    {
        let last = po.wall_history.as_mut().unwrap().last_mut().unwrap();
        let wall = last.response.as_mut().unwrap();
        wall.qw_n = 0.0;
        wall.qdir_n = 0.0;
        for resultant in [
            &mut wall.bottom,
            &mut wall.top,
            &mut wall.equilibrium_residual,
        ] {
            resultant.force_n = [0.0; 3];
            resultant.moment_nmm = [0.0; 3];
        }
        let step = last.step;
        assert_eq!(po.wall_response_at(elem, step).unwrap().qdir_n, 0.0);
    }
    let csv = sepika_app::summary::build_report_csv(&app);
    assert!(csv
        .lines()
        .any(|line| line.contains("Qdir[N]") && line.ends_with(",\"0\"")));
}

#[test]
fn diagonal_wall_response_uses_directional_re_and_keeps_ds_checks() {
    check_diagonal_wall_response(0.9, true);
    check_diagonal_wall_response(1.0, false);
}

fn check_diagonal_wall_response(target_mm: f64, reached: bool) {
    use sepika_solver::nonlinear::pushover::PushoverTermination;
    let mut app = unperforated_wall_bay_app();
    app.core.analysis_cfg.push_use_drift_angle = false;
    app.core.analysis_cfg.push_use_max_disp = true;
    app.core.analysis_cfg.push_max_disp = target_mm;
    app.core.analysis_cfg.push_steps = 4;
    let section = &mut app.core.model.sections[2];
    section.shape = Some(SectionShape::RcWall {
        thickness: 150.0,
        bars: {
            use sepika_core::section_shape::{StandardRebar, WallBar, WallBars};
            WallBars::both(WallBar::single(StandardRebar::D10, 39.62777777777777))
        },
    });
    let c = std::f64::consts::FRAC_1_SQRT_2;
    for node in &mut app.core.model.nodes {
        let [x, y, z] = node.coord;
        node.coord = [c * (x - y), c * (x + y), z];
    }
    for elem in &mut app.core.model.elements {
        let [x, y, z] = elem.local_axis.ref_vector;
        elem.local_axis.ref_vector = [c * (x - y), c * (x + y), z];
    }
    app.run_preparation();
    select_frame_gravity(&mut app.core.model);
    app.run_static_all();
    app.run_pushover();
    app.run_seismic(SeismicDir::Y);
    let po = app.displayed_pushover().unwrap();
    let step = po.capacity_curve.last().unwrap().step;
    let last_mm = po.steps[step as usize].top_disp;
    assert!(po.steps.iter().all(|s| s.top_disp <= target_mm));
    if reached {
        assert_eq!(po.termination, PushoverTermination::TargetReached);
        assert!(last_mm >= 0.9999 * target_mm);
        assert_eq!(po.target_qu_step(&app.core.model).unwrap(), Some(step));
    } else {
        assert!(matches!(
            po.termination,
            PushoverTermination::TargetResolutionLimit { .. }
        ));
        assert!(last_mm < 0.9999 * target_mm);
        assert_eq!(po.target_qu_step(&app.core.model).unwrap(), None);
        assert!(po.capacity_evaluation.is_none());
    }
    // 方向間連成の判定を独立に検証するため、精度未達時にも試験用の評価点を明示する。
    select_holding_points(&mut app);
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    let po = app.displayed_pushover().unwrap();
    let last = po.wall_history.as_ref().unwrap().last().unwrap();
    let qu_step = po.capacity_evaluation.as_ref().unwrap().step;
    assert_eq!(qu_step, last.step);
    assert_eq!(qu_step as usize + 1, po.steps.len());
    let wall = po.wall_response_at(last.elem, last.step).unwrap();
    assert!(
        wall.qw_n.abs() > 100.0,
        "実壁の局所せん断は有限非ゼロ: Qw={}, Qdir={}, steps={}",
        wall.qw_n,
        wall.qdir_n,
        po.steps.len()
    );
    assert!((wall.qw_n.abs() - wall.qdir_n.abs()).abs() > 10.0);
    assert!((wall.inplane_axis[0].abs() - c).abs() < 1e-12);
    assert!((wall.inplane_axis[1].abs() - c).abs() < 1e-12);
    let elem_id = last.elem;
    let (expanded, _, _) = sepika_core::wall_expand::expand_wall_elements(&app.core.model);
    let elem = expanded.element(elem_id).unwrap();
    let qu = po
        .wall_capacities
        .iter()
        .find(|(id, _)| *id == elem_id)
        .unwrap()
        .1;
    let geom = sepika_core::model::wall_element_geometry(elem, &expanded).unwrap();
    let r2 = sepika_element::wall::wall_element::WallElement::opening_strength_reduction(
        elem, &expanded,
    );
    let fc = expanded.element_material(elem).unwrap().fc.unwrap();
    let tau_case_qw = 0.105 * fc * 150.0 * geom.lw * r2;
    assert!(
        tau_case_qw < 0.99 * qu[0],
        "τu単独の試験で頭打ちに達しない: Qw={tau_case_qw}, Qu={qu:?}"
    );
    app.core.design_rank_auto = true;
    app.core.wall_structure = true;
    let metric = sepika_app::summary::seismic_story_metrics(&app).remove(0);
    assert!(metric.re.is_ok(), "{:?}", metric.re);
    assert!(metric.fes().is_ok());
    assert!(metric.rigidity_cases.unwrap().coupling_warning.is_some());
    give_wall_candidate_fixture_independent_column_ranks(&mut app);
    let reason = app.compute_holding_capacity().err().unwrap();
    assert!(reason.contains("Ds判定保留"), "{reason}");
    assert!(reason.contains("壁せん断破壊時のβuは採用保留"), "{reason}");
    assert!(app.core.scoped.holding_capacity_source.is_none());
}

fn select_holding_points(app: &mut sepika_app::app::App) {
    use sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose;
    let dir = app.core.scoped.pushover_view_dir;
    let Some(bundle) = &mut app.core.scoped.results else {
        return;
    };
    for po in [&mut bundle.pushover_x, &mut bundle.pushover_y]
        .into_iter()
        .flatten()
    {
        let Some(step) = po.capacity_curve.last().map(|p| p.step) else {
            continue;
        };
        if let Ok(mut ds) = po.evaluation_point(
            EvaluationPurpose::Ds,
            dir,
            step,
            "テストの明示採用点".into(),
        ) {
            let mut ids: std::collections::BTreeSet<_> =
                po.member_response.iter().map(|r| r.elem).collect();
            if let Some(walls) = &po.wall_history {
                ids.extend(walls.iter().map(|r| r.elem));
            }
            ds.member_capacities_n = ids.into_iter().map(|id| (id, 1_000_000.0)).collect();
            po.ds_evaluation = Some(ds);
            if po.termination
                == sepika_solver::nonlinear::pushover::PushoverTermination::TargetReached
            {
                continue;
            }
            po.capacity_evaluation = po
                .evaluation_point(
                    EvaluationPurpose::HoldingCapacity,
                    dir,
                    step,
                    "テストの明示採用点".into(),
                )
                .ok();
        }
    }
}

#[test]
fn rc柱梁の剛性方式を編集すると再計算が必要になり取消と再実行で準備結果に反映する() {
    use sepika_core::model::{MiscWallBending, RcFrameShearArea, RcFrameStiffness};
    let mut app = unperforated_wall_bay_app();
    app.run_preparation();
    app.core.scoped.staleness.mark_fresh();
    let settings = RcFrameStiffness {
        bending: MiscWallBending::OriginalDepth,
        shear: RcFrameShearArea::BareRectangle,
        exclude_wings_from_column_area: true,
        slit: sepika_core::model::SlitStiffness::WeightOnly,
    };
    assert!(app.apply_model_edit(Box::new(sepika_app::edit::SetRcFrameStiffness { settings })));
    assert!(app.core.scoped.staleness.preparation_stale);
    assert!(app.core.scoped.staleness.results_stale);
    app.undo_action();
    assert_eq!(
        app.core.model.stress_cfg.rc_frame_stiffness,
        RcFrameStiffness::default()
    );
    app.redo_action();
    app.run_preparation();
    assert_eq!(
        app.core
            .scoped
            .preparation
            .as_ref()
            .unwrap()
            .rc_frame_stiffness,
        settings
    );
    let csv = sepika_app::summary::build_preparation_csv(&app);
    assert!(csv.contains("完全スリット付き雑壁,重量のみ"));
    let elem = app.core.model.elements[0].id;
    let planes = [Some([1.25, 1.15]), None];
    assert!(app.apply_model_edit(Box::new(sepika_app::edit::SetSlitFactors { elem, planes })));
    assert_eq!(app.core.model.slit_factors(elem), planes);
    assert!(app.core.scoped.staleness.preparation_stale);
    app.undo_action();
    assert_eq!(app.core.model.slit_factors(elem), [None; 2]);
    assert!(csv.contains("RC柱の軸剛性,袖壁を除く"));
    assert!(csv.contains("雑壁の曲げ,原断面と同じせいの等面積矩形"));
    assert!(csv.contains("せん断有効断面積,原断面のみ（κ＝1.5）"));
}

#[test]
fn 雑壁の別途加算条件を編集すると既存結果を無効にして取り消せる() {
    use sepika_core::model::{AdditionalWall, IrregularitySettings, WallStiffnessBasis};
    let mut app = unperforated_wall_bay_app();
    app.run_preparation();
    app.core.scoped.staleness.mark_fresh();
    let settings = IrregularitySettings {
        ordinary_eccentricity: true,
        mean_column_drift: true,
        opening_piers: [(
            app.core.model.layers()[0].top,
            WallStiffnessBasis::UnitArea { n_per_mm3: 0.12 },
        )]
        .into(),
        walls: vec![AdditionalWall {
            story: app.core.model.layers()[0].top,
            start_mm: [0., 500.],
            end_mm: [500., 500.],
            thickness_mm: 120.,
            stiffness: WallStiffnessBasis::UnitArea { n_per_mm3: 0.1 },
        }],
        ..Default::default()
    };
    assert!(
        app.apply_model_edit(Box::new(sepika_app::edit::SetIrregularity(
            settings.clone()
        )))
    );
    assert!(app.core.scoped.staleness.preparation_stale);
    assert!(app.core.scoped.staleness.results_stale);
    app.undo_action();
    assert_eq!(
        app.core.model.stress_cfg.irregularity,
        IrregularitySettings::default()
    );
    app.redo_action();
    assert_eq!(app.core.model.stress_cfg.irregularity, settings);
}
