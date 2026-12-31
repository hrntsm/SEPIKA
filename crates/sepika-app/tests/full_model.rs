//! 実建物モデルでは剛床・小梁・混構造を含む架構を扱う。
//! スラブ協力付きRC梁は入力不足の診断までとし、非線形解析の収束は鋼構造サンプルで検証する。
//! 鋼小梁は軸力なしのウェブピン接合とし、偏心付加力を考慮しない。

use sepika_app::app::{App, StaticCaseKey};
use sepika_core::dof::Dof6Mask;
use sepika_core::ids::SectionId;
use sepika_core::model::DL_CASE_NAME;
use sepika_core::model::{
    ElementKind, EndCondition, FrameSectionUse, GirderSlabSetting, MaterialCategory,
    SecondaryBeamBoltConnection, SlabAttachment,
};
use sepika_job::settings::{ThDampingModel, ThDir};
use sepika_solver::statics::analysis::SeismicDir;

#[path = "support/frame_gravity.rs"]
mod frame_gravity;
use frame_gravity::select_frame_gravity;

/// 実建物のOVIKAフィクスチャのパス。
fn fixture_path() -> std::path::PathBuf {
    std::path::Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("tests")
        .join("fixtures")
        .join("full_model.ovika")
}

#[test]
fn rounded_fixture_properties_and_weight_are_independently_integrated() {
    use sepika_core::section_shape::SectionShape;
    use sepika_edit::EditCommand;
    use std::f64::consts::PI;
    fn integrate(h: f64, breaks: Vec<f64>, width: impl Fn(f64) -> f64) -> [f64; 4] {
        let mut bounds = breaks;
        bounds.extend([-h / 2.0, 0.0, h / 2.0]);
        bounds.sort_by(f64::total_cmp);
        bounds.dedup();
        let mut result = [0.0; 4];
        for pair in bounds.windows(2) {
            let mid = (pair[0] + pair[1]) / 2.0;
            let half = (pair[1] - pair[0]) / 2.0;
            let dt = PI / 16384.0;
            for i in 0..16384 {
                let theta = -PI / 2.0 + (i as f64 + 0.5) * dt;
                let z = mid + half * theta.sin();
                let dz = half * theta.cos() * dt;
                let b = width(z);
                result[0] += b * dz;
                result[1] += b * z * z * dz;
                result[2] += b.powi(3) / 12.0 * dz;
                result[3] += b * z.abs() * dz;
            }
        }
        result
    }
    fn rectangle(h: f64, b: f64, r: f64) -> [f64; 4] {
        integrate(h, vec![-h / 2.0 + r, h / 2.0 - r], |z| {
            let d = z.abs() - h / 2.0 + r;
            if d <= 0.0 {
                b
            } else {
                b - 2.0 * r + 2.0 * (r * r - d * d).max(0.0).sqrt()
            }
        })
    }
    fn reference(shape: &SectionShape) -> Option<([f64; 4], f64)> {
        match *shape {
            SectionShape::SteelH {
                height: h,
                width: b,
                web_thick: tw,
                flange_thick: tf,
                root_r: Some(r),
            } => {
                let hw = h - 2.0 * tf;
                Some((
                    integrate(
                        h,
                        vec![-hw / 2.0, hw / 2.0, -hw / 2.0 + r, hw / 2.0 - r],
                        |z| {
                            let d = hw / 2.0 - z.abs();
                            if d <= 0.0 {
                                b
                            } else if d >= r {
                                tw
                            } else {
                                tw + 2.0 * (r - (r * r - (r - d).powi(2)).max(0.0).sqrt())
                            }
                        },
                    ),
                    2.0 * b * tf + hw * tw,
                ))
            }
            SectionShape::SteelBox {
                height: h,
                width: b,
                thick: t,
                horizontal_thick: _,
                corner_r: Some(r),
            } => {
                let outer = rectangle(h, b, r);
                let inner = rectangle(h - 2.0 * t, b - 2.0 * t, (r - t).max(0.0));
                Some((
                    std::array::from_fn(|i| outer[i] - inner[i]),
                    h * b - (h - 2.0 * t) * (b - 2.0 * t),
                ))
            }
            _ => None,
        }
    }
    let mut app = imported();
    let mut references = std::collections::HashMap::new();
    let mut max_error = 0.0_f64;
    for section in &app.core.model.sections {
        let Some(shape) = &section.shape else {
            continue;
        };
        let Some((p, old_area)) = reference(shape) else {
            continue;
        };
        for (actual, expected) in [section.area, section.iy, section.iz].into_iter().zip(p) {
            let error = (actual / expected - 1.0).abs();
            max_error = max_error.max(error);
            assert!(error < 1.0e-7, "{}: {actual}/{expected}", section.name);
        }
        let zp = shape.plastic_modulus_strong().unwrap();
        assert!((zp / p[3] - 1.0).abs() < 1.0e-7);
        references.insert(section.id, (p[0], old_area));
    }
    assert!(!references.is_empty());
    let mut model = app.core.model.clone();
    model.retain_slabs(|_| false);
    model.retain_wall_plates(|_| false);
    let secondaries: Vec<_> = model
        .beams()
        .chain(model.posts())
        .map(|member| member.id)
        .collect();
    for member in secondaries.into_iter().rev() {
        let inverse = sepika_edit::DeleteSecondaryMember { member }.apply(&mut model);
        assert!(
            inverse.rejection().is_none(),
            "delete secondary {member:?}: {:?}",
            inverse.rejection()
        );
    }
    let removed: Vec<_> = model
        .elements
        .iter()
        .filter(|e| !e.section.is_some_and(|id| references.contains_key(&id)))
        .map(|e| e.id)
        .collect();
    model.floor_assignment_regions = Default::default();
    model.wall_assignment_regions = Default::default();
    for id in removed.into_iter().rev() {
        let inverse = sepika_edit::DeleteMember { id }.apply_candidate(&mut model);
        assert!(
            inverse.rejection().is_none(),
            "delete member {id:?}: {:?}",
            inverse.rejection()
        );
    }
    model.rebuild_assignment_regions().unwrap();
    for region in &mut model.floor_assignment_regions.regions {
        region.assignment = sepika_core::model::PlateAssignment::NoPlate;
    }
    assert!(model.wall_plates.is_empty());
    assert!(model.generated_wall_origins.is_empty());
    model.validate().unwrap();
    let mut expected = 0.0;
    let mut old = 0.0;
    for elem in &model.elements {
        let material = model.element_material(elem).unwrap();
        assert_eq!(
            material.category,
            sepika_core::model::MaterialCategory::Steel
        );
        assert_eq!(material.fc, None);
        assert!((material.density / 7.85e-9 - 1.0).abs() < 1.0e-12);
        let (area, old_area) = references[&elem.section.unwrap()];
        let length = model.member_length(elem);
        expected += area * length * 78.5e-6;
        old += old_area * length * 78.5e-6;
    }
    let (nodal, member) =
        sepika_load::self_weight::self_weight_case_content(&model, &Default::default()).unwrap();
    let mut actual: f64 = nodal.iter().map(|n| -n.values[2]).sum();
    for load in member {
        if let sepika_core::model::MemberLoadKind::Distributed { a, b, w1, w2 } = load.kind {
            actual += (b - a) * (w1 + w2) / 2.0;
        }
    }
    assert!(
        (actual / expected - 1.0).abs() < 1.0e-7,
        "actual={actual:.12e}, independently expected={expected:.12e}"
    );
    eprintln!(
        "実モデル断面数={}, 独立 A/I 最大差={max_error:.12e}, 対象線材DL={actual:.12e} N, 独立DL={expected:.12e} N, 直角モデルDL={old:.12e} N, 差={:.12e} N",
        references.len(),
        actual - old
    );
    let mut baseline = imported();
    for section in &mut baseline.core.model.sections {
        if let Some((_, old_area)) = references.get(&section.id) {
            section.area = *old_area;
            section.property_basis.area = sepika_core::model::PropertyBasis::Supplied;
        }
    }
    app.run_preparation();
    baseline.run_preparation();
    assert_no_error(&app, "角丸モデルの準備計算");
    assert_no_error(&baseline, "独立直角面積の比較用準備計算");
    let new_weight = app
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
        (old_weight - 3.195e6).abs() < 500.0,
        "旧スナップショットの重量と不整合: {old_weight}"
    );
    assert!(
        (new_weight - 3.192e6).abs() < 500.0,
        "新スナップショットの重量と不整合: {new_weight}"
    );
    eprintln!(
        "小梁・床荷重を含む総地震用重量: 角丸={new_weight:.12e} N, 独立直角面積={old_weight:.12e} N, 差={:.12e} N",
        new_weight - old_weight
    );
}

/// テストが書き込む一時ディレクトリ（プロセス ID 入り）。
/// `std::env::temp_dir()` 直下へ固定名で書き込むと、同一マシンで並行する
/// 別プロセスのテスト実行と衝突するため、プロセスごとに一意なサブディレクトリを
/// 介する（同一プロセス内はテストごとの固有ファイル名で分離する）。
fn test_tmp() -> std::path::PathBuf {
    let d = std::env::temp_dir().join(format!("sepika-full-model-{}", std::process::id()));
    let _ = std::fs::create_dir_all(&d);
    d
}

/// 直前の操作でエラーが出ていないことを確認する。
///
/// `App::last_error` はステータスバー共用の単一スロットで、前の操作の内容が
/// 残るため、各ステップの前に [`clear_error`] でクリアしてから使う。
fn assert_no_error(app: &App, what: &str) {
    assert!(
        app.core.scoped.last_error.is_none(),
        "{what} でエラー: {}",
        app.core.scoped.last_error.as_deref().unwrap_or("")
    );
}

/// `last_error` をクリアする（次のステップの判定に前の内容を持ち越さない）。
fn clear_error(app: &mut App) {
    app.core.scoped.last_error = None;
}

#[test]
fn native_fixture_preserves_beam_offsets_and_explicit_rebar_geometry() {
    use sepika_core::model::{FrameSectionUse, SupportMemberId};
    use sepika_core::section_shape::SectionShape;
    let model = sepika_io::ovika::load_ovika(&fixture_path()).unwrap().model;
    for element in &model.elements {
        let section = model.element_section(element).unwrap();
        let offset_mm = if section.frame_use == Some(FrameSectionUse::Girder) {
            -section.depth / 2.0
        } else {
            0.0
        };
        assert_eq!(element.end_offsets_mm, [[0.0, 0.0, offset_mm]; 2]);
    }
    for beam in model.beams() {
        let section = model.section(beam.section.unwrap()).unwrap();
        assert_eq!(beam.end_offsets_mm, [[0.0, 0.0, -section.depth / 2.0]; 2]);
        assert!(model
            .beam_placement(SupportMemberId::Secondary(beam.id))
            .is_ok());
    }
    for (name, floor, dimensions, center_mm) in [
        ("FB1", None, (300.0, 1800.0), 51.0),
        ("FGY1", Some("1"), (500.0, 1800.0), 65.5),
        ("FGX1", Some("1"), (500.0, 1800.0), 65.5),
        ("B1", None, (400.0, 700.0), 65.5),
    ] {
        let section = model
            .sections
            .iter()
            .find(|section| section.name == name && section.floor.as_deref() == floor)
            .unwrap();
        let Some(SectionShape::RcBeamRect { b, d, rebar }) = &section.shape else {
            panic!("{name}は矩形RC梁");
        };
        assert_eq!((*b, *d), dimensions);
        assert_eq!(rebar.main_dia.designation_or_diameter_mm(), 25.0);
        assert_eq!(rebar.stirrup.dia.designation_or_diameter_mm(), 13.0);
        assert_eq!((rebar.stirrup.pitch, rebar.stirrup.legs), (200.0, 2));
        assert_eq!(rebar.top, [4]);
        assert_eq!(rebar.bottom, [4]);
        assert_eq!(rebar.cover, center_mm - 13.0 - 25.0 / 2.0);
    }
}

fn declare_analysis_story_levels(model: &mut sepika_core::model::Model) {
    let input = [
        (200.0, 0.0),
        (4700.0, 0.0),
        (8700.0, 0.0),
        (12700.0, 0.0),
        (16500.0, 0.0),
    ];
    assert_eq!(model.stories.len(), input.len());
    for (story, (fl, offset)) in model.stories.iter_mut().zip(input) {
        assert_eq!(story.fl_mm(), Some(fl));
        story.sl_offset_mm = Some(offset);
    }
}

const SLAB_GIRDERS: [u32; 17] = [
    40, 41, 48, 49, 56, 57, 66, 67, 76, 77, 78, 91, 92, 93, 103, 104, 105,
];

/// 矩形RC梁は梁上端を節点高さへ、その他は材軸を節点高さへ揃える。
fn declare_analysis_beam_placements(model: &mut sepika_core::model::Model) {
    let girder_sections: std::collections::HashSet<_> = model
        .sections
        .iter()
        .filter(|section| section.frame_use == Some(sepika_core::model::FrameSectionUse::Girder))
        .map(|section| section.id)
        .collect();
    for element in &mut model.elements {
        if element
            .section
            .is_some_and(|id| girder_sections.contains(&id))
        {
            let section = model
                .sections
                .iter()
                .find(|s| Some(s.id) == element.section)
                .unwrap();
            element.end_offsets_mm = [[
                0.0,
                0.0,
                if matches!(
                    section.shape,
                    Some(sepika_core::section_shape::SectionShape::RcBeamRect { .. })
                ) {
                    -section.depth / 2.0
                } else {
                    0.0
                },
            ]; 2];
        }
    }
    model.girder_slabs = SLAB_GIRDERS
        .into_iter()
        .map(|id| GirderSlabSetting {
            bending_factor: None,
            elem: sepika_core::ids::ElemId(id),
            sides: Some(match id {
                48 | 49 | 56 | 57 | 91..=93 => SlabAttachment::BothSides,
                _ => SlabAttachment::OneSide,
            }),
            perimeter: Default::default(),
        })
        .collect();
    for beam in model
        .floor_regions
        .iter_mut()
        .flat_map(|region| region.secondary_beams.iter_mut())
        .chain(model.unassigned_beams.iter_mut())
    {
        let section = &model.sections[beam.section.unwrap().index()];
        if matches!(
            section.shape,
            Some(sepika_core::section_shape::SectionShape::RcBeamRect { .. })
        ) {
            assert_eq!(beam.end_offsets_mm, [[0., 0., -section.depth / 2.]; 2]);
        } else {
            beam.end_offsets_mm = [[0.0, 0.0, 0.0]; 2];
        }
    }
}

fn imported() -> App {
    let mut app = App::default();
    // 並列集計の加算順が変わるとスナップショットの比較が安定しない。
    app.core.analysis_cfg.threads = 1;
    app.open_project_from(fixture_path());
    assert_no_error(&app, "OVIKA読込");
    declare_analysis_story_levels(&mut app.core.model);
    declare_analysis_beam_placements(&mut app.core.model);
    declare_analysis_slab_placements(&mut app.core.model);
    let model = &mut app.core.model;
    model.secondary_beam_bolts = model
        .beams()
        .filter(|beam| model.secondary_material(beam).unwrap().category == MaterialCategory::Steel)
        .map(|beam| {
            (
                model.section(beam.section.unwrap()).unwrap().name.clone(),
                SecondaryBeamBoltConnection {
                    count: 2,
                    ..Default::default()
                },
            )
        })
        .collect();
    app
}

/// 取り込み＋準備計算まで済ませた `App`（階・剛域・仕口パネル・地震力が確定した状態）。
fn prepared() -> App {
    prepare_imported(imported())
}

fn imported_with_spring_girders() -> App {
    let mut app = imported();
    app.core.model.panel_zone = sepika_core::model::PanelZoneMode::None;
    for elem in &mut app.core.model.elements {
        if elem.section.is_some_and(|id| {
            app.core.model.sections[id.index()].frame_use
                == Some(sepika_core::model::FrameSectionUse::Girder)
        }) {
            elem.force_regime = sepika_core::model::ForceRegime::ConcentratedSpring;
        }
    }
    app
}

fn prepare_imported(mut app: App) -> App {
    app.run_preparation();
    assert_no_error(&app, "準備計算");
    select_frame_gravity(&mut app.core.model);
    app
}

fn prepare_public(input: &App) -> sepika_core::model::Model {
    let mut model = input.core.model.clone();
    let report =
        sepika_job::prepare::prepare_model(&mut model, &input.core.analysis_cfg, None, true)
            .unwrap();
    assert_eq!(report.frame_preparation.weight_failure(), None);
    select_frame_gravity(&mut model);
    let report =
        sepika_job::prepare_model_for_analysis(&mut model, &input.core.analysis_cfg, None).unwrap();
    assert_eq!(report.frame_preparation.weight_failure(), None);
    model
}

#[test]
fn imported_slab_group_overlap_matches_independent_prismatic_volumes() {
    let app = imported();
    let model = &app.core.model;
    let element = model.element(sepika_core::ids::ElemId(41)).unwrap();
    let gamma = model
        .element_material(element)
        .unwrap()
        .design_unit_weight_n_per_mm3();
    let weight = sepika_load::self_weight::girder_self_weight_breakdown(model, element)
        .unwrap()
        .unwrap();
    assert!((weight.body_weight_n - 500. * 1800. * 8800. * gamma).abs() < 1e-6);
    assert!((weight.slab_overlap_weight_n - 500. * 150. * 8800. * gamma).abs() < 1e-6);
    assert_eq!(model.slab_thickness, 0.0);
    // 下柱のない鉄骨柱脚間。X方向は4通りの各2スパン、Y方向は3通りの各3スパン。
    let mut deduction_n = 0.0;
    for id in SLAB_GIRDERS {
        let length_mm = match id {
            40 | 48 | 56 | 66 => 4000.,
            41 | 49 | 57 | 67 => 8800.,
            _ => 6400.,
        };
        let element = model.element(sepika_core::ids::ElemId(id)).unwrap();
        let adopted_gamma = model
            .element_material(element)
            .unwrap()
            .design_unit_weight_n_per_mm3();
        assert!((adopted_gamma - 24e-6).abs() < 1e-18);
        let weight = sepika_load::self_weight::girder_self_weight_breakdown(model, element)
            .unwrap()
            .unwrap();
        let expected_n = 500. * 150. * length_mm * 24e-6;
        assert!(
            (weight.slab_overlap_weight_n - expected_n).abs() < 1e-6,
            "{id}"
        );
        deduction_n += weight.slab_overlap_weight_n;
    }
    assert!((deduction_n - 195_840.).abs() < 1e-6);
}
/// 準備計算＋静的解析（全荷重ケース・全組合せ）＋固有値解析まで済ませた `App`。
fn analyzed() -> App {
    let mut app = prepared();
    app.run_static_all();
    assert_no_error(&app, "静的解析（一括）");
    app.run_eigen(app.core.analysis_cfg.n_modes);
    assert_no_error(&app, "固有値解析");
    app
}

fn analyze_ultimate_gravity(app: &mut App) {
    select_frame_gravity(&mut app.core.model);
    let terms = sepika_design_jp::design_load::ultimate_gravity_terms(&app.core.model)
        .expect("架構用長期重力の入力契約");
    for (case, _) in terms {
        app.run_linear_static(case);
        assert_no_error(app, "終局検定用の架構用長期重力解析");
    }
}

/// 既存鋼門型の断面・材料を使う床なし4層（各3500 mm）・1スパン6000 mmの独立fixture。
/// 各層梁に既存の鉛直10 N/mm、各層両節点に水平20 kNを明示して与える。
fn four_story_steel_portal() -> sepika_core::model::Model {
    use sepika_core::ids::{ElemId, NodeId};
    let base = sepika_app::sample::portal_frame();
    let mut model = base.clone();
    model.stories = [0.0, 3500.0, 7000.0, 10500.0, 14000.0]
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
        .collect();
    model.nodes.clear();
    model.elements.clear();
    model.load_cases[0].member.clear();
    model.load_cases[1].nodal.clear();
    for level in 0..=4u32 {
        for side in 0..2u32 {
            let mut node = base.nodes[if level == 0 { side } else { side + 2 } as usize].clone();
            node.id = NodeId(2 * level + side);
            node.coord[2] = 3500.0 * f64::from(level);
            model.nodes.push(node);
        }
    }
    for level in 0..4u32 {
        for (offset, source) in base.elements.iter().enumerate() {
            let mut element = source.clone();
            element.id = ElemId(3 * level + offset as u32);
            element.nodes = source
                .nodes
                .iter()
                .map(|node| NodeId(node.0 + 2 * level))
                .collect();
            model.elements.push(element);
        }
        let mut gravity = base.load_cases[0].member[0].clone();
        gravity.elem = ElemId(3 * level + 2);
        model.load_cases[0].member.push(gravity);
        for source in &base.load_cases[1].nodal {
            let mut load = source.clone();
            load.node = NodeId(source.node.0 + 2 * level);
            model.load_cases[1].nodal.push(load);
        }
    }
    model.validate().expect("4層鋼門型のモデル契約");
    model
}

#[test]
fn column_beam_ratios_follow_signed_combinations_and_survive_reopening() {
    use sepika_core::ids::{LoadCaseId, LoadCombinationId, MaterialId, StoryId};
    use sepika_core::model::{LoadCase, LoadCaseKind, LoadCombination, NodalLoad};
    use sepika_core::section_shape::SectionShape;
    let mut model = four_story_steel_portal();
    let mut steel = model.materials[0].clone();
    steel.id = MaterialId(1);
    steel.name = "BCP325".into();
    steel.fy = Some(325.);
    model.materials.push(steel);
    let mut column = SectionShape::SteelBox {
        height: 400.,
        width: 400.,
        thick: 16.,
        horizontal_thick: 16.,
        corner_r: Some(48.),
    }
    .to_section(SectionId(0), "C1".into());
    column.material = Some(MaterialId(1));
    column.frame_use = Some(FrameSectionUse::Column);
    model.sections[0] = column;
    model.load_cases[1].name = "EX".into();
    for load in &mut model.load_cases[1].nodal {
        *load = NodalLoad::seismic_ai(StoryId(load.node.0 / 2), load.node, load.values);
    }
    model.load_cases.push(LoadCase {
        id: LoadCaseId(2),
        name: "P".into(),
        kind: LoadCaseKind::Live,
        origin: Default::default(),
        member: Vec::new(),
        nodal: Vec::new(),
    });
    for (id, sign) in [(0, 1.), (1, -1.)] {
        model.combinations.push(LoadCombination {
            id: LoadCombinationId(id),
            name: format!("G+P{sign:+}EX"),
            display_only: false,
            terms: vec![
                (LoadCaseId(0), 1.),
                (LoadCaseId(2), 1.),
                (LoadCaseId(1), sign),
            ],
        });
    }
    let mut app = App::default();
    assert!(app.load_model(model));
    use sepika_app::design::ColumnBeamRoute::{Route2, Route3};
    let mut cfg = app.core.analysis_cfg;
    assert_eq!(cfg.column_beam.seismic_factor, 1.5);
    cfg.column_beam.routes = [Route2, Route3];
    assert!(app.commit_analysis_settings(cfg));
    let mut values = Vec::new();
    for (i, direction) in ["X＋", "X－"].into_iter().enumerate() {
        app.run_combination(i);
        assert_no_error(&app, "地震組合せ");
        app.run_design_check();
        assert_no_error(&app, "柱梁耐力比");
        let rows = &app.current_design_results().unwrap().column_beam_ratios;
        assert_eq!(rows.len(), 9, "{rows:?}");
        assert_eq!(rows.iter().filter(|r| r.node.is_none()).count(), 3);
        assert!(
            rows.iter()
                .all(|r| r.direction == direction && r.result.is_ok()),
            "{rows:?}"
        );
        assert!(rows.iter().all(|row| row.outcome.is_none()));
        values.push(rows[0].result.as_ref().unwrap().ratio());
        let csv = sepika_app::summary::build_report_csv(&app);
        assert!(csv.contains("柱梁耐力比・階別検定"));
        assert!(csv.contains("Mpp="));
        assert!(csv.contains(direction));
    }
    assert_ne!(values[0], values[1]);
    cfg.column_beam.seismic_factor = 2.;
    assert!(app.commit_analysis_settings(cfg));
    assert!(app.current_design_results().is_none());
    app.run_design_check();
    assert_no_error(&app, "倍率を変更して再検定");
    let changed = app.current_design_results().unwrap().column_beam_ratios[0]
        .result
        .as_ref()
        .unwrap()
        .ratio();
    assert_ne!(changed, values[1]);
    cfg.column_beam.routes.swap(0, 1);
    assert!(app.commit_analysis_settings(cfg));
    assert!(app.current_design_results().is_none());
    app.run_design_check();
    assert_no_error(&app, "検定ルートを変更");
    let path = test_tmp().join("column_beam.ovika");
    app.save_project_to(path.clone());
    assert_no_error(&app, "柱梁耐力比を保存");
    let mut restored = App::default();
    restored.open_project_from(path);
    let rows = &restored
        .current_design_results()
        .unwrap()
        .column_beam_ratios;
    assert_eq!(restored.core.analysis_cfg.column_beam, cfg.column_beam);
    assert!(rows
        .iter()
        .all(|row| row.outcome.is_some() == row.node.is_none()));
    assert_eq!(rows[0].result.as_ref().unwrap().ratio(), changed);
    assert_eq!(rows[0].direction, "X－");
    let path = test_tmp().join("column_beam.zip");
    restored.save_calculation_report(&path).unwrap();
    let mut archive = zip::ZipArchive::new(std::fs::File::open(path).unwrap()).unwrap();
    let mut read = |name: &str| std::io::read_to_string(archive.by_name(name).unwrap()).unwrap();
    let checks: serde_json::Value = serde_json::from_str(&read("data/checks.json")).unwrap();
    let loads = checks["loads"].as_array().unwrap();
    assert!(loads
        .iter()
        .any(|l| l["column_beam_ratios"][0]["direction"] == "X－"));
    let chapter = read("markdown/07_断面検定.md");
    assert!(chapter.contains("柱梁耐力比・階別検定"));
    assert!(chapter.contains("地震時軸力倍率 2"));
    assert!(chapter.contains("ルート3"));
    assert!(chapter.contains("階計への比較値="));
}

/// 床を持たない鋼構造の非線形解析用モデル。
fn steel_portal_input(four_story: bool) -> App {
    let mut app = App::default();
    app.core.analysis_cfg.threads = 1;
    let mut model = if four_story {
        four_story_steel_portal()
    } else {
        sepika_app::sample::portal_frame()
    };
    for girder in model
        .elements
        .iter_mut()
        .filter(|e| e.section == Some(SectionId(1)))
    {
        girder.force_regime = sepika_core::model::ForceRegime::ConcentratedSpring;
    }
    model.panel_zone = sepika_core::model::PanelZoneMode::None;
    assert!(app.load_model(model));
    app
}

fn prepared_steel_portal(four_story: bool) -> App {
    prepare_steel_portal(steel_portal_input(four_story))
}

fn prepare_steel_portal(mut app: App) -> App {
    app.generate_stories_action();
    app.run_preparation();
    assert_no_error(&app, "鋼構造サンプルの準備計算");
    select_frame_gravity(&mut app.core.model);
    assert!(app.core.model.slabs.is_empty());
    sepika_element::factory::ensure_nonlinear_input(&app.core.model)
        .expect("鋼構造サンプルの非線形入力");
    app
}

/// 床なし4層RC矩形。柱600角・梁400×700、D25主筋、Fc24/SD345を明示した独立fixture。
fn prepared_rectangular_rc_portal() -> App {
    prepared_rectangular_rc_portal_with_beam_cover(40.0)
}

fn prepared_rectangular_rc_portal_with_beam_cover(beam_cover: f64) -> App {
    let mut app = App::default();
    app.core.analysis_cfg.threads = 1;
    app.load_model(rectangular_rc_portal_input(beam_cover));
    app.generate_stories_action();
    app.run_preparation();
    assert_no_error(&app, "RC矩形準備");
    sepika_element::factory::ensure_nonlinear_input(&app.core.model).expect("RC矩形入力");
    app
}

fn rectangular_rc_portal_input(beam_cover: f64) -> sepika_core::model::Model {
    use sepika_core::ids::{MaterialId, SectionId};
    use sepika_core::model::{FrameSectionUse, Material, MaterialCategory};
    use sepika_core::section_shape::{
        BeamStirrup, RcBeamRebar, RcRectColumnRebar, RectColumnHoop, SectionShape,
    };
    let mut model = four_story_steel_portal();
    let shapes = [
        SectionShape::RcColumnRect {
            b: 600.0,
            d: 600.0,
            rebar: RcRectColumnRebar {
                main_dia: sepika_core::section_shape::RebarSize::DiameterMm(25.0),
                x: vec![8],
                y: vec![8],
                cover: 40.0,
                hoop: RectColumnHoop {
                    dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                    pitch: 100.0,
                    legs_x: 2,
                    legs_y: 2,
                },
            },
        },
        SectionShape::RcBeamRect {
            b: 400.0,
            d: 700.0,
            rebar: RcBeamRebar {
                main_dia: sepika_core::section_shape::RebarSize::Standard(
                    sepika_core::section_shape::StandardRebar::D25,
                ),
                top: vec![4],
                bottom: vec![4],
                cover: beam_cover,
                stirrup: BeamStirrup {
                    dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                    pitch: 100.0,
                    legs: 2,
                },
            },
        },
    ];
    model.sections = shapes
        .into_iter()
        .enumerate()
        .map(|(i, shape)| {
            let mut sec = shape.to_section(SectionId(i as u32), format!("RC矩形{i}"));
            sec.frame_use = Some(if i == 0 {
                FrameSectionUse::Column
            } else {
                FrameSectionUse::Girder
            });
            sec.material = Some(MaterialId(0));
            sec.rebar_material = Some(MaterialId(1));
            sec.shear_rebar_material = Some(MaterialId(1));
            sec
        })
        .collect();
    model.materials = vec![
        Material {
            id: MaterialId(0),
            name: "Fc24".into(),
            category: MaterialCategory::Concrete,
            young: 23000.0,
            poisson: 0.2,
            density: 2.4e-9,
            shear: None,
            fc: Some(24.0),
            fy: None,
            approved_rebar: Default::default(),
            strength_factor: None,
            concrete_class: Default::default(),
        },
        Material {
            id: MaterialId(1),
            name: "SD345".into(),
            category: MaterialCategory::Rebar,
            young: 205000.0,
            poisson: 0.3,
            density: 7.85e-9,
            shear: None,
            fc: None,
            fy: Some(345.0),
            approved_rebar: Default::default(),
            strength_factor: None,
            concrete_class: Default::default(),
        },
    ];
    let rc_beams: Vec<_> = model
        .elements
        .iter()
        .filter(|element| element.section == Some(SectionId(1)))
        .map(|element| element.id)
        .collect();
    for elem in rc_beams {
        model.elements[elem.index()].force_regime =
            sepika_core::model::ForceRegime::ConcentratedSpring;
        model.set_member_rc_beam_reference(
            elem,
            Some(sepika_core::model::RcBeamReference::AntisymmetricHalfMemberWithoutAxialForce),
        );
    }
    model
}

fn assert_t_beam_diagnostic(app: &App) {
    let error = app.core.scoped.last_error.as_deref().expect("T形入力診断");
    for id in [40, 41, 48, 49, 56] {
        assert!(
            error.contains(&format!("部材 ID {id} はスラブ協力付きRC梁")),
            "{error}"
        );
    }
    assert!(error.contains("スラブ引張筋面積と正負別骨格"), "{error}");
    assert!(
        error.contains("矩形梁への代用は行わず解析を停止"),
        "{error}"
    );
    assert!(error.contains("他 12 件"), "{error}");
}

#[test]
fn imported_t_beams_stop_pushover_and_nonlinear_time_history() {
    let mut input = imported_with_spring_girders();
    input.core.analysis_cfg.th_nonlinear = true;
    let direct = prepare_public(&input);
    let mut app = prepare_imported(input);
    app.start_pushover_job();
    assert!(app.core.scoped.job.is_some());
    let started = std::time::Instant::now();
    while !app.poll_job() {
        assert!(started.elapsed() < std::time::Duration::from_secs(5));
        std::thread::sleep(std::time::Duration::from_millis(10));
    }
    assert_t_beam_diagnostic(&app);
    let error = sepika_job::compute::compute_pushover(direct.clone(), app.core.analysis_cfg)
        .err()
        .unwrap();
    assert!(matches!(&error, sepika_job::JobError::InvalidInput(_)));
    let message = error.to_string();
    assert!(message.starts_with("入力不備: "), "{message}");
    assert_eq!(
        app.core.scoped.last_error.as_deref(),
        Some(message.as_str())
    );
    assert!(app
        .core
        .scoped
        .results
        .as_ref()
        .is_none_or(|r| r.pushover_x.is_none()));
    clear_error(&mut app);
    app.run_time_history_sample();
    assert_t_beam_diagnostic(&app);
    let reason = sepika_job::compute::compute_time_history(
        direct,
        app.core.analysis_cfg,
        sepika_job::sample_ground_motion(&app.core.analysis_cfg).unwrap(),
    )
    .err()
    .unwrap()
    .to_string();
    assert_eq!(app.core.scoped.last_error.as_deref(), Some(reason.as_str()));
    assert!(app
        .core
        .scoped
        .results
        .as_ref()
        .is_none_or(|r| r.time_history.is_none()));
}

/// 解析対象の梁要素（断面力が必ず得られる部材）の本数。
/// 準備計算が自動生成する仕口パネル要素（`PanelZone`）は断面力の対象外のため除く。
fn frame_elem_count(app: &App) -> usize {
    app.core
        .model
        .elements
        .iter()
        .filter(|e| e.kind == ElementKind::Beam && e.nodes.len() == 2)
        .count()
}

/// 荷重ケースの解析結果が格納されるキー。
///
/// 標準の水平力ケース（EX/EY）は Ai 分布から水平力を組み立て直して解かれ、
/// 方向別の [`StaticCaseKey::Seismic`] に格納される（`App::standard_lateral_case`。
/// `pub(crate)` のためテストからは呼べず、同じ判定をここに置く）。それ以外は
/// [`StaticCaseKey::User`]。
fn static_case_key(app: &App, lc: sepika_core::ids::LoadCaseId) -> StaticCaseKey {
    use sepika_core::model::{LoadCaseKind, EX_CASE_NAME, EY_CASE_NAME};
    let case = app
        .core
        .model
        .load_cases
        .iter()
        .find(|c| c.id == lc)
        .unwrap_or_else(|| panic!("荷重ケース {lc:?} が見つからない"));
    match (case.name.as_str(), case.kind) {
        (EX_CASE_NAME, LoadCaseKind::Seismic) => StaticCaseKey::Seismic(SeismicDir::X),
        (EY_CASE_NAME, LoadCaseKind::Seismic) => StaticCaseKey::Seismic(SeismicDir::Y),
        _ => StaticCaseKey::User(lc),
    }
}

/// 指定した静的結果を取り出す。
fn static_of(app: &App, key: StaticCaseKey) -> &sepika_solver::statics::linear::StaticOnce {
    app.core
        .scoped
        .results
        .as_ref()
        .expect("解析結果が格納されているはず")
        .statics
        .iter()
        .find(|(k, _)| *k == key)
        .map(|(_, v)| v)
        .unwrap_or_else(|| panic!("{key:?} の静的結果が見つからない"))
}

/// DL（固定荷重）の荷重ケース ID。
fn dl_case_id(app: &App) -> sepika_core::ids::LoadCaseId {
    app.core
        .model
        .load_cases
        .iter()
        .find(|lc| lc.name == DL_CASE_NAME)
        .expect("標準荷重ケース DL が自動生成されるはず")
        .id
}

/// 名前で荷重ケースを取り出す（内容の比較用）。
fn auto_case(app: &App, name: &str) -> sepika_core::model::LoadCase {
    app.core
        .model
        .load_cases
        .iter()
        .find(|lc| lc.name == name)
        .unwrap_or_else(|| panic!("荷重ケース「{name}」が見つからない"))
        .clone()
}

/// 柱脚（支点に取り付く鉛直部材の支点側材端）の軸力 [N] を集める。
/// 同じ支点に取り付く基礎梁の負担分を含まないため、合計を総反力の代わりには使えない。
fn base_column_axials(app: &App, res: &sepika_solver::statics::linear::StaticOnce) -> Vec<f64> {
    let mut out = Vec::new();
    for (eid, mf) in &res.member_forces {
        let Some(e) = app.core.model.elements.get(eid.index()) else {
            continue;
        };
        if e.kind != ElementKind::Beam || e.nodes.len() != 2 {
            continue;
        }
        let (Some(na), Some(nb)) = (
            app.core.model.nodes.get(e.nodes[0].index()),
            app.core.model.nodes.get(e.nodes[1].index()),
        ) else {
            continue;
        };
        if (nb.coord[2] - na.coord[2]).abs() <= 1e-6 {
            continue;
        }
        let i_is_base = na.coord[2] < nb.coord[2];
        let base_node = if i_is_base { na } else { nb };
        if base_node.restraint == Dof6Mask::FREE {
            continue;
        }
        let (Some((_, fi)), Some((_, fj))) = (mf.at.first(), mf.at.last()) else {
            continue;
        };
        out.push(if i_is_base { fi[0] } else { fj[0] });
    }
    out
}

/// 有効数字 4 桁の指数表記へ丸める（スナップショット用）。
///
/// 手元（Windows）で生成したスナップショットを CI（Linux）で照合するため、
/// 浮動小数の環境差（ベクトル化の差・`faer` の並べ替え・libm の実装差。
/// 通常 1e-12 オーダー）が結果に出ないところまで桁を落とす。4 桁あれば
/// 設計上意味のある変化（例: T1 が 0.4676→0.4931）は確実に捕まる。
fn sig4(v: f64) -> String {
    if !v.is_finite() {
        return format!("{v}");
    }
    // -0.0 が "-0.000e0" と "0.000e0" で揺れないよう正規化する。
    let v = if v == 0.0 { 0.0 } else { v };
    format!("{v:.3e}")
}

#[test]
fn import_builds_expected_model() {
    let app = imported();
    let m = &app.core.model;

    assert_eq!(m.nodes.len(), 166, "節点数");
    assert_eq!(m.elements.len(), 115, "解析要素数（柱 40・大梁 75）");
    assert_eq!(m.beams().count(), 56, "二次部材（小梁）");
    assert_eq!(m.floor_regions.len(), 26, "床領域（大梁1床領域単位）");
    assert_eq!(m.stories.len(), 5, "階（1FL/2FL/3FL/RFL/PHRFL）");

    use sepika_core::region_gen::generate_region_boundaries;
    assert!(
        m.slabs.iter().all(|s| s.section().is_some()),
        "すべて Enclosed かつ版あり"
    );
    let boundaries = generate_region_boundaries(m);
    for r in &m.floor_regions {
        for sm in &r.secondary_beams {
            let coords = r.boundary_coords(m).expect("領域境界");
            let n = coords.len() as f64;
            let centroid = [
                coords.iter().map(|p| p[0]).sum::<f64>() / n,
                coords.iter().map(|p| p[1]).sum::<f64>() / n,
            ];
            let z = coords[0][2];
            let boundary = boundaries
                .iter()
                .find(|b| b.is_same_level(z) && b.contains(m, centroid))
                .expect("領域が大梁の境界に載る");
            let Some((a, b)) = m.secondary_member_end_points(sm) else {
                continue;
            };
            let mid = [(a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0];
            assert!(
                boundary.contains(m, mid),
                "小梁 {:?} の中点が所属領域に入らない",
                sm.id
            );
        }
    }

    let names: Vec<&str> = m.load_cases.iter().map(|lc| lc.name.as_str()).collect();
    assert_eq!(
        names,
        vec!["DL", "LL(架構用)", "LL(地震用)", "EX", "EY"],
        "標準荷重ケースが自動生成される"
    );
    assert!(!m.combinations.is_empty(), "標準荷重組合せも用意される");

    let supports = m
        .nodes
        .iter()
        .filter(|n| n.restraint != Dof6Mask::FREE)
        .count();
    assert_eq!(supports, 12, "自動設定される支点の数");

    for e in &m.elements {
        assert!(
            e.section.is_some(),
            "部材 {:?} に断面が割り当たっていない",
            e.id
        );
    }
    let total = m.beams().count() + m.posts().count();
    let anchored = m
        .beams()
        .chain(m.posts())
        .filter(|sm| !sm.is_detached())
        .count();
    assert_eq!(
        anchored, total,
        "実フィクスチャの二次部材は全端をアンカーへ解決できる"
    );
}

#[test]
fn native_floor_plates_preserve_independent_area_and_volume() {
    let app = imported();
    let m = &app.core.model;

    // 入力の版境界を靴紐公式で積算した面積と、各版の面積に板厚を掛けた体積。
    let source_area = 999_040_000.0;
    let source_area_thickness = 139_843_200_000.0;
    let mut slab_area = 0.0;
    let mut slab_area_thickness = 0.0;
    for slab in &m.slabs {
        let coords = slab
            .boundary_coords(m)
            .unwrap_or_else(|| panic!("床板 {:?} の境界が解決できない", slab.id));
        let area = sepika_core::geom::polygon::area_xy(&coords);
        slab_area += area;
        if let Some(t) = m.slab_plate_thickness(slab) {
            slab_area_thickness += area * t;
        }
    }

    let rel = |a: f64, b: f64| {
        if b == 0.0 {
            (a - b).abs()
        } else {
            (a - b).abs() / b.abs()
        }
    };
    assert!(
        rel(slab_area, source_area) < 1e-6,
        "床板総面積: 取り込み {slab_area} / 元 {source_area}"
    );
    assert!(
        rel(slab_area_thickness, source_area_thickness) < 1e-6,
        "床板の総重量（面積×板厚）: 取り込み {slab_area_thickness} / 元 {source_area_thickness}"
    );
}

#[test]
fn preparation_computes_stories_and_seismic_forces() {
    let app = prepared();
    let prep = app
        .core
        .scoped
        .preparation
        .as_ref()
        .expect("準備計算の結果が入るはず");

    assert!(prep.is_ready(), "整合性チェックにエラーがない");
    assert_eq!(
        app.core.model.stories.len(),
        5,
        "階（1FL/2FL/3FL/RFL/PHRFL）"
    );
    // 準備計算の階の表は「層」（階と階の間）を並べるため、階数より 1 少ない。
    assert_eq!(prep.stories.len(), 4, "階の分布の行数");
    assert_eq!(prep.summary.n_supports, 12, "支点数");
    assert_eq!(prep.summary.n_diaphragms, 5, "剛床数");
    assert!(
        prep.summary.total_seismic_weight > 0.0,
        "地震用重量の総和が正"
    );

    let elevations: Vec<f64> = prep.stories.iter().map(|s| s.elevation).collect();
    assert!(
        elevations.windows(2).all(|w| w[0] < w[1]),
        "階は下階→上階の順（床レベル単調増加）: {elevations:?}"
    );

    for s in &prep.stories {
        assert!(s.height > 0.0, "階 {} の階高が正", s.name);
        assert!(s.weight > 0.0, "階 {} の地震用重量が正", s.name);
    }

    let seismic = prep.seismic.as_ref().expect("地震力が算定されるはず");
    assert_eq!(seismic.rows.len(), prep.stories.len(), "Ai 分布の層数");
    assert!(
        !seismic.clamped_negative_pi,
        "Pi に負値クランプが発生しない"
    );
    assert!(seismic.t > 0.0, "設計用一次固有周期 T が正");
    assert!(
        seismic.rt > 0.0 && seismic.rt <= 1.0,
        "振動特性係数 Rt は 0<Rt≤1"
    );

    // 令88条: Q1 = Z·Rt·C0·ΣW（最下層は Ai=1.0）。
    let expected_q1 = seismic.z * seismic.rt * seismic.c0 * prep.summary.total_seismic_weight;
    assert!(
        (seismic.base_shear - expected_q1).abs() <= expected_q1.abs() * 1e-9,
        "基部せん断力 Q1={} が Z·Rt·C0·ΣW={} と一致しない",
        seismic.base_shear,
        expected_q1
    );

    let qi: Vec<f64> = seismic.rows.iter().map(|r| r.qi).collect();
    assert!(
        qi.windows(2).all(|w| w[0] >= w[1]),
        "層せん断力 Qi が上階ほど小さくない: {qi:?}"
    );

    assert!(
        prep.rigid_zone_candidates > 0,
        "剛域の算定対象となる梁がある"
    );
    assert!(!prep.sections.is_empty(), "断面性能が算定される");
    assert_eq!(
        prep.load_cases.len(),
        app.core.model.load_cases.len(),
        "荷重ケースの集計行数"
    );
}

// RC梁の自重は柱面間の内法長で決まるため、初回からフェース距離が必要になる。
#[test]
fn preparation_is_idempotent() {
    let mut app = prepared();
    assert_eq!(
        app.core.model.floor_regions.len(),
        26,
        "準備計算後も床領域は 26"
    );
    let stories = app.core.model.stories.len();
    let weights: Vec<Option<f64>> = app
        .core
        .model
        .stories
        .iter()
        .map(|s| s.seismic_weight)
        .collect();
    let dl = auto_case(&app, DL_CASE_NAME);

    for n in 2..=3 {
        app.run_preparation();
        assert_no_error(&app, &format!("準備計算（{n} 回目）"));
        assert_eq!(
            app.core.model.stories.len(),
            stories,
            "{n} 回目で階数が変わった"
        );
        assert_eq!(
            app.core
                .model
                .stories
                .iter()
                .map(|s| s.seismic_weight)
                .collect::<Vec<_>>(),
            weights,
            "{n} 回目で地震用重量が変わった"
        );
        assert_eq!(
            auto_case(&app, DL_CASE_NAME),
            dl,
            "{n} 回目で固定荷重 DL の内容が変わった"
        );
    }
}

#[test]
fn saved_legacy_shear_areas_warn_until_recalculated() {
    use sepika_app::app::{DiagSeverity, DiagTarget};

    let mut app = prepared();
    app.run_diagnostics();
    assert_no_error(&app, "診断");
    assert_eq!(app.diagnostics_counts(), (0, 98));

    let mut actual = Vec::new();
    for diagnostic in &app.core.scoped.diagnostics {
        if diagnostic.severity == DiagSeverity::Info {
            continue;
        }
        assert_eq!(diagnostic.code, "D06067", "{diagnostic:?}");
        assert_eq!(diagnostic.severity, DiagSeverity::Warning);
        assert!(diagnostic.message.contains("Asz（Qy）"), "{diagnostic:?}");
        assert!(diagnostic.message.contains("Asy（Qz）"), "{diagnostic:?}");
        let Some(DiagTarget::Member(id)) = diagnostic.target else {
            panic!("部材を特定できない診断 {diagnostic:?}");
        };
        actual.push(id.0);
    }
    actual.sort_unstable();
    let box_columns = 0..=39;
    let h_girders = [
        42..=47,
        50..=55,
        58..=65,
        68..=75,
        79..=90,
        94..=102,
        106..=114,
    ];
    let expected: Vec<_> = box_columns.chain(h_girders.into_iter().flatten()).collect();
    assert_eq!(actual, expected);
    for section in &mut app.core.model.sections {
        if let Some(shape) = section
            .shape
            .as_ref()
            .filter(|s| s.supports_steel_shear_area_input())
        {
            let (asy, asz) = shape.steel_shear_areas_mm2().unwrap();
            if section.property_basis.as_y == sepika_core::model::PropertyBasis::Shape {
                section.as_y = asy;
            }
            if section.property_basis.as_z == sepika_core::model::PropertyBasis::Shape {
                section.as_z = asz;
            }
        }
    }
    app.run_diagnostics();
    assert_eq!(app.diagnostics_counts(), (0, 0));
}

#[test]
fn static_all_solves_every_case_and_combination() {
    let input = imported();
    let direct_model = prepare_public(&input);
    let mut app = prepare_imported(input);
    app.run_static_all();
    assert_no_error(&app, "静的解析（一括）");
    let results = app.core.scoped.results.as_ref().expect("解析結果");
    let n_elems = frame_elem_count(&app);
    let dl = dl_case_id(&app);
    let direct = sepika_job::compute::compute_linear_static(direct_model, dl).unwrap();
    let via_app = static_of(&app, static_case_key(&app, dl));
    assert_eq!(via_app.disp, direct.disp);
    let forces = |result: &sepika_solver::statics::linear::StaticOnce| {
        result
            .member_forces
            .iter()
            .map(|(id, forces)| (*id, forces.at.clone()))
            .collect::<Vec<_>>()
    };
    assert_eq!(forces(via_app), forces(&direct));

    assert_eq!(results.statics.len(), 5, "荷重ケース単体の結果数");
    assert_eq!(
        results.combos.len(),
        app.core.model.combinations.len(),
        "荷重組合せの結果数"
    );

    for (key, once) in results.statics.iter() {
        assert_eq!(
            once.disp.len(),
            app.core.model.nodes.len(),
            "{key:?}: 変位が全節点分ない"
        );
        assert!(
            once.disp.iter().flatten().all(|v| v.is_finite()),
            "{key:?}: 変位に非有限値がある"
        );
        assert_eq!(
            once.member_forces.len(),
            n_elems,
            "{key:?}: 断面力が全部材分ない（応力の欠落）"
        );
        for (eid, mf) in &once.member_forces {
            assert!(!mf.at.is_empty(), "{key:?}: 部材 {eid:?} の評価断面が空");
            assert!(
                mf.at.iter().all(|(_, f)| f.iter().all(|v| v.is_finite())),
                "{key:?}: 部材 {eid:?} の断面力に非有限値がある"
            );
        }
    }

    for (index, (name, _)) in results.combos.iter().enumerate() {
        let once = results.combo_response(index).unwrap();
        assert_eq!(
            once.member_forces.len(),
            n_elems,
            "組合せ「{name}」: 断面力が全部材分ない"
        );
    }
}

#[test]
fn dead_load_transfers_to_column_bases() {
    let app = analyzed();
    let dl = static_of(&app, StaticCaseKey::User(dl_case_id(&app)));

    let max_uz = dl
        .disp
        .iter()
        .map(|d| d[2])
        .fold(f64::NEG_INFINITY, f64::max);
    let min_uz = dl.disp.iter().map(|d| d[2]).fold(f64::INFINITY, f64::min);
    assert!(
        max_uz <= 1e-9,
        "固定荷重で上向きに変位する節点がある（最大 uz={max_uz}）"
    );
    assert!(min_uz < 0.0, "固定荷重で誰も沈まない（荷重が載っていない）");

    let axials = base_column_axials(&app, dl);
    assert_eq!(axials.len(), 12, "柱脚の本数（支点に取り付く柱）");
    for (i, n) in axials.iter().enumerate() {
        assert!(*n < 0.0, "柱脚 {i} が固定荷重で圧縮になっていない（N={n}）");
    }
}

#[test]
fn combination_is_linear_sum_of_load_cases() {
    let app = analyzed();
    let results = app.core.scoped.results.as_ref().expect("解析結果");
    assert!(!results.combos.is_empty(), "荷重組合せの結果が空");

    for (index, (name, _)) in results.combos.iter().enumerate() {
        let combo_res = results.combo_response(index).unwrap();
        let combo = app
            .core
            .model
            .combinations
            .iter()
            .find(|c| c.name == *name)
            .unwrap_or_else(|| panic!("組合せ「{name}」の定義が見つからない"));

        let mut expected = vec![[0.0_f64; 6]; app.core.model.nodes.len()];
        for (case, factor) in &combo.terms {
            let once = static_of(&app, static_case_key(&app, *case));
            for (dst, src) in expected.iter_mut().zip(once.disp.iter()) {
                for k in 0..6 {
                    dst[k] += factor * src[k];
                }
            }
        }
        for (i, (got, want)) in combo_res.disp.iter().zip(expected.iter()).enumerate() {
            for k in 0..6 {
                let tol = want[k].abs() * 1e-9 + 1e-9;
                assert!(
                    (got[k] - want[k]).abs() <= tol,
                    "組合せ「{name}」節点 {i} 成分 {k}: {} != {}（線形和と不一致）",
                    got[k],
                    want[k]
                );
            }
        }
    }
}

#[test]
fn eigen_returns_descending_positive_periods() {
    let app = analyzed();
    let modal = app
        .core
        .scoped
        .results
        .as_ref()
        .expect("解析結果")
        .modal
        .as_ref()
        .expect("固有値解析の結果");

    assert_eq!(modal.period.len(), 3, "モード数（既定 3）");
    assert!(
        modal.period.iter().all(|t| t.is_finite() && *t > 0.0),
        "固有周期に非正・非有限がある: {:?}",
        modal.period
    );
    assert!(
        modal.period.windows(2).all(|w| w[0] > w[1]),
        "固有周期が降順でない（1 次が最長のはず）: {:?}",
        modal.period
    );
    assert_eq!(modal.node_shapes.len(), 3, "モード形状の本数");
    for (i, shape) in modal.node_shapes.iter().enumerate() {
        assert_eq!(
            shape.len(),
            app.core.model.nodes.len(),
            "{i} 次モードの形状が全節点分ない"
        );
        assert!(
            shape.iter().flatten().all(|v| v.is_finite()),
            "{i} 次モードの形状に非有限値がある"
        );
        assert!(
            shape.iter().flatten().any(|v| v.abs() > 1e-12),
            "{i} 次モードの形状が全ゼロ（サイレント失敗）"
        );
    }
}

#[test]
fn seismic_static_produces_monotonic_story_displacement() {
    for dir in [SeismicDir::X, SeismicDir::Y] {
        let mut app = prepared();
        app.run_seismic(dir);
        assert_no_error(&app, &format!("地震静的解析 {dir:?}"));

        let res = static_of(&app, StaticCaseKey::Seismic(dir));
        let comp = match dir {
            SeismicDir::X => 0,
            SeismicDir::Y => 1,
        };

        let mut prev = -1.0_f64;
        for s in &app.core.model.stories {
            let mx = s
                .node_ids
                .iter()
                .filter_map(|n| res.disp.get(n.index()))
                .map(|d| d[comp].abs())
                .fold(0.0_f64, f64::max);
            assert!(
                mx >= prev,
                "{dir:?}: 階 {} の水平変位 {mx} が下階の {prev} より小さい",
                s.name
            );
            prev = mx;
        }
        assert!(
            prev > 0.0,
            "{dir:?}: 最上階が全く動いていない（水平力が載っていない）"
        );
    }
}

fn slender_web_shear_skip(
    section: &sepika_core::model::Section,
    forces: &[f64; 6],
    reason: &str,
) -> bool {
    let Some((_, detail)) = reason.split_once("ウェブのせん断を含む照査は未算定です。")
    else {
        return false;
    };
    let Some((_, reported)) = detail.split_once("ウェブ d/t=") else {
        return false;
    };
    let (ratio, limit) = reported.split_once("（上限 ").unwrap();
    let limit: f64 = limit.split_once('）').unwrap().0.parse().unwrap();
    let Some(sepika_core::section_shape::SectionShape::SteelH {
        height,
        flange_thick,
        web_thick,
        root_r,
        ..
    }) = section.shape
    else {
        panic!("{}: {reason}", section.name);
    };
    let web_ratio = (height - 2.0 * (flange_thick + root_r.unwrap_or(0.0))) / web_thick;
    assert_eq!(
        ratio,
        format!("{web_ratio:.4}"),
        "{}: {reason}",
        section.name
    );
    assert!(
        limit.is_finite() && limit > 0.0 && web_ratio > limit,
        "{reason}"
    );
    assert!([forces[1], forces[2]].iter().all(|q| q.is_finite()));
    assert!(forces[1] != 0.0 || forces[2] != 0.0, "{forces:?}: {reason}");
    assert!(detail.contains("設計者が別途照査"), "{reason}");
    true
}

/// 全部材の危険断面・全接合部・全スラブに検定結果があり、照査条件を満たさない位置には理由が付く。
fn rc_beam_provision_input_is_unverified(
    shape: &sepika_core::section_shape::SectionShape,
    reason: &str,
) -> bool {
    use sepika_core::section_shape::{RebarSize, SectionShape};

    let SectionShape::RcBeamRect { rebar, .. } = shape else {
        return false;
    };
    reason.starts_with("RC梁の構造規定は一部未判定です。")
        && (matches!(rebar.main_dia, RebarSize::DiameterMm(_)) && reason.contains("主筋の入力径")
            || matches!(rebar.stirrup.dia, RebarSize::DiameterMm(_))
                && reason.contains("あばら筋の入力径"))
}

fn rc_beam_flange_is_unverified(
    shape: &sepika_core::section_shape::SectionShape,
    reason: &str,
) -> bool {
    matches!(
        shape,
        sepika_core::section_shape::SectionShape::RcBeamRect { .. }
    ) && reason.starts_with("RC 梁曲げ検定不能（正曲げ）")
        && reason.contains("T形梁の対向梁側面またはスラブ自由縁までの幅を確定できません")
}

#[test]
fn design_check_covers_every_member() {
    use sepika_core::ids::ElemId;
    use sepika_core::section_shape::SectionShape;
    use sepika_core::structure_kind::{structure_kind_of, StructureKind};
    use sepika_design_jp::{CheckKind, CheckOutcome, QdMethod};

    let mut app = analyzed();
    // 数値解の丸め残差がゼロでも、材軸ねじりによる未検定を必ず確認する。
    let dead = StaticCaseKey::User(dl_case_id(&app));
    for (case, response) in app.core.scoped.results.as_mut().unwrap().statics_mut() {
        let (_, forces) = response
            .member_forces
            .iter_mut()
            .find(|(elem, _)| *elem == ElemId(40))
            .unwrap();
        let (_, mid) = forces.at.iter_mut().find(|(xi, _)| *xi == 0.5).unwrap();
        mid[3] = if *case == dead { 1000. } else { 0. };
    }
    app.core.analysis_cfg.rc_damage_control = false;
    assert_eq!(app.core.analysis_cfg.qd_method, QdMethod::Min);
    app.run_design_check();
    assert_no_error(&app, "断面検定");

    let results = app.core.scoped.results.as_ref().expect("解析結果");
    assert_eq!(
        results.member_checks.len(),
        frame_elem_count(&app),
        "検定された部材が全部材分ない"
    );
    assert!(!results.joint_checks.is_empty(), "接合部の検定結果が空");
    assert!(!results.slab_checks.is_empty(), "スラブの検定結果が空");

    let ordinary_steel_columns = app
        .core
        .model
        .elements
        .iter()
        .filter(|elem| {
            let Some(sec) = app.core.model.element_section(elem) else {
                return false;
            };
            let Some(mat) = app.core.model.element_material(elem) else {
                return false;
            };
            sec.frame_use == Some(sepika_core::model::FrameSectionUse::Column)
                && structure_kind_of(Some(sec), Some(mat.category)) == StructureKind::S
        })
        .count();
    assert_eq!(ordinary_steel_columns, 40);
    let mut steel_column_positions = 0usize;
    let mut steel_column_bases = 0usize;
    let mut steel_unavailable_shear_positions = 0usize;
    let mut rc_zero_torsion_positions = 0usize;
    let mut slab_girder_positions = 0usize;
    let mut slab_girder_checked = 0usize;
    let mut rc_beam_provision_unverified = 0;
    let adjacency = sepika_core::adjacency::NodeAdjacency::primary_frame(&app.core.model);
    let mut max_rc_mx_nmm = 0.0_f64;
    let mut symmetric_h_girders = 0;
    let mut unverified_h_girder_shears = Vec::new();
    let mut unverified_h_girder_spans = std::collections::BTreeMap::<&str, usize>::new();
    for mc in &results.member_checks {
        let mut positions: Vec<_> = mc.positions.iter().map(|p| p.xi).collect();
        positions.dedup();
        let elem = app.core.model.element(mc.elem).unwrap();
        let section = app.core.model.element_section(elem).unwrap();
        let structure = structure_kind_of(
            Some(section),
            app.core
                .model
                .element_material(elem)
                .map(|mat| mat.category),
        );
        let is_rc_src = matches!(structure, StructureKind::Rc);
        let is_steel = structure == StructureKind::S;
        let is_steel_column =
            is_steel && section.frame_use == Some(sepika_core::model::FrameSectionUse::Column);
        let is_steel_girder = is_steel && section.frame_use == Some(FrameSectionUse::Girder);
        let is_h_girder =
            is_steel_girder && sepika_design_jp::steel::is_symmetric_h_section(section);
        if is_h_girder {
            symmetric_h_girders += 1;
        }
        let regular_positions = if SLAB_GIRDERS.contains(&mc.elem.0) {
            let g =
                sepika_design_jp::rc::beam_qd1_geometry(&app.core.model, &adjacency, elem).unwrap();
            let expected_span_mm = match mc.elem.0 {
                40 | 48 | 56 | 66 => 4000.0,
                41 | 49 | 57 | 67 => 8800.0,
                _ => 6400.0,
            };
            assert_eq!(g.clear_span_mm, expected_span_mm, "部材 {:?}", mc.elem);
            assert_eq!(g.uses_material_end, [true, true]);
            vec![0.0, 0.5, 1.0]
        } else if is_steel_girder {
            vec![0.0, 0.5, 1.0]
        } else {
            sepika_design_jp::design_position::design_positions(
                elem,
                app.core.model.member_length(elem),
            )
        };
        assert_eq!(regular_positions.len(), 3, "部材 {:?}", mc.elem);
        assert!(
            regular_positions
                .iter()
                .all(|expected| positions.iter().any(|pos| (pos - expected).abs() < 1e-9)),
            "部材 {:?} の既定の検定位置: {positions:?} / {regular_positions:?}",
            mc.elem
        );
        assert_eq!(positions.len(), 3, "部材 {:?}: {positions:?}", mc.elem);
        let (_, forces) = app
            .current_static()
            .unwrap()
            .member_forces
            .iter()
            .find(|(elem, _)| *elem == mc.elem)
            .unwrap();
        for xi in positions {
            if is_steel_column {
                let length_mm = app.core.model.member_length(elem);
                let expected_faces = [
                    elem.rigid_zone.face_i.unwrap() / length_mm,
                    0.5,
                    1.0 - elem.rigid_zone.face_j.unwrap() / length_mm,
                ];
                assert!(expected_faces.iter().any(|face| (xi - face).abs() < 1e-9));
                // 基礎梁はせい1800 mm、下向き偏心900 mmで、天端が柱脚節点に一致する。
                let base = app.core.model.node(elem.nodes[0]).unwrap().coord[2] == 200.0;
                if base && xi == expected_faces[0] {
                    assert_eq!(xi, 0.0, "基礎梁天端の柱脚 {:?}", mc.elem);
                    steel_column_bases += 1;
                } else {
                    assert!(xi > 0.0 && xi < 1.0, "鋼柱 {:?} の検定位置 {xi}", mc.elem);
                }
                steel_column_positions += 1;
            }
            let outcomes: Vec<_> =
                mc.positions
                    .iter()
                    .filter(|p| p.xi == xi)
                    .map(|p| &p.outcome)
                    .filter(|outcome| {
                        let CheckOutcome::Skipped { reason } = outcome else {
                            return true;
                        };
                        if section.shape.as_ref().is_some_and(|shape| {
                            rc_beam_provision_input_is_unverified(shape, reason)
                        }) {
                            assert_eq!(xi, 0.5, "部材 {:?}: {reason}", mc.elem);
                            rc_beam_provision_unverified += 1;
                            return false;
                        }
                        let Some(detail) =
                            reason.strip_prefix("補剛区間の強軸曲げ・横座屈は未算定です。")
                        else {
                            return true;
                        };
                        assert!(is_h_girder, "部材 {:?}: {reason}", mc.elem);
                        *unverified_h_girder_spans.entry(detail).or_default() += 1;
                        let (q_min, q_max) = forces
                            .at
                            .iter()
                            .fold((0.0_f64, 0.0_f64), |(lo, hi), (_, f)| {
                                (lo.min(f[1]), hi.max(f[1]))
                            });
                        unverified_h_girder_shears.push((mc.elem, q_min, q_max));
                        false
                    })
                    .collect();
            let (_, local_forces) = forces
                .at
                .iter()
                .find(|(pos, _)| (xi - pos).abs() < 1e-9)
                .unwrap();
            let mx_nmm = local_forces[3];
            if is_rc_src {
                if mx_nmm == 0.0 {
                    rc_zero_torsion_positions += 1;
                } else {
                    max_rc_mx_nmm = max_rc_mx_nmm.max(mx_nmm.abs());
                }
            }
            if SLAB_GIRDERS.contains(&mc.elem.0) {
                assert_eq!(structure, StructureKind::Rc);
                assert!(matches!(
                    section.shape,
                    Some(SectionShape::RcBeamRect { .. })
                ));
                if outcomes.iter().any(|outcome| {
                    matches!(outcome, CheckOutcome::Skipped { reason }
                        if section.shape.as_ref().is_some_and(|shape| rc_beam_flange_is_unverified(shape, reason)))
                }) {
                    assert!(local_forces[5] > 0.0, "部材 {:?} 位置 {xi}", mc.elem);
                    assert!(outcomes.iter().all(|outcome| match outcome {
                        CheckOutcome::Checked(result) => result.components.iter().all(|component|
                            component.kind != CheckKind::Bending && component.ratio > 1.0),
                        CheckOutcome::Skipped { .. } => true,
                    }));
                } else if mx_nmm == 0.0 {
                    let components=outcomes.iter().flat_map(|outcome|{
                        let CheckOutcome::Checked(result)=outcome else{panic!("部材 {:?} 位置 {xi}: {outcomes:?}", mc.elem)};
                        result.components.iter()
                    }).collect::<Vec<_>>();
                    assert_eq!(components.iter().filter(|c|c.kind==CheckKind::Shear).count(),1);
                    assert_eq!(components.iter().filter(|c|c.kind==CheckKind::Bending).count(),1);
                    assert!(components.iter()
                        .all(|c| c.ratio.is_finite() && c.ratio >= 0.0));
                    assert!(
                        components.iter().any(|c| c.kind == CheckKind::Shear
                            && c.detail.contains("QD2・実材軸のi端・j端間")
                            && c.rc_beam_qd1_slab_warning().is_none()),
                        "部材 {:?} 位置 {xi}: {components:?}",
                        mc.elem
                    );
                    assert!(
                        components.iter()
                            .any(|c| c.kind == CheckKind::Bending
                                && c.detail
                                    .contains(&format!("|mz|={:.1}", local_forces[5].abs()))),
                        "部材 {:?} 位置 {xi}: {components:?}",
                        mc.elem
                    );
                    slab_girder_checked += 1;
                } else {
                    let reasons: Vec<_> = outcomes
                        .iter()
                        .filter_map(|outcome| match outcome {
                            CheckOutcome::Skipped { reason } => Some(reason.as_str()),
                            _ => None,
                        })
                        .collect();
                    assert!(
                        matches!(&reasons[..], [reason] if reason.starts_with("ねじりモーメントMx")
                        && reason.contains("材軸ねじりとそれを含む組合せは検定対象外")),
                        "部材 {:?} 位置 {xi}: {outcomes:?}",
                        mc.elem
                    );
                    assert!(
                        outcomes.iter().all(|outcome| match outcome {
                            CheckOutcome::Checked(result) =>
                                !result.ok()
                                    && result.components.iter().all(|c| c.ratio.is_finite()
                                        && c.ratio > 1.0
                                        && (c.kind != CheckKind::Shear
                                            || c.detail.contains("QD2・実材軸のi端・j端間"))),
                            CheckOutcome::Skipped { .. } => true,
                        }),
                        "部材 {:?} 位置 {xi}: {outcomes:?}",
                        mc.elem
                    );
                }
                slab_girder_positions += 1;
                continue;
            }
            if is_rc_src && mx_nmm != 0.0 {
                assert_eq!(
                    outcomes
                        .iter()
                        .filter(|outcome| matches!(outcome, CheckOutcome::Skipped { .. }))
                        .count(),
                    1,
                    "部材 {:?} 位置 {xi} Mx={mx_nmm} N·mm: {outcomes:?}",
                    mc.elem
                );
                assert!(
                    outcomes.iter().all(|outcome| match outcome {
                        CheckOutcome::Checked(result) => !result.ok(),
                        CheckOutcome::Skipped { reason } =>
                            reason.contains("Mx")
                                && reason.contains("材軸ねじりとそれを含む組合せは検定対象外"),
                    }),
                    "部材 {:?} 位置 {xi} Mx={mx_nmm} N·mm: {outcomes:?}",
                    mc.elem
                );
                continue;
            }
            if is_steel && mx_nmm != 0.0 {
                assert!(
                    outcomes.iter().any(|outcome| matches!(outcome, CheckOutcome::Skipped { reason }
                        if reason.contains("ねじりモーメントMx") && reason.contains("材軸ねじりとそれを含む組合せは検定対象外")))
                        && outcomes.iter().all(|outcome| match outcome {
                            CheckOutcome::Checked(result) => !result.ok(),
                            CheckOutcome::Skipped { .. } => true,
                        }),
                    "部材 {:?} 位置 {xi}: {outcomes:?}",
                    mc.elem
                );
                continue;
            }
            let slender_web = is_steel
                && outcomes.iter().any(|outcome| {
                    matches!(outcome, CheckOutcome::Skipped { reason }
                    if slender_web_shear_skip(section, local_forces, reason))
                });
            if is_steel
                && (slender_web
                    || outcomes.iter().any(|outcome| {
                        matches!(outcome, CheckOutcome::Skipped { reason }
                        if reason.contains("作用するせん断力の断面形状・方向")
                            || reason.contains("弱軸せん断力Qz")
                            || reason.contains("弱軸せん断と強軸曲げ")
                            || reason.contains("弱軸せん断・強軸曲げ")
                            || reason.contains("式(5.24)の同一点"))
                    }))
            {
                assert!(local_forces[1] != 0.0 || local_forces[2] != 0.0);
                assert_eq!(
                    outcomes
                        .iter()
                        .filter(|outcome| matches!(outcome, CheckOutcome::Skipped { .. }))
                        .count(),
                    1
                );
                assert!(outcomes.iter().all(|outcome| match outcome {
                    CheckOutcome::Checked(result) =>
                        result.ratio().is_finite()
                            && !result.ok()
                            && (!slender_web
                                || result
                                    .components
                                    .iter()
                                    .all(|component| component.kind != CheckKind::Shear)),
                    CheckOutcome::Skipped { .. } => true,
                }));
                steel_unavailable_shear_positions += 1;
                continue;
            }
            if is_h_girder && outcomes.iter().any(|outcome| matches!(outcome,
                CheckOutcome::Skipped { reason } if reason.contains("単一補剛区間の強軸曲げ分布を確認できず")))
            {
                assert_eq!(outcomes.iter().filter(|outcome| matches!(outcome, CheckOutcome::Skipped { .. })).count(), 1);
                assert!(outcomes.iter().all(|outcome| match outcome {
                    CheckOutcome::Checked(result) => result.ratio().is_finite() && !result.ok(),
                    CheckOutcome::Skipped { .. } => true,
                }));
                continue;
            }
            assert!(!outcomes.is_empty());
            if !is_h_girder {
                assert_eq!(outcomes.len(), 1);
            }
            for outcome in &outcomes {
                let CheckOutcome::Checked(r) = outcome else {
                    panic!("部材 {:?} 位置 {xi}: {outcomes:?}", mc.elem)
                };
                let ratio = r.ratio();
                assert!(
                    ratio.is_finite() && ratio >= 0.0,
                    "部材 {:?} 位置 {xi} の検定比が異常: {ratio}",
                    mc.elem
                );
                if is_steel_column {
                    let i = app.core.model.node(elem.nodes[0]).unwrap();
                    let j = app.core.model.node(elem.nodes[1]).unwrap();
                    let span_mm = sepika_core::geom::vec3::dist(i.coord, j.coord);
                    let lengths =
                        sepika_design_jp::steel::buckling_length::column_buckling_lengths_mm(
                            &app.core.model,
                            elem,
                            [None; 2],
                        );
                    let [Some(y), Some(z)] = lengths else {
                        panic!("{lengths:?}")
                    };
                    assert!(y >= span_mm && z >= span_mm);
                    assert!(r.detail.contains(&format!("強軸 {y} ／ 弱軸 {z}")), "{r:?}");
                    if mc.elem.0 == 0 {
                        assert!((y - 4937.49).abs() < 0.01 && (z - 5178.34).abs() < 0.01);
                    }
                    assert!(
                        r.components.iter().any(|c| c.kind == CheckKind::Shear),
                        "{r:?}"
                    );
                }
            }
        }
    }
    println!(
        "一般H形鋼梁={symmetric_h_girders}, 強軸曲げ・横座屈未算定={unverified_h_girder_spans:?}"
    );
    let observed_reversals = unverified_h_girder_shears
        .iter()
        .filter(|(_, lo, hi)| *lo < 0.0 && *hi > 0.0)
        .count();
    println!("未算定のうち保存Qyに反転あり={observed_reversals}, 各梁の保存Qy最小・最大[N]={unverified_h_girder_shears:?}");
    assert_eq!(steel_column_positions, 120, "通常S柱40本・各3位置");
    assert_eq!(steel_column_bases, 12, "基礎梁天端の柱脚");
    assert_eq!(steel_unavailable_shear_positions, 0);
    assert!(
        rc_zero_torsion_positions > 0,
        "RC 部材に Mx が 0 の検定位置がない"
    );
    assert!(max_rc_mx_nmm > 0.0, "RC 部材に非零の Mx がない");
    println!("RC 部材の検定位置の最大 |Mx| = {max_rc_mx_nmm} N·mm");
    assert_eq!(slab_girder_positions, SLAB_GIRDERS.len() * 3);
    assert!(slab_girder_checked > 0);
    assert!(rc_beam_provision_unverified > 0);

    let beam_id = ElemId(40);
    for (case, response) in app.core.scoped.results.as_mut().unwrap().statics_mut() {
        let (_, forces) = response
            .member_forces
            .iter_mut()
            .find(|(elem, _)| *elem == beam_id)
            .unwrap();
        let (_, mid) = forces.at.iter_mut().find(|(xi, _)| *xi == 0.5).unwrap();
        mid[3] = 0.0;
        mid[5] = if *case == dead { 1e10 } else { 0.0 };
    }
    app.run_design_check();
    assert_no_error(&app, "スラブ付き梁の独立した曲げ不適合");
    let beam = app
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .member_checks
        .iter()
        .find(|member| member.elem == beam_id)
        .unwrap();
    let outcomes: Vec<_> = beam
        .positions
        .iter()
        .filter(|p| p.xi == 0.5)
        .map(|p| &p.outcome)
        .collect();
    let [CheckOutcome::Checked(ng), CheckOutcome::Skipped { reason }, CheckOutcome::Skipped {
        reason: provision_reason,
    }] = outcomes.as_slice()
    else {
        panic!("スラブ付き梁 {beam_id:?} 中央: {outcomes:?}");
    };
    assert!(
        reason.contains("解析断面力と部材荷重の釣合いを確認できません"),
        "{reason}"
    );
    let shape = app
        .core
        .model
        .element_section(app.core.model.element(beam_id).unwrap())
        .unwrap()
        .shape
        .as_ref()
        .unwrap();
    assert!(rc_beam_provision_input_is_unverified(
        shape,
        provision_reason
    ));
    assert!(ng
        .components
        .iter()
        .any(|c| c.kind == CheckKind::Bending && c.ratio > 1.0));
    assert!(ng
        .components
        .iter()
        .any(|c| c.kind == CheckKind::Bond && c.ratio > 1.0));
    assert!(ng.components.iter().all(|c| c.kind != CheckKind::Shear));
}

fn story_metrics(
    app: &App,
    dir: SeismicDir,
) -> Vec<sepika_design_jp::secondary::story_metrics::StoryMetric> {
    sepika_app::summary::seismic_story_metrics_for_dir(app, dir)
}

#[test]
fn story_metrics_use_parallel_response_in_every_orthogonal_layer() {
    let app = analyzed();
    for dir in [SeismicDir::X, SeismicDir::Y] {
        let metrics = story_metrics(&app, dir);
        assert_eq!(metrics.len(), 4, "層指標の層数（階数 5 − 1）");
        let result = app
            .core
            .scoped
            .results
            .as_ref()
            .unwrap()
            .seismic(dir)
            .unwrap();
        let parallel = result.parallel_seismic.as_ref().unwrap().as_ref().unwrap();
        let mean = metrics.iter().map(|m| *m.rs.as_ref().unwrap()).sum::<f64>() / 4.0;
        assert!((mean - 1.0).abs() < 1e-12);
        for (i, (m, name)) in metrics.iter().zip(["1FL", "2FL", "3FL", "RFL"]).enumerate() {
            assert_eq!(m.name, name);
            assert!(m.height.is_finite() && m.height > 0.0, "{m:?}");
            let drift = m.drift.as_ref().unwrap().as_ref().unwrap().member.drift;
            assert!(drift.is_finite() && drift > 0.0, "{name} {dir:?}: {drift}");
            let rs = *m.rs.as_ref().unwrap();
            assert!(rs.is_finite() && rs > 0.0, "{name} {dir:?}: {rs}");
            let r = m.height / parallel.story_drifts[i].1.abs();
            let first_r = metrics[0].height / parallel.story_drifts[0].1.abs();
            assert!((rs / metrics[0].rs.as_ref().unwrap() - r / first_r).abs() < 1e-12);
            assert_eq!(m.re_reference, None);
        }
    }
    check_eccentricity_against_load_moments(&app);
}

#[test]
fn imported_orthogonal_girders_transfer_horizontal_motion_through_vertical_displacement() {
    use sepika_core::dof::Dof;
    use sepika_core::ids::{ElemId, LoadCaseId, NodeId};
    use sepika_core::model::{LoadCase, LoadCaseKind, NodalLoad};

    let app = prepared();
    let model = &app.core.model;
    let common = model.node(NodeId(12)).unwrap();
    assert!(!common.restraint.is_fixed(Dof::Uz));
    for (id, end, axis, span_mm) in [(42, 13, 0, 4000.0), (79, 15, 1, 6400.0)] {
        let beam = model.element(ElemId(id)).unwrap();
        assert_eq!(beam.nodes.as_slice(), &[NodeId(12), NodeId(end)]);
        assert_eq!(beam.end_cond, [EndCondition::Fixed; 2]);
        let end_coord = model.node(NodeId(end)).unwrap().coord;
        let mut expected = common.coord;
        expected[axis] += span_mm;
        assert_eq!(end_coord, expected);
    }

    let masters: Vec<_> = model
        .layers()
        .iter()
        .map(|layer| model.diaphragms_of(layer.top).next().unwrap().master)
        .collect();
    let transverse_at_fixed_rz = |fix_uz, loaded_master, along_y| {
        let mut model = model.clone();
        for node in &mut model.nodes {
            node.restraint.set_fixed(Dof::Rz);
            if fix_uz {
                node.restraint.set_fixed(Dof::Uz);
            }
        }
        let case = LoadCaseId(0);
        let axis = usize::from(along_y);
        let mut load = [0.0; 6];
        load[axis] = 1_000_000.0;
        model.load_cases = vec![LoadCase {
            id: case,
            name: "独立水平加力".into(),
            kind: LoadCaseKind::Seismic,
            origin: Default::default(),
            nodal: vec![NodalLoad::manual(loaded_master, load)],
            member: Vec::new(),
        }];
        model.combinations.clear();
        let result = sepika_job::compute::compute_linear_static(model, case).unwrap();
        let mut transverse = Vec::new();
        for master in &masters {
            let disp = result.disp[master.index()];
            assert_eq!(disp[Dof::Rz as usize], 0.0);
            transverse.push(disp[1 - axis]);
        }
        transverse
    };
    let free_uz = transverse_at_fixed_rz(false, masters[0], false);
    assert!(free_uz.iter().all(|uy| uy.abs() > 1e-8), "{free_uz:?}");
    for &master in &masters {
        for along_y in [false, true] {
            let fixed_uz = transverse_at_fixed_rz(true, master, along_y);
            assert!(
                fixed_uz.iter().all(|u| u.abs() <= 1e-12),
                "{master:?}, Y加力={along_y}: {fixed_uz:?}"
            );
        }
    }
}

#[test]
fn fixing_vertical_translation_can_leave_cross_axis_element_forces() {
    let mut app = prepared();
    for node in &mut app.core.model.nodes {
        node.restraint.set_fixed(sepika_core::dof::Dof::Uz);
    }
    app.run_static_all();
    assert_no_error(&app, "鉛直変位を拘束した対照の静的解析");
    let result = app
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .seismic(SeismicDir::X)
        .unwrap();
    let parallel = result.parallel_seismic.as_ref().unwrap().as_ref().unwrap();
    let forces = parallel.story_element_forces[0].1.as_ref().unwrap();
    assert!(forces.iter().any(|(_, force)| force[1].abs() > 1e-6));
    check_eccentricity_against_load_moments(&app);
}

#[test]
fn story_metrics_eccentricity_matches_load_moments_in_an_orthogonal_frame() {
    use sepika_core::section_shape::SectionShape;

    let mut app = prepared_steel_portal(true);
    let model = &mut app.core.model;
    let column = &model.sections[0];
    let mut shape = column.shape.clone().unwrap();
    let SectionShape::SteelH { width, .. } = &mut shape else {
        unreachable!();
    };
    *width = 350.0;
    let section_id = SectionId(model.sections.len() as u32);
    let mut right_column = shape.to_section(section_id, "右柱 H-300x350".into());
    right_column.material = column.material;
    right_column.frame_use = column.frame_use;
    model.sections.push(right_column);
    for member in model
        .elements
        .iter_mut()
        .filter(|member| member.id.0 % 3 == 1)
    {
        member.section = Some(section_id);
    }
    app.run_static_all();
    assert_no_error(&app, "直交する4層鋼構造の静的解析");
    check_eccentricity_against_load_moments(&app);
}

fn check_eccentricity_against_load_moments(app: &App) {
    use sepika_core::model::{LoadSource, EX_CASE_NAME, EY_CASE_NAME};
    let model = &app.core.model;
    let layers = model.layers();
    assert_eq!(layers.len(), 4);
    let directions = [SeismicDir::X, SeismicDir::Y];
    let bundle = app.core.scoped.results.as_ref().unwrap();
    let responses = directions.map(|direction| bundle.seismic(direction).unwrap());
    let cases = [EX_CASE_NAME, EY_CASE_NAME].map(|name| {
        model
            .load_cases
            .iter()
            .find(|case| case.name == name)
            .unwrap()
    });
    let metrics = directions.map(|dir| story_metrics(app, dir));
    assert!(metrics.iter().all(|items| items.len() == layers.len()));
    assert!(metrics[1]
        .iter()
        .any(|m| m.re.as_ref().is_ok_and(|re| *re > 1e-6)));
    for (layer_index, layer) in layers.iter().enumerate() {
        let moments = [0, 1].map(|axis| {
            let parallel = responses[axis]
                .parallel_seismic
                .as_ref()
                .unwrap()
                .as_ref()
                .unwrap();
            let (story, drift) = parallel.story_drifts[layer_index];
            assert_eq!(story, layer.top);
            assert_eq!(parallel.story_element_forces[layer_index].0, layer.top);
            parallel.story_element_forces[layer_index]
                .1
                .as_ref()
                .unwrap()
                .iter()
                .fold([0.0; 3], |mut sums, (id, force)| {
                    let member = model.element(*id).unwrap();
                    let position = model.node(member.nodes[0]).unwrap().coord[1 - axis];
                    let k = force[axis] / drift;
                    sums[0] += k;
                    sums[1] += k * position;
                    sums[2] += k * position.powi(2);
                    sums
                })
        });
        let torsion_nmm: f64 = moments
            .iter()
            .map(|[k, first, second]| second - first.powi(2) / k)
            .sum();
        for (axis, dir) in directions.into_iter().enumerate() {
            let m = &metrics[axis][layer_index];
            let [k, first, _] = moments[axis];
            let [force, moment] = cases[axis].nodal.iter().fold([0.0; 2], |mut sums, load| {
                if let LoadSource::SeismicAi(story) = load.source {
                    if layers[layer_index..].iter().any(|upper| upper.top == story) {
                        sums[0] += load.values[axis];
                        sums[1] +=
                            load.values[axis] * model.node(load.node).unwrap().coord[1 - axis];
                    }
                }
                sums
            });
            let offset_mm = (moment / force - first / k).abs();
            let expected = offset_mm * (k / torsion_nmm).sqrt();
            assert!(
                (m.re.as_ref().unwrap() - expected).abs() < 1e-12,
                "{dir:?} {m:?}, Re={expected}"
            );
            assert_eq!(m.re_ok, Some(expected <= 0.15), "{dir:?} {m:?}");
            assert!(m.fes().is_ok_and(|f| f >= 1.0), "{dir:?} {m:?}");
        }
    }
}

fn select_holding_points(app: &mut App) -> u32 {
    use sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose;
    let dir = app.core.scoped.pushover_view_dir;
    let bundle = app.core.scoped.results.as_mut().unwrap();
    let po = bundle.pushover_x.as_mut().unwrap();
    let selected_step = po.capacity_curve.last().unwrap().step;
    po.ds_evaluation = Some(
        po.evaluation_point(
            EvaluationPurpose::Ds,
            dir,
            selected_step,
            "終端確定stepを試験で明示採用".into(),
        )
        .unwrap(),
    );
    po.capacity_evaluation = Some(
        po.evaluation_point(
            EvaluationPurpose::HoldingCapacity,
            dir,
            selected_step,
            "終端確定stepを試験で明示採用".into(),
        )
        .unwrap(),
    );
    selected_step
}

#[test]
fn steel_portal_uniform_bracing_allows_evaluation_and_preserves_response_and_imported_rc_checks() {
    use sepika_design_jp::steel::limits::SteelLimitCriteria;
    let mut app = prepared_steel_portal(true);
    app.run_static_all();
    assert_no_error(&app, "鋼構造サンプルの静的解析");
    app.run_eigen(app.core.analysis_cfg.n_modes);
    assert_no_error(&app, "鋼構造サンプルの固有値解析");
    app.run_pushover();
    assert_no_error(&app, "増分解析");
    let po = app
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .pushover_x
        .as_ref()
        .unwrap();
    let last = po.capacity_curve.last().unwrap();
    println!(
        "holding terminal step={}, termination={:?}",
        last.step, po.termination
    );

    use sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose;
    for purpose in [EvaluationPurpose::Ds, EvaluationPurpose::HoldingCapacity] {
        for (step, reason) in [(1, "水平加力の初回"), (last.step, "終端確定step")] {
            let point = po
                .evaluation_point(purpose, SeismicDir::X, step, reason.into())
                .expect("採用候補の確定応答");
            let response = sepika_design_jp::secondary::holding_capacity::confirmed_response(
                po, &point, purpose,
            )
            .expect("均等配置で補剛された分布荷重区間の鋼梁の設計採用点");
            assert_eq!(response.step, step);
        }
    }
    let warning = sepika_app::summary::first_short_shear_span_warning(po)
        .expect("途中のステップで短いシアスパンを警告");
    assert!(warning.contains("step 2 部材ID 11 i端"), "{warning}");
    assert!(warning.contains("過大評価"), "{warning}");
    assert!(sepika_app::summary::steel_member_limit_rows(po, Some(2))
        .iter()
        .any(|(label, value)| label.contains("部材ID 11") && value.contains("式(3.6.1)")));
    assert!(po.steel_limit_checks.iter().any(|event| {
        event.check.kind == sepika_solver::nonlinear::pushover::SteelLimitKind::BeamBracedByLayout
            && event.check.ratio.is_none()
            && event.check.detail.contains("作用高さ")
            && !event.check.prevents_design_adoption()
    }));
    assert!(po.ds_evaluation.is_none());
    assert_eq!(po.capacity_evaluation.as_ref().unwrap().step, last.step);
    let confirmed = po.confirmed_history.as_ref().unwrap().last().unwrap();
    assert_eq!(confirmed.step, last.step);
    let forces = confirmed
        .cuts
        .iter()
        .map(|cut| cut.evaluate().unwrap())
        .collect::<Vec<_>>();
    let metrics = story_metrics(&app, SeismicDir::X);
    let qud = required_story_shear(&app);
    // h=14m、S造高さ比1よりT=.42s、地盤IIのRt=1。独立手計算のQud。
    let expected_qud = [
        278_488.0739614658,
        239_747.96841710428,
        185_103.76674667903,
        111_996.66208577435,
    ];
    for (actual, expected) in qud.iter().zip(expected_qud) {
        assert!((actual - expected).abs() < 1e-7, "Qud={actual}");
    }
    assert_eq!(forces.len(), 4);
    for (force, metric) in forces.iter().zip(&metrics) {
        assert!(force.qu_n > 0.0 && force.qu_n.is_finite());
        assert!(force.residual_n.abs() <= force.tolerance_n);
        assert!(metric.fes().unwrap() >= 1.0);
    }
    let response_scalars = forces
        .iter()
        .zip(&metrics)
        .enumerate()
        .map(|(i, (force, metric))| {
            format!(
                "story[{i}].shear={}\nstory[{i}].Fes={}",
                sig4(force.qu_n),
                sig4(metric.fes().unwrap())
            )
        })
        .collect::<Vec<_>>()
        .join("\n");
    let reason = app.compute_holding_capacity().err().expect("設計採用不可");
    assert!(reason.contains("Ds判定用の評価点を明示"), "{reason}");
    assert!(app.core.scoped.holding_capacity_source.is_none());
    let mut app = analyzed();
    analyze_ultimate_gravity(&mut app);
    let ultimate = app
        .compute_ultimate_checks()
        .expect("終局検定の対象部材と理由を取得できるはず");
    assert_eq!(
        ultimate
            .iter()
            .map(|check| check.elem.0)
            .collect::<Vec<_>>(),
        [40, 41, 48, 49, 56, 57, 66, 67, 76, 77, 78, 91, 92, 93, 103, 104, 105]
    );
    let combination = app.core.model.ultimate_gravity_combination.unwrap();
    app.run_combination(combination);
    assert_no_error(&app, "終局検定用の架構用長期重力組合せ");
    let forces = &app.current_static().unwrap().member_forces;
    for check in &ultimate {
        let model = &app.core.model;
        let beam = model.element(check.elem).unwrap();
        assert_eq!(beam.end_cond, [EndCondition::Fixed; 2]);
        for &node in &beam.nodes {
            assert_eq!(model.node(node).unwrap().restraint, Dof6Mask::PINNED);
            assert!(model.elements.iter().any(|column| {
                column.nodes.contains(&node)
                    && model
                        .element_section(column)
                        .and_then(|section| section.frame_use)
                        == Some(FrameSectionUse::Column)
            }));
        }
        let at = &forces
            .iter()
            .find(|(id, _)| *id == check.elem)
            .unwrap()
            .1
            .at;
        let (_, center) = at.iter().find(|(xi, _)| *xi == 0.5).unwrap();
        let (_, end_j) = at.iter().find(|(xi, _)| *xi == 1.0).unwrap();
        assert!(
            center[5] > 1e6 && end_j[5] < -1e6,
            "部材 {} の Mz [N·mm] 中央={} j端={}",
            check.elem.0,
            center[5],
            end_j[5]
        );
        let reason = check.unchecked_reason.as_deref().unwrap();
        assert!(
            reason.starts_with("ultimate_beam_hinge_support_unverified: i端"),
            "{reason}"
        );
        assert!(reason.contains("ultimate_beam_mz_mixed_signs:"), "{reason}");
        assert!(
            reason.contains("正負地震荷重ごとの梁端の曲げ降伏状態")
                && reason.contains("検定断面の採用主筋・鉄筋応力度"),
            "{reason}"
        );
        assert!(check.beam_bond.is_none());
        assert!(
            reason.contains(&format!("member={} ", check.elem.0)),
            "{reason}"
        );
        assert!(!check.ok);
        assert!(check.mu.is_nan() && check.qsu.is_nan() && check.bond_stress.is_none());
        assert!(check.qmu.is_nan() && check.shear_margin.is_nan() && check.bond_margin.is_nan());
    }
    insta::assert_snapshot!(
        "four_story_steel_portal_unadopted_response",
        response_scalars
    );
}

#[test]
fn pushover_reaches_target_and_matches_public_job() {
    let input = steel_portal_input(true);
    let direct_model = prepare_public(&input);
    let mut app = prepare_steel_portal(input);
    app.run_pushover();
    assert_no_error(&app, "増分解析");

    let push = app
        .core
        .scoped
        .results
        .as_ref()
        .expect("解析結果")
        .pushover_x
        .as_ref()
        .expect("増分解析の結果");
    let direct =
        sepika_job::compute::compute_pushover(direct_model, app.core.analysis_cfg).unwrap();
    assert_eq!(push.qu, direct.qu);
    assert_eq!(push.termination, direct.termination);
    assert_eq!(push.steps.len(), direct.steps.len());
    for (gui, public) in push.steps.iter().zip(&direct.steps) {
        assert_eq!(gui.load_factor, public.load_factor);
        assert_eq!(gui.top_disp, public.top_disp);
        assert_eq!(gui.base_shear, public.base_shear);
    }

    assert!(
        push.steps.len() > 1,
        "確定ステップが 1 つ以下（即座に発散）"
    );
    assert!(!push.capacity_curve.is_empty(), "性能曲線が空");
    assert!(
        push.qu > 0.0 && push.qu.is_finite(),
        "解析経過の最大ベースシアが異常: {}",
        push.qu
    );

    assert_eq!(
        push.termination,
        sepika_solver::nonlinear::pushover::PushoverTermination::TargetReached
    );
    let run = push.wall_run.as_ref().unwrap();
    assert!(run.gravity_applied);
    assert!(!run.gravity_terms.is_empty());
    assert_eq!(push.steps[0].load_factor, 0.0);
    println!(
        "PO termination={:?}, terminal_step={}, gravity_applied={}, gravity_terms={:?}, gravity_load_factor={}",
        push.termination,
        push.capacity_curve.last().unwrap().step,
        run.gravity_applied,
        run.gravity_terms,
        push.steps[0].load_factor
    );
    assert_steel_portal_gravity_and_panel_loads(&app, push);

    let roof: Vec<f64> = push.capacity_curve.iter().map(|c| c.roof_disp).collect();
    assert!(
        roof.windows(2).all(|w| w[1] >= w[0]),
        "性能曲線の屋根変位が単調増加でない: {roof:?}"
    );

    let last = push.capacity_curve.last().expect("最終ステップ");
    // この4層架構の階高は全層3500 mm、目標は1/150 rad。
    let target_mm = 3500.0 / 150.0;
    for point in &push.capacity_curve {
        assert!(point.story_drift.iter().all(|d| d.abs() <= target_mm));
    }
    let peak_mm = last.story_drift.iter().map(|d| d.abs()).fold(0.0, f64::max);
    assert!(peak_mm >= 0.9999 * target_mm, "{peak_mm} mm");
    assert_eq!(
        push.target_qu_step(&app.core.model).unwrap(),
        Some(last.step)
    );
    assert!(
        (last.base_shear - push.qu).abs() <= push.qu.abs() * 1e-9,
        "最終ステップのベースシア {} が解析経過の最大ベースシア {} と一致しない",
        last.base_shear,
        push.qu
    );
    assert_eq!(last.story_shear.len(), 4, "4層の層せん断");
    assert!(
        (last.story_shear[0] - last.base_shear).abs() <= last.base_shear.abs() * 1e-9,
        "最下層のせん断力がベースシアと一致しない: {:?}",
        last.story_shear
    );
    assert!(
        last.story_shear.windows(2).all(|w| w[0] >= w[1]),
        "層せん断力が上階ほど小さくない: {:?}",
        last.story_shear
    );
    assert!(
        !push.member_response.is_empty(),
        "最終確定ステップの部材別応答が空"
    );
    insta::assert_snapshot!(
        "four_story_steel_portal_pushover",
        format!(
            "steps={}\nmax_base_shear={}\nmechanism={:?}\nhinges={}",
            push.steps.len(),
            sig4(push.qu),
            push.mechanism,
            push.hinges.len(),
        )
    );
}

fn assert_steel_portal_gravity_and_panel_loads(
    app: &App,
    push: &sepika_solver::nonlinear::pushover::PushoverResult,
) {
    use sepika_core::model::{AnalysisKind, MemberLoadKind};
    use sepika_element::behavior::{Ctx, LocalVec};
    use sepika_element::factory::{build_nonlinear_behavior, StrengthBasis};
    let model = &app.core.model;
    let mut panel_model = model.clone();
    panel_model.panel_zone = sepika_core::model::PanelZoneMode::Model;
    sepika_element::springs::panel_gen::apply_auto_panel_zones(&mut panel_model).unwrap();
    let initial = push.confirmed_history.as_ref().unwrap().first().unwrap();
    let terms = sepika_design_jp::design_load::ultimate_gravity_terms(model).unwrap();
    for id in [2, 5, 8, 11] {
        let element = panel_model.element(sepika_core::ids::ElemId(id)).unwrap();
        let beam = sepika_element::frame::beam::BeamElement::new(element, &panel_model);
        let mut loads = Vec::new();
        let mut w_n_per_mm = 0.0;
        for &(case, factor) in &terms {
            for load in model
                .load_cases
                .iter()
                .find(|lc| lc.id == case)
                .unwrap()
                .member
                .iter()
                .filter(|load| load.elem == element.id)
            {
                let MemberLoadKind::Distributed { a, b, w1, w2 } = load.kind else {
                    panic!("全長等分布荷重の対照")
                };
                assert_eq!((a, b), (0.0, beam.length));
                assert_eq!(w1, w2);
                assert_eq!(load.dir, [0.0, 0.0, -1.0]);
                assert_eq!(factor, 1.0);
                w_n_per_mm -= w1;
                loads.push(load.clone());
            }
        }
        let expected_shear_n = -w_n_per_mm * beam.length / 2.0;
        let recorded = initial
            .members
            .iter()
            .find(|member| member.elem == element.id)
            .unwrap();
        assert!((recorded.shear_strong - expected_shear_n).abs() < 1e-6);
        let li_mm = beam.rigid.rigid_length_i();
        let lj_mm = beam.rigid.rigid_length_j();
        assert_eq!(li_mm, lj_mm);
        let flex_mm = beam.length - li_mm - lj_mm;
        // 全長等分布の可撓部固定端曲げは wL²/12。両剛域の荷重は腕長で節点へ移す。
        let q_moment_nmm =
            w_n_per_mm * (flex_mm.powi(2) / 12.0 + li_mm * flex_mm / 2.0 + li_mm.powi(2) / 2.0);
        let mut local = [0.0; 12];
        local[1] = -expected_shear_n;
        local[7] = -expected_shear_n;
        local[5] = q_moment_nmm;
        local[11] = -q_moment_nmm;
        let expected = beam.axis.rotate_to_global(&local).map(|load| -load);
        let mut behavior = build_nonlinear_behavior(
            element,
            &panel_model,
            StrengthBasis::MaterialStrength,
            AnalysisKind::Incremental,
            None,
        );
        assert_eq!(behavior.n_dof(), 16);
        let zero = LocalVec {
            data: smallvec::smallvec![0.0; 16],
        };
        behavior
            .update_state_with_member_loads(
                &zero,
                &loads,
                false,
                &Ctx {
                    model: &panel_model,
                },
            )
            .unwrap();
        let response = behavior.state_frame_load_response().unwrap().unwrap();
        for (actual, expected) in response.nodal_residual.data[..12].iter().zip(expected) {
            assert!((actual - expected).abs() < 1e-7 * expected.abs().max(1.0));
        }
        for end in 0..2 {
            for axis in 0..2 {
                let expected_panel = -0.5 * expected[end * 6 + 3 + axis];
                let actual = response.nodal_residual.data[12 + 2 * end + axis];
                assert!((actual - expected_panel).abs() < 1e-7 * expected_panel.abs().max(1.0));
            }
        }
    }
    for step in push.confirmed_history.as_ref().unwrap().iter().skip(1) {
        for cut in &step.cuts {
            let evaluated = cut.evaluate().unwrap();
            assert!(evaluated.residual_n.abs() <= evaluated.tolerance_n);
        }
    }
}

#[test]
fn time_history_linear_runs() {
    let mut app = prepared();
    app.core.analysis_cfg.th_dir = ThDir::X;
    app.core.analysis_cfg.th_nonlinear = false;
    app.run_time_history_sample();
    assert_no_error(&app, "線形時刻歴応答解析");

    let th = app
        .core
        .scoped
        .results
        .as_ref()
        .expect("解析結果")
        .time_history
        .as_ref()
        .expect("時刻歴の結果");

    let expected_frames =
        (app.core.analysis_cfg.th_duration / app.core.analysis_cfg.th_dt).round() as usize + 1;
    assert_eq!(th.time.len(), expected_frames, "時刻ステップ数");
    assert!(!th.nonlinear, "線形として記録される");
    assert_eq!(
        th.peak_disp.len(),
        app.core.model.nodes.len(),
        "ピーク変位が全節点分ない"
    );
    assert!(
        th.peak_disp.iter().flatten().all(|v| v.is_finite()),
        "ピーク変位に非有限値がある（発散）"
    );
    assert!(
        th.peak_disp.iter().any(|d| d[0].abs() > 1e-6),
        "X 加振なのに X 方向の応答がゼロ"
    );
    assert_eq!(th.story_drift_angle.len(), 4, "層間変形角の層数");
    assert!(
        th.story_drift_angle
            .iter()
            .all(|a| a.is_finite() && *a > 0.0),
        "層間変形角が異常: {:?}",
        th.story_drift_angle
    );
}

#[test]
fn time_history_nonlinear_long_duration_has_no_false_non_convergence() {
    let mut app = prepared_steel_portal(false);
    app.core.analysis_cfg.th_dir = ThDir::X;
    app.core.analysis_cfg.th_nonlinear = true;
    app.core.analysis_cfg.th_apply_long_term = false;
    app.core.analysis_cfg.th_duration = 120.0;
    // 既定の刻みでは12000ステップとなるため、長時間の減衰検証は0.05秒刻みで行う。
    app.core.analysis_cfg.th_dt = 0.05;
    app.run_time_history_sample();
    assert_no_error(&app, "非線形時刻歴応答解析（120 秒）");

    let th = app
        .core
        .scoped
        .results
        .as_ref()
        .expect("解析結果")
        .time_history
        .as_ref()
        .expect("時刻歴の結果");
    assert!(th.nonlinear);
    assert!(!th.applied_long_term);
    assert!((th.time.last().unwrap() - 120.0).abs() < 1e-9);
    assert!(th.peak_disp.iter().flatten().any(|v| v.abs() > 0.0));
    assert_eq!(th.non_converged_steps, 0);
    assert!(
        th.peak_disp.iter().flatten().all(|v| v.is_finite()),
        "ピーク変位に非有限値がある"
    );
}

#[test]
fn rectangular_rc_time_history_converges_as_ground_motion_decays() {
    let mut app = prepared_rectangular_rc_portal_with_beam_cover(50.0);
    app.core.analysis_cfg.th_dir = ThDir::X;
    app.core.analysis_cfg.th_nonlinear = true;
    app.core.analysis_cfg.th_apply_long_term = false;
    app.core.analysis_cfg.th_duration = 120.0;
    app.core.analysis_cfg.th_dt = 0.05;
    // NewRCの圧縮強度時ひずみを超えると加振初期に解析が止まり、入力加速度が小さい時間帯を検証できない。
    app.core.analysis_cfg.th_amp = 7500.0;
    app.core.analysis_cfg.th_period = 1.0;
    app.run_time_history_sample();
    assert_no_error(&app, "RC矩形架構の非線形時刻歴応答解析");
    let th = app
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .time_history
        .as_ref()
        .unwrap();
    assert!(th.nonlinear);
    assert!(!th.applied_long_term);
    assert_eq!(th.time.len(), 2401);
    assert!((th.time.last().unwrap() - 120.0).abs() < 1e-9);
    assert_eq!(th.non_converged_steps, 0);
    assert!(th.peak_disp.iter().flatten().all(|v| v.is_finite()));
    assert!(th.peak_disp.iter().flatten().any(|v| v.abs() > 0.0));
}

#[test]
fn time_history_nonlinear_runs() {
    let mut input = steel_portal_input(false);
    input.core.analysis_cfg.th_dir = ThDir::X;
    input.core.analysis_cfg.th_nonlinear = true;
    let direct_model = prepare_public(&input);
    let mut app = prepare_steel_portal(input);
    app.run_time_history_sample();
    assert_no_error(&app, "非線形時刻歴応答解析");

    let th = app
        .core
        .scoped
        .results
        .as_ref()
        .expect("解析結果")
        .time_history
        .as_ref()
        .expect("時刻歴の結果");
    let mut linear_cfg = app.core.analysis_cfg;
    linear_cfg.th_nonlinear = false;
    let wave = sepika_job::sample_ground_motion(&linear_cfg).unwrap();
    let linear =
        sepika_job::compute::compute_time_history(direct_model.clone(), linear_cfg, wave.clone())
            .unwrap();
    let direct =
        sepika_job::compute::compute_time_history(direct_model, app.core.analysis_cfg, wave)
            .unwrap();
    let peak = |disp: &[[f64; 6]]| disp.iter().map(|d| d[0].abs()).fold(0.0, f64::max);
    let ux = peak(&th.peak_disp);
    let linear_ux = peak(&linear.peak_disp);
    eprintln!("鉄骨門形架構の最大水平変位 [mm] 線形 {linear_ux:e} 非線形 {ux:e}");
    assert!((ux - linear_ux).abs() < 1e-6 * linear_ux);
    assert_eq!(th.peak_disp, direct.peak_disp);
    assert_eq!(th.time, direct.time);
    assert_eq!(th.non_converged_steps, direct.non_converged_steps);
    assert_eq!(
        th.non_converged_steps, 0,
        "既存鋼門型の全時刻ステップが収束する"
    );
    println!(
        "TH non_converged_steps={}, gravity_applied={}, frames={}, peak_ux={:.16e}",
        th.non_converged_steps,
        th.applied_long_term,
        th.time.len(),
        th.peak_disp.iter().map(|d| d[0].abs()).fold(0.0, f64::max)
    );
    assert!(th.nonlinear, "非線形として記録される");
    assert!(
        th.applied_long_term,
        "既定の長期荷重初期化が解析まで反映される"
    );
    assert!(
        th.peak_disp.iter().flatten().all(|v| v.is_finite()),
        "ピーク変位に非有限値がある（発散）"
    );
    insta::assert_snapshot!(
        "steel_portal_nonlinear_time_history",
        format!(
            "frames={}\npeak_ux={}\ndrift_angle={}",
            th.time.len(),
            sig4(th.peak_disp.iter().map(|d| d[0].abs()).fold(0.0, f64::max)),
            sig4(th.story_drift_angle[0]),
        )
    );
}

#[test]
fn ovika_roundtrip_preserves_model_and_results() {
    let mut app = analyzed();
    assert!(app.prepared_frame_analysis().is_ok());
    app.run_design_check();
    clear_error(&mut app);
    app.core.analysis_cfg.th_damping = 0.037;
    app.core.analysis_cfg.th_damping_model = ThDampingModel::Rayleigh;
    app.core.analysis_cfg.n_modes = 5;

    let path = test_tmp().join("full_model_roundtrip.ovika");
    app.save_project_to(path.clone());
    assert_no_error(&app, "プロジェクト保存");

    let contents = sepika_io::ovika::load_ovika(&path).unwrap();
    contents.model.validate().unwrap();
    assert!(app.core.model.eq_ignoring_dofmap(&contents.model));
    for bytes in [
        contents.preparation.as_ref().unwrap(),
        contents.results.as_ref().unwrap(),
        contents.analysis_settings.as_ref().unwrap(),
    ] {
        let fields: std::collections::BTreeMap<String, serde::de::IgnoredAny> =
            rmp_serde::from_slice(bytes).unwrap();
        assert!(!fields.is_empty(), "任意 payload のトップレベルは map");
    }
    #[derive(serde::Deserialize)]
    struct ReorderedPreparation {
        diag_warnings: usize,
        #[serde(default)]
        added_field: bool,
        computed_at: std::time::SystemTime,
    }
    let prep: ReorderedPreparation =
        rmp_serde::from_slice(contents.preparation.as_ref().unwrap()).unwrap();
    let original_prep = app.core.scoped.preparation.as_ref().unwrap();
    assert_eq!(prep.computed_at, original_prep.computed_at);
    assert_eq!(prep.diag_warnings, original_prep.diag_warnings);
    assert!(!prep.added_field);

    #[derive(serde::Deserialize)]
    struct ReorderedResults {
        last_run: Option<std::time::SystemTime>,
        #[serde(default)]
        added_field: bool,
        bundle: sepika_app::app::ResultsBundle,
    }
    let results: ReorderedResults =
        rmp_serde::from_slice(contents.results.as_ref().unwrap()).unwrap();
    assert_eq!(results.last_run, app.core.scoped.staleness.last_run);
    assert!(!results.added_field);
    assert_eq!(
        rmp_serde::to_vec_named(&results.bundle).unwrap(),
        rmp_serde::to_vec_named(app.core.scoped.results.as_ref().unwrap()).unwrap()
    );

    #[derive(serde::Deserialize)]
    struct ReorderedSettings {
        wave_name: Option<String>,
        #[serde(default)]
        added_field: bool,
        cfg: ReorderedConfig,
    }
    #[derive(serde::Deserialize)]
    struct ReorderedConfig {
        th_damping: f64,
        n_modes: usize,
    }
    let settings: ReorderedSettings =
        rmp_serde::from_slice(contents.analysis_settings.as_ref().unwrap()).unwrap();
    assert_eq!(settings.wave_name, app.core.scoped.wave_library_selection);
    assert_eq!(settings.cfg.th_damping, app.core.analysis_cfg.th_damping);
    assert_eq!(settings.cfg.n_modes, app.core.analysis_cfg.n_modes);
    assert!(!settings.added_field);

    let mut reopened = App::default();
    reopened.core.analysis_cfg.threads = 1;
    reopened.open_project_from(path.clone());
    assert_no_error(&reopened, "プロジェクト読込");
    assert_eq!(
        reopened.prepared_frame_analysis().err(),
        Some("現在の入力で準備計算を実行してください。")
    );

    reopened.core.model.validate().unwrap();
    assert!(app.core.model.eq_ignoring_dofmap(&reopened.core.model));
    assert_eq!(
        rmp_serde::to_vec_named(reopened.core.scoped.results.as_ref().unwrap()).unwrap(),
        rmp_serde::to_vec_named(&results.bundle).unwrap()
    );
    assert_eq!(
        rmp_serde::to_vec_named(reopened.core.scoped.preparation.as_ref().unwrap()).unwrap(),
        rmp_serde::to_vec_named(original_prep).unwrap()
    );
    assert_eq!(
        rmp_serde::to_vec_named(&reopened.core.analysis_cfg).unwrap(),
        rmp_serde::to_vec_named(&app.core.analysis_cfg).unwrap()
    );

    assert_eq!(
        reopened.core.model.nodes.len(),
        app.core.model.nodes.len(),
        "節点数"
    );
    assert_eq!(
        reopened.core.model.elements.len(),
        app.core.model.elements.len(),
        "要素数"
    );
    assert_eq!(
        reopened.core.model.beams().count(),
        app.core.model.beams().count(),
        "二次部材数"
    );
    assert_eq!(
        reopened.core.model.floor_regions.len(),
        app.core.model.floor_regions.len(),
        "スラブ数"
    );
    assert_eq!(
        reopened.core.model.stories.len(),
        app.core.model.stories.len(),
        "階数"
    );

    let after = reopened
        .core
        .scoped
        .results
        .as_ref()
        .expect("読込後に結果が復元されるはず");
    assert!(after.modal.is_some(), "固有値解析の結果が復元される");

    std::fs::remove_file(&path).ok();
}

#[test]
fn ovika_reads_defaulted_settings_fields() {
    #[derive(serde::Serialize)]
    struct SettingsWithoutLumpedSelection {
        wave_sha256: Option<String>,
        wave_name: Option<String>,
        cfg: sepika_job::settings::AnalysisSettings,
    }
    let mut app = imported();
    app.core.analysis_cfg.th_damping = 0.043;
    let bytes = rmp_serde::to_vec_named(&SettingsWithoutLumpedSelection {
        wave_sha256: None,
        wave_name: None,
        cfg: app.core.analysis_cfg,
    })
    .unwrap();
    let settings: sepika_app::app::SavedAnalysisSettings = rmp_serde::from_slice(&bytes).unwrap();
    assert!(settings.lumped_wave_name.is_none());
    assert!(settings.lumped_wave_sha256.is_none());
    let path = test_tmp().join("defaulted_settings.ovika");
    sepika_io::ovika::save_ovika(
        &path,
        &app.core.model,
        sepika_io::ovika::OvikaExtras {
            analysis_settings: Some(&bytes),
            ..Default::default()
        },
    )
    .unwrap();
    let mut reopened = App::default();
    reopened.open_project_from(path.clone());
    assert_no_error(&reopened, "default フィールドを持つ設定の復元");
    assert_eq!(reopened.core.analysis_cfg.th_damping, 0.043);
    std::fs::remove_file(path).unwrap();
}

#[test]
fn ovika_corrupt_optional_payloads_report_notices() {
    let app = imported();
    let path = test_tmp().join("corrupt_optional.ovika");
    let corrupt = [0xc1];
    sepika_io::ovika::save_ovika(
        &path,
        &app.core.model,
        sepika_io::ovika::OvikaExtras {
            preparation: Some(&corrupt),
            results: Some(&corrupt),
            analysis_settings: Some(&corrupt),
        },
    )
    .unwrap();
    let mut reopened = App::default();
    let damping = reopened.core.analysis_cfg.th_damping;
    reopened.open_project_from(path.clone());
    assert_no_error(&reopened, "破損した任意 payload はモデル読込を妨げない");
    assert!(reopened.core.scoped.preparation.is_none());
    assert!(reopened.core.scoped.results.is_none());
    assert_eq!(reopened.core.analysis_cfg.th_damping, damping);
    for label in ["準備計算の結果", "解析結果", "解析設定"] {
        assert!(reopened
            .core
            .log
            .entries
            .iter()
            .any(|e| e.message.contains(label) && e.message.contains("読み込めませんでした")));
    }
    std::fs::remove_file(path).unwrap();
}

#[test]
fn ovika_save_refuses_missing_use_and_keeps_previous_project() {
    let mut app = imported();
    let path = test_tmp().join("invalid_restored_model.ovika");
    app.save_project_to(path.clone());
    assert_no_error(&app, "最初の保存");
    let original_file = std::fs::read(&path).unwrap();
    let section_id = app
        .core
        .model
        .elements
        .iter()
        .filter(|element| matches!(element.kind, ElementKind::Beam))
        .filter_map(|element| element.section)
        .find(|id| {
            app.core
                .model
                .section(*id)
                .is_some_and(|section| section.rc_frame_use().is_none())
        })
        .expect("主架構に割り当てた非RC断面");
    app.core.model.sections[section_id.index()].frame_use = None;
    assert!(app
        .core
        .model
        .validate()
        .unwrap_err()
        .to_string()
        .contains("登録断面の用途が未指定"));
    app.save_project_to(path.clone());
    assert!(app
        .core
        .scoped
        .last_error
        .as_ref()
        .unwrap()
        .contains("用途"));
    assert_eq!(std::fs::read(&path).unwrap(), original_file);
    std::fs::remove_file(path).unwrap();
}

#[test]
fn native_roundtrip_preserves_placements_and_is_reanalyzable() {
    let mut app = imported();
    let path = test_tmp().join("full_model_roundtrip.ovika");
    app.save_project_to(path.clone());
    assert_no_error(&app, "OVIKA保存");

    let mut reimported = App::default();
    reimported.open_project_from(path.clone());
    assert_no_error(&reimported, "OVIKA読込");
    assert_eq!(
        reimported.core.model.nodes.len(),
        app.core.model.nodes.len(),
        "往復で節点数が変わる"
    );
    assert_eq!(
        reimported.core.model.elements.len(),
        app.core.model.elements.len(),
        "往復で要素数が変わる"
    );
    assert_eq!(
        reimported.core.model.beams().count(),
        app.core.model.beams().count(),
        "往復で二次部材数が変わる"
    );
    assert_eq!(
        reimported.core.model.floor_regions.len(),
        app.core.model.floor_regions.len(),
        "往復でスラブ数が変わる"
    );
    assert_eq!(
        app.core.model.floor_regions.len(),
        26,
        "床領域を細分化せず保持する"
    );

    for (original, reread) in app
        .core
        .model
        .elements
        .iter()
        .zip(&reimported.core.model.elements)
    {
        assert_eq!(reread.end_offsets_mm, original.end_offsets_mm);
        let expected = app
            .core
            .model
            .beam_placement(sepika_core::model::SupportMemberId::Primary(original.id))
            .unwrap();
        let actual = reimported
            .core
            .model
            .beam_placement(sepika_core::model::SupportMemberId::Primary(reread.id))
            .unwrap();
        assert_eq!(actual.actual_ends, expected.actual_ends);
    }
    for (original, reread) in app.core.model.beams().zip(reimported.core.model.beams()) {
        assert_eq!(reread.end_offsets_mm, original.end_offsets_mm);
    }
    reimported.run_preparation();
    assert_eq!(
        reimported.core.model.floor_regions.len(),
        26,
        "準備計算で 26 のまま"
    );
    assert_no_error(&reimported, "往復後の準備計算");
    reimported.run_static_all();
    assert_no_error(&reimported, "往復後の静的解析");

    std::fs::remove_file(&path).ok();
}

#[test]
fn beam_design_checks_cover_imported_secondary_members() {
    let mut app = analyzed();
    app.run_design_check();
    assert_no_error(&app, "断面検定");

    let results = app.core.scoped.results.as_ref().expect("解析結果");
    let n_beams = app.core.model.beams().count();
    assert!(
        !results.beam_checks.is_empty(),
        "小梁 {n_beams} 本が 1 件も検定されていない"
    );

    let mut checked = 0;
    let mut checked_on_same_level = 0;
    for (slab_id, target, jr) in &results.beam_checks {
        let sepika_design_jp::floor::BeamCheckTarget::SecondaryBeam { member } = target else {
            continue;
        };
        checked += 1;
        if jr.bolts.is_none() {
            continue;
        }
        let sm = app.core.model.secondary_member(*member).expect("小梁");
        let z_beam = app
            .core
            .model
            .secondary_member_end_points(sm)
            .map(|(a, b)| (a[2] + b[2]) / 2.0)
            .unwrap_or(0.0);
        let Some(sid) = slab_id else {
            continue;
        };
        let slab = app
            .core
            .model
            .slabs
            .iter()
            .find(|s| s.id == *sid)
            .expect("検定結果の床板が実在する");
        let z_slab = slab.level(&app.core.model).expect("床板のレベル");
        assert!(
            (z_slab - z_beam).abs() <= 1.0,
            "小梁 {}（Z={z_beam}）が別レベルのスラブ {:?}（Z={z_slab}）で検定されている",
            member.0,
            slab_id
        );
        checked_on_same_level += 1;
    }
    assert_eq!(
        checked, n_beams,
        "取り込んだ小梁がすべて検定されていない（{checked}/{n_beams}）"
    );
    assert!(
        checked_on_same_level > 0,
        "曲げ・たわみ算定済みの小梁と床板を照合する"
    );
}

#[test]
fn floor_regions_and_slabs_are_consistent() {
    use sepika_core::region_gen::scan_region_boundaries;
    use std::collections::BTreeMap;

    let app = imported();
    let scan = scan_region_boundaries(&app.core.model);
    assert_eq!(scan.unclosed, 0, "閉じない面走査はない");
    assert!(
        scan.crossings.is_empty(),
        "節点を共有せずに交差する大梁がある: {:?}",
        scan.crossings
    );

    let mut per_level: BTreeMap<i64, (usize, f64)> = BTreeMap::new();
    for b in &scan.boundaries {
        let e = per_level.entry(b.level.round() as i64).or_insert((0, 0.0));
        e.0 += 1;
        e.1 += b.area(&app.core.model);
    }
    let counts: Vec<(i64, usize)> = per_level.iter().map(|(z, (n, _))| (*z, *n)).collect();
    assert_eq!(
        counts,
        vec![(200, 6), (4700, 6), (8700, 6), (12700, 7), (16500, 1)],
        "レベル別の床領域数（Euler の公式による検算値と一致すること）"
    );
    assert_eq!(scan.boundaries.len(), 26, "床領域総数");
    assert_eq!(
        app.core.model.floor_regions.len(),
        scan.boundaries.len(),
        "取り込み後の床領域数は床領域数 26"
    );

    let mut slab_area: BTreeMap<i64, f64> = BTreeMap::new();
    for s in &app.core.model.slabs {
        let Some(coords) = s.boundary_coords(&app.core.model) else {
            continue;
        };
        if coords.len() < 3 {
            continue;
        }
        *slab_area.entry(coords[0][2].round() as i64).or_default() +=
            sepika_core::geom::polygon::area_xy(&coords);
    }
    for (z, (_, area)) in &per_level {
        let s = slab_area.get(z).copied().unwrap_or(0.0);
        assert!(
            (area - s).abs() / s < 1e-6,
            "Z={z}: 床領域の面積 {area} と床板面積 {s} が一致しない"
        );
    }

    let mut by_region: BTreeMap<usize, Vec<usize>> = BTreeMap::new();
    let mut unassigned = Vec::new();
    for (si, slab) in app.core.model.slabs.iter().enumerate() {
        let Some(coords) = slab.boundary_coords(&app.core.model) else {
            continue;
        };
        if coords.len() < 3 {
            continue;
        }
        let n = coords.len() as f64;
        let centroid = [
            coords.iter().map(|p| p[0]).sum::<f64>() / n,
            coords.iter().map(|p| p[1]).sum::<f64>() / n,
        ];
        let z = coords[0][2];
        match scan
            .boundaries
            .iter()
            .position(|b| b.is_same_level(z) && b.contains(&app.core.model, centroid))
        {
            Some(bi) => by_region.entry(bi).or_default().push(si),
            None => unassigned.push(si),
        }
    }
    assert!(
        unassigned.is_empty(),
        "どの床領域にも収まらない床板: {unassigned:?}"
    );
    assert_eq!(
        by_region.len(),
        scan.boundaries.len(),
        "床板を持たない床領域はない"
    );
}

#[test]
fn region_gen_finds_wall_bounded_regions() {
    use sepika_core::region_gen::scan_wall_region_boundaries;
    use std::collections::HashSet;

    let app = imported();
    let scan = scan_wall_region_boundaries(&app.core.model);
    assert_eq!(scan.unclosed, 0, "半辺の後続は一意に定まるはず");

    // 合計面積と境界数だけでは同じ構面の重複検出を見逃すため、節点集合の一意性も照合する。
    // この直交グリッドでは、正面積を持つ壁構面はX・Y方向に限られる。
    let mut seen: HashSet<Vec<u32>> = HashSet::new();
    for b in &scan.boundaries {
        let area = b.area(&app.core.model);
        assert!(area > 0.0, "境界の面積は必ず正: {area}");
        let axis_aligned = b.plane_direction[0].abs() < 1e-6 || b.plane_direction[1].abs() < 1e-6;
        assert!(
            axis_aligned,
            "直交グリッド建物のはずが斜め構面に正の面積を持つ境界がある（構造的に無意味な面の疑い）: {:?}",
            b.plane_direction
        );
        let mut nodes: Vec<u32> = b.boundary.iter().map(|n| n.0).collect();
        nodes.sort_unstable();
        assert!(
            seen.insert(nodes.clone()),
            "同じ節点集合を持つ境界が重複している（構面の重複統合ミスの疑い）: {nodes:?}"
        );
    }

    let total_area: f64 = scan
        .boundaries
        .iter()
        .map(|b| b.area(&app.core.model))
        .sum();
    assert_eq!(scan.boundaries.len(), 55, "壁側の鉛直構面の境界数");
    assert!(
        (total_area - 1_427_640_000.0).abs() / total_area < 1e-6,
        "境界の合計面積（ニューエルの公式） {total_area}"
    );
}

#[test]
fn rebuilding_wall_regions_matches_detected_boundaries() {
    let mut app = imported();
    sepika_core::wall_region_rebuild::rebuild_wall_regions(&mut app.core.model);
    assert_eq!(
        app.core.model.wall_regions.len(),
        55,
        "region_gen_finds_wall_bounded_regions と同じ件数のはず"
    );
    assert!(
        app.core
            .model
            .wall_regions
            .iter()
            .all(|r| r.wall_plate_ids.is_empty()),
        "本フィクスチャは壁版を持たないため、壁版の割当は 0 件のはず"
    );
    for (i, r) in app.core.model.wall_regions.iter().enumerate() {
        assert_eq!(r.id.0, i as u32, "id は配列添字と一致するはず");
    }
    assert!(
        app.core.model.validate().is_ok(),
        "{:?}",
        app.core.model.validate()
    );
}

#[test]
fn wall_regions_survive_save_reopen_reprepare() {
    let app = prepared();
    let before = app.core.model.wall_regions.clone();
    assert!(!before.is_empty(), "本フィクスチャは壁領域を持つはず");

    let path = test_tmp().join("wall_regions_reprepare_roundtrip.ovika");
    let mut app = app;
    app.save_project_to(path.clone());
    assert_no_error(&app, "プロジェクト保存");

    let mut reopened = App::default();
    reopened.core.analysis_cfg.threads = 1;
    reopened.open_project_from(path.clone());
    assert_no_error(&reopened, "プロジェクト読込");

    reopened.run_preparation();
    assert_no_error(&reopened, "再度の準備計算");

    assert_eq!(
        reopened.core.model.wall_regions, before,
        "保存→読込→再準備計算を経ても壁領域（ID・境界）は変わらないはず"
    );

    std::fs::remove_file(&path).ok();
}

fn assert_panel_505_fixture_geometry_and_states(app: &App) {
    use sepika_core::{model::FrameSectionUse, section_shape::SectionShape};
    use sepika_design_jp::CheckOutcome;
    let model = &app.core.model;
    let response = app.current_static().unwrap();
    let staggered = [13, 16, 19, 22, 25, 28, 31, 34, 37, 40, 44, 48];
    let unequal_ms_depth = [14, 17, 20, 23, 26, 29, 32, 35, 38, 41, 45, 49];
    let standard = [
        12, 14, 15, 17, 18, 20, 21, 23, 24, 26, 27, 29, 30, 32, 33, 35, 36, 38, 39, 41, 42, 43, 45,
        46, 47, 49, 50, 51, 52, 53,
    ];
    let mut panels: Vec<_> = model
        .elements
        .iter()
        .filter(|e| matches!(e.kind, ElementKind::PanelZone))
        .map(|e| e.nodes[0].0)
        .collect();
    panels.sort_unstable();
    assert_eq!(panels, standard);
    assert_eq!(model.elements.len(), 115 + 30);
    let checks: Vec<_> = app
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .joint_checks
        .iter()
        .collect();
    let mut skipped = Vec::new();
    let mut ms_depth_skipped = Vec::new();
    let mut combined = Vec::new();
    for check in &checks {
        if check.label == "パネルゾーン(S) 合成" {
            assert!(matches!(check.outcome, CheckOutcome::Checked(_)));
            combined.push(check.node.0);
        }
    }
    combined.sort_unstable();
    assert_eq!(
        combined,
        [12, 15, 18, 21, 24, 27, 30, 33, 36, 39, 42, 43, 46, 47, 50, 51, 52, 53]
    );
    for id in standard.into_iter().chain(staggered) {
        let pair: Vec<_> = checks
            .iter()
            .filter(|c| {
                c.node.0 == id
                    && matches!(
                        c.label.as_str(),
                        "パネルゾーン(S) 強軸" | "パネルゾーン(S) 弱軸"
                    )
            })
            .collect();
        let scope = checks
            .iter()
            .find(|c| c.node.0 == id && c.label == "仕口パネル（S） 適用範囲");
        let node = model.node(sepika_core::ids::NodeId(id)).unwrap();
        let mut flange_distances = [Vec::new(), Vec::new()];
        let mut columns = Vec::new();
        for member in model.elements.iter().filter(|e| e.nodes.contains(&node.id)) {
            let Some(section) = model.element_section(member) else {
                continue;
            };
            if section.frame_use == Some(FrameSectionUse::Column) {
                columns.push((member, section));
                assert_eq!(member.local_axis.ref_vector, [1.0, 0.0, 0.0]);
                let ends = member
                    .nodes
                    .iter()
                    .map(|n| model.node(*n).unwrap().coord)
                    .collect::<Vec<_>>();
                assert_eq!(ends[0][0..2], ends[1][0..2]);
            } else if section.frame_use == Some(FrameSectionUse::Girder) {
                let a = model.node(member.nodes[0]).unwrap().coord;
                let b = model.node(member.nodes[1]).unwrap().coord;
                assert_eq!(a[2], b[2]);
                let direction = if a[1] == b[1] {
                    0
                } else {
                    assert_eq!(a[0], b[0]);
                    1
                };
                let Some(SectionShape::SteelH {
                    height,
                    flange_thick,
                    ..
                }) = section.shape
                else {
                    panic!("節点{id}の鋼梁断面");
                };
                assert!(matches!(
                    (height, flange_thick),
                    (500.0, 16.0) | (700.0, 19.0)
                ));
                flange_distances[direction].push(height - flange_thick);
            }
        }
        for distances in &mut flange_distances {
            distances.sort_by(f64::total_cmp);
            distances.dedup();
        }
        assert_eq!(flange_distances[1], [484.0], "節点{id} Y面");
        assert_eq!(
            flange_distances[0],
            if staggered.contains(&id) {
                vec![484.0, 681.0]
            } else if unequal_ms_depth.contains(&id) {
                vec![681.0]
            } else {
                vec![484.0]
            },
            "節点{id} X面"
        );
        assert_eq!(
            app.current_static()
                .unwrap()
                .panel_moments
                .iter()
                .any(|(n, _)| *n == node.id),
            !staggered.contains(&id)
        );
        if columns.len() == 1 && staggered.contains(&id) {
            assert!(pair.is_empty(), "節点{id}");
            assert!(checks.iter().any(|check| check.node == node.id
                    && check.label.starts_with("パネルゾーン(S) 入力診断")
                    && matches!(&check.outcome, CheckOutcome::Skipped { reason } if reason.contains("段違い"))), "節点{id}の段違い診断");
            continue;
        }
        if columns.len() == 1 {
            assert!(pair.iter().any(|check|matches!(&check.outcome, CheckOutcome::Checked(r) if r.basis.contains("片側柱"))),"節点{id}");
        } else {
            assert_eq!(columns[0].1.shape, columns[1].1.shape, "節点{id}");
            assert_eq!(columns[0].1.area, columns[1].1.area, "節点{id}");
            assert_eq!(columns[0].1.material, columns[1].1.material, "節点{id}");
        }
        for (member, _) in columns {
            let start = model.node(member.nodes[0]).unwrap().coord[2];
            let end = model.node(member.nodes[1]).unwrap().coord[2];
            let length = (end - start).abs();
            for &db in flange_distances.iter().flatten() {
                let cut_mm = if member.nodes[0] == node.id {
                    db / 2.0
                } else {
                    length - db / 2.0
                };
                assert!(
                    response.steel_panel_column_face_forces.iter().any(|cut| {
                        cut.element == member.id
                            && cut.position_mm == cut_mm
                            && cut.axial_n.as_ref().is_ok_and(|value| value.is_finite())
                    }),
                    "節点{id}・柱{}の仕口フランジ面{cut_mm} mm",
                    member.id.0
                );
            }
        }
        assert!(scope.is_none(), "節点{id}の適用範囲診断: {scope:?}");
        let strong = pair.iter().find(|c| c.label == "パネルゾーン(S) 強軸");
        let weak = pair.iter().find(|c| c.label == "パネルゾーン(S) 弱軸");
        if unequal_ms_depth.contains(&id) {
            let weak =
                weak.unwrap_or_else(|| panic!("節点{id}弱軸の梁フランジ距離診断がありません"));
            assert!(
                matches!(&weak.outcome, CheckOutcome::Skipped { reason }
                if reason.contains("解析MS応答の共通db=681 mm") && reason.contains("柱弱軸") && reason.contains("db=484 mm") && reason.contains("不整合")),
                "節点{id}: {:?}",
                weak.outcome
            );
            ms_depth_skipped.push(id);
        } else {
            let weak = weak.unwrap_or_else(|| panic!("節点{id}弱軸の結果がありません"));
            assert!(
                matches!(weak.outcome, CheckOutcome::Checked(_)),
                "節点{id}弱軸: {:?}",
                weak.outcome
            );
        }
        if staggered.contains(&id) {
            let strong = strong.unwrap_or_else(|| panic!("節点{id}強軸の段違い診断がありません"));
            let CheckOutcome::Skipped { reason } = &strong.outcome else {
                panic!("節点{id}段違いX面");
            };
            assert!(
                reason.contains("db=484 mm") && reason.contains("db=681 mm"),
                "{reason}"
            );
            assert!(
                reason.contains("上位置差=-98.5 mm") && reason.contains("下位置差=98.5 mm"),
                "{reason}"
            );
            skipped.push(id);
        } else {
            let strong = strong.unwrap_or_else(|| panic!("節点{id}強軸の結果がありません"));
            assert!(
                matches!(strong.outcome, CheckOutcome::Checked(_)),
                "節点{id}標準X面"
            );
        }
    }
    skipped.sort_unstable();
    assert_eq!(skipped, [13, 16, 19, 22, 25, 28, 31, 34]);
    ms_depth_skipped.sort_unstable();
    assert_eq!(ms_depth_skipped, unequal_ms_depth);
}

#[test]
fn panel_758_real_fixture_recovers_column_faces_and_distinguishes_scope_diagnostics() {
    let mut app = prepared();
    app.run_linear_static(
        app.core
            .model
            .load_cases
            .iter()
            .find(|case| case.name == DL_CASE_NAME)
            .unwrap()
            .id,
    );
    assert_no_error(&app, "実モデルDLと面別検定");
    assert_panel_505_fixture_geometry_and_states(&app);
}

#[test]
fn snapshot_key_scalars() {
    let mut app = analyzed();
    let selected = app.core.scoped.last_static.unwrap();
    app.select_displayed_result(sepika_app::app::StaticKey::Case(StaticCaseKey::User(
        dl_case_id(&app),
    )));
    app.run_design_check();
    assert_no_error(&app, "DLの仕口検定");
    assert_panel_505_fixture_geometry_and_states(&app);
    let dl_joint_check_count = app.core.scoped.results.as_ref().unwrap().joint_checks.len();
    app.select_displayed_result(selected);
    app.core.analysis_cfg.qd_method = sepika_design_jp::QdMethod::Qd2;
    // 既存の検定式の数値回帰がMxの丸め残差で左右されるため、この検定への入力だけMxを0にする。
    let saved_cases = app.core.scoped.results.as_ref().unwrap().statics.to_vec();
    for (_, response) in app.core.scoped.results.as_mut().unwrap().statics_mut() {
        for (_, forces) in &mut response.member_forces {
            for (_, components) in &mut forces.at {
                components[3] = 0.0;
            }
        }
    }
    app.run_design_check();
    *app.core.scoped.results.as_mut().unwrap().statics_mut() = saved_cases;
    clear_error(&mut app);

    let mut out = String::new();
    let mut line = |k: &str, v: String| {
        out.push_str(k);
        out.push_str(" = ");
        out.push_str(&v);
        out.push('\n');
    };

    line("model.nodes", app.core.model.nodes.len().to_string());
    line("model.elements", app.core.model.elements.len().to_string());
    line("model.beams()", app.core.model.beams().count().to_string());
    line(
        "model.floor_regions",
        app.core.model.floor_regions.len().to_string(),
    );
    line("model.stories", app.core.model.stories.len().to_string());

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
    line("prep.height", sig4(prep.summary.height_mm));
    for s in &prep.stories {
        line(
            &format!("prep.story[{}].seismic_weight", s.name),
            sig4(s.weight),
        );
    }
    let seismic = prep.seismic.as_ref().expect("地震力");
    line("prep.seismic.T", sig4(seismic.t));
    line("prep.seismic.Rt", sig4(seismic.rt));
    line("prep.seismic.base_shear", sig4(seismic.base_shear));
    for r in &seismic.rows {
        line(&format!("prep.seismic[{}].Ai", r.name), sig4(r.ai));
        line(&format!("prep.seismic[{}].Qi", r.name), sig4(r.qi));
    }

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

    let dl = static_of(&app, StaticCaseKey::User(dl_case_id(&app)));
    line(
        "static.DL.min_uz",
        sig4(dl.disp.iter().map(|d| d[2]).fold(f64::INFINITY, f64::min)),
    );
    line(
        "static.DL.sum_base_axial",
        sig4(base_column_axials(&app, dl).iter().sum::<f64>()),
    );
    let ex = static_of(&app, StaticCaseKey::Seismic(SeismicDir::X));
    for s in &app.core.model.stories {
        let mx = s
            .node_ids
            .iter()
            .filter_map(|n| ex.disp.get(n.index()))
            .map(|d| d[0].abs())
            .fold(0.0_f64, f64::max);
        line(&format!("static.EX.story[{}].max_ux", s.name), sig4(mx));
    }

    let results = app.core.scoped.results.as_ref().expect("解析結果");
    line(
        "design.member_checks",
        results.member_checks.len().to_string(),
    );
    line("design.dl_joint_checks", dl_joint_check_count.to_string());
    line("design.beam_checks", results.beam_checks.len().to_string());
    line("design.slab_checks", results.slab_checks.len().to_string());
    let steel_beam_unverified = "補剛区間の強軸曲げ・横座屈は未算定です。";
    // E68の右補剛区間はQyが反転し、|Mz|の最大は区間端に残る。
    let e68 = results
        .member_checks
        .iter()
        .find(|mc| mc.elem.0 == 68)
        .unwrap();
    assert!(e68.positions.iter().any(|p|p.xi==0.5 && matches!(&p.outcome,sepika_design_jp::CheckOutcome::Checked(r) if r.components.iter().any(|c|c.detail.contains("C=1.0000, 塑性限界細長比=0.3000")))),"{:?}",e68.positions);
    let (checked_positions, unchecked_positions, max_ratio) = results
        .member_checks
        .iter()
        .flat_map(|mc| mc.positions.iter().map(|p| (mc.elem, p)))
        .fold(
            (
                std::collections::HashSet::new(),
                std::collections::HashSet::new(),
                0.0_f64,
            ),
            |(mut checked, mut unchecked, max_ratio), (elem, p)| match &p.outcome {
                sepika_design_jp::CheckOutcome::Checked(result) => {
                    let ratio = result.ratio();
                    assert!(
                        ratio.is_finite() && ratio >= 0.0,
                        "{elem:?}/{}: {result:?}",
                        p.xi
                    );
                    checked.insert((elem, p.xi.to_bits()));
                    (checked, unchecked, max_ratio.max(ratio))
                }
                sepika_design_jp::CheckOutcome::Skipped { reason } => {
                    let shape = app
                        .core
                        .model
                        .element(elem)
                        .and_then(|element| app.core.model.element_section(element))
                        .and_then(|section| section.shape.as_ref());
                    assert!(
                        shape.is_some_and(|shape| {
                            (p.xi == 0.5 && rc_beam_provision_input_is_unverified(shape, reason))
                                || rc_beam_flange_is_unverified(shape, reason)
                        }) || reason.contains("せん断")
                            || (reason.starts_with(steel_beam_unverified)
                                && app.core.model.element(elem).is_some_and(|element| {
                                    app.core.model.element_section(element).is_some_and(|sec| {
                                        sec.frame_use == Some(FrameSectionUse::Girder)
                                            && sepika_design_jp::steel::is_symmetric_h_section(sec)
                                    })
                                })),
                        "Mx=0の部材 {elem:?} 位置 {}: {reason}",
                        p.xi
                    );
                    unchecked.insert((elem, p.xi.to_bits()));
                    (checked, unchecked, max_ratio)
                }
            },
        );
    let checked_positions = checked_positions.len();
    let unchecked_positions = unchecked_positions.len();
    assert!(checked_positions > 0 && unchecked_positions > 0);
    line("design.qd2_zero_mx_max_ratio", sig4(max_ratio));
    line(
        "design.qd2_zero_mx_checked_positions",
        checked_positions.to_string(),
    );
    line(
        "design.qd2_zero_mx_unchecked_positions",
        unchecked_positions.to_string(),
    );
    let beam_results: Vec<_> = results
        .beam_checks
        .iter()
        .filter(|(_, target, r)| {
            matches!(
                target,
                sepika_design_jp::floor::BeamCheckTarget::SecondaryBeam { .. }
            ) && r.bolts.is_some()
        })
        .map(|(_, _, r)| r)
        .collect();
    assert!(!beam_results.is_empty(), "曲げ・たわみ算定済みの小梁がある");
    assert!(
        beam_results.iter().all(|r| {
            let bolts = r.bolts.as_ref().unwrap();
            bolts.input.count == 2 && bolts.complete() && !r.unchecked && bolts.axial_n == [0.; 2]
        }),
        "片端2本のウェブピン接合で面内せん断を検定する"
    );
    let beam_max_ratio = beam_results
        .iter()
        .map(|r| r.bending_ratio.max(r.deflection_ratio))
        .fold(0.0_f64, f64::max);
    line(
        "design.beam_bending_deflection_max_ratio",
        sig4(beam_max_ratio),
    );

    let metrics = story_metrics(&app, SeismicDir::X);
    for m in &metrics {
        line(
            &format!("metrics[{}].drift_angle", m.name),
            sig4(m.drift.as_ref().unwrap().as_ref().unwrap().angle),
        );
        line(
            &format!("metrics[{}].Rs", m.name),
            sig4(*m.rs.as_ref().unwrap()),
        );
        line(
            &format!("metrics[{}].Re", m.name),
            m.re.as_ref()
                .map_or_else(|_| "算定不能".into(), |re| sig4(*re)),
        );
    }

    let mut nonlinear_app = prepare_imported(imported_with_spring_girders());
    nonlinear_app.run_pushover();
    assert_t_beam_diagnostic(&nonlinear_app);
    assert!(nonlinear_app
        .core
        .scoped
        .results
        .as_ref()
        .is_none_or(|r| r.pushover_x.is_none()));
    line("pushover.input", "T形梁の情報不足により停止".into());
    clear_error(&mut app);
    analyze_ultimate_gravity(&mut app);
    line(
        "ultimate.checks",
        app.compute_ultimate_checks()
            .expect("終局検定")
            .len()
            .to_string(),
    );

    app.core.analysis_cfg.th_dir = ThDir::X;
    app.core.analysis_cfg.th_nonlinear = false;
    app.run_time_history_sample();
    clear_error(&mut app);
    let th = app
        .core
        .scoped
        .results
        .as_ref()
        .expect("解析結果")
        .time_history
        .as_ref()
        .expect("時刻歴");
    line("th.frames", th.time.len().to_string());
    line(
        "th.peak_ux",
        sig4(th.peak_disp.iter().map(|d| d[0].abs()).fold(0.0, f64::max)),
    );
    for (i, a) in th.story_drift_angle.iter().enumerate() {
        line(&format!("th.drift_angle[{i}]"), sig4(*a));
    }

    clear_error(&mut nonlinear_app);
    nonlinear_app.core.analysis_cfg.th_dir = ThDir::X;
    nonlinear_app.core.analysis_cfg.th_nonlinear = false;
    nonlinear_app.run_time_history_sample();
    assert_no_error(&nonlinear_app, "T形梁モデルの線形時刻歴");
    nonlinear_app.core.analysis_cfg.th_nonlinear = true;
    nonlinear_app.run_time_history_sample();
    assert_t_beam_diagnostic(&nonlinear_app);
    assert!(
        !nonlinear_app
            .core
            .scoped
            .results
            .as_ref()
            .unwrap()
            .time_history
            .as_ref()
            .unwrap()
            .nonlinear
    );
    line("th_nl.input", "T形梁の情報不足により停止".into());

    insta::assert_snapshot!(out);
}

#[test]
fn slab_floor_load_reaches_primary_frame() {
    use sepika_load::secondary::{node_connected_flags, resolve_nodal_to_primary, SPAN_TOL_MM};

    let app = prepared();
    let model = &app.core.model;

    let extra = std::collections::HashMap::<sepika_core::ids::SlabId, f64>::new();
    let w_of = |slab: &sepika_core::model::Slab| {
        model.slab_dead_intensity(slab) + extra.get(&slab.id).copied().unwrap_or(0.0)
    };
    let mut expected = 0.0_f64;
    for slab in &model.slabs {
        let Some(coords) = slab.boundary_coords(model) else {
            continue;
        };
        let mut area2 = 0.0;
        let n = coords.len();
        for k in 0..n {
            let (p, q) = (coords[k], coords[(k + 1) % n]);
            area2 += p[0] * q[1] - q[0] * p[1];
        }
        expected += w_of(slab) * (area2 / 2.0).abs();
    }
    assert!(expected > 0.0, "床板の固定荷重が 0");

    // 二次部材の自重は主架構の自重集計に含まれず、逐次伝達で固定荷重に加わる。
    let steel_factor = model
        .load_cfg
        .as_ref()
        .map(|c| c.effective_steel_factor())
        .unwrap_or(1.0);
    for sm in model.beams().chain(model.posts()) {
        let (Some(sec), Some(mat)) = (
            sm.section.and_then(|id| model.sections.get(id.index())),
            model.secondary_material(sm),
        ) else {
            continue;
        };
        let [a, b] = sepika_core::face_distance::secondary_self_weight_interval(model, sm)
            .expect("自重フェース間区間");
        let len = b - a;
        let factor = if mat.fc.is_some() { 1.0 } else { steel_factor };
        expected += mat.design_unit_weight_n_per_mm3() * sec.area * len * factor;
    }

    // 内法 5900 mm、床厚 150 mm。B1 は幅 400 mm が6本、FB1 は幅 300 mm が2本。
    let overlap_n = (400. * 6. + 300. * 2.) * 5900. * 150. * 24e-6;
    expected -= overlap_n;

    let beam_loads = sepika_job::auto_loads::compute_dl_beam_loads(model).expect("DL 分配");
    let (nodal, mut member) = sepika_job::auto_loads::slab_load_case_content(model, &beam_loads);
    let (nodal, extra_member) = resolve_nodal_to_primary(model, nodal, SPAN_TOL_MM);
    member.extend(extra_member);

    let connected = node_connected_flags(model);
    let mut delivered = 0.0_f64;
    let mut dropped = 0.0_f64;
    for nl in &nodal {
        let w = -nl.values[2];
        if connected.get(nl.node.index()).copied().unwrap_or(false) {
            delivered += w;
        } else {
            dropped += w;
        }
    }
    for ml in &member {
        let total = match ml.kind {
            sepika_core::model::MemberLoadKind::Distributed { a, b, w1, w2 } => {
                (w1 + w2) / 2.0 * (b - a)
            }
            sepika_core::model::MemberLoadKind::Point { p, .. } => p,
        };
        delivered += total * -ml.dir[2];
    }

    let ratio = delivered / expected;
    assert!(
        dropped.abs() <= expected * 1e-9,
        "非構造節点で捨てられる床荷重が {dropped:.1} N ある（総床荷重 {expected:.1} N）"
    );
    assert!(
        (ratio - 1.0).abs() < 1e-6,
        "主架構へ届いた床荷重 {delivered:.1} N / 期待 {expected:.1} N = {ratio:.6}"
    );
}

#[test]
fn prepared_member_rejects_zero_shear_area_with_public_static_diagnostic() {
    let mut app = App::default();
    assert!(app.load_model(sepika_app::sample::portal_frame()));
    app.core.model.sections[1].as_y = 0.0;
    let direct = prepare_public(&app);
    app.run_preparation();
    let reason = "断面の有効せん断断面積 As が 0 です";
    let member = app.core.model.elements[2].id;
    let report = app
        .prepared_frame_analysis()
        .expect("部材不備で共通準備は失効しない");
    let prepared_reason = report
        .decision(member, None)
        .unwrap()
        .as_ref()
        .err()
        .unwrap()
        .reason();
    assert_eq!(prepared_reason, format!("部材 ID {}: {reason}", member.0));
    assert!(report
        .decision(app.core.model.elements[0].id, None)
        .unwrap()
        .is_ok());
    let expected = sepika_solver::statics::analysis::precheck::model_issues(&direct)
        .into_iter()
        .find(|issue| issue.short == reason)
        .unwrap();
    let dl = dl_case_id(&app);
    let error = sepika_job::compute::compute_linear_static(direct, dl)
        .err()
        .unwrap()
        .to_string();
    assert!(error.contains(&expected.message), "{error}");
    app.run_linear_static(dl);
    assert_eq!(app.core.scoped.last_error.as_deref(), Some(error.as_str()));
}

#[test]
fn linear_preparation_and_public_static_report_missing_rc_rebar_material() {
    use sepika_core::ids::SectionId;
    for (section_id, reason) in [
        (SectionId(0), "断面に主筋の材料が未割当です"),
        (SectionId(1), "断面にせん断補強筋の材料が未割当です"),
    ] {
        let mut app = prepared_rectangular_rc_portal();
        let section = &mut app.core.model.sections[section_id.index()];
        if section_id == SectionId(0) {
            section.rebar_material = None;
        } else {
            section.shear_rebar_material = None;
        }
        app.run_preparation();
        let report = app.prepared_frame_analysis().unwrap();
        let member = app
            .core
            .model
            .elements
            .iter()
            .find(|e| e.section == Some(section_id))
            .unwrap()
            .id;
        let issue = report
            .decision(member, None)
            .unwrap()
            .as_ref()
            .err()
            .unwrap();
        assert_eq!(issue.reason(), format!("部材 ID {}: {reason}", member.0));
        let expected = sepika_solver::statics::analysis::precheck::model_issues(&app.core.model)
            .into_iter()
            .find(|issue| issue.short == reason)
            .expect("公開解析の部材診断");
        let error =
            sepika_job::compute::compute_linear_static(app.core.model.clone(), dl_case_id(&app))
                .err()
                .unwrap()
                .to_string();
        assert!(error.contains(&expected.message), "{error}");
    }
}

#[test]
fn rc_reference_rejects_only_member_loads_applied_in_the_current_analysis() {
    use sepika_core::model::AnalysisKind;
    use sepika_element::factory::FrameAnalysisMethod;

    let mut app = prepared_rectangular_rc_portal();
    assert!(app
        .core
        .model
        .load_cases
        .iter()
        .filter(|case| case.kind.is_long_term())
        .any(|case| !case.member.is_empty()));
    app.core.analysis_cfg.th_dir = ThDir::X;
    app.core.analysis_cfg.th_nonlinear = true;
    app.core.analysis_cfg.th_apply_long_term = true;
    app.core.analysis_cfg.th_duration = 0.2;
    app.core.analysis_cfg.th_dt = 0.05;
    app.core.analysis_cfg.push_apply_long_term = true;
    app.core.model.ultimate_gravity_combination = None;
    app.run_preparation();
    let report = app.prepared_frame_analysis().unwrap();
    let (member, prepared_reason) = app
        .core
        .model
        .elements
        .iter()
        .find_map(|data| {
            let issue = report
                .decision(data.id, Some(AnalysisKind::TimeHistory))?
                .as_ref()
                .err()?;
            issue
                .reason()
                .contains("一定せん断・三角形")
                .then(|| (data.id, issue.reason().to_owned()))
        })
        .expect("時刻歴で有効な材間荷重を準備計算でも拒否");
    assert_eq!(
        report
            .decision(member, None)
            .unwrap()
            .as_ref()
            .unwrap()
            .method,
        FrameAnalysisMethod::Elastic
    );
    assert!(matches!(
        report.decision(member, Some(AnalysisKind::Incremental)),
        Some(Err(sepika_job::prepare::PreparedFrameIssue::Unconfirmed(reason)))
            if reason.contains("長期架構用組合せが未指定")
    ));
    select_frame_gravity(&mut app.core.model);
    app.run_preparation();
    let report = app.prepared_frame_analysis().unwrap();
    let push_error =
        sepika_job::compute::compute_pushover(app.core.model.clone(), app.core.analysis_cfg)
            .err()
            .unwrap()
            .to_string();
    assert!(
        app.core.model.elements.iter().any(|data| {
            report
                .decision(data.id, Some(AnalysisKind::Incremental))
                .and_then(|decision| decision.as_ref().err())
                .is_some_and(|issue| {
                    issue.reason().contains("一定せん断・三角形")
                        && push_error.contains(issue.reason())
                })
        }),
        "{push_error}"
    );
    app.run_time_history_sample();
    let error = app
        .core
        .scoped
        .last_error
        .as_ref()
        .expect("有効な非三角部材荷重を拒否");
    assert!(
        error.contains(&prepared_reason)
            || app.core.model.elements.iter().any(|data| {
                app.prepared_frame_analysis()
                    .unwrap()
                    .decision(data.id, Some(AnalysisKind::TimeHistory))
                    .and_then(|decision| decision.as_ref().err())
                    .is_some_and(|issue| {
                        issue.reason().contains("一定せん断・三角形")
                            && error.contains(issue.reason())
                    })
            }),
        "{error}"
    );
    app.core.scoped.last_error = None;
    app.core.analysis_cfg.th_apply_long_term = false;
    app.core.analysis_cfg.push_apply_long_term = false;
    assert!(app.prepared_frame_analysis().is_err());
    app.run_preparation();
    for kind in [AnalysisKind::Incremental, AnalysisKind::TimeHistory] {
        assert_eq!(
            app.prepared_frame_analysis()
                .unwrap()
                .decision(member, Some(kind))
                .unwrap()
                .as_ref()
                .unwrap()
                .method,
            FrameAnalysisMethod::ConcentratedSpring
        );
    }
    app.run_time_history_sample();
    assert_no_error(&app, "未適用部材荷重を拒否しない");
    let response = app
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .time_history
        .as_ref()
        .unwrap();
    assert!(!response.applied_long_term);
    assert!(response
        .peak_disp
        .iter()
        .flatten()
        .all(|value| value.is_finite()));
}

#[test]
fn prepared_member_reports_actual_rebar_error_for_its_own_section() {
    use sepika_core::section_shape::SectionShape;
    let mut model = rectangular_rc_portal_input(40.0);
    let section = &mut model.sections[1];
    let Some(SectionShape::RcBeamRect { rebar, .. }) = &mut section.shape else {
        panic!("RC梁")
    };
    rebar.top = vec![100];
    let detail = section
        .shape
        .as_ref()
        .unwrap()
        .validate_rebar()
        .unwrap_err()
        .to_string();
    let section_id = section.id;
    let mut app = App::default();
    assert!(app.load_model(model));
    let public = prepare_public(&app);
    app.run_preparation();
    let report = app.prepared_frame_analysis().unwrap();
    for member in public
        .elements
        .iter()
        .filter(|e| e.section == Some(section_id))
    {
        let reason = report
            .decision(member.id, None)
            .unwrap()
            .as_ref()
            .err()
            .unwrap()
            .reason();
        assert!(
            reason.starts_with(&format!("部材 ID {}:", member.id.0)),
            "{reason}"
        );
        assert!(
            reason.contains(&format!("断面 ID {}", section_id.0)),
            "{reason}"
        );
        assert!(reason.contains(&detail), "{reason}");
    }
    let error = sepika_job::compute::compute_linear_static(public, dl_case_id(&app))
        .unwrap_err()
        .to_string();
    assert!(error.contains(&detail), "{error}");
}

#[test]
fn saved_legacy_rc_beam_reference_requires_reselection_in_both_analyses() {
    use sepika_core::model::RcBeamReference;

    let mut app = prepared_rectangular_rc_portal();
    let beam = app
        .core
        .model
        .member_hysteresis_attrs
        .iter()
        .find(|attr| attr.rc_beam_reference.is_some())
        .unwrap()
        .elem;
    let legacy_reference = Some(RcBeamReference::AntisymmetricHalfMember);
    app.core
        .model
        .set_member_rc_beam_reference(beam, legacy_reference);
    let path = test_tmp().join("legacy_rc_beam_reference.ovika");
    app.save_project_to(path.clone());
    assert_no_error(&app, "旧RC梁基準の保存");

    let mut reopened = App::default();
    reopened.open_project_from(path.clone());
    assert_no_error(&reopened, "旧RC梁基準の読込");
    std::fs::remove_file(path).unwrap();
    assert_eq!(
        reopened.core.model.member_rc_beam_reference(beam),
        legacy_reference
    );

    reopened.core.analysis_cfg.push_apply_long_term = false;
    reopened.core.analysis_cfg.push_dir = SeismicDir::X;
    reopened.core.analysis_cfg.push_steps = 3;
    reopened.core.analysis_cfg.th_dir = ThDir::X;
    reopened.core.analysis_cfg.th_nonlinear = true;
    reopened.core.analysis_cfg.th_apply_long_term = false;
    reopened.core.analysis_cfg.th_duration = 0.2;
    reopened.core.analysis_cfg.th_dt = 0.05;
    for run in [App::run_pushover, App::run_time_history_sample] {
        run(&mut reopened);
        let error = reopened.core.scoped.last_error.as_deref().unwrap();
        assert!(
            error.contains(&format!("部材 ID {}", beam.0))
                && error.contains("軸力を見込まない前提")
                && error.contains("基準の再指定が必要"),
            "{error}"
        );
        let results = reopened.core.scoped.results.as_ref();
        assert!(results.is_none_or(|r| r.pushover_x.is_none() && r.time_history.is_none()));
        clear_error(&mut reopened);
    }

    assert!(reopened.core.scoped.undo.run(
        &mut reopened.core.model,
        Box::new(sepika_edit::SetMemberRcBeamReference {
            elem: beam,
            reference: Some(RcBeamReference::AntisymmetricHalfMemberWithoutAxialForce),
        }),
    ));
    reopened.run_pushover();
    assert_no_error(&reopened, "再指定後の増分解析");
    reopened.run_time_history_sample();
    assert_no_error(&reopened, "再指定後の非線形時刻歴");
    let results = reopened.core.scoped.results.as_ref().unwrap();
    assert!(results.pushover_x.is_some());
    assert!(results.time_history.is_some());
}

#[test]
fn gui_basement_depth_edit_rejects_conflicting_ground_in_all_standard_results() {
    use sepika_core::model::StoryLevelKind;
    let mut model = four_story_steel_portal();
    model.panel_zone = sepika_core::model::PanelZoneMode::None;
    let elevations = [-9000.0, -6000.0, -3000.0, 6000.0, 12000.0];
    for (story, fl) in model.stories.iter_mut().zip(elevations) {
        story.elevation = Some(fl);
    }
    for node in &mut model.nodes {
        node.coord[2] = elevations[node.id.index() / 2];
    }
    let mut app = App::default();
    app.core.analysis_cfg.threads = 1;
    app.load_model(model);
    app.generate_stories_action();
    app.core.analysis_cfg.push_steps = 3;
    app.core.analysis_cfg.push_use_drift_angle = false;
    for (i, elevation) in elevations.into_iter().enumerate() {
        if i > 0 {
            app.core.model.stories[i].weight_override = Some(100_000.0);
        }
        if i == 1 || i == 2 {
            assert!(app.core.scoped.undo.run(
                &mut app.core.model,
                Box::new(sepika_edit::SetStoryLevelKind {
                    story: sepika_core::ids::StoryId(i as u32),
                    level_kind: StoryLevelKind::Basement {
                        depth_mm: -elevation
                    },
                })
            ));
        }
    }
    app.run_preparation();
    let prep = app.core.scoped.preparation.as_ref().unwrap();
    assert!(prep.seismic_note.is_none(), "{:?}", prep.seismic_note);
    assert!((prep.seismic.as_ref().unwrap().rows[0].qi - 57_750.0).abs() < 1e-8);
    select_frame_gravity(&mut app.core.model);
    app.run_seismic(sepika_solver::statics::analysis::SeismicDir::X);
    assert_no_error(&app, "整合GLの地震静的");
    app.run_pushover();
    assert_no_error(&app, "整合GLの増分解析");
    app.run_seismic(SeismicDir::Y);
    select_holding_points(&mut app);
    let qud = required_story_shear(&app)[0];
    assert!(app
        .compute_holding_capacity()
        .err()
        .unwrap()
        .contains("Ds判定保留"));
    assert!((qud - 217_750.0).abs() < 1e-8);
    for (i, elevation) in [(4, 30_000.0), (3, 15_000.0)] {
        let name = app.core.model.stories[i].name.clone();
        assert!(app.core.scoped.undo.run(
            &mut app.core.model,
            Box::new(sepika_edit::SetStoryLevel {
                story: sepika_core::ids::StoryId(i as u32),
                name,
                elevation: Some(elevation),
                sl_offset_mm: Some(0.0),
            })
        ));
        for node in app.core.model.stories[i].node_ids.clone() {
            app.core.model.nodes[node.index()].coord[2] = elevation;
        }
    }
    let rc = prepared_rectangular_rc_portal().core.model;
    let material_offset = app.core.model.materials.len() as u32;
    for mut material in rc.materials {
        material.id = sepika_core::ids::MaterialId(material.id.0 + material_offset);
        app.core.model.materials.push(material);
    }
    let section_offset = app.core.model.sections.len() as u32;
    for mut section in rc.sections.into_iter().take(2) {
        section.id = sepika_core::ids::SectionId(section.id.0 + section_offset);
        section.material = section
            .material
            .map(|id| sepika_core::ids::MaterialId(id.0 + material_offset));
        section.rebar_material = section
            .rebar_material
            .map(|id| sepika_core::ids::MaterialId(id.0 + material_offset));
        section.shear_rebar_material = section
            .shear_rebar_material
            .map(|id| sepika_core::ids::MaterialId(id.0 + material_offset));
        app.core.model.sections.push(section);
    }
    for element in &mut app.core.model.elements {
        if (9..=11).contains(&element.id.0) {
            element.section = Some(sepika_core::ids::SectionId(
                section_offset + u32::from(element.id.0 == 11),
            ));
        }
    }

    app.core.model.set_member_rc_beam_reference(
        sepika_core::ids::ElemId(11),
        Some(sepika_core::model::RcBeamReference::AntisymmetricHalfMemberWithoutAxialForce),
    );
    app.core.model.elements[11].force_regime = sepika_core::model::ForceRegime::ConcentratedSpring;
    app.run_seismic(sepika_solver::statics::analysis::SeismicDir::X);
    assert_no_error(&app, "GL跨ぎ混合構造の地震静的");
    let ex = app
        .core
        .model
        .load_cases
        .iter()
        .find(|case| case.name == "EX")
        .unwrap();
    assert!(
        (ex.nodal
            .iter()
            .filter(|l| l.source.is_auto())
            .map(|l| l.values[0])
            .sum::<f64>()
            - 57_250.0)
            .abs()
            < 1e-7
    );
    let ex_result = app
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .seismic(sepika_solver::statics::analysis::SeismicDir::X)
        .unwrap();
    let beam = &ex_result
        .member_forces
        .iter()
        .find(|(id, _)| id.0 == 11)
        .unwrap()
        .1;
    let fi = beam.at.first().unwrap().1;
    let fj = beam.at.last().unwrap().1;
    for component in [4, 5] {
        let scale = fi[component].abs().max(fj[component].abs()).max(1.0);
        assert!((fi[component] + fj[component]).abs() < 1e-8 * scale);
    }
    for (_, force) in &beam.at {
        for component in [1, 2] {
            assert!((force[component] - fi[component]).abs() < 1e-8 * fi[component].abs().max(1.0));
        }
    }
    // GLと周期の照合は純水平載荷。中間部材荷重を持つ長期載荷へRC基準を代用しない。
    app.core.analysis_cfg.push_apply_long_term = false;
    app.run_pushover();
    assert_no_error(&app, "GL跨ぎ混合構造の増分解析");
    app.run_seismic(SeismicDir::Y);

    assert!((required_story_shear(&app)[0] - 215_250.0).abs() < 1e-7);
    let push = app
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .pushover_x
        .as_ref()
        .unwrap();
    let last_step = push.capacity_curve.last().unwrap().step;
    assert_eq!(
        sepika_design_jp::secondary::holding_capacity::design_unavailable_at(push, last_step),
        None
    );
    assert!(push.analysis_diagnostics(&app.core.model).iter().any(|d| {
        d.code == "D06066" && d.severity == sepika_core::diagnostic::DiagSeverity::Warning
    }));

    assert!(app.core.scoped.undo.run(
        &mut app.core.model,
        Box::new(sepika_edit::SetStoryLevelKind {
            story: sepika_core::ids::StoryId(1),
            level_kind: StoryLevelKind::Basement { depth_mm: 9000.0 },
        })
    ));
    app.run_preparation();
    let prep = app.core.scoped.preparation.as_ref().unwrap();
    assert!(prep.seismic.is_none());
    assert!(prep.seismic_note.as_ref().unwrap().contains("GL"));
    assert!(app.compute_holding_capacity().err().unwrap().contains("GL"));
    app.run_seismic(sepika_solver::statics::analysis::SeismicDir::X);
    assert!(app.core.scoped.last_error.as_ref().unwrap().contains("GL"));
    app.run_pushover();
    assert!(app.core.scoped.last_error.as_ref().unwrap().contains("GL"));
}

fn declare_analysis_slab_placements(model: &mut sepika_core::model::Model) {
    let inputs: Vec<_> = model
        .slabs
        .iter()
        .map(|slab| {
            let z = slab.boundary_coords(model).unwrap()[0][2];
            let story = model
                .stories
                .iter()
                .min_by(|a, b| {
                    (a.fl_mm().unwrap() - z)
                        .abs()
                        .total_cmp(&(b.fl_mm().unwrap() - z).abs())
                })
                .unwrap();
            (story.id, z - story.fl_mm().unwrap())
        })
        .collect();
    for (slab, (story, eccentricity)) in model.slabs.iter_mut().zip(inputs) {
        slab.reference_story = Some(story);
        slab.vertical_eccentricity_mm = Some(eccentricity);
    }
}

fn required_story_shear(app: &App) -> Vec<f64> {
    use sepika_solver::statics::analysis::{Analysis, SeismicCfg};
    let analysis = Analysis::prepare(&app.core.model).unwrap();
    let t = analysis
        .seismic_period(app.core.analysis_cfg.ai_mode)
        .unwrap();
    sepika_solver::statics::analysis::seismic_distribution_for_model(
        &app.core.model,
        SeismicCfg {
            dir: app.core.scoped.pushover_view_dir,
            mode: app.core.analysis_cfg.ai_mode,
            z: app.core.analysis_cfg.z,
            soil: app.core.analysis_cfg.soil,
            c0: 1.0,
        },
        t,
    )
    .unwrap()
    .qi
}

#[test]
#[ignore = "実架構で保存応答の合成と再検定の時間を比較する"]
fn measure_frame_composition() {
    use sepika_solver::statics::linear::superpose_recorded_responses;
    use std::hint::black_box;
    use std::time::Instant;
    let mut app = prepared();
    app.run_static_all();
    let results = app.current_design_results().unwrap();
    let terms = app
        .core
        .model
        .combinations
        .iter()
        .max_by_key(|c| c.terms.len())
        .unwrap()
        .terms
        .clone();
    let cases: Vec<_> = terms
        .iter()
        .map(|&(id, k)| (static_of(&app, static_case_key(&app, id)), k))
        .collect();
    let mut trimmed: Vec<_> = cases
        .iter()
        .map(|&(r, k)| {
            let mut r = r.clone();
            r.column_end_horizontal_forces.clear();
            r.column_end_axial_forces.clear();
            (r, k)
        })
        .collect();
    let repeat = 100;
    let measure = |terms: &[(&sepika_solver::statics::linear::StaticOnce, f64)]| {
        let start = Instant::now();
        for _ in 0..repeat {
            black_box(superpose_recorded_responses(terms).unwrap());
        }
        start.elapsed() / repeat
    };
    let expected = superpose_recorded_responses(&cases).unwrap();
    println!(
        "members={} nodes={} combos={} cases={}",
        expected.member_forces.len(),
        expected.disp.len(),
        results.combos.len(),
        cases.len()
    );
    for i in 0..2 {
        if i == 1 {
            for (r, _) in &mut trimmed {
                r.disp.clear();
                r.story_shears = None;
            }
        }
        let partial: Vec<_> = trimmed.iter().map(|(r, k)| (r, *k)).collect();
        let actual = superpose_recorded_responses(&partial).unwrap();
        assert_eq!(expected.member_forces, actual.member_forces);
        assert_eq!(expected.panel_moments, actual.panel_moments);
        for _ in 0..3 {
            println!(
                "full={:?} trimmed[{i}]={:?}",
                measure(&cases),
                measure(&partial)
            );
        }
    }
    let start = Instant::now();
    for _ in 0..10 {
        app.require_design_input().unwrap();
    }
    println!("verify={:?}", start.elapsed() / 10);
    let start = Instant::now();
    for _ in 0..5 {
        app.run_all_design_checks();
    }
    println!("recheck={:?}", start.elapsed() / 5);
    app.require_design_input().unwrap();
}
