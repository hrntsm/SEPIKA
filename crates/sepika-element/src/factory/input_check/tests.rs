//! 非線形解析の入力チェック（[`super::nonlinear_input_issues`]）のテスト。

use super::*;
use sepika_core::dof::Dof6Mask;
use sepika_core::ids::{ElemId, MaterialId, NodeId, SectionId};
use sepika_core::model::{
    EndCondition, ForceRegime, LocalAxis, Material, MaterialCategory, Node, Section,
};
use sepika_core::section_shape::{RcBeamRebar, SectionShape};

fn steel_material() -> Material {
    Material {
        approved_rebar: Default::default(),
        strength_factor: None,
        concrete_class: Default::default(),
        id: MaterialId(0),
        name: "SN400B".into(),
        category: MaterialCategory::Steel,
        young: 205000.0,
        poisson: 0.3,
        density: 0.0,
        shear: None,
        fc: None,
        fy: Some(235.0),
    }
}

#[test]
fn public_spring_factory_rejects_unresolved_yield_with_the_precheck_reason() {
    let mut material = steel_material();
    material.name = "未知鋼材".into();
    material.fy = None;
    let section = SectionShape::SteelH {
        height: 400.0,
        width: 200.0,
        web_thick: 8.0,
        flange_thick: 13.0,
        root_r: Some(13.0),
    }
    .to_section(SectionId(0), "G1".into());
    let mut model = beam_model(section, material);
    model.elements[0].force_regime = ForceRegime::ConcentratedSpring;
    let reason = ensure_nonlinear_input(&model).unwrap_err();
    assert!(reason.contains("fy"), "{reason}");
    let panic = std::panic::catch_unwind(|| {
        crate::factory::build_nonlinear_behavior(
            &model.elements[0],
            &model,
            StrengthBasis::MaterialStrength,
            AnalysisKind::Incremental,
            None,
        )
    })
    .err()
    .expect("未設定の降伏強度を既定値で代用しない");
    assert_eq!(panic.downcast_ref::<String>(), Some(&reason));
}

/// コンクリート区分の材料（RC 断面の部材に割り当てる）。
fn concrete_material() -> Material {
    Material {
        category: MaterialCategory::Concrete,
        name: "FC24".into(),
        fy: None,
        fc: Some(24.0),
        ..steel_material()
    }
}

/// 主筋・せん断補強筋の材料（`MaterialId(1)`）。RC 断面へ割り当てる。
fn rebar_material() -> Material {
    Material {
        id: MaterialId(1),
        name: "SD345".into(),
        category: MaterialCategory::Rebar,
        fy: Some(345.0),
        fc: None,
        ..steel_material()
    }
}

/// 鋼材（`MaterialId(2)`）。鋼種名から F 値を引くため名前が要る。
fn steel_grade_material(grade: &str) -> Material {
    Material {
        id: MaterialId(2),
        name: grade.into(),
        ..steel_material()
    }
}

fn rc_section() -> Section {
    let mut sec = rc_section_shape();
    sec.rebar_material = Some(MaterialId(1));
    sec.shear_rebar_material = Some(MaterialId(1));
    sec
}

fn rc_section_shape() -> Section {
    use sepika_core::section_shape::BeamStirrup;
    SectionShape::RcBeamRect {
        b: 400.0,
        d: 600.0,
        rebar: RcBeamRebar {
            main_dia: sepika_core::section_shape::RebarSize::DiameterMm(22.0),
            top: vec![6],
            bottom: vec![4],
            cover: 40.0,
            stirrup: BeamStirrup {
                dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                pitch: 200.0,
                legs: 2,
            },
        },
    }
    .to_section(SectionId(0), "G1".into())
}

/// `rc_section` の主筋材料を取り除いた断面（未割当の入力不備を模擬）。
fn rc_section_without_rebar_material() -> Section {
    let mut sec = rc_section();
    sec.rebar_material = None;
    sec
}

/// 1 部材（2 節点の梁）だけのモデル。断面形状・材料は引数で差し替える。
///
/// 材料は断面が持つため、`material` は断面の主材料として割り当てる。主筋
/// （`MaterialId(1)`）・鋼材（`MaterialId(2)`）はモデルへ常に登録しておき、
/// 断面側の割り当ての有無で不備を作り分ける。
fn beam_model(mut section: Section, material: Material) -> Model {
    section.material = Some(MaterialId(0));
    beam_model_inner(
        section,
        vec![material, rebar_material(), steel_grade_material("SN400B")],
    )
}

/// 材料一覧まで指定する版。
fn beam_model_inner(section: Section, materials: Vec<Material>) -> Model {
    let mk = |id: u32, c: [f64; 3]| Node {
        id: NodeId(id),
        coord: c,
        restraint: Dof6Mask::FREE,
        mass: None,
        story: None,
        support_spring: None,
    };
    Model {
        nodes: vec![mk(0, [0.0, 0.0, 0.0]), mk(1, [6000.0, 0.0, 0.0])],
        elements: vec![ElementData {
            id: ElemId(0),
            kind: ElementKind::Beam,
            nodes: smallvec::smallvec![NodeId(0), NodeId(1)],
            section: Some(SectionId(0)),
            local_axis: LocalAxis {
                ref_vector: [0.0, 0.0, 1.0],
            },
            end_cond: [EndCondition::Fixed, EndCondition::Fixed],
            force_regime: ForceRegime::Fiber,
            rigid_zone: Default::default(),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            plastic_zone: None,
            spring: None,
        }],
        sections: vec![section],
        materials,
        ..Default::default()
    }
}

#[test]
fn test_valid_inputs_produce_no_issues() {
    let mut sec = rc_section();
    sec.shape = None;
    sec.width = 400.0;
    sec.depth = 600.0;
    sec.property_basis = Default::default();
    let model = beam_model(
        sec,
        Material {
            name: "直接入力".into(),
            ..steel_material()
        },
    );
    assert!(
        nonlinear_input_issues(&model).is_empty(),
        "{:?}",
        nonlinear_input_issues(&model)
    );
    assert!(ensure_nonlinear_input(&model).is_ok());

    let model = beam_model(rc_section(), concrete_material());
    assert!(nonlinear_input_issues(&model).is_empty());

    let model = beam_model(steel_h_section(), steel_material());
    assert!(nonlinear_input_issues(&model).is_empty());
}

#[test]
fn test_issue_when_rebar_yield_strength_unresolvable() {
    let model = beam_model(rc_section_without_rebar_material(), concrete_material());
    let issues = nonlinear_input_issues(&model);
    assert_eq!(issues.len(), 1, "{:?}", issues);
    assert!(issues[0].contains("主筋の材料"), "{}", issues[0]);

    let mut mats = vec![
        concrete_material(),
        rebar_material(),
        steel_grade_material("SN400B"),
    ];
    mats[1].fy = None;
    let mut sec = rc_section();
    sec.material = Some(MaterialId(0));
    let model = beam_model_inner(sec, mats);
    let issues = nonlinear_input_issues(&model);
    assert_eq!(issues.len(), 1, "{:?}", issues);
    assert!(issues[0].contains("主筋の材料"), "{}", issues[0]);
}

#[test]
fn test_issue_when_rc_member_fc_missing_or_not_positive() {
    for fc in [None, Some(0.0)] {
        let mut mat = concrete_material();
        mat.fc = fc;
        let model = beam_model(rc_section(), mat);
        let issues = nonlinear_input_issues(&model);
        assert_eq!(issues.len(), 1, "{:?}", issues);
        assert!(issues[0].contains("Fc"), "{}", issues[0]);
        assert!(ensure_nonlinear_input(&model).is_err());
    }
}

#[test]
fn test_issue_when_shear_rebar_grade_unsupported() {
    let mut mats = vec![
        concrete_material(),
        rebar_material(),
        steel_grade_material("SN400B"),
    ];
    mats[1].name = "KH785".into();
    let mut sec = rc_section();
    sec.material = Some(MaterialId(0));
    let model = beam_model_inner(sec, mats);
    let issues = nonlinear_input_issues(&model);
    assert_eq!(issues.len(), 1, "{:?}", issues);
    assert!(issues[0].contains("KH785"), "{}", issues[0]);
    assert!(issues[0].contains("未対応"), "{}", issues[0]);
    assert!(ensure_nonlinear_input(&model).is_err());
}

#[test]
fn test_issue_when_supported_shear_rebar_fy_missing() {
    let make = |fy: Option<f64>| {
        let mut shear = rebar_material();
        shear.id = MaterialId(3);
        shear.name = "SD295".into();
        shear.fy = fy;
        let mut sec = rc_section();
        sec.material = Some(MaterialId(0));
        sec.shear_rebar_material = Some(MaterialId(3));
        beam_model_inner(
            sec,
            vec![
                concrete_material(),
                rebar_material(),
                steel_grade_material("SN400B"),
                shear,
            ],
        )
    };

    let model = make(None);
    let issues = nonlinear_input_issues(&model);
    assert_eq!(issues.len(), 1, "{:?}", issues);
    assert!(issues[0].contains("SD295"), "{}", issues[0]);
    assert!(issues[0].contains("fy"), "{}", issues[0]);
    assert!(ensure_nonlinear_input(&model).is_err());

    let model = make(Some(235.0));
    assert!(
        nonlinear_input_issues(&model).is_empty(),
        "{:?}",
        nonlinear_input_issues(&model)
    );
}

#[test]
fn test_issue_when_shapeless_member_lacks_positive_strength() {
    let shapeless = || {
        let mut sec = rc_section();
        sec.shape = None;
        sec
    };

    let mut mat = steel_material();
    mat.name = "直接入力".into();
    mat.fy = None;
    let model = beam_model(shapeless(), mat);
    let issues = nonlinear_input_issues(&model);
    assert_eq!(issues.len(), 1, "{:?}", issues);
    assert!(issues[0].contains("fy"), "{}", issues[0]);

    let mut mat = steel_material();
    mat.name = "直接入力".into();
    mat.fy = Some(0.0);
    let model = beam_model(shapeless(), mat);
    let issues = nonlinear_input_issues(&model);
    assert_eq!(issues.len(), 1, "{:?}", issues);
    assert!(issues[0].contains("fy"), "{}", issues[0]);
    assert!(ensure_nonlinear_input(&model).is_err());

    let mut mat = concrete_material();
    mat.fc = Some(0.0);
    let model = beam_model(shapeless(), mat);
    let issues = nonlinear_input_issues(&model);
    assert_eq!(issues.len(), 1, "{:?}", issues);
    assert!(issues[0].contains("Fc"), "{}", issues[0]);
}

/// H 形鋼断面を持つ部材の断面（鋼材ファイバ領域あり）。
fn steel_h_section() -> Section {
    SectionShape::SteelH {
        root_r: Some(0.0),
        height: 400.0,
        width: 200.0,
        web_thick: 8.0,
        flange_thick: 13.0,
    }
    .to_section(SectionId(0), "H400".into())
}

#[test]
fn adopted_shear_modulus_is_checked_for_regular_rc_and_steel_beams() {
    use crate::frame::beam::BeamElement;
    let mut failures = Vec::new();
    for (section, material, adopted) in [
        (steel_h_section(), steel_material(), 0),
        (rc_section(), concrete_material(), 0),
    ] {
        let baseline = beam_model(section, material);
        assert!(BeamElement::try_new(&baseline.elements[0], &baseline).is_ok());
        for (shear, poisson) in [
            (Some(f64::NAN), 0.3),
            (Some(f64::INFINITY), 0.3),
            (Some(f64::NEG_INFINITY), 0.3),
            (Some(-1.0), 0.3),
            (Some(0.0), 0.3),
            (None, -1.0),
            (None, -2.0),
            (None, f64::NAN),
            (None, f64::INFINITY),
        ] {
            let mut invalid = baseline.clone();
            invalid.materials[adopted].shear = shear;
            invalid.materials[adopted].poisson = poisson;
            match BeamElement::try_new(&invalid.elements[0], &invalid) {
                Ok(_) => failures.push(format!(
                    "{} のG={shear:?}/nu={poisson}が受理された",
                    invalid.sections[0].name
                )),
                Err(error) => {
                    assert!(error.contains("部材 ID 0"), "{error}");
                    {
                        assert_eq!(
                            elastic_stiffness_input_issue(&invalid.elements[0], &invalid),
                            Some(error.clone())
                        );
                    }
                    let fiber_error = match crate::frame::fiber::FiberBeam::try_with_plastic_zone(
                        &invalid.elements[0],
                        &invalid,
                        300.0,
                        crate::factory::StrengthBasis::Nominal,
                        sepika_core::model::AnalysisKind::Incremental,
                    ) {
                        Ok(_) => panic!("不正Gのファイバー梁が受理された"),
                        Err(error) => error,
                    };
                    assert_eq!(fiber_error, error);
                    for kind in [
                        sepika_core::model::AnalysisKind::Incremental,
                        sepika_core::model::AnalysisKind::TimeHistory,
                    ] {
                        assert!(ensure_nonlinear_input_for_kind(&invalid, kind)
                            .unwrap_err()
                            .contains(&error));
                    }
                }
            }
        }
        let mut explicit = baseline;
        explicit.materials[adopted].shear = Some(80000.0);
        let beam = BeamElement::try_new(&explicit.elements[0], &explicit).unwrap();
        assert_eq!(beam.g, 80000.0);
        if adopted == 2 {
            explicit.materials[0].shear = Some(f64::NAN);
            assert!(BeamElement::try_new(&explicit.elements[0], &explicit).is_ok());
        }
    }
    assert!(failures.is_empty(), "{}", failures.join("; "));
}

#[test]
fn 鋼種と板厚で強度が決まる場合だけfyの省略を許す() {
    for kind in [AnalysisKind::Incremental, AnalysisKind::TimeHistory] {
        let mut model = beam_model(steel_h_section(), steel_material());
        model.materials[0].fy = None;
        prepare_nonlinear_elements(&model, kind).unwrap();
        model.sections[0].shape = None;
        let reason = ensure_nonlinear_input_for_kind(&model, kind).unwrap_err();
        assert!(reason.contains("板厚"), "{reason}");
        model.sections[0] = steel_h_section();
        model.sections[0].material = Some(MaterialId(0));
        model.materials[0].name = "直接入力".into();
        let reason = ensure_nonlinear_input_for_kind(&model, kind).unwrap_err();
        assert!(reason.contains("fy"), "{reason}");
    }
}

#[test]
fn test_issue_when_member_has_no_material() {
    let mut sec = rc_section();
    sec.shape = None;
    let mut model = beam_model(sec, steel_material());
    model.sections[0].material = None;
    let issues = nonlinear_input_issues(&model);
    assert_eq!(issues.len(), 1, "{:?}", issues);
    assert!(
        issues[0].contains("材料が設定されていません"),
        "{}",
        issues[0]
    );
}

#[test]
fn test_elastic_only_element_kinds_are_not_checked() {
    let mut sec = rc_section();
    sec.shape = None;
    let mut mat = steel_material();
    mat.fy = None;
    let mut model = beam_model(sec, mat);
    model.elements[0].kind = ElementKind::NodalSpring;
    assert!(nonlinear_input_issues(&model).is_empty());
}

#[test]
fn test_issue_when_rc_section_has_steel_material() {
    let model = beam_model(rc_section(), steel_material());
    let issues = nonlinear_input_issues(&model);
    assert_eq!(issues.len(), 1, "{:?}", issues);
    assert!(issues[0].contains("区分が鋼材"), "{}", issues[0]);
}

#[test]
fn test_issue_when_member_material_is_rebar() {
    let mut mat = concrete_material();
    mat.category = MaterialCategory::Rebar;
    mat.name = "SD345".into();
    let model = beam_model(rc_section(), mat);
    let issues = nonlinear_input_issues(&model);
    assert_eq!(issues.len(), 1, "{:?}", issues);
    assert!(issues[0].contains("区分が鉄筋"), "{}", issues[0]);
}

#[test]
fn test_issue_when_rebar_geometry_is_invalid() {
    use sepika_core::section_shape::{RcRectColumnRebar, RectColumnHoop};

    let mut sec = SectionShape::RcColumnRect {
        b: 400.0,
        d: 600.0,
        rebar: RcRectColumnRebar {
            main_dia: sepika_core::section_shape::RebarSize::DiameterMm(22.0),
            x: vec![4, 2],
            y: vec![3],
            cover: 40.0,
            hoop: RectColumnHoop {
                dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                pitch: 100.0,
                legs_x: 2,
                legs_y: 2,
            },
        },
    }
    .to_section(SectionId(0), "C1".into());
    sec.rebar_material = Some(MaterialId(1));
    sec.shear_rebar_material = Some(MaterialId(1));
    assert!(sec
        .shape
        .as_ref()
        .is_some_and(|s| s.validate_rebar().is_err()));
    let model = beam_model(sec, concrete_material());
    let issues = nonlinear_input_issues(&model);
    assert_eq!(issues.len(), 1, "{:?}", issues);
    assert!(issues[0].contains("幾何が不整合"), "{}", issues[0]);
    assert!(ensure_nonlinear_input(&model).is_err());
}

#[test]
fn test_error_message_lists_head_and_remaining_count() {
    let mut mat = concrete_material();
    mat.fc = None;
    let mut model = beam_model(rc_section(), mat);
    let base = model.elements[0].clone();
    for i in 1..8u32 {
        let mut e = base.clone();
        e.id = ElemId(i);
        model.elements.push(e);
    }
    assert_eq!(nonlinear_input_issues(&model).len(), 8);
    let msg = ensure_nonlinear_input(&model).expect_err("不備があればエラー");
    assert_eq!(msg.lines().count(), MAX_LISTED + 1);
    assert!(msg.contains("他 3 件"), "{}", msg);
}

#[test]
fn rc_ratio_factory_fixture_and_invalid_geometry_are_diagnosed() {
    let mut model = beam_model(rc_section(), concrete_material());
    model.elements[0].force_regime = ForceRegime::ConcentratedSpring;
    model.nodes[1].coord[0] = 3600.0;
    model.materials[0].young = 20_000.0;
    model.materials[1].young = 200_000.0;
    model.sections[0].shape = Some(SectionShape::RcBeamRect {
        b: 300.0,
        d: 600.0,
        rebar: RcBeamRebar {
            main_dia: sepika_core::section_shape::RebarSize::Standard(
                sepika_core::section_shape::StandardRebar::D29,
            ),
            top: vec![3],
            bottom: vec![3],
            // D29の最外径33 mm、あばら筋10 mmで1段目の縁距離を60 mmとする。
            cover: 33.5,
            stirrup: sepika_core::section_shape::BeamStirrup {
                dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                pitch: 100.0,
                legs: 2,
            },
        },
    });
    model.set_member_rc_beam_reference(
        ElemId(0),
        Some(sepika_core::model::RcBeamReference::AntisymmetricHalfMemberWithoutAxialForce),
    );
    model.sections[0].iy = 5_400_000_000.0;
    model.sections[0].iz = 1_350_000_000.0;
    model.sections[0].width = 300.0;
    model.sections[0].property_basis.area = sepika_core::model::PropertyBasis::Supplied;
    assert!(ensure_nonlinear_input(&model).is_ok());
    assert!(
        (super::super::springs::flexural_alpha_y(&model.elements[0], &model) - 0.281_547_36).abs()
            < 1e-12
    );
    let [(_, backbone), (_, _)] = super::super::springs::build_flexural_springs(
        &model.elements[0],
        &model,
        sepika_core::model::HysteresisModel::Takeda,
        crate::factory::StrengthBasis::Nominal,
    );
    let [theta_y, my] = backbone.points[2];
    assert!((my / (backbone.k_rot * theta_y) - 0.281_547_36).abs() < 1e-12);
    for bad in [f64::NAN, f64::INFINITY, 0.0, -1.0] {
        let mut invalid = model.clone();
        if let Some(SectionShape::RcBeamRect { b, .. }) = invalid.sections[0].shape.as_mut() {
            *b = bad;
        }
        assert!(ensure_nonlinear_input(&invalid)
            .unwrap_err()
            .contains("梁幅 b・全せい D"));
    }
    for bad in [f64::NAN, f64::INFINITY, 0.0, -1.0] {
        for material in [0, 1] {
            let mut invalid = model.clone();
            invalid.materials[material].young = bad;
            assert!(ensure_nonlinear_input(&invalid)
                .unwrap_err()
                .contains("正の有限値"));
        }
    }
    let mut invalid = model.clone();
    if let Some(SectionShape::RcBeamRect { rebar, .. }) = invalid.sections[0].shape.as_mut() {
        rebar.cover = -100.0;
    }
    assert!(ensure_nonlinear_input(&invalid).is_err());
}

fn public_generation_diagnostic(model: &Model) -> String {
    public_generation_diagnostic_for_kind(model, sepika_core::model::AnalysisKind::Incremental)
}

fn public_generation_diagnostic_for_kind(
    model: &Model,
    kind: sepika_core::model::AnalysisKind,
) -> String {
    let result = std::panic::catch_unwind(|| {
        crate::factory::build_nonlinear_behavior(
            &model.elements[0],
            model,
            crate::factory::StrengthBasis::Nominal,
            kind,
            None,
        )
    });
    *result
        .err()
        .expect("不正入力で公開生成を停止すること")
        .downcast::<String>()
        .expect("入力診断をpanicへ引き継ぐこと")
}

fn slab_fixture() -> Model {
    use sepika_core::ids::{FloorRegionId, SlabId};
    use sepika_core::model::{FloorRegion, Slab, SlabPlate};
    let mut model = beam_model(rc_section(), concrete_material());
    model
        .girder_slabs
        .push(sepika_core::model::GirderSlabSetting {
            bending_factor: None,
            elem: model.elements[0].id,
            sides: Some(sepika_core::model::SlabAttachment::OneSide),
            perimeter: Default::default(),
        });
    model.elements[0].force_regime = ForceRegime::ConcentratedSpring;
    model
        .sections
        .push(SectionShape::RcSlab { thickness: 150.0 }.to_section(SectionId(1), "S15".into()));
    for (id, coord) in [(2, [6000.0, 2500.0, 0.0]), (3, [0.0, 2500.0, 0.0])] {
        model.nodes.push(Node {
            id: NodeId(id),
            coord,
            restraint: Dof6Mask::FREE,
            mass: None,
            story: None,
            support_spring: None,
        });
    }
    model.floor_regions.push(FloorRegion {
        slab_ids: vec![SlabId(0)],
        ..FloorRegion::new(
            FloorRegionId(0),
            vec![NodeId(0), NodeId(1), NodeId(2), NodeId(3)],
        )
    });
    model.slabs.push(Slab {
        id: SlabId(0),
        plate: SlabPlate {
            section: Some(SectionId(1)),
            ..Default::default()
        },
        reference_story: None,
        vertical_eccentricity_mm: None,
    });
    model.sections[0].frame_use = Some(sepika_core::model::FrameSectionUse::Girder);
    model.elements[0].end_offsets_mm = [[0.0, 0.0, 0.0]; 2];
    model.elements[0].local_axis.ref_vector = [0.0, 0.0, 1.0];
    model.stories.push(sepika_core::model::Story::new(
        sepika_core::ids::StoryId(0),
        "1F".into(),
        Some(300.0),
        Some(-300.0),
    ));
    model.slabs[0].reference_story = Some(sepika_core::ids::StoryId(0));
    model.slabs[0].vertical_eccentricity_mm = Some(0.0);
    for nodes in [[1, 2], [2, 3], [3, 0]] {
        let mut edge = model.elements[0].clone();
        edge.id = ElemId(model.elements.len() as u32);
        edge.force_regime = ForceRegime::Fiber;
        edge.nodes = nodes.map(NodeId).into_iter().collect();
        model.elements.push(edge);
    }
    model
        .floor_assignment_regions
        .regions
        .push(sepika_core::model::FloorPlateAssignmentRegion {
            id: sepika_core::ids::FloorPlateAssignmentRegionId(0),
            assignment: sepika_core::model::PlateAssignment::Plate(SlabId(0)),
            boundary: (0..4)
                .map(|id| sepika_core::model::SupportBoundary {
                    support: sepika_core::model::SupportMemberId::Primary(ElemId(id)),
                    span: [0.0, 1.0],
                })
                .collect(),
        });
    model
}

#[test]
fn スラブの有無によらず両解析で矩形梁本体の強軸せん断を評価する() {
    use crate::behavior::{Ctx, LocalVec};
    let mut bare_limit_n = None;
    for slab in [false, true] {
        let mut model = slab_fixture();
        model.elements[0].force_regime = ForceRegime::Fiber;
        if let Some(SectionShape::RcBeamRect { rebar, .. }) = model.sections[0].shape.as_mut() {
            rebar.top = rebar.bottom.clone();
        }
        if !slab {
            model.floor_assignment_regions.regions.clear();
            model.slabs.clear();
            model.girder_slabs.clear();
            model.floor_regions.clear();
        }
        assert_eq!(model.beam_has_slab(&model.elements[0]), slab);
        let ctx = Ctx { model: &model };
        for kind in [AnalysisKind::Incremental, AnalysisKind::TimeHistory] {
            let mut beam = prepare_nonlinear_elements(&model, kind)
                .unwrap()
                .build(&[])
                .remove(0);
            let mut du = LocalVec {
                data: smallvec::smallvec![0.; 12],
            };
            for dz_mm in [1e-6, -1e-6] {
                du.data[8] = dz_mm;
                beam.update_state(&du, false, &ctx).unwrap();
                assert!(beam.internal_force(&ctx).data[8] * dz_mm > 0.);
                for end in &beam.member_shear_status().unwrap().ends {
                    let limit_n = end.as_ref().unwrap().as_ref().unwrap().limit_n;
                    assert!(limit_n > 0.);
                    let reference_n = *bare_limit_n.get_or_insert(limit_n);
                    assert!(
                        (limit_n - reference_n).abs() < 1.,
                        "{limit_n} {reference_n}"
                    );
                }
                beam.revert_state();
            }
            for (axis, reason) in [(6, "軸力"), (7, "弱軸")] {
                du.data[axis] = 1e-7;
                beam.update_state(&du, false, &ctx).unwrap();
                for end in &beam.member_shear_status().unwrap().ends {
                    let error = end.as_ref().unwrap().as_ref().unwrap_err();
                    assert!(error.contains(reason), "{error}");
                }
                beam.revert_state();
                du.data[axis] = 0.;
            }
        }
    }
}

#[test]
fn slab_cooperating_rc_concentrated_spring_stops_without_tension_slab_rebar() {
    let mut model = slab_fixture();
    assert!(
        crate::frame::beam::stiffness_breakdown(&model, &model.elements[0])
            .unwrap()
            .slab
            > 1.0
    );
    let error = ensure_nonlinear_input(&model).unwrap_err();
    assert!(error.contains("スラブ引張筋面積と正負別骨格"), "{error}");
    assert!(error.contains(&public_generation_diagnostic(&model)));
    model.set_member_rc_beam_reference(
        ElemId(0),
        Some(sepika_core::model::RcBeamReference::AntisymmetricHalfMemberWithoutAxialForce),
    );
    if let Some(SectionShape::RcBeamRect { rebar, .. }) = model.sections[0].shape.as_mut() {
        rebar.top = rebar.bottom.clone();
        rebar.main_dia = sepika_core::section_shape::RebarSize::Standard(
            sepika_core::section_shape::StandardRebar::D22,
        );
    }
    model.elements.truncate(1);
    model.floor_assignment_regions.regions.clear();
    model.slabs.clear();
    model.girder_slabs.clear();
    model.floor_regions.clear();
    assert!(ensure_nonlinear_input(&model).is_ok());
    let _behavior = crate::factory::build_nonlinear_behavior(
        &model.elements[0],
        &model,
        crate::factory::StrengthBasis::Nominal,
        sepika_core::model::AnalysisKind::Incremental,
        None,
    );
}

#[test]
fn missing_rc_beam_tension_rebar_stops_analysis_and_has_no_public_backbone() {
    for (top, bottom, missing_side) in [
        (vec![], vec![], "下端"),
        (vec![], vec![4], "上端"),
        (vec![6], vec![], "下端"),
    ] {
        let mut model = beam_model(rc_section(), concrete_material());
        model.elements[0].force_regime = ForceRegime::ConcentratedSpring;
        if let Some(SectionShape::RcBeamRect { rebar, .. }) = model.sections[0].shape.as_mut() {
            rebar.top = top;
            rebar.bottom = bottom;
        }
        let error = ensure_nonlinear_input(&model).unwrap_err();
        assert!(error.contains("部材 ID 0"), "{error}");
        assert!(error.contains(missing_side), "{error}");
        assert_eq!(public_generation_diagnostic(&model), error);
        let view = crate::factory::build_hinge_view(
            &model.elements[0],
            &model,
            crate::factory::StrengthBasis::Nominal,
            sepika_core::model::AnalysisKind::Incremental,
            0.0,
            8,
            8,
        )
        .unwrap();
        assert!(view.backbone.is_none());
    }
}

fn explicit_rc_reference_fixture() -> Model {
    let mut model = beam_model(rc_section(), concrete_material());
    let mut section = SectionShape::RcBeamRect {
        b: 300.0,
        d: 600.0,
        rebar: RcBeamRebar {
            main_dia: sepika_core::section_shape::RebarSize::Standard(
                sepika_core::section_shape::StandardRebar::D29,
            ),
            top: vec![3],
            bottom: vec![3],
            // D29の最外径33 mm、あばら筋10 mmで1段目の縁距離を60 mmとする。
            cover: 33.5,
            stirrup: sepika_core::section_shape::BeamStirrup {
                dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                pitch: 100.0,
                legs: 2,
            },
        },
    }
    .to_section(SectionId(0), "RC基準".into());
    section.material = Some(MaterialId(0));
    section.rebar_material = Some(MaterialId(1));
    section.shear_rebar_material = Some(MaterialId(1));
    model.sections[0] = section;
    model.materials[0].young = 20000.0;
    model.materials[0].density = 2.4e-9;
    model.materials[1].young = 200000.0;
    model.elements[0].force_regime = ForceRegime::ConcentratedSpring;
    model.set_member_hysteresis(ElemId(0), sepika_core::model::HysteresisModel::Retrograde);
    model.set_member_rc_beam_reference(
        ElemId(0),
        Some(sepika_core::model::RcBeamReference::AntisymmetricHalfMemberWithoutAxialForce),
    );
    model
}

#[test]
fn antisymmetric_rc_springs_use_matching_end_rebar_or_assume_a_uniform_center() {
    use crate::factory::build_hinge_view_at_end;
    let mut model = explicit_rc_reference_fixture();
    model.nodes[1].coord[0] = 3600.;
    let view = |model: &Model, end| {
        build_hinge_view_at_end(
            &model.elements[0],
            model,
            StrengthBasis::Nominal,
            AnalysisKind::Incremental,
            0.,
            [8, 24],
            end,
        )
        .unwrap()
    };
    model.sections[0].frame_use = Some(sepika_core::model::FrameSectionUse::Girder);
    let center = view(&model, 0).total_backbone.unwrap();
    for (id, top) in [(1, 2), (2, 3)] {
        let mut section = model.sections[0].clone();
        section.id = SectionId(id);
        let Some(SectionShape::RcBeamRect { rebar, .. }) = section.shape.as_mut() else {
            unreachable!()
        };
        rebar.top = vec![top];
        rebar.bottom = vec![2];
        model.sections.push(section);
    }
    model.set_member_end_sections(ElemId(0), [Some(SectionId(1)); 2]);
    let matching = view(&model, 1);
    assert!(!matching.assumed_center_section);
    let matching = matching.total_backbone.unwrap();
    assert!((matching[2][1] / center[2][1] - 2. / 3.).abs() < 1e-12);
    for sections in [[Some(SectionId(1)), None], [Some(SectionId(2)); 2]] {
        model.set_member_end_sections(ElemId(0), sections);
        for end in 0..2 {
            let adopted = view(&model, end);
            assert!(adopted.assumed_center_section);
            assert_eq!(adopted.total_backbone.unwrap(), center);
        }
    }
    model.elements[0].section = Some(SectionId(2));
    assert!(ensure_nonlinear_input(&model)
        .unwrap_err()
        .contains("上下引張側"));
}

#[test]
fn rc_reference_requires_explicit_zero_axial_force_and_applies_both_documented_spans() {
    use crate::factory::{build_hinge_view, StrengthBasis};
    use sepika_core::model::{AnalysisKind, RcBeamReference};

    let mut model = explicit_rc_reference_fixture();
    for (span, alpha, crack_angle, yield_angle) in [
        (1800.0, 0.125469, 0.000187927925706259, 0.007065585921622073),
        (
            2400.0,
            0.24671736,
            0.000250570567608345,
            0.004790972147237632,
        ),
        (
            3600.0,
            0.28154736,
            0.000375855851412518,
            0.006297427189514404,
        ),
    ] {
        model.nodes[1].coord[0] = span;
        ensure_nonlinear_input(&model).unwrap();
        let calculated =
            crate::factory::springs::flexural_alpha_y_checked(&model.elements[0], &model).unwrap();
        assert!((calculated - alpha).abs() < 1e-12, "L={span}: {calculated}");
        let total = build_hinge_view(
            &model.elements[0],
            &model,
            StrengthBasis::Nominal,
            AnalysisKind::Incremental,
            0.0,
            8,
            24,
        )
        .unwrap()
        .total_backbone
        .unwrap();
        assert!(
            (total[1][0] - crack_angle).abs() < 1e-14,
            "L={span}: {total:?}"
        );
        assert!((total[1][1] - 67_654_053.254_253_16).abs() < 1e-5);
        assert!(
            (total[2][0] - yield_angle).abs() < 1e-14,
            "L={span}: {total:?}"
        );
        assert!((total[2][1] - 319_144_320.0).abs() < 1e-5);
    }
    model.nodes[1].coord[0] = 6600.0;
    assert!(ensure_nonlinear_input(&model)
        .unwrap_err()
        .contains("1.0〜5.0"));
    model.nodes[1].coord[0] = 3600.0;
    model.set_member_rc_beam_reference(ElemId(0), Some(RcBeamReference::AntisymmetricHalfMember));
    assert!(ensure_nonlinear_input(&model)
        .unwrap_err()
        .contains("軸力を見込まない前提"));
}

#[test]
fn symmetric_multilayer_rc_backbone_uses_both_rebar_centroids() {
    use crate::factory::{build_hinge_view, StrengthBasis};

    let mut model = explicit_rc_reference_fixture();
    let Some(SectionShape::RcBeamRect { rebar, .. }) = &mut model.sections[0].shape else {
        unreachable!()
    };
    rebar.top = vec![2, 1];
    rebar.bottom = vec![2, 1];
    let view = build_hinge_view(
        &model.elements[0],
        &model,
        StrengthBasis::Nominal,
        sepika_core::model::AnalysisKind::Incremental,
        0.0,
        8,
        24,
    )
    .unwrap();
    let total = view
        .total_backbone
        .unwrap_or_else(|| panic!("{:?}", view.unavailability_reason));
    assert!((total[2][1] - 285_013_608.0).abs() < 1e-5, "{total:?}");
    let Some(SectionShape::RcBeamRect { rebar, .. }) = model.sections[0].shape.as_mut() else {
        unreachable!()
    };
    rebar.main_dia = sepika_core::section_shape::RebarSize::DiameterMm(29.0);
    assert!(ensure_nonlinear_input(&model)
        .unwrap_err()
        .contains("D41以下"));
}

#[test]
fn hinge_view_refuses_the_same_invalid_shear_material_as_incremental_analysis() {
    use crate::factory::build_hinge_view;

    let mut model = explicit_rc_reference_fixture();
    let mut shear = model.materials[1].clone();
    shear.id = MaterialId(model.materials.len() as u32);
    shear.category = MaterialCategory::Steel;
    model.sections[0].shear_rebar_material = Some(shear.id);
    model.materials.push(shear);
    let issues = nonlinear_input_issues_for_kind(&model, AnalysisKind::Incremental);
    assert_eq!(issues.len(), 1, "{issues:?}");
    assert!(issues[0].contains("せん断補強筋"));
    let view = |kind| {
        build_hinge_view(
            &model.elements[0],
            &model,
            StrengthBasis::Nominal,
            kind,
            0.0,
            8,
            24,
        )
        .unwrap()
    };
    let push = view(AnalysisKind::Incremental);
    assert_eq!(push.unavailability_reason.as_ref(), Some(&issues[0]));
    assert!(push.backbone.is_none());
    assert!(push.mn_linear.is_none() && push.mn_surface.is_none());
    assert_eq!(
        view(AnalysisKind::TimeHistory).unavailability_reason,
        push.unavailability_reason
    );
}

#[test]
fn rc_reference_checks_the_yield_moment_domain_for_short_and_basic_spans() {
    let mut model = explicit_rc_reference_fixture();
    for span in [1800.0, 2400.0] {
        model.nodes[1].coord[0] = span;
        let mut inadequate = model.clone();
        let Some(SectionShape::RcBeamRect { rebar, .. }) = &mut inadequate.sections[0].shape else {
            unreachable!();
        };
        rebar.main_dia = sepika_core::section_shape::RebarSize::Standard(
            sepika_core::section_shape::StandardRebar::D16,
        );
        ensure_nonlinear_input(&inadequate).unwrap();
        let sections =
            crate::factory::rc_beam_reference_ratios(&inadequate.elements[0], &inadequate);
        assert_eq!(sections.len(), 1);
        assert!(sections[0].ratios.pt_yield_ratio < 0.004);
        assert_eq!(sections[0].span_ratio >= 2.0, span == 2400.);

        let mut unsupported = model.clone();
        unsupported.materials[1].name = "USD685".into();
        unsupported.materials[1].fy = Some(685.0);
        unsupported.materials[1].strength_factor = Some(1.0);
        unsupported.materials[2] = Material {
            id: MaterialId(2),
            ..model.materials[1].clone()
        };
        unsupported.sections[0].shear_rebar_material = Some(MaterialId(2));
        assert!(ensure_nonlinear_input(&unsupported)
            .unwrap_err()
            .contains("降伏モーメント"));
    }
}

#[test]
fn actual_rc_factory_connects_additional_angle_and_publishes_both_backbones() {
    use crate::behavior::{Ctx, ElementBehavior, LocalVec, MassOption};
    use sepika_core::model::AnalysisKind;
    let model = explicit_rc_reference_fixture();
    ensure_nonlinear_input(&model).unwrap();
    let data = &model.elements[0];
    let mut behavior = crate::factory::build_nonlinear_behavior(
        data,
        &model,
        crate::factory::StrengthBasis::Nominal,
        AnalysisKind::Incremental,
        None,
    );
    let reference = crate::factory::build_hinge_view(
        data,
        &model,
        crate::factory::StrengthBasis::Nominal,
        AnalysisKind::Incremental,
        0.0,
        8,
        24,
    )
    .unwrap();
    let total = reference.total_backbone.unwrap();
    let additional = reference.backbone.unwrap();
    assert!((total[2][0] - 0.008_413_946_678_110_617).abs() < 1e-14);
    assert!((additional[2][0] - 0.005_458_906_678_110_617).abs() < 1e-14);
    assert!(additional[1][0].abs() < 1e-15);
    let elastic = crate::frame::beam::BeamElement::new(data, &model);
    let ctx = Ctx { model: &model };
    assert!(elastic
        .mass_matrix(MassOption::Consistent)
        .data
        .iter()
        .any(|value| value.abs() > 0.0));
    let reference_mass = behavior.mass_matrix(MassOption::Consistent);
    assert!(reference_mass.data.iter().all(|value| value.is_finite()));
    assert!(reference_mass.data.iter().any(|value| value.abs() > 0.0));
    let mut unit = [0.0; 12];
    unit[5] = 1.0;
    let unit_global = elastic.axis.rotate_to_global(&unit);
    let quadratic = |matrix: &crate::behavior::LocalMat, left: &[f64; 12], right: &[f64; 12]| {
        (0..12)
            .map(|i| {
                (0..12)
                    .map(|j| left[i] * matrix.get(i, j) * right[j])
                    .sum::<f64>()
            })
            .sum::<f64>()
    };
    assert_eq!(
        reference_mass.data,
        elastic.mass_matrix(MassOption::Consistent).data
    );
    let phi = 12. * 108e12 / (elastic.g * elastic.as_y * 6000.0_f64.powi(2));
    unit[11] = 1.0;
    let equal_rotations = elastic.axis.rotate_to_global(&unit);
    let initial = behavior.tangent_stiffness(&ctx);
    assert!(
        (quadratic(&initial, &unit_global, &equal_rotations) / (108e9 / (1. + phi)) - 1.0).abs()
            < 1e-12
    );
    let rule = crate::factory::resolve_member_hysteresis(data, &model, AnalysisKind::Incremental);
    let [(spring_i, backbone), (spring_j, _)] = crate::factory::springs::build_flexural_springs(
        data,
        &model,
        rule,
        crate::factory::StrengthBasis::Nominal,
    );
    let mut original = crate::frame::concentrated::ConcentratedSpringBeam::new(
        elastic.clone(),
        spring_i,
        spring_j,
    )
    .with_total_rotation_reference(backbone.k_rot);
    let mut local = [0.0; 12];
    local[7] = 0.015;
    let increment = LocalVec {
        data: elastic.axis.rotate_to_global(&local).into_iter().collect(),
    };
    behavior.update_state(&increment, false, &ctx).unwrap();
    original.update_state(&increment, false, &ctx).unwrap();
    assert_eq!(
        behavior.internal_force(&ctx).data,
        original.internal_force(&ctx).data
    );
    assert_eq!(
        behavior.tangent_stiffness(&ctx).data,
        original.tangent_stiffness(&ctx).data
    );
    assert!(behavior
        .member_shear_status()
        .unwrap()
        .ends
        .iter()
        .all(|end| {
            end.as_ref()
                .is_some_and(|end| end.as_ref().is_ok_and(|end| !end.reached))
        }));
    behavior.revert_state();
    assert_eq!(
        behavior.mass_matrix(MassOption::Lumped).data,
        elastic.mass_matrix(MassOption::Lumped).data
    );
    let mut local = [0.0; 12];
    local[5] = 0.008_413_946_678_110_617 + 319_144_320.0 / 108e9 * phi;
    local[11] = local[5];
    let global = elastic.axis.rotate_to_global(&local);
    behavior
        .update_state(
            &LocalVec {
                data: global.into_iter().collect(),
            },
            true,
            &ctx,
        )
        .unwrap();
    let force = behavior.internal_force(&ctx);
    let force_global: [f64; 12] = std::array::from_fn(|i| force.data[i]);
    let force_local = elastic.axis.rotate_to_local(&force_global);
    assert!((force_local[5] - 319_144_320.0).abs() < 0.1);
    assert!((force_local[11] - 319_144_320.0).abs() < 0.1);
    for extra in behavior.end_spring_rotations().unwrap() {
        assert!((extra - 0.005_458_906_678_110_617).abs() < 1e-12);
    }
}

#[test]
fn rc_total_rotation_beam_adds_shear_deformation_at_the_same_force_after_qu() {
    use crate::behavior::{Ctx, ElementBehavior, LocalVec};
    use sepika_core::model::AnalysisKind;

    let mut model = explicit_rc_reference_fixture();
    model.nodes[1].coord[0] = 1200.0;
    let data = &model.elements[0];
    let ctx = Ctx { model: &model };
    let basis = crate::factory::StrengthBasis::Nominal;
    let mut behavior = crate::factory::build_nonlinear_behavior(
        data,
        &model,
        basis,
        AnalysisKind::Incremental,
        None,
    );
    let elastic = crate::frame::beam::BeamElement::new(data, &model);
    let axis = elastic.axis;
    let rule = crate::factory::resolve_member_hysteresis(data, &model, AnalysisKind::Incremental);
    let [(si, backbone), (sj, _)] =
        crate::factory::springs::build_flexural_springs(data, &model, rule, basis);
    let mut original = crate::frame::concentrated::ConcentratedSpringBeam::new(elastic, si, sj)
        .with_total_rotation_reference(backbone.k_rot);

    let force_at = |element: &mut dyn ElementBehavior, displacement_mm: f64| {
        element.revert_state();
        let mut local = [0.0; 12];
        local[7] = displacement_mm;
        element
            .update_state(
                &LocalVec {
                    data: axis.rotate_to_global(&local).into_iter().collect(),
                },
                false,
                &ctx,
            )
            .unwrap();
        element
            .state_frame_load_response()
            .unwrap()
            .unwrap()
            .flex_face_force_local[7]
    };
    let (applied_mm, qu_reached_n) = [0.5, 1.0, 2.0, 4.0, 8.0, 16.0]
        .into_iter()
        .find_map(|u| {
            let force_n = force_at(behavior.as_mut(), u);
            behavior
                .member_shear_status()
                .unwrap()
                .ends
                .iter()
                .flatten()
                .any(|end| {
                    end.as_ref()
                        .is_ok_and(|end| end.reached && (end.utilization - 1.).abs() < 1e-8)
                })
                .then_some((u, force_n))
        })
        .expect("せん断Qu到達後の集中ばね梁の応答");
    assert!(force_at(&mut original, applied_mm) > qu_reached_n);
    let mut lo: f64 = 0.0;
    let mut hi = applied_mm;
    for _ in 0..45 {
        let mid = lo.midpoint(hi);
        if force_at(&mut original, mid) < qu_reached_n {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    let original_mm = lo.midpoint(hi);
    assert!((force_at(&mut original, original_mm) - qu_reached_n).abs() < 0.01);
    assert!(applied_mm - original_mm > 0.01);
}

#[test]
fn both_nonlinear_input_checks_report_a_hysteresis_ref_to_a_missing_member() {
    use sepika_core::model::{AnalysisKind, HysteresisModel};

    let mut model = Model::default();
    model.set_member_hysteresis_th(ElemId(7), Some(HysteresisModel::Retrograde));
    for kind in [AnalysisKind::Incremental, AnalysisKind::TimeHistory] {
        let error = ensure_nonlinear_input_for_kind(&model, kind).unwrap_err();
        assert!(error.contains("部材の履歴則指定 -> 部材 7"), "{error}");
    }
}

#[test]
fn both_nonlinear_input_checks_report_a_damper_attr_to_a_missing_member() {
    use sepika_core::model::AnalysisKind;

    let mut model = Model::default();
    model.set_damper_props(ElemId(7), Some(Default::default()));
    for kind in [AnalysisKind::Incremental, AnalysisKind::TimeHistory] {
        let error = ensure_nonlinear_input_for_kind(&model, kind).unwrap_err();
        assert!(error.contains("制振ダンパー属性 -> 部材 7"), "{error}");
    }
}

#[test]
fn rc_reference_kind_and_active_load_diagnostics_do_not_use_inactive_settings() {
    use sepika_core::ids::LoadCaseId;
    use sepika_core::model::{AnalysisKind, HysteresisModel, LoadCase, LoadCaseKind, MemberLoad};
    let mut model = explicit_rc_reference_fixture();
    model.set_member_hysteresis_th(ElemId(0), Some(HysteresisModel::OriginOriented));
    assert!(ensure_nonlinear_input_for_kind(&model, AnalysisKind::Incremental).is_ok());
    assert!(
        ensure_nonlinear_input_for_kind(&model, AnalysisKind::TimeHistory)
            .unwrap_err()
            .contains("原点指向型")
    );
    model.set_member_hysteresis_th(ElemId(0), Some(HysteresisModel::Retrograde));
    model.set_member_hysteresis(ElemId(0), HysteresisModel::OriginOriented);
    assert!(ensure_nonlinear_input_for_kind(&model, AnalysisKind::TimeHistory).is_ok());
    assert!(ensure_nonlinear_input_for_kind(&model, AnalysisKind::Incremental).is_err());
    model.set_member_hysteresis(ElemId(0), HysteresisModel::Retrograde);
    model.load_cases.push(LoadCase {
        origin: Default::default(),
        id: LoadCaseId(0),
        name: "長期".into(),
        kind: LoadCaseKind::Dead,
        nodal: vec![],
        member: vec![MemberLoad::full_length_uniform(
            ElemId(0),
            [0.0, 0.0, -1.0],
            6000.0,
            10.0,
        )],
    });
    assert!(ensure_rc_beam_reference_loads(&model, &[]).is_ok());
    assert!(ensure_rc_beam_reference_loads(&model, &[LoadCaseId(0)])
        .unwrap_err()
        .contains("一定せん断・三角形"));
    directional_reference(&mut model, [None; 2]);
    assert!(ensure_rc_beam_reference_loads(&model, &[LoadCaseId(0)]).is_ok());
    model.set_member_rc_beam_reference(ElemId(0), None);
    let reason = ensure_nonlinear_input(&model).unwrap_err();
    assert!(reason.contains("未指定"));
    assert!(public_generation_diagnostic(&model).contains("未指定"));
    let view = crate::factory::build_hinge_view(
        &model.elements[0],
        &model,
        crate::factory::StrengthBasis::Nominal,
        AnalysisKind::Incremental,
        0.0,
        8,
        24,
    )
    .unwrap();
    assert!(view.backbone.is_none());
    assert!(view.unavailability_reason.unwrap().contains("未指定"));
}

#[test]
fn rc_alpha_materials_are_required_and_explicit_basis_never_falls_back_to_other_laws() {
    use sepika_core::model::{AnalysisKind, HysteresisModel};
    let model = explicit_rc_reference_fixture();
    for role in ["Ec", "Es"] {
        let mut missing = model.clone();
        if role == "Ec" {
            missing.sections[0].material = None;
        } else {
            missing.sections[0].rebar_material = None;
        }
        let error =
            crate::factory::springs::flexural_alpha_y_checked(&missing.elements[0], &missing)
                .unwrap_err();
        assert!(error.to_string().contains(role), "{error}");
    }
    for rule in [HysteresisModel::Standard, HysteresisModel::SteelBuckling] {
        let mut other = model.clone();
        other.set_member_hysteresis(ElemId(0), rule);
        assert!(ensure_nonlinear_input_for_kind(&other, AnalysisKind::Incremental).is_err());
        assert!(public_generation_diagnostic(&other).contains("対象外"));
    }
}

#[test]
fn rc_reference_cracking_uses_the_same_rectangular_geometry_as_alpha_and_yield() {
    use sepika_core::model::AnalysisKind;
    let model = explicit_rc_reference_fixture();
    let view = |model: &Model| {
        crate::factory::build_hinge_view(
            &model.elements[0],
            model,
            crate::factory::StrengthBasis::Nominal,
            AnalysisKind::Incremental,
            0.0,
            8,
            24,
        )
        .unwrap()
    };
    let before = view(&model);
    let mut supplied = model;
    supplied.sections[0].depth = 1200.0;
    supplied.sections[0].property_basis.depth = sepika_core::model::PropertyBasis::Supplied;
    assert!(ensure_nonlinear_input(&supplied).is_ok());
    let after = view(&supplied);
    assert_eq!(before.total_backbone, after.total_backbone);
    assert_eq!(before.backbone, after.backbone);
    let mc = after.total_backbone.unwrap()[1][1];
    assert!((mc - 0.56 * 24.0_f64.sqrt() * 24_660_403.2).abs() < 1e-6);
}

#[test]
fn rc_alpha_checks_each_material_before_their_ratio() {
    let model = explicit_rc_reference_fixture();
    assert!(crate::factory::springs::flexural_alpha_y_checked(&model.elements[0], &model).is_ok());
    for (index, role) in [(0, "Ec"), (1, "Es")] {
        for value in [0.0, -1.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            let mut invalid = model.clone();
            invalid.materials[index].young = value;
            let error =
                crate::factory::springs::flexural_alpha_y_checked(&invalid.elements[0], &invalid)
                    .unwrap_err();
            assert!(error.to_string().contains(role), "{error}");
        }
    }
    let mut both_negative = model;
    both_negative.materials[0].young = -20000.0;
    both_negative.materials[1].young = -200000.0;
    assert!(crate::factory::springs::flexural_alpha_y_checked(
        &both_negative.elements[0],
        &both_negative
    )
    .is_err());
}

#[test]
fn unsupported_concentrated_rc_law_never_falls_through_to_takeda_without_basis() {
    use sepika_core::model::{AnalysisKind, HysteresisModel};
    let mut model = explicit_rc_reference_fixture();
    model.set_member_rc_beam_reference(ElemId(0), None);
    model.set_member_hysteresis(ElemId(0), HysteresisModel::OriginOriented);
    for kind in [AnalysisKind::Incremental, AnalysisKind::TimeHistory] {
        let reason = ensure_nonlinear_input_for_kind(&model, kind).unwrap_err();
        assert!(reason.contains("原点指向型"), "{reason}");
        assert!(reason.contains("未対応"), "{reason}");
        assert_eq!(public_generation_diagnostic_for_kind(&model, kind), reason);
        let view = crate::factory::build_hinge_view(
            &model.elements[0],
            &model,
            crate::factory::StrengthBasis::Nominal,
            kind,
            0.0,
            8,
            24,
        )
        .unwrap();
        assert!(view.backbone.is_none());
        assert!(view.total_backbone.is_none());
        assert!(view.unavailability_reason.unwrap().contains("原点指向型"));
    }
    // 未実行側の指定が対応済みの実行側を拒否する根拠にはならない。
    model.set_member_rc_beam_reference(
        ElemId(0),
        Some(sepika_core::model::RcBeamReference::AntisymmetricHalfMemberWithoutAxialForce),
    );
    model.set_member_hysteresis_th(ElemId(0), Some(HysteresisModel::Takeda));
    assert!(ensure_nonlinear_input_for_kind(&model, AnalysisKind::TimeHistory).is_ok());
    assert!(ensure_nonlinear_input_for_kind(&model, AnalysisKind::Incremental).is_err());
}

#[test]
fn explicit_rc_basis_rejects_every_other_resolved_element_path() {
    use sepika_core::model::AnalysisKind;
    let base = explicit_rc_reference_fixture();
    let mut fiber = base.clone();
    fiber.elements[0].force_regime = ForceRegime::Fiber;
    let mut variants = vec![fiber];
    for element_kind in [
        ElementKind::Wall,
        ElementKind::PanelZone,
        ElementKind::Brace,
        ElementKind::NodalSpring,
        ElementKind::Damper,
    ] {
        let mut model = base.clone();
        model.elements[0].kind = element_kind;
        variants.push(model);
    }
    let mut column = base;
    column.sections[0].frame_use = Some(sepika_core::model::FrameSectionUse::Column);
    variants.push(column);
    for model in variants {
        for kind in [AnalysisKind::Incremental, AnalysisKind::TimeHistory] {
            let reason = ensure_nonlinear_input_for_kind(&model, kind).unwrap_err();
            assert!(reason.contains("材端集中ばね専用"), "{reason}");
            assert_eq!(public_generation_diagnostic_for_kind(&model, kind), reason);
            let view = crate::factory::build_hinge_view(
                &model.elements[0],
                &model,
                crate::factory::StrengthBasis::Nominal,
                kind,
                0.0,
                8,
                24,
            )
            .unwrap();
            assert!(view.backbone.is_none());
            assert!(view.total_backbone.is_none());
            assert!(view.mn_surface.is_none());
            assert!(view
                .unavailability_reason
                .unwrap()
                .contains("材端集中ばね専用"));
        }
    }
}

#[test]
fn unspecified_rc_basis_preserves_the_existing_fiber_path() {
    use sepika_core::model::AnalysisKind;
    let mut model = explicit_rc_reference_fixture();
    model.set_member_rc_beam_reference(ElemId(0), None);
    model.elements[0].force_regime = ForceRegime::Fiber;
    for kind in [AnalysisKind::Incremental, AnalysisKind::TimeHistory] {
        assert!(ensure_nonlinear_input_for_kind(&model, kind).is_ok());
        let view = crate::factory::build_hinge_view(
            &model.elements[0],
            &model,
            crate::factory::StrengthBasis::Nominal,
            kind,
            0.0,
            8,
            24,
        )
        .unwrap();
        assert!(view.unavailability_reason.is_none());
        assert!(view.mn_surface.is_some());
        let _element = crate::factory::build_nonlinear_behavior(
            &model.elements[0],
            &model,
            crate::factory::StrengthBasis::Nominal,
            kind,
            None,
        );
    }
}

#[test]
fn rc梁の時刻歴と増分で主筋の材料強度を一度だけ反映する() {
    use crate::behavior::{Ctx, LocalVec};
    use crate::factory::{build_hinge_view, build_nonlinear_behavior, StrengthBasis};
    use sepika_core::model::AnalysisKind;

    let mut model = explicit_rc_reference_fixture();
    for (factor, my_nmm) in [
        (None, 351_058_752.),
        (Some(1.), 319_144_320.),
        (Some(1.05), 335_101_536.),
    ] {
        model.materials[1].strength_factor = factor;
        let data = &model.elements[0];
        let axis = crate::frame::beam::BeamElement::new(data, &model).axis;
        for kind in [AnalysisKind::Incremental, AnalysisKind::TimeHistory] {
            let basis = StrengthBasis::MaterialStrength;
            let view = build_hinge_view(data, &model, basis, kind, 0., 8, 24).unwrap();
            assert!((view.total_backbone.unwrap()[2][1] - my_nmm).abs() < 1e-5);
            let mut beam = build_nonlinear_behavior(data, &model, basis, kind, None);
            let ctx = Ctx { model: &model };
            let mut local = [0.; 12];
            local[5] = 0.012;
            local[11] = 0.012;
            beam.update_state(
                &LocalVec {
                    data: axis.rotate_to_global(&local).into_iter().collect(),
                },
                true,
                &ctx,
            )
            .unwrap();
            let force = beam.internal_force(&ctx);
            let end_forces = axis.rotate_to_local(&std::array::from_fn(|i| force.data[i]));
            for moment_nmm in [end_forces[5], end_forces[11]] {
                assert!((moment_nmm - my_nmm).abs() < 0.1, "{moment_nmm}");
            }
        }
    }
}

#[test]
fn rc_reference_backbone_diagnostics_follow_the_actual_strength_basis() {
    use crate::factory::StrengthBasis;
    use sepika_core::model::AnalysisKind;
    let mut base = explicit_rc_reference_fixture();
    base.materials.push(Material {
        id: MaterialId(3),
        ..base.materials[1].clone()
    });
    base.sections[0].shear_rebar_material = Some(MaterialId(3));
    let view = |model: &Model, basis| {
        crate::factory::build_hinge_view(
            &model.elements[0],
            model,
            basis,
            AnalysisKind::Incremental,
            0.0,
            8,
            24,
        )
        .unwrap()
    };
    let nominal = view(&base, StrengthBasis::Nominal).total_backbone.unwrap();
    for factor in [0.1, 0.0, -1.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        let mut model = base.clone();
        model.materials[1].strength_factor = Some(factor);
        assert!(ensure_nonlinear_input_with_basis(
            &model,
            AnalysisKind::Incremental,
            StrengthBasis::Nominal
        )
        .is_ok());
        assert_eq!(
            view(&model, StrengthBasis::Nominal).total_backbone.as_ref(),
            Some(&nominal)
        );
        let reason = ensure_nonlinear_input_with_basis(
            &model,
            AnalysisKind::Incremental,
            StrengthBasis::MaterialStrength,
        )
        .unwrap_err();
        let unavailable = view(&model, StrengthBasis::MaterialStrength);
        assert_eq!(
            ensure_nonlinear_input_for_kind(&model, AnalysisKind::TimeHistory).unwrap_err(),
            reason
        );
        assert!(unavailable.backbone.is_none());
        assert!(unavailable.total_backbone.is_none());
        assert!(reason.contains(&unavailable.unavailability_reason.unwrap()));
        let result = std::panic::catch_unwind(|| {
            crate::factory::build_nonlinear_behavior(
                &model.elements[0],
                &model,
                StrengthBasis::MaterialStrength,
                AnalysisKind::Incremental,
                None,
            )
        });
        let factory_reason = *result.err().unwrap().downcast::<String>().unwrap();
        assert_eq!(factory_reason, reason);
        assert!(reason.contains("割増は空欄または 1.0～1.1"), "{reason}");
    }
    let mut enhanced = base.clone();
    enhanced.materials[1].strength_factor = Some(1.1);
    assert!(ensure_nonlinear_input_with_basis(
        &enhanced,
        AnalysisKind::Incremental,
        StrengthBasis::MaterialStrength
    )
    .is_ok());
    let backbone = view(&enhanced, StrengthBasis::MaterialStrength)
        .total_backbone
        .unwrap();
    assert!((backbone[2][1] - nominal[2][1] * 1.1).abs() < 1e-6);
}

#[test]
fn finite_extreme_g_rejects_computed_beam_stiffness_without_a_material_upper_limit() {
    use crate::behavior::{ElementBehavior, MassOption};
    use crate::frame::beam::BeamElement;
    let mut model = beam_model(steel_h_section(), steel_material());
    for end_cond in [
        [EndCondition::Fixed; 2],
        [EndCondition::Pinned, EndCondition::Fixed],
        [
            EndCondition::SemiRigid { k_theta: 1.0e9 },
            EndCondition::Fixed,
        ],
    ] {
        model.elements[0].end_cond = end_cond;
        model.materials[0].shear = Some(80_000.0);
        let mut beam = BeamElement::try_new(&model.elements[0], &model).unwrap();
        assert!(beam.try_mass_matrix(MassOption::Consistent).is_ok());
        assert!(elastic_stiffness_input_issue(&model.elements[0], &model).is_none());
        model.materials[0].shear = Some(f64::MAX);
        let reason = BeamElement::try_new(&model.elements[0], &model)
            .err()
            .unwrap();
        assert!(
            reason.contains("部材 ID 0") && reason.contains("GJ/L") && reason.contains("非有限"),
            "{reason}"
        );
        assert_eq!(
            elastic_stiffness_input_issue(&model.elements[0], &model),
            Some(reason.clone())
        );
        for analysis in [
            sepika_core::model::AnalysisKind::Incremental,
            sepika_core::model::AnalysisKind::TimeHistory,
        ] {
            assert!(ensure_nonlinear_input_for_kind(&model, analysis)
                .unwrap_err()
                .contains(&reason));
        }
        beam.g = f64::MAX;
        assert_eq!(
            beam.try_mass_matrix(MassOption::Consistent).err().unwrap(),
            reason
        );
    }
    model.sections[0].shape = None;
    model.sections[0].j = 0.0;
    model.sections[0].property_basis.area = sepika_core::model::PropertyBasis::Supplied;
    model.sections[0].property_basis.j = sepika_core::model::PropertyBasis::Supplied;
    model.elements[0].end_cond = [EndCondition::Fixed; 2];
    let beam = BeamElement::try_new(&model.elements[0], &model).unwrap();
    assert_eq!(beam.g, f64::MAX);
    assert!(beam.local_stiffness().data.iter().all(|v| v.is_finite()));
}

mod common_frame;
mod rc_beam_peak;

fn directional_reference(model: &mut Model, slab_tension_area_mm2: [Option<u32>; 2]) {
    model.set_member_rc_beam_reference(
        ElemId(0),
        Some(sepika_core::model::RcBeamReference::DirectionalHalfSpan {
            slab_tension_area_mm2,
        }),
    );
}

#[test]
fn antisymmetric_rc_beam_holds_yield_moment_after_load_reversal() {
    use sepika_core::model::HysteresisModel::*;
    let mut model = explicit_rc_reference_fixture();
    model.nodes[1].coord[0] = 3600.;
    for rule in [Takeda, Retrograde, MaxPointOriented] {
        let [(mut spring, backbone), _] = crate::factory::build_flexural_springs(
            &model.elements[0],
            &model,
            rule,
            StrengthBasis::Nominal,
        );
        let theta_y_rad = backbone.points[2][0];
        for ratio in [2.0, -2.0, 3.0, -5.0] {
            let (moment_nmm, tangent) = spring.trial(ratio * theta_y_rad);
            assert!(
                (moment_nmm - ratio.signum() * 319144320.).abs() < 1e-5,
                "{rule:?} {ratio} {moment_nmm} {tangent}"
            );
            assert_eq!(tangent, 0.);
            spring.commit();
        }
    }
}

#[test]
fn directional_half_span_keeps_the_actual_end_sections_and_local_signs() {
    use sepika_core::model::HysteresisModel::*;
    let mut model = explicit_rc_reference_fixture();
    model.nodes[1].coord[0] = 3600.;
    model.sections[0].frame_use = Some(sepika_core::model::FrameSectionUse::Girder);
    let mut section = model.sections[0].clone();
    section.id = SectionId(1);
    let Some(SectionShape::RcBeamRect { rebar, .. }) = section.shape.as_mut() else {
        unreachable!()
    };
    rebar.bottom = vec![2];
    model.sections.push(section);
    model.set_member_end_sections(ElemId(0), [Some(SectionId(1)), None]);
    directional_reference(&mut model, [None; 2]);
    assert_eq!(
        crate::factory::hinge_section_positions(&model.elements[0], &model),
        [
            sepika_core::model::MemberPosition::I,
            sepika_core::model::MemberPosition::J
        ]
    );
    for rule in [Takeda, Retrograde, MaxPointOriented] {
        model.set_member_hysteresis(ElemId(0), rule);
        ensure_nonlinear_input(&model).unwrap();
        let springs = crate::factory::build_flexural_springs(
            &model.elements[0],
            &model,
            rule,
            StrengthBasis::Nominal,
        );
        for (idx, (spring, backbone)) in springs.iter().enumerate() {
            let neg = backbone.negative_points.as_ref().unwrap();
            // SD345、重心間距離480 mm。i端下のみ2-D29、他は3-D29。
            assert!((spring.probe(backbone.points[2][0]).0 - 319144320.).abs() < 1e-5);
            let expected = if idx == 0 { 212762880. } else { 319144320. };
            assert!((spring.probe(-neg[2][0]).0 + expected).abs() < 1e-5);
            for (points, sign, moment_nmm) in
                [(&backbone.points, 1., 319144320.), (neg, -1., expected)]
            {
                let (moment, tangent) = spring.probe(sign * 2. * points[2][0]);
                assert!((moment - sign * moment_nmm).abs() < 1e-5);
                assert_eq!(tangent, 0.);
                assert_eq!(points[3][1], points[2][1]);
            }
            let view = crate::factory::build_hinge_view_at_end(
                &model.elements[0],
                &model,
                StrengthBasis::Nominal,
                AnalysisKind::Incremental,
                0.,
                [8, 24],
                idx,
            )
            .unwrap();
            assert!(!view.assumed_center_section);
            assert!((view.negative_backbone.unwrap()[2][1] - expected).abs() < 1e-5);
            let th = crate::factory::build_hinge_view_at_end(
                &model.elements[0],
                &model,
                StrengthBasis::MaterialStrength,
                AnalysisKind::TimeHistory,
                0.,
                [8, 24],
                idx,
            )
            .unwrap();
            let my_nmm = if idx == 0 { 234_039_168. } else { 351_058_752. };
            assert!((th.negative_backbone.unwrap()[2][1] - my_nmm).abs() < 1e-5);
        }
    }
}

#[test]
fn directional_flange_needs_confirmed_area_and_checks_effective_width_ratio() {
    let mut model = slab_fixture();
    model.sections[1].material = Some(MaterialId(0));
    let Some(SectionShape::RcBeamRect { rebar, .. }) = model.sections[0].shape.as_mut() else {
        unreachable!()
    };
    rebar.main_dia = sepika_core::section_shape::RebarSize::Standard(
        sepika_core::section_shape::StandardRebar::D29,
    );
    rebar.top = vec![4];
    rebar.bottom = vec![4];
    model.materials[0].young = 24000.;
    model.materials[0].density = 2.4e-9;
    model.set_member_hysteresis(ElemId(0), sepika_core::model::HysteresisModel::Takeda);
    let check = |model: &Model| {
        crate::factory::rc_beam_reference_input_issue(
            &model.elements[0],
            model,
            AnalysisKind::Incremental,
            StrengthBasis::Nominal,
        )
    };
    assert!(
        crate::factory::beam_reference_diagnostics(&model.elements[0], &model)
            .0
            .is_none()
    );
    directional_reference(&mut model, [None, Some(0)]);
    let issue = check(&model).unwrap();
    assert!(issue.contains("未確認"), "{issue}");
    directional_reference(&mut model, [Some(300), Some(0)]);
    assert_eq!(check(&model), None);
    let [i, j] =
        crate::factory::directional_limits(&model.elements[0], &model, StrengthBasis::Nominal)
            .unwrap();
    assert!(i.yield_nmm[0] > j.yield_nmm[1]);
    assert_eq!(i.yield_nmm[1], j.yield_nmm[0]);
    assert!(i.crack_nmm[0] > i.crack_nmm[1]);
    if let Some(SectionShape::RcBeamRect { rebar, .. }) = model.sections[0].shape.as_mut() {
        rebar.bottom = vec![2];
    }
    assert_eq!(check(&model), None);
    let (assumption, sections) =
        crate::factory::beam_reference_diagnostics(&model.elements[0], &model);
    assert_eq!(assumption.unwrap().code, "D03006");
    let lower: Vec<_> = sections
        .iter()
        .filter(|s| s.ratios.pt_alpha_ratio < 0.004)
        .collect();
    assert_eq!(lower.len(), 2);
    assert_eq!(
        [lower[0].position, lower[1].position],
        ["i端下端引張", "j端下端引張"]
    );
    assert!(lower.iter().all(|s| s.ratios.pt_yield_ratio >= 0.004));
}
