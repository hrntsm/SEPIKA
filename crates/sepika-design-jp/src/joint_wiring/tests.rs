use super::*;
use crate::design_load::MemberLoadSource;
use crate::CheckResult;
use sepika_core::dof::Dof6Mask;
use sepika_core::ids::{ElemId, MaterialId, NodeId, SectionId};
use sepika_core::model::ElementKind;
use sepika_core::model::{
    ElementData, EndCondition, ForceRegime, LocalAxis, Material, MaterialCategory,
    MultiOpeningMode, Node, RigidZone, Section, WallAttr, WallOpening,
};
use sepika_core::section_shape::SectionShape;
use smallvec::SmallVec;

/// 矩形壁（4000×3000, t=180）1 枚のモデル。
/// `wall_attr` を指定すると `model.wall_attrs` に登録する。
fn wall_model(wall_attr: Option<WallAttr>) -> Model {
    wall_model_sized(4000.0, 3000.0, 180.0, wall_attr)
}

/// 矩形壁（`l`×`h`, 厚さ `thickness`）1 枚のモデル。
/// `wall_model` の寸法可変版（近接開口・包絡開口のテストで、開口周比 r0
/// を任意の壁面積に対して調整するために用いる）。
///
fn wall_model_sized(l: f64, h: f64, thickness: f64, wall_attr: Option<WallAttr>) -> Model {
    let mut nodes: Vec<Node> = Vec::new();
    let coords = [[0.0, 0.0, 0.0], [l, 0.0, 0.0], [l, 0.0, h], [0.0, 0.0, h]];
    for (i, c) in coords.iter().enumerate() {
        nodes.push(Node {
            id: NodeId(i as u32),
            coord: *c,
            restraint: if i < 2 {
                Dof6Mask::FIXED
            } else {
                Dof6Mask::FREE
            },
            mass: None,
            story: None,
            support_spring: None,
        });
    }
    let mut sections = vec![Section {
        frame_use: None,
        id: SectionId(0),
        name: "wall".to_string(),
        area: 0.0,
        iy: 1.0,
        iz: 1.0,
        j: 1.0,
        depth: 0.0,
        width: 0.0,
        as_y: 0.0,
        as_z: 0.0,
        floor: None,
        panel_thickness: None,
        thickness: Some(thickness),
        shape: Some(SectionShape::RcWall {
            thickness,
            bars: {
                use sepika_core::section_shape::{StandardRebar, WallBar, WallBars};
                WallBars::both(WallBar::single(
                    StandardRebar::D10,
                    71.33 / (thickness * 0.006),
                ))
            },
        }),
        material: Some(MaterialId(0)),
        rebar_material: Some(MaterialId(1)),
        shear_rebar_material: Some(MaterialId(1)),
        property_basis: Default::default(),
    }];
    let mut girder = Section::zero(SectionId(1), "G".into());
    girder.frame_use = Some(sepika_core::model::FrameSectionUse::Girder);
    girder.material = Some(MaterialId(0));
    sections.push(girder);
    let materials = vec![
        Material {
            approved_rebar: Default::default(),
            strength_factor: None,
            concrete_class: Default::default(),
            id: MaterialId(0),
            name: "Fc24".to_string(),
            category: MaterialCategory::Concrete,
            young: 23000.0,
            poisson: 0.2,
            density: 2.4e-9,
            shear: None,
            fc: Some(24.0),
            fy: None,
        },
        Material {
            approved_rebar: Default::default(),
            strength_factor: None,
            concrete_class: Default::default(),
            id: MaterialId(1),
            name: "SD345".to_string(),
            category: MaterialCategory::Rebar,
            young: 205000.0,
            poisson: 0.3,
            density: 7.85e-9,
            shear: None,
            fc: None,
            fy: Some(345.0),
        },
    ];
    let frame_member = |id: u32, n0: u32, n1: u32| ElementData {
        id: ElemId(id),
        kind: ElementKind::Beam,
        nodes: {
            let mut v: SmallVec<[NodeId; 8]> = SmallVec::new();
            v.push(NodeId(n0));
            v.push(NodeId(n1));
            v
        },
        section: Some(SectionId(1)),
        local_axis: LocalAxis {
            ref_vector: [0.0, 1.0, 0.0],
        },
        end_cond: [EndCondition::Fixed, EndCondition::Fixed],
        force_regime: ForceRegime::default(),
        rigid_zone: RigidZone::default(),
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        plastic_zone: None,
        spring: None,
    };
    let elements = vec![
        ElementData {
            id: ElemId(0),
            kind: ElementKind::Wall,
            nodes: {
                let mut v: SmallVec<[NodeId; 8]> = SmallVec::new();
                v.push(NodeId(0));
                v.push(NodeId(1));
                v.push(NodeId(2));
                v.push(NodeId(3));
                v
            },
            section: Some(SectionId(0)),
            local_axis: LocalAxis {
                ref_vector: [0.0, 0.0, 1.0],
            },
            end_cond: [EndCondition::Fixed, EndCondition::Fixed],
            force_regime: ForceRegime::default(),
            rigid_zone: RigidZone::default(),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            plastic_zone: None,
            spring: None,
        },
        frame_member(1, 0, 1),
        frame_member(2, 3, 2),
    ];
    Model {
        nodes,
        elements,
        sections,
        materials,
        wall_attrs: wall_attr.into_iter().collect(),
        ..Default::default()
    }
}

/// 壁要素 ElemId(0) の耐震壁(RC)検定結果（なければ None）。
fn wall_check_result(model: &Model, forces: ForcesAt<'_>) -> Option<CheckResult> {
    wall_check_outcome(model, forces).and_then(|outcome| match outcome {
        CheckOutcome::Checked(cr) => Some(cr),
        CheckOutcome::Skipped { .. } => None,
    })
}

/// 壁要素 ElemId(0) の耐震壁(RC)検定アウトカム（検定不能なら `Skipped`）。
fn wall_check_outcome(model: &Model, forces: ForcesAt<'_>) -> Option<CheckOutcome> {
    let member_forces = vec![(ElemId(0), forces)];
    collect_joint_checks(model, &member_forces, LoadTerm::Short)
        .into_iter()
        .find(|(_, label, _)| label == "耐震壁(RC)")
        .map(|(_, _, outcome)| outcome)
}

#[test]
fn trapezoidal_wall_long_term_identifies_narrow_end_using_in_plane_shear() {
    let mut model = wall_model(None);
    model.nodes[2].coord[0] = 3500.0;
    model.nodes[3].coord[0] = 500.0;
    let forces = [
        (0.0, [0.0, 430_000.0, 900_000.0, 0.0, 0.0, 0.0]),
        (0.5, [0.0, 430_000.0, 900_000.0, 0.0, 0.0, 0.0]),
        (1.0, [0.0, 430_000.0, 900_000.0, 0.0, 0.0, 0.0]),
    ];
    let rows = collect_wall_design_checks(
        &model,
        &[(ElemId(0), &forces)],
        LoadTerm::Long,
        None,
        "G+P",
        None,
    );
    let CheckOutcome::Checked(result) = &rows[0].outcome else {
        panic!("無開口の台形壁は上下端で照査できる: {:?}", rows[0]);
    };
    assert!(result.detail.contains("上端"), "{result:?}");
    assert!(result.components[0].detail.contains("l=3000.0 mm"));
    assert!((result.ratio() - 1.091).abs() < 0.01, "{result:?}");

    let rows = collect_wall_design_checks(
        &model,
        &[(ElemId(0), &forces[..2])],
        LoadTerm::Long,
        None,
        "G+P",
        None,
    );
    assert!(
        matches!(&rows[0].outcome, CheckOutcome::Skipped {reason} if reason.contains("上下端の応答不足"))
    );

    let mut malformed = forces;
    malformed[1].1[1] = f64::NAN;
    let rows = collect_joint_checks(&model, &[(ElemId(0), &malformed)], LoadTerm::Long);
    assert!(rows.iter().any(|(_, label, outcome)| label == "耐震壁(RC)"
        && matches!(
            outcome, CheckOutcome::Skipped {reason} if reason.contains("支配断面")
        )));
}

#[test]
fn damage_control_q1_fallback_requires_wall_thickness_for_clear_height() {
    let mut model = wall_with_columns_model();
    model.nodes[2].coord[2] = 6000.0;
    model.nodes[3].coord[2] = 6000.0;
    model.sections[0].shear_rebar_material = None;
    if let Some(SectionShape::RcWall { thickness, .. }) = &mut model.sections[0].shape {
        *thickness = 120.0;
    }
    let forces = [(0.0, [0.0, 100_000.0, 0.0, 0.0, 0.0, 0.0])];
    assert!(matches!(
        wall_check_outcome(&model, &forces),
        Some(CheckOutcome::Skipped { reason })
            if reason.contains("19条7(1)") && reason.contains("下限 180.0 mm")
    ));
}

#[test]
fn wall_with_mildly_inclined_side_column_requires_horizontal_section_geometry() {
    let mut model = wall_with_columns_model();
    model.nodes[2].coord[0] += 100.0;
    let forces = [(0.0, [0.0, 100_000.0, 0.0, 0.0, 0.0, 0.0]); 1];
    assert!(matches!(
        wall_check_outcome(&model, &forces),
        Some(CheckOutcome::Skipped { reason })
            if reason.contains("傾斜する側柱 ID 4") && reason.contains("水平切断面")
    ));
}

#[test]
fn wall_side_column_without_main_bars_cannot_supply_q2() {
    let mut model = wall_with_columns_model();
    let Some(SectionShape::RcColumnRect { rebar, .. }) = &mut model.sections[1].shape else {
        panic!("側柱の配筋断面が必要です");
    };
    rebar.x.clear();
    rebar.y.clear();
    let forces = |q| [(0.0, [0.0, q, 0.0, 0.0, 0.0, 0.0])];
    let Some(CheckOutcome::Checked(low)) = wall_check_outcome(&model, &forces(100_000.0)) else {
        panic!("Q1に基づく損傷制御の適合判定が必要です");
    };
    assert!(low.components[0].detail.contains("Q1に基づく適合"));
    assert!(low.components[0].detail.contains("主筋配筋が不足"));
    assert!(matches!(
        wall_check_outcome(&model, &forces(2_000_000.0)),
        Some(CheckOutcome::Skipped { reason }) if reason.contains("有効せい d")
    ));
}

#[test]
fn wall_concrete_uses_outside_dimensions_and_records_centerline_substitution() {
    let mut model = wall_with_columns_model();
    model.materials[0].fc = Some(24.0);
    let forces = [(0.0, [0.0, 560_000.0, 0.0, 0.0, 0.0, 0.0])];
    let verify = |model: &Model, expected: f64, dimension: &str, substitute| {
        let rows = collect_wall_design_checks(
            model,
            &[(ElemId(0), &forces)],
            LoadTerm::Long,
            None,
            "G+P",
            None,
        );
        let CheckOutcome::Checked(result) = &rows[0].outcome else {
            panic!("長期許容せん断の検定結果が必要: {:?}", rows[0]);
        };
        assert!(
            result.components[0].detail.contains(dimension),
            "{result:?}"
        );
        assert!((result.ratio() - expected).abs() < 0.005, "{result:?}");
        assert_eq!(result.detail.contains("柱心間距離"), substitute);
    };
    verify(&model, 0.926, "l=4600.0 mm", false);
    model.sections[1].shape = None;
    verify(&model, 1.065, "l=4000.0 mm", true);
}

fn continuous_wall_model(extra_spans: &[f64]) -> Model {
    let mut model = wall_with_columns_model();
    let mut left = [1, 2];
    for &length in extra_spans {
        let bottom = model.nodes.len() as u32;
        let top = bottom + 1;
        for (source, id) in [(left[0], bottom), (left[1], top)] {
            let mut node = model.nodes[source as usize].clone();
            node.id = NodeId(id);
            node.coord[0] += length;
            model.nodes.push(node);
        }
        for (source, nodes) in [
            (0, vec![left[0], bottom, top, left[1]]),
            (1, vec![left[0], bottom]),
            (2, vec![left[1], top]),
            (4, vec![bottom, top]),
        ] {
            let mut element = model.elements[source].clone();
            element.id = ElemId(model.elements.len() as u32);
            element.nodes = nodes.into_iter().map(NodeId).collect();
            model.elements.push(element);
        }
        left = [bottom, top];
    }
    model
}

fn continuous_wall_checks(model: &Model, term: LoadTerm, shears: &[f64]) -> Vec<CheckOutcome> {
    let responses: Vec<_> = shears
        .iter()
        .map(|&q| [(0.0, [0.0, q, 0.0, 0.0, 0.0, 0.0])])
        .collect();
    let batch: Vec<_> = [0, 5, 9]
        .into_iter()
        .zip(&responses)
        .map(|(id, f)| (ElemId(id), f.as_slice()))
        .collect();
    collect_wall_design_checks(model, &batch, term, None, "G+P", None)
        .into_iter()
        .filter(|w| w.kind == crate::wall_check::WallCheckKind::AllowableShear)
        .map(|w| w.outcome)
        .collect()
}

#[test]
fn continuous_wall_counts_middle_column_once_and_keeps_signed_span_forces() {
    let model = continuous_wall_model(&[4000.0]);
    for (term, qa) in [
        (LoadTerm::Long, 877_200.0),
        (LoadTerm::Short, 4_836_206.049),
    ] {
        let checks = continuous_wall_checks(&model, term, &[500_000.0, -400_000.0]);
        assert_eq!(checks.len(), 2);
        for outcome in checks {
            let CheckOutcome::Checked(result) = outcome else {
                panic!("{outcome:?}")
            };
            assert!(result.detail.contains("連続2スパン全体"));
            assert!(result.detail.contains("壁 ID 5 Q=-400000.0 N"));
            assert!(
                result.components[0].detail.contains("l=8600.0 mm"),
                "{result:?}"
            );
            assert!((result.ratio() - 100_000.0 / qa).abs() < 1e-8, "{result:?}");
        }
    }
}

#[test]
fn continuous_wall_uses_each_panel_reinforcement_and_normalizes_reversed_span() {
    let mut model = continuous_wall_model(&[6000.0, 3000.0]);
    let mut section = model.sections[0].clone();
    section.id = SectionId(3);
    if let Some(SectionShape::RcWall { thickness, bars }) = &mut section.shape {
        bars.horizontal.pitch_mm = bars.horizontal.dia.area_mm2() / (*thickness * (0.004));
    }
    model.sections.push(section);
    model.elements[5].section = Some(SectionId(3));
    model.elements[5].nodes = [4, 1, 2, 5].map(NodeId).into_iter().collect();
    let checks =
        continuous_wall_checks(&model, LoadTerm::Short, &[100_000.0, -300_000.0, 200_000.0]);
    assert_eq!(checks.len(), 3);
    for outcome in checks {
        let CheckOutcome::Checked(result) = outcome else {
            panic!("{outcome:?}")
        };
        assert!(
            result.components[0].detail.contains("l=13600.0 mm"),
            "{result:?}"
        );
        assert!(
            (result.ratio() - 600_000.0 / 6_019_347.271).abs() < 1e-8,
            "{result:?}"
        );
    }
}

#[test]
fn continuous_wall_does_not_cut_out_spans_when_one_is_unsupported() {
    let mut model = continuous_wall_model(&[6000.0, 3000.0]);
    let skipped = |model: &Model, q: &[f64]| {
        let checks = continuous_wall_checks(model, LoadTerm::Long, q);
        assert_eq!(checks.len(), 3);
        assert!(
            checks
                .iter()
                .all(|r| matches!(r, CheckOutcome::Skipped { .. })),
            "{checks:?}"
        );
    };
    skipped(&model, &[10.0, 20.0]);
    model.elements[7].end_cond[0] = EndCondition::Pinned;
    skipped(&model, &[10.0, 20.0, 30.0]);
    model.elements[7].end_cond[0] = EndCondition::Fixed;
    set_wall_openings(&mut model, vec![opening_at(300.0, 800.0, 700.0, 500.0)]);
    skipped(&model, &[10.0, 20.0, 30.0]);
    model.wall_attrs.clear();
    let mut section = model.sections[0].clone();
    section.id = SectionId(3);
    section.thickness = Some(200.0);
    if let Some(SectionShape::RcWall { thickness, .. }) = &mut section.shape {
        *thickness = 200.0;
    }
    model.sections.push(section);
    model.elements[9].section = Some(SectionId(3));
    skipped(&model, &[10.0, 20.0, 30.0]);
    model.elements[9].section = Some(SectionId(0));
    model.elements.pop();
    skipped(&model, &[10.0, 20.0, 30.0]);
}

#[test]
fn continuous_wall_damage_control_requires_q1_applicability_in_every_span() {
    let mut model = continuous_wall_model(&[4000.0]);
    model.sections[0].shear_rebar_material = None;
    let checks = continuous_wall_checks(&model, LoadTerm::Short, &[700_000.0, 615_800.0]);
    assert!(checks.iter().all(|r| matches!(r, CheckOutcome::Checked(result)
        if result.components[0].detail.contains("Q1に基づく適合") && (result.ratio() - 1.0).abs() < 1e-10)), "{checks:?}");
    let checks = continuous_wall_checks(&model, LoadTerm::Short, &[700_000.0, 615_801.0]);
    assert!(checks
        .iter()
        .all(|r| matches!(r, CheckOutcome::Skipped { .. })));
    let mut section = model.sections[0].clone();
    section.id = SectionId(3);
    if let Some(SectionShape::RcWall { thickness, bars }) = &mut section.shape {
        bars.vertical.pitch_mm = bars.vertical.dia.area_mm2() / (*thickness * (0.002));
    }
    model.sections.push(section);
    model.elements[5].section = Some(SectionId(3));
    let checks = continuous_wall_checks(&model, LoadTerm::Short, &[10.0, 20.0]);
    assert!(checks
        .iter()
        .all(|r| matches!(r, CheckOutcome::Skipped { reason } if reason.contains("下限"))));
}

#[test]
fn continuous_wall_safety_amplifies_only_the_signed_seismic_sum() {
    use crate::wall_check::{WallSafetyRoute, WallSafetySettings};
    use sepika_element::frame::beam::MemberForces;
    let mut model = continuous_wall_model(&[4000.0]);
    model.elements[5].nodes = [4, 1, 2, 5].map(NodeId).into_iter().collect();
    let response = |q| MemberForces {
        at: vec![
            (0.0, [0.0, q, 0.0, 0.0, 0.0, 0.0]),
            (1.0, [0.0, q, 0.0, 0.0, 0.0, 0.0]),
        ],
    };
    let gravity = [
        (ElemId(0), response(-40_000.0)),
        (ElemId(5), response(-10_000.0)),
    ];
    let checks = |model: &Model, g: &[(ElemId, MemberForces)]| {
        collect_wall_safety_checks(
            model,
            &[
                (ElemId(5), response(60_000.0)),
                (ElemId(0), response(210_000.0)),
            ],
            None,
            "G+P+E",
            None,
            WallSafetySettings {
                route: Some(WallSafetyRoute::Route1),
                factor: None,
            },
            Ok(g),
        )
    };
    let rows = checks(&model, &gravity);
    assert_eq!(rows.len(), 2);
    for row in rows {
        let CheckOutcome::Checked(result) = row.outcome else {
            panic!("{row:?}")
        };
        assert!(
            result.detail.contains("QL=-30000.0 N、QE=180000.0 N"),
            "{result:?}"
        );
        assert!(result.components[0].detail.contains("QD=330000.0 N"));
    }
    assert!(checks(&model, &gravity[..1]).iter().all(
        |w| matches!(&w.outcome,CheckOutcome::Skipped { reason } if reason.contains("長期応答不足"))
    ));
    let mut opened = reinforced_wall_group();
    opened.elements[5].nodes = model.elements[5].nodes.clone();
    let rows = checks(&opened, &gravity);
    let CheckOutcome::Checked(row) = &rows[0].outcome else {
        panic!("{rows:?}")
    };
    assert!(row
        .components
        .iter()
        .any(|c| c.detail.contains("全体 QD=330000.0 N")));
    assert!(row
        .components
        .iter()
        .any(|c| c.detail.contains("スパン QD=460000.0 N")));
}

#[test]
fn wall_safety_uses_same_section_signed_gravity_and_seismic_shear() {
    use crate::wall_check::{WallCheckKind, WallSafetyRoute, WallSafetySettings, WallSkipKind};
    use sepika_element::frame::beam::MemberForces;

    let mut model = wall_model(None);
    let response = |q| MemberForces {
        at: vec![
            (0.0, [0.0, q, 0.0, 0.0, 0.0, 0.0]),
            (1.0, [0.0, q, 0.0, 0.0, 0.0, 0.0]),
        ],
    };
    let gravity = [(ElemId(0), response(-40_000.0))];
    let settings = WallSafetySettings {
        route: Some(WallSafetyRoute::Route1),
        factor: None,
    };
    for (q, expected) in [(210_000.0, "QD=460000.0 N"), (-290_000.0, "QD=-540000.0 N")] {
        let rows = collect_wall_safety_checks(
            &model,
            &[(ElemId(0), response(q))],
            None,
            "G+P±E",
            None,
            settings,
            Ok(&gravity),
        );
        assert_eq!(rows[0].kind, WallCheckKind::SafetyShear);
        let CheckOutcome::Checked(result) = &rows[0].outcome else {
            panic!("安全性の検定結果が必要: {:?}", rows[0]);
        };
        assert!(result.components[0].detail.contains(expected), "{result:?}");
        assert!(result.detail.contains("QL=-40000.0 N"), "{result:?}");
    }
    for (fy, gravity_issue, expected) in [
        (
            model.materials[1].fy,
            WallSkipKind::MissingResponse,
            WallSkipKind::MissingResponse,
        ),
        (
            None,
            WallSkipKind::MissingResponse,
            WallSkipKind::MissingInput,
        ),
        (
            Some(-1.0),
            WallSkipKind::MissingResponse,
            WallSkipKind::InvalidInput,
        ),
        (
            Some(-1.0),
            WallSkipKind::InvalidInput,
            WallSkipKind::InvalidInput,
        ),
    ] {
        model.materials[1].fy = fy;
        let rows = collect_wall_safety_checks(
            &model,
            &[(ElemId(0), response(210_000.0))],
            None,
            "G+P+E",
            None,
            settings,
            Err((gravity_issue, "長期ケースを参照できません")),
        );
        assert_eq!(rows[0].skip_kind, Some(expected));
        let CheckOutcome::Skipped { reason } = &rows[0].outcome else {
            panic!("未算定理由が必要: {:?}", rows[0]);
        };
        assert!(reason.contains("長期ケースを参照できません"));
        assert_eq!(
            reason.contains("降伏強度 fy"),
            expected != WallSkipKind::MissingResponse
        );
    }
}

#[test]
fn allowable_shear_uses_rc_standard_opening_projections() {
    let forces = [(0.0, [0.0, 500_000.0, 0.0, 0.0, 0.0, 0.0])];
    let mut model = wall_with_columns_model();
    model.nodes[0].restraint = Dof6Mask::PINNED;
    model.nodes[1].restraint = Dof6Mask::PINNED;
    let solid = wall_check_result(&model, &forces).expect("無開口の許容せん断検定");
    model.multi_opening_mode = MultiOpeningMode::Equivalent;
    set_wall_openings(
        &mut model,
        vec![
            opening_at(300.0, 800.0, 700.0, 500.0),
            opening_at(200.0, 500.0, 2700.0, 500.0),
        ],
    );
    let opened = wall_check_result(&model, &forces).expect("等価開口の許容せん断検定");

    // 当該壁の高さは3000 mm、開口鉛直投影の和は800 mm。高さ項が支配する。
    let reduction = 1.0 - 800.0 / 3000.0;
    assert!((opened.ratio() * reduction - solid.ratio()).abs() < 1e-9);

    let mut ambiguous = model.clone();
    let mut lower_foundation = ambiguous.nodes[0].clone();
    lower_foundation.id = NodeId(ambiguous.nodes.len() as u32);
    lower_foundation.coord[2] = -1000.0;
    lower_foundation.restraint = Dof6Mask::FIXED;
    ambiguous.nodes.push(lower_foundation);
    ambiguous.nodes[0].restraint = Dof6Mask::FREE;
    ambiguous.nodes[1].restraint = Dof6Mask::FREE;
    assert!(matches!(
        wall_check_outcome(&ambiguous, &forces),
        Some(CheckOutcome::Skipped { reason }) if reason.contains("下枠梁が基礎梁か上階梁か")
    ));

    for node in &mut model.nodes {
        node.coord[2] += 1000.0;
    }
    for story in &mut model.stories {
        story.elevation = story.elevation.map(|z| z + 1000.0);
    }
    model.stories.insert(
        0,
        sepika_core::model::Story::new(
            sepika_core::ids::StoryId(0),
            "低い側の基礎階".into(),
            Some(0.0),
            Some(0.0),
        ),
    );
    for (index, story) in model.stories.iter_mut().enumerate() {
        story.id = sepika_core::ids::StoryId(index as u32);
    }
    let mut lower_foundation = model.nodes[0].clone();
    lower_foundation.id = NodeId(model.nodes.len() as u32);
    lower_foundation.coord[2] = 0.0;
    lower_foundation.restraint = Dof6Mask::FIXED;
    model.nodes.push(lower_foundation);
    assert!(model.validate_story_structure_inputs().is_ok());
    let stepped = wall_check_result(&model, &forces).expect("高低差のある基礎の許容せん断検定");
    assert!((stepped.ratio() - opened.ratio()).abs() < 1e-9);

    for side in 0..2 {
        let lower = NodeId(model.nodes.len() as u32);
        let mut node = model.nodes[side].clone();
        node.id = lower;
        node.coord[2] = 0.0;
        model.nodes.push(node);
        let mut column = model.elements[3 + side].clone();
        column.id = ElemId(model.elements.len() as u32);
        column.nodes = [lower, NodeId(side as u32)].into_iter().collect();
        model.elements.push(column);
        model.nodes[side].restraint = Dof6Mask::FREE;
        model.nodes[side]
            .restraint
            .set_fixed(sepika_core::dof::Dof::Ux);
    }
    assert!(matches!(
        wall_check_outcome(&model, &forces),
        Some(CheckOutcome::Skipped { reason }) if reason.contains("下枠梁が基礎梁か上階梁か")
    ));

    model.nodes[0].restraint = Dof6Mask::FREE;
    model.nodes[1].restraint = Dof6Mask::FREE;
    let ordinary = wall_check_result(&model, &forces).expect("上階梁の許容せん断検定");
    let reduction = 1.0 - 800.0 / 3600.0;
    assert!((ordinary.ratio() * reduction - solid.ratio()).abs() < 1e-9);
}

fn opening_at(width: f64, height: f64, x: f64, z: f64) -> WallOpening {
    WallOpening {
        reinforcement: None,
        width,
        height,
        offset: Some([x, z]),
    }
}

fn set_wall_openings(model: &mut Model, openings: Vec<WallOpening>) {
    model.wall_attrs = vec![WallAttr {
        elem: ElemId(0),
        opening_area: 0.0,
        opening_weight: 0.0,
        slit: Default::default(),
        openings,
        finish_intensity: 0.0,
    }];
}

#[test]
fn wall_shear_rebar_fy_missing_is_skipped() {
    let forces: [(f64, [f64; 6]); 1] = [(0.0, [0.0, 2_000_000.0, 0.0, 0.0, 0.0, 0.0])];

    let mut model = wall_model(None);
    model.materials[1].name = "SD295".into();
    model.materials[1].fy = None;
    match wall_check_outcome(&model, &forces).expect("耐震壁(RC)の結果") {
        CheckOutcome::Skipped { reason } => {
            assert!(
                reason.contains("SD295") && reason.contains("fy"),
                "{reason}"
            );
        }
        CheckOutcome::Checked(_) => panic!("fy 未設定は検定不能(Skipped)のはず"),
    }

    model.materials[1].fy = Some(295.0);
    match wall_check_outcome(&model, &forces).expect("耐震壁(RC)の結果") {
        CheckOutcome::Checked(_) => {}
        CheckOutcome::Skipped { reason } => panic!("fy 設定時は検定するはず: {reason}"),
    }
}

#[test]
fn wall_with_column_face_slit_is_not_checked() {
    let forces: [(f64, [f64; 6]); 1] = [(0.0, [0.0, 500_000.0, 0.0, 0.0, 0.0, 0.0])];
    let model = wall_model(Some(WallAttr {
        elem: ElemId(0),
        opening_area: 0.0,
        opening_weight: 0.0,
        slit: sepika_core::model::WallSlit {
            column_face: [true, true],
            beam_face: [false, false],
        },
        openings: vec![],
        finish_intensity: 0.0,
    }));
    assert!(wall_check_result(&model, &forces).is_none());
}

#[test]
fn wall_with_unsupported_shear_rebar_grade_is_skipped_with_reason() {
    let forces: [(f64, [f64; 6]); 1] = [(0.0, [0.0, 2_000_000.0, 0.0, 0.0, 0.0, 0.0])];
    let mut model = wall_model(None);
    model.materials[1].name = "KH785".to_string();

    let outcome =
        wall_check_outcome(&model, &forces).expect("未対応グレードの壁も検定行（検定不能）を返す");
    match outcome {
        CheckOutcome::Skipped { reason } => {
            assert!(reason.contains("耐震壁 ID 0"), "壁要素 ID を含む: {reason}");
            assert!(reason.contains("KH785"), "材料名を含む: {reason}");
            assert!(
                reason.contains("SD295・SD345・SD390・SD490"),
                "対応グレードの一覧を含む: {reason}"
            );
        }
        CheckOutcome::Checked(_) => panic!("未対応グレードの壁は検定してはならない"),
    }
}

#[test]
fn wall_opening_mode_for_notification_does_not_change_rc_standard_projections() {
    let forces = [(0.0, [0.0, 500_000.0, 0.0, 0.0, 0.0, 0.0])];
    let mut model = wall_with_columns_model();
    set_wall_openings(
        &mut model,
        vec![
            opening_at(300.0, 350.0, 500.0, 700.0),
            opening_at(300.0, 350.0, 1999.0, 1150.0),
        ],
    );
    model.multi_opening_mode = MultiOpeningMode::Equivalent;
    let equivalent = wall_check_result(&model, &forces).expect("等価開口の許容せん断検定");
    model.multi_opening_mode = MultiOpeningMode::Auto;
    let automatic = wall_check_result(&model, &forces).expect("自動で包絡した開口の許容せん断検定");
    assert!((automatic.ratio() - equivalent.ratio()).abs() < 1e-9);
}

#[test]
fn wall_default_envelope_excludes_wall_when_envelope_ratio_is_too_large() {
    let forces = [(0.0, [0.0, 500_000.0, 0.0, 0.0, 0.0, 0.0])];
    let mut model = wall_with_columns_model();
    set_wall_openings(
        &mut model,
        vec![
            opening_at(200.0, 200.0, 400.0, 400.0),
            opening_at(200.0, 200.0, 3500.0, 2350.0),
        ],
    );
    assert!(wall_check_result(&model, &forces).is_none());
    model.multi_opening_mode = MultiOpeningMode::Equivalent;
    assert!(wall_check_result(&model, &forces).is_some());
}

fn wall_with_columns_model() -> Model {
    use sepika_core::section_shape::{RcRectColumnRebar, RectColumnHoop};
    let mut model = wall_model(None);
    let col_shape = SectionShape::RcColumnRect {
        b: 600.0,
        d: 600.0,
        rebar: RcRectColumnRebar {
            main_dia: sepika_core::section_shape::RebarSize::DiameterMm(22.0),
            x: vec![4],
            y: vec![4],
            cover: 50.0,
            hoop: RectColumnHoop {
                dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                pitch: 100.0,
                legs_x: 2,
                legs_y: 2,
            },
        },
    };
    let mut col_sec = col_shape.to_section(SectionId(1), "C600".into());
    col_sec.frame_use = Some(sepika_core::model::FrameSectionUse::Column);
    col_sec.material = Some(MaterialId(0));
    col_sec.rebar_material = Some(MaterialId(1));
    col_sec.shear_rebar_material = Some(MaterialId(1));
    model.sections[1] = col_sec;
    for (id, nodes) in [(3, [0, 3]), (4, [1, 2])] {
        let mut column = model.elements[1].clone();
        column.id = ElemId(id);
        column.nodes = nodes.map(NodeId).into_iter().collect();
        model.elements.push(column);
    }
    for e in model
        .elements
        .iter_mut()
        .filter(|e| e.id == ElemId(3) || e.id == ElemId(4))
    {
        e.section = Some(SectionId(1));
        e.local_axis = LocalAxis {
            ref_vector: [1.0, 0.0, 0.0],
        };
    }
    let mut beam_section = model.sections[1].clone();
    beam_section.id = SectionId(2);
    beam_section.shape = Some(SectionShape::RcBeamRect {
        b: 600.0,
        d: 600.0,
        rebar: sepika_core::section_shape::RcBeamRebar {
            main_dia: sepika_core::section_shape::RebarSize::DiameterMm(22.0),
            top: vec![4],
            bottom: vec![4],
            cover: 50.0,
            stirrup: sepika_core::section_shape::BeamStirrup {
                dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                pitch: 100.0,
                legs: 2,
            },
        },
    });
    beam_section.frame_use = Some(sepika_core::model::FrameSectionUse::Girder);
    model.sections.push(beam_section);
    for e in &mut model.elements {
        if e.nodes.len() == 2
            && model.nodes[e.nodes[0].index()].coord[2] == model.nodes[e.nodes[1].index()].coord[2]
        {
            e.section = Some(SectionId(2));
        }
        if [ElemId(3), ElemId(4)].contains(&e.id) {
            e.rigid_zone.face_i = Some(300.0);
            e.rigid_zone.face_j = Some(300.0);
        }
    }
    model.stories = [0.0, 3000.0]
        .into_iter()
        .enumerate()
        .map(|(id, z)| {
            sepika_core::model::Story::new(
                sepika_core::ids::StoryId(id as u32),
                format!("F{id}"),
                Some(z),
                Some(0.0),
            )
        })
        .collect();
    model.materials[0].fc = Some(17.0);
    if let Some(SectionShape::RcWall { thickness, bars }) = &mut model.sections[0].shape {
        bars.horizontal.pitch_mm = bars.horizontal.dia.area_mm2() / (*thickness * (0.015));
    }
    model
}

#[test]
fn wall_with_side_columns_emits_reference_skeleton_and_missing_columns_are_skipped() {
    let model = wall_with_columns_model();
    let forces: [(f64, [f64; 6]); 1] = [(0.0, [-1_000_000.0, 800_000.0, 0.0, 0.0, 0.0, 1.0e9])];
    let col_forces: [(f64, [f64; 6]); 1] = [(0.1, [-500_000.0, 0.0, 0.0, 0.0, 0.0, 0.0])];
    let member_forces = vec![
        (ElemId(0), forces.as_slice()),
        (ElemId(3), col_forces.as_slice()),
        (ElemId(4), col_forces.as_slice()),
    ];
    let checks = collect_joint_checks(&model, &member_forces, LoadTerm::Short);

    let nl = checks
        .iter()
        .find(|(_, label, _)| label == "耐震壁(RC)せん断非線形")
        .expect("側柱付き壁でせん断非線形トリリニアが出力される");
    let CheckOutcome::Checked(cr) = &nl.2 else {
        panic!("せん断非線形検定は検定実施（Checked）のはず: {:?}", nl.2);
    };
    let full = crate::full_detail(cr);
    assert!(
        full.contains("Qc=") && full.contains("βs=") && full.contains("Qu="),
        "detail にトリリニア諸元が含まれる: {}",
        full
    );
    assert!(cr.ratio() > 0.0, "Qu 検定比が正: {}", cr.ratio());

    let columnless = wall_model(None);
    let plain = collect_joint_checks(&columnless, &member_forces, LoadTerm::Short);
    assert!(
        plain.iter().any(|(_, label, outcome)| label == "耐震壁(RC)せん断非線形"
            && matches!(outcome, CheckOutcome::Skipped { reason } if reason.contains("両側柱付き壁が参考骨格の適用範囲") && reason.contains("側柱なし"))),
        "側柱のない壁はトリリニア対象外"
    );
}

#[test]
fn wall_reference_entry_evaluates_zero_face_moment_at_lower_bound_for_both_methods() {
    let mut model = wall_with_columns_model();
    let columns = [(0.1, [-500_000.0, 0.0, 0.0, 0.0, 0.0, 0.0])];
    for method in [
        sepika_core::model::RcWallShearMethod::ArakawaMin,
        sepika_core::model::RcWallShearMethod::ArakawaMean,
    ] {
        model.stress_cfg.rc_wall_shear_method = method;
        for shear_n in [800_000.0, -800_000.0] {
            let reference = |moment_nmm| {
                let wall = [(0.0, [-1_000_000.0, shear_n, 0.0, 0.0, 0.0, moment_nmm])];
                let batch = [
                    (ElemId(0), wall.as_slice()),
                    (ElemId(3), columns.as_slice()),
                    (ElemId(4), columns.as_slice()),
                ];
                let state = sepika_element::wall::static_face::StaticWallFace::new(
                    &model.elements[0],
                    &model,
                )
                .unwrap()
                .recover(&batch)
                .unwrap();
                let mut checks = Vec::new();
                let mut skeletons = wall::check_walls(
                    &wall::WallCheckContext::new(&model, LoadTerm::Short, None),
                    &batch,
                    &batch,
                    &mut checks,
                );
                let outcome = checks
                    .into_iter()
                    .find(|(_, label, _)| label == "耐震壁(RC)せん断非線形")
                    .unwrap()
                    .2;
                let CheckOutcome::Checked(result) = outcome else {
                    panic!("{outcome:?}");
                };
                assert!(result.ratio().is_finite());
                assert_eq!(
                    result.components[0].detail.contains("設計採用は未確認"),
                    state.moment_nmm == 0.0,
                    "{}",
                    result.components[0].detail
                );
                (state, skeletons.remove(&ElemId(0)).unwrap())
            };
            let (zero, zero_skeleton) = reference(-shear_n * 300.0);
            assert_eq!(zero.moment_nmm, 0.0);
            assert_eq!(zero.shear_n, shear_n);
            let (_, lower_bound_skeleton) = reference(shear_n * (4600.0 - 300.0));
            assert_eq!(zero_skeleton, lower_bound_skeleton);
        }
    }
}

#[test]
fn wall_reference_entry_rejects_zero_face_shear_regardless_of_moment() {
    let model = wall_with_columns_model();
    let columns = [(0.1, [-500_000.0, 0.0, 0.0, 0.0, 0.0, 0.0])];
    for method in [
        sepika_core::model::RcWallShearMethod::ArakawaMin,
        sepika_core::model::RcWallShearMethod::ArakawaMean,
    ] {
        let mut model = model.clone();
        model.stress_cfg.rc_wall_shear_method = method;
        for moment_nmm in [0.0, 1.0e9] {
            let wall = [(0.0, [-1_000_000.0, 0.0, 0.0, 0.0, 0.0, moment_nmm])];
            let batch = [
                (ElemId(0), wall.as_slice()),
                (ElemId(3), columns.as_slice()),
                (ElemId(4), columns.as_slice()),
            ];
            let mut checks = Vec::new();
            let skeletons = wall::check_walls(
                &wall::WallCheckContext::new(&model, LoadTerm::Short, None),
                &batch,
                &batch,
                &mut checks,
            );
            assert!(skeletons.is_empty());
            let outcome = checks
                .into_iter()
                .find(|(_, label, _)| label == "耐震壁(RC)せん断非線形")
                .unwrap()
                .2;
            assert!(
                matches!(&outcome, CheckOutcome::Skipped { reason } if reason.contains("Q=0")),
                "{method:?}, M={moment_nmm}: {outcome:?}"
            );
        }
    }
}

#[test]
fn rc_cross_joint_ultimate_is_skipped() {
    use sepika_core::section_shape::{BeamStirrup, RcBeamRebar, RcRectColumnRebar, RectColumnHoop};

    let col_rebar = |count: u32, dia: f64| RcRectColumnRebar {
        main_dia: sepika_core::section_shape::RebarSize::DiameterMm(dia),
        x: vec![count / 2],
        y: vec![count / 2],
        cover: 40.0,
        hoop: RectColumnHoop {
            dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
            pitch: 100.0,
            legs_x: 2,
            legs_y: 2,
        },
    };
    let beam_rebar = |top: Vec<u32>, bottom: Vec<u32>, dia: f64| RcBeamRebar {
        main_dia: sepika_core::section_shape::RebarSize::DiameterMm(dia),
        top,
        bottom,
        cover: 40.0,
        stirrup: BeamStirrup {
            dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
            pitch: 100.0,
            legs: 2,
        },
    };
    let col_shape = SectionShape::RcColumnRect {
        b: 600.0,
        d: 600.0,
        rebar: col_rebar(8, 25.0),
    };
    let beam_shape = SectionShape::RcBeamRect {
        b: 400.0,
        d: 700.0,
        rebar: beam_rebar(vec![4], vec![4], 25.0),
    };

    let coords = [
        [0.0, 0.0, 3000.0],
        [0.0, 0.0, 0.0],
        [0.0, 0.0, 6000.0],
        [-6000.0, 0.0, 3000.0],
        [6000.0, 0.0, 3000.0],
    ];
    let mut nodes = Vec::new();
    for (i, c) in coords.iter().enumerate() {
        nodes.push(Node {
            id: NodeId(i as u32),
            coord: *c,
            restraint: if i == 1 {
                Dof6Mask::FIXED
            } else {
                Dof6Mask::FREE
            },
            mass: None,
            story: None,
            support_spring: None,
        });
    }
    let with_mats = |mut sec: Section| {
        sec.frame_use = Some(match &sec.shape {
            Some(SectionShape::RcColumnRect { .. } | SectionShape::RcColumnCircle { .. }) => {
                sepika_core::model::FrameSectionUse::Column
            }
            _ => sepika_core::model::FrameSectionUse::Girder,
        });
        sec.material = Some(MaterialId(0));
        sec.rebar_material = Some(MaterialId(1));
        sec.shear_rebar_material = Some(MaterialId(1));
        sec
    };
    let sections = vec![
        with_mats(col_shape.to_section(SectionId(0), "C600".into())),
        with_mats(beam_shape.to_section(SectionId(1), "B400x700".into())),
    ];
    let materials = vec![
        Material {
            approved_rebar: Default::default(),
            strength_factor: None,
            concrete_class: Default::default(),
            id: MaterialId(0),
            name: "Fc24".to_string(),
            category: MaterialCategory::Concrete,
            young: 23000.0,
            poisson: 0.2,
            density: 2.4e-9,
            shear: None,
            fc: Some(24.0),
            fy: None,
        },
        Material {
            approved_rebar: Default::default(),
            strength_factor: None,
            concrete_class: Default::default(),
            id: MaterialId(1),
            name: "SD345".to_string(),
            category: MaterialCategory::Rebar,
            young: 205000.0,
            poisson: 0.3,
            density: 7.85e-9,
            shear: None,
            fc: None,
            fy: Some(345.0),
        },
    ];
    let make_elem = |id: u32, sec: u32, n0: u32, n1: u32| ElementData {
        id: ElemId(id),
        kind: ElementKind::Beam,
        nodes: {
            let mut v: SmallVec<[NodeId; 8]> = SmallVec::new();
            v.push(NodeId(n0));
            v.push(NodeId(n1));
            v
        },
        section: Some(SectionId(sec)),
        local_axis: LocalAxis {
            ref_vector: [1.0, 0.0, 0.0],
        },
        end_cond: [EndCondition::Fixed, EndCondition::Fixed],
        force_regime: ForceRegime::default(),
        rigid_zone: RigidZone::default(),
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        plastic_zone: None,
        spring: None,
    };
    let elements = vec![
        make_elem(0, 0, 1, 0),
        make_elem(1, 0, 0, 2),
        make_elem(2, 1, 3, 0),
        make_elem(3, 1, 0, 4),
    ];
    let model = Model {
        nodes,
        elements,
        sections,
        materials,
        ..Default::default()
    };

    let col_f: [(f64, [f64; 6]); 2] = [
        (0.0, [0.0, 100_000.0, 0.0, 0.0, 0.0, 0.0]),
        (1.0, [0.0, 100_000.0, 0.0, 0.0, 0.0, 0.0]),
    ];
    let beam_f: [(f64, [f64; 6]); 2] = [
        (0.0, [0.0, 0.0, 0.0, 0.0, 0.0, 2.0e8]),
        (1.0, [0.0, 0.0, 0.0, 0.0, 0.0, 2.0e8]),
    ];
    let member_forces: Vec<(ElemId, ForcesAt)> = vec![
        (ElemId(0), &col_f),
        (ElemId(1), &col_f),
        (ElemId(2), &beam_f),
        (ElemId(3), &beam_f),
    ];

    let checks = collect_joint_checks(&model, &member_forces, LoadTerm::Short);
    let ult = checks
        .iter()
        .find(|(_, label, _)| label == "接合部終局(RC)")
        .expect("十字形 RC 接合部は終局検定が出力されるはず");
    assert!(
        matches!(&ult.2, CheckOutcome::Skipped { reason } if reason.contains("検討目的・設計状態"))
    );
}

/// 中央節点に上下柱・左右梁が取り付く十字形接合部のモデル。
fn cross_joint_model(col_shape: SectionShape, beam_shape: SectionShape) -> Model {
    let coords = [
        [0.0, 0.0, 3000.0],
        [0.0, 0.0, 0.0],
        [0.0, 0.0, 6000.0],
        [-6000.0, 0.0, 3000.0],
        [6000.0, 0.0, 3000.0],
    ];
    let mut nodes = Vec::new();
    for (i, c) in coords.iter().enumerate() {
        nodes.push(Node {
            id: NodeId(i as u32),
            coord: *c,
            restraint: if i == 1 {
                Dof6Mask::FIXED
            } else {
                Dof6Mask::FREE
            },
            mass: None,
            story: None,
            support_spring: None,
        });
    }
    let with_mats = |mut sec: Section| {
        sec.frame_use = Some(match &sec.shape {
            Some(SectionShape::RcColumnRect { .. } | SectionShape::RcColumnCircle { .. }) => {
                sepika_core::model::FrameSectionUse::Column
            }
            _ => sepika_core::model::FrameSectionUse::Girder,
        });
        sec.material = Some(MaterialId(0));
        sec.rebar_material = Some(MaterialId(1));
        sec.shear_rebar_material = Some(MaterialId(1));
        sec
    };
    let sections = vec![
        with_mats(col_shape.to_section(SectionId(0), "C".into())),
        with_mats(beam_shape.to_section(SectionId(1), "B".into())),
    ];
    let materials = vec![
        Material {
            approved_rebar: Default::default(),
            strength_factor: None,
            concrete_class: Default::default(),
            id: MaterialId(0),
            name: "Fc24".to_string(),
            category: MaterialCategory::Concrete,
            young: 23000.0,
            poisson: 0.2,
            density: 2.4e-9,
            shear: None,
            fc: Some(24.0),
            fy: None,
        },
        Material {
            approved_rebar: Default::default(),
            strength_factor: None,
            concrete_class: Default::default(),
            id: MaterialId(1),
            name: "SD345".to_string(),
            category: MaterialCategory::Rebar,
            young: 205000.0,
            poisson: 0.3,
            density: 7.85e-9,
            shear: None,
            fc: None,
            fy: Some(345.0),
        },
        Material {
            approved_rebar: Default::default(),
            strength_factor: None,
            concrete_class: Default::default(),
            id: MaterialId(2),
            name: "SN400B".to_string(),
            category: MaterialCategory::Steel,
            young: 205000.0,
            poisson: 0.3,
            density: 7.85e-9,
            shear: None,
            fc: None,
            fy: Some(235.0),
        },
    ];
    let make_elem = |id: u32, sec: u32, n0: u32, n1: u32| ElementData {
        id: ElemId(id),
        kind: ElementKind::Beam,
        nodes: {
            let mut v: SmallVec<[NodeId; 8]> = SmallVec::new();
            v.push(NodeId(n0));
            v.push(NodeId(n1));
            v
        },
        section: Some(SectionId(sec)),
        local_axis: LocalAxis {
            ref_vector: if sec == 1 {
                [0.0, 0.0, 1.0]
            } else {
                [1.0, 0.0, 0.0]
            },
        },
        end_cond: [EndCondition::Fixed, EndCondition::Fixed],
        force_regime: ForceRegime::default(),
        rigid_zone: RigidZone::default(),
        end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
        plastic_zone: None,
        spring: None,
    };
    let elements = vec![
        make_elem(0, 0, 1, 0),
        make_elem(1, 0, 0, 2),
        make_elem(2, 1, 3, 0),
        make_elem(3, 1, 0, 4),
    ];
    Model {
        nodes,
        elements,
        sections,
        materials,
        ..Default::default()
    }
}

fn joint_design_model() -> Model {
    use sepika_core::section_shape::{
        BeamStirrup, RcBeamRebar, RcRectColumnRebar, RebarSize, RectColumnHoop, StandardRebar,
    };

    let column = SectionShape::RcColumnRect {
        b: 600.0,
        d: 600.0,
        rebar: RcRectColumnRebar {
            main_dia: RebarSize::DiameterMm(25.0),
            x: vec![4, 2],
            y: vec![4],
            cover: 40.0,
            hoop: RectColumnHoop {
                dia: RebarSize::Standard(StandardRebar::D10),
                pitch: 100.0,
                legs_x: 2,
                legs_y: 2,
            },
        },
    };
    let beam = SectionShape::RcBeamRect {
        b: 400.0,
        d: 700.0,
        rebar: RcBeamRebar {
            main_dia: RebarSize::DiameterMm(25.0),
            top: vec![4, 2],
            bottom: vec![3, 2],
            cover: 40.0,
            stirrup: BeamStirrup {
                dia: RebarSize::DiameterMm(10.0),
                pitch: 100.0,
                legs: 2,
            },
        },
    };
    let mut model = cross_joint_model(column, beam);
    for i in [3, 4] {
        attach_base_column(&mut model, NodeId(i));
    }
    model
}

mod ds_joint {
    use super::*;
    use sepika_core::section_shape::{RebarSize, StandardRebar};
    use sepika_element::behavior::RcBeamEndState;

    fn cross() -> Model {
        let mut model = joint_design_model();
        let d22 = RebarSize::Standard(StandardRebar::D22);
        let Some(SectionShape::RcColumnRect { rebar, .. }) = &mut model.sections[0].shape else {
            unreachable!()
        };
        rebar.main_dia = d22;
        let Some(SectionShape::RcBeamRect { rebar, .. }) = &mut model.sections[1].shape else {
            unreachable!()
        };
        rebar.main_dia = d22;
        rebar.cover = 38.;
        rebar.top = vec![4];
        rebar.bottom = vec![3];
        model
    }

    use sepika_solver::nonlinear::pushover::{
        HingeEvent, HingeLevel, MemberHistory, MemberStepState, RcBeamFaceIssue, RcBeamFaceState,
    };
    fn hinge(elem: u32, pos: f64, step: u32) -> HingeEvent {
        HingeEvent {
            elem: ElemId(elem),
            step,
            pos,
            level: HingeLevel::Yield,
            ductility: 1.1,
        }
    }
    fn check(model: &Model, sign: f64, alpha: f64) -> Result<RcJointDsCheck, String> {
        evaluate(
            model,
            sign,
            alpha,
            &[
                hinge(2, 1.0, 1),
                hinge(
                    3,
                    if model.elements[3].nodes[0] == NodeId(0) {
                        0.0
                    } else {
                        1.0
                    },
                    2,
                ),
            ],
            -600e6 * sign,
        )
    }
    fn face_step(step: u32, mz: f64) -> MemberStepState {
        let mut state = MemberStepState {
            mz_i: mz as f32,
            mz_j: mz as f32,
            ..Default::default()
        };
        for (end, (position_mm, moment)) in [(300.0, -mz), (5700.0, mz)].into_iter().enumerate() {
            state.rc_beam_faces[end] = Ok(RcBeamFaceState {
                step,
                position_mm,
                n: 0.0,
                my: 0.0,
                mz: moment,
                state: if moment < 0.0 {
                    RcBeamEndState::TopYield
                } else if moment > 0.0 {
                    RcBeamEndState::BottomYield
                } else {
                    RcBeamEndState::BeforeYield
                },
            });
        }
        state
    }
    fn evaluate(
        model: &Model,
        sign: f64,
        alpha: f64,
        hinges: &[HingeEvent],
        mz: f64,
    ) -> Result<RcJointDsCheck, String> {
        let history = [2, 3].map(|id| {
            let reversed = id == 3 && model.elements[id].nodes[1] == NodeId(0);
            let force = if reversed { -mz } else { mz };
            MemberHistory {
                elem: ElemId(id as u32),
                records: (0..4)
                    .map(|step| face_step(step, if step == 0 { 0.0 } else { force }))
                    .collect(),
            }
        });
        let evidence = RcJointDsHistory {
            step: 3,
            hinges,
            shear_yields: &[],
            member_history: &history,
            confirmed: &(0..4).map(ElemId).collect(),
        };
        rc_joint_ds_checks(model, [sign, 0.0, 0.0], alpha, &evidence)
            .into_iter()
            .find(|(id, _)| *id == NodeId(0))
            .unwrap()
            .1
    }

    #[test]
    fn both_beam_ends_must_yield_in_plane_before_columns_by_ds_step() {
        let model = cross();
        let a = hinge(2, 1.0, 1);
        let b = hinge(3, 0.0, 2);
        let check = |events: &[HingeEvent]| evaluate(&model, 1.0, 1.1, events, -600e6);
        assert!(check(&[a.clone(), b.clone(), hinge(0, 1.0, 3)])
            .unwrap()
            .passed());
        for other in [hinge(0, 1.0, 1), hinge(1, 0.0, 2)] {
            assert!(check(&[a.clone(), b.clone(), other])
                .unwrap_err()
                .contains("先行"));
        }
        for other in [hinge(3, 1.0, 1), hinge(3, 0.0, 4)] {
            assert!(check(&[a.clone(), other]).unwrap_err().contains("曲げ降伏"));
        }
        for (mz, reason) in [(0.0, "強軸"), (600e6, "反対側"), (-100e6, "強軸")] {
            assert!(evaluate(&model, 1.0, 1.1, &[a.clone(), b.clone()], mz)
                .unwrap_err()
                .contains(reason));
        }
    }

    #[test]
    fn actual_tension_side_must_reach_capacity_before_column_yield() {
        use sepika_solver::nonlinear::pushover::ShearYieldEvent;
        let model = cross();
        let mut members = [2, 3].map(|id| MemberHistory {
            elem: ElemId(id),
            records: vec![
                face_step(0, 0.0),
                face_step(1, -400e6),
                face_step(2, -400e6),
                face_step(3, -400e6),
            ],
        });
        let early = &mut members[0].records[1];
        early.rc_beam_ends[1] = RcBeamEndState::TopYield;
        early.rc_beam_faces[1].as_mut().unwrap().mz = -270e6;
        early.rc_beam_faces[1].as_mut().unwrap().state = RcBeamEndState::BeforeYield;
        let hinges = [
            hinge(2, 1.0, 2),
            hinge(3, 0.0, 1),
            hinge(2, 1.0, 1),
            hinge(0, 1.0, 3),
        ];
        let shear = [ShearYieldEvent {
            step: 3,
            elem: ElemId(3),
            detail: None,
        }];
        let mut history = RcJointDsHistory {
            step: 2,
            hinges: &hinges,
            shear_yields: &shear,
            member_history: &members,
            confirmed: &(0..4).map(ElemId).collect(),
        };
        let check = |evidence: &RcJointDsHistory<'_>| {
            rc_joint_ds_checks(&model, [1.0, 0.0, 0.0], 1.1, evidence)
                .remove(0)
                .1
        };
        assert_eq!(check(&history).unwrap().beam_yield_steps, [2, 1]);
        for (my, mz) in [(500e6, -400e6), (0.0, 400e6)] {
            let mut changed = members.clone();
            changed[0].records[1].my_j = my;
            changed[0].records[1].mz_j = mz;
            assert!(check(&RcJointDsHistory {
                member_history: &changed,
                ..history
            })
            .unwrap_err()
            .contains("可撓端"));
        }
        for (step, state, reason) in [
            (0, RcBeamEndState::Unavailable, "断面応答"),
            (0, RcBeamEndState::CompressionLimit, "圧縮縁"),
            (2, RcBeamEndState::CompressionLimit, "圧縮縁"),
            (1, RcBeamEndState::BottomYield, "反対側"),
            (2, RcBeamEndState::BeforeYield, "全主筋"),
        ] {
            let mut changed = members.clone();
            changed[0].records[step].rc_beam_faces[1]
                .as_mut()
                .unwrap()
                .state = state;
            let altered = RcJointDsHistory {
                member_history: &changed,
                ..history
            };
            assert!(check(&altered).unwrap_err().contains(reason));
        }
        let mut changed = members.clone();
        changed[0].records[1].rc_beam_faces[1] = Err(RcBeamFaceIssue::Equilibrium);
        assert!(check(&RcJointDsHistory {
            member_history: &changed,
            ..history
        })
        .unwrap_err()
        .contains("釣合い"));
        changed[0].records.remove(1);
        assert!(check(&RcJointDsHistory {
            member_history: &changed,
            ..history
        })
        .unwrap_err()
        .contains("順序"));
        history.step = 3;
        assert!(check(&history).unwrap_err().contains("せん断降伏"));
        history.shear_yields = &[];
        history.member_history = &members[..1];
        assert!(check(&history).unwrap_err().contains("曲げ履歴"));
        let incomplete = (0..3).map(ElemId).collect();
        history.confirmed = &incomplete;
        assert!(check(&history).unwrap_err().contains("確定応答"));
    }

    #[test]
    fn face_yield_requires_the_requested_position_and_current_step_on_each_end() {
        let mut beam = MemberHistory {
            elem: ElemId(2),
            records: vec![
                face_step(0, 0.0),
                face_step(1, -400e6),
                face_step(2, -400e6),
            ],
        };
        beam.records[1].rc_beam_faces[0].as_mut().unwrap().state = RcBeamEndState::BeforeYield;
        beam.records[2].rc_beam_faces[1].as_mut().unwrap().state = RcBeamEndState::BeforeYield;
        let ends = |step| {
            [
                rc_beam_face_yield(&beam, 0, 300.0, false, step, 250e6).unwrap(),
                rc_beam_face_yield(&beam, 1, 5700.0, true, step, 350e6).unwrap(),
            ]
        };
        assert_eq!(ends(1), [false, true]);
        assert_eq!(ends(2), [true, false]);
        assert!(rc_beam_face_yield(&beam, 0, 150.0, false, 2, 250e6)
            .unwrap_err()
            .contains("位置"));
        beam.records[0].rc_beam_faces[0].as_mut().unwrap().n = f64::NAN;
        assert!(rc_beam_face_yield(&beam, 0, 300.0, false, 2, 250e6)
            .unwrap_err()
            .contains("軸力"));
        beam.records[1].rc_beam_faces[1].as_mut().unwrap().my = 400e6;
        assert!(rc_beam_face_yield(&beam, 1, 5700.0, true, 2, 350e6)
            .unwrap_err()
            .contains("強軸"));
    }

    #[test]
    fn beam_tension_ratio_must_be_below_two_percent() {
        // 4-D22は1548.4 mm²・有効せい196 mm、3-D29は1927.2 mm²・有効せい292 mm。
        for (width, depth, bars, size) in [
            (395.0, 257.0, 4, StandardRebar::D22),
            (330.0, 356.5, 3, StandardRebar::D29),
        ] {
            let mut model = cross();
            let Some(SectionShape::RcBeamRect { b, d, rebar }) = &mut model.sections[1].shape
            else {
                unreachable!()
            };
            *b = width;
            *d = depth;
            rebar.top = vec![bars];
            rebar.main_dia = RebarSize::Standard(size);
            rebar.cover = 40.0;
            let reason = check(&model, 1.0, 1.1).unwrap_err();
            assert!(reason.contains("2%"), "{reason}");
            assert!(rc_beam_face_capacity(&model, &model.elements[2], true)
                .unwrap_err()
                .contains("2%"));
        }
    }

    #[test]
    fn face_capacity_uses_the_requested_local_side_and_validated_materials() {
        let mut model = cross();
        let capacity = |model: &Model, top| rc_beam_face_capacity(model, &model.elements[2], top);
        assert!((capacity(&model, true).unwrap() - 337_938_996.78).abs() < 1e-6);
        assert!((capacity(&model, false).unwrap() - 253_454_247.585).abs() < 1e-6);
        model.materials[0].fc = Some(61.0);
        assert!(capacity(&model, true)
            .unwrap_err()
            .contains("普通コンクリート"));
        model.materials[0].fc = Some(24.0);
        model.materials[1].strength_factor = Some(1.2);
        assert!(capacity(&model, true).is_err());
        model.sections[1].rebar_material = None;
        assert!(capacity(&model, true).unwrap_err().contains("主筋材料"));
    }

    #[test]
    fn through_diameter_equality_is_allowed_only_for_columns() {
        let mut model = cross();
        let Some(SectionShape::RcBeamRect { d, .. }) = &mut model.sections[1].shape else {
            unreachable!()
        };
        *d = 600.0;
        // SD345・D22、相手せい600 mmで D/d が下限に一致する Fc。
        model.materials[0].fc = Some(725.0 / 36.0);
        let failures = check(&model, 1.0, 1.1).unwrap().diameter_failures;
        assert_eq!(failures.len(), 2);
        assert!(failures.iter().all(|reason| reason.starts_with('梁')));
        model.materials[0].fc = Some(20.0);
        assert_eq!(check(&model, 1.0, 1.1).unwrap().diameter_failures.len(), 4);
        model.materials[0].fc = Some(21.0);
        assert!(check(&model, 1.0, 1.1).unwrap().passed());
    }

    #[test]
    fn uses_design_strength_and_scales_the_net_joint_force() {
        let model = cross();
        let result = check(&model, 1.0, 1.1).unwrap();
        assert!(result.passed());
        assert_eq!(result.beams, [ElemId(2), ElemId(3)]);
        assert_eq!(result.width_mm, 500.0);
        assert!((result.strength_n - 1_785_000.0).abs() < 1e-6);
        assert!((result.column_shear_n - 219_034.534_95).abs() < 1e-6);
        assert!((result.demand_n - 890_226.276_555).abs() < 1e-6);
        assert!((result.shear_ratio() - 0.498_726_205_353).abs() < 1e-12);
        assert!(result.hoop.contains("D10"));
        assert!(!check(&model, 1.0, 2.3).unwrap().passed());
        for alpha in [1.099, f64::NAN, f64::INFINITY] {
            assert!(check(&model, 1.0, alpha).unwrap_err().contains("1.1"));
        }
    }

    #[test]
    fn unequal_depths_keep_each_moment_arm_and_follow_loading_direction() {
        let mut model = cross();
        let mut deeper = model.sections[1].clone();
        deeper.id = SectionId(2);
        let Some(SectionShape::RcBeamRect { d, .. }) = &mut deeper.shape else {
            unreachable!()
        };
        *d = 800.0;
        model.sections.push(deeper);
        model.elements[3].section = Some(SectionId(2));
        assert!(check(&model, 1.0, 1.1).unwrap_err().contains("梁上端"));
        model.elements[3].end_offsets_mm = [[0.0, 0.0, -50.0]; 2];
        let positive = check(&model, 1.0, 1.1).unwrap();
        assert!((positive.demand_n - 874_066.787_055).abs() < 1e-6);
        model.elements[3].nodes.reverse();
        let negative = check(&model, -1.0, 1.1).unwrap();
        assert_eq!(negative.beams, [ElemId(3), ElemId(2)]);
        assert!((negative.demand_n - 868_680.290_555).abs() < 1e-6);
    }

    #[test]
    fn bar_limit_failure_is_independent_of_shear_and_missing_information() {
        let mut model = cross();
        let Some(SectionShape::RcBeamRect { rebar, .. }) = &mut model.sections[1].shape else {
            unreachable!()
        };
        rebar.main_dia = RebarSize::Standard(StandardRebar::D25);
        let result = check(&model, 1.0, 1.1).unwrap();
        assert!(result.demand_n < result.strength_n);
        assert!(!result.passed());
        assert_eq!(result.diameter_failures.len(), 2);
        model.sections[0].rebar_material = None;
        assert!(check(&model, 1.0, 1.1).unwrap_err().contains("主筋材料"));
    }

    #[test]
    fn slab_with_unknown_contribution_or_missing_yield_basis_cannot_pass() {
        use sepika_core::ids::{FloorPlateAssignmentRegionId, SlabId};
        use sepika_core::model::{
            FloorPlateAssignmentRegion, PlateAssignment, SupportBoundary, SupportMemberId,
        };
        let mut model = cross();
        assert!(evaluate(&model, 1.0, 1.1, &[], 0.0)
            .unwrap_err()
            .contains("曲げ降伏"));
        model
            .floor_assignment_regions
            .regions
            .push(FloorPlateAssignmentRegion {
                id: FloorPlateAssignmentRegionId(0),
                assignment: PlateAssignment::Unset,
                boundary: vec![SupportBoundary {
                    support: SupportMemberId::Primary(ElemId(3)),
                    span: [0.0, 0.5],
                }],
            });
        for assignment in [PlateAssignment::Unset, PlateAssignment::Plate(SlabId(0))] {
            model.floor_assignment_regions.regions[0].assignment = assignment;
            assert!(check(&model, 1.0, 1.1).unwrap_err().contains("スラブ筋"));
        }
        model.floor_assignment_regions.regions[0].assignment = PlateAssignment::NoPlate;
        assert!(check(&model, 1.0, 1.1).unwrap().passed());
    }
}

fn attach_base_column(model: &mut Model, head: NodeId) {
    let mut node = model.nodes[1].clone();
    node.id = NodeId(model.nodes.len() as u32);
    node.coord = model.node(head).unwrap().coord;
    node.coord[2] -= 3000.0;
    let mut column = model.elements[0].clone();
    column.id = ElemId(model.elements.len() as u32);
    column.nodes = [node.id, head].into_iter().collect();
    model.nodes.push(node);
    model.elements.push(column);
}

fn joint_design_results(model: &Model) -> Vec<(NodeId, String, CheckOutcome)> {
    frame_joint_results(model)
        .into_iter()
        .map(|row| (row.node, row.label, row.outcome))
        .collect()
}
fn frame_joint_results(model: &Model) -> Vec<JointCheck> {
    let forces = [
        (0.0, [-100_000.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
        (1.0, [-100_000.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
    ];
    let responses: Vec<_> = model
        .elements
        .iter()
        .map(|elem| (elem.id, forces.as_slice()))
        .collect();
    collect_frame_joint_checks(model, &responses, &[], LoadTerm::Short)
        .into_iter()
        .filter(|row| row.node == NodeId(0))
        .collect()
}

fn primary_joint_result(checks: &[(NodeId, String, CheckOutcome)]) -> &CheckResult {
    checks
        .iter()
        .find_map(|(_, label, outcome)| match outcome {
            CheckOutcome::Checked(result) if label.starts_with("接合部(RC)") => Some(result),
            _ => None,
        })
        .unwrap_or_else(|| panic!("接合部の面内せん断が未算定: {checks:?}"))
}

fn hoop_recommendation(checks: &[(NodeId, String, CheckOutcome)]) -> Option<&str> {
    checks.iter().find_map(|(_, label, outcome)| match outcome {
        CheckOutcome::Skipped { reason } if label == RC_JOINT_HOOP_RECOMMENDATION_LABEL => {
            Some(reason.as_str())
        }
        _ => None,
    })
}

#[test]
fn rc_joint_uses_the_opposite_tension_faces_without_elastic_beam_moments() {
    let mut model = joint_design_model();
    let checks = joint_design_results(&model);
    let allowable = primary_joint_result(&checks);
    assert!(allowable.basis.contains("十字形"));
    assert!(allowable.detail.contains("QAj=1785000.0 N"));
    assert!(hoop_recommendation(&checks).is_some_and(|reason| reason.contains("接合部帯筋 D10")));
    assert_eq!(allowable.components.len(), 2);
    for component in &allowable.components {
        assert!(
            component.detail.contains("式（解15.32） QDj=1491723.9 N"),
            "{}",
            component.detail
        );
        assert!((component.ratio - 0.835_699_651_673_465_6).abs() < 1e-10);
    }
    assert!(checks.iter().any(|(_, label, outcome)| label == "接合部終局(RC)"
        && matches!(outcome, CheckOutcome::Skipped { reason } if reason.contains("検討目的・設計状態"))));

    model.elements[0].end_offsets_mm = [[100.0, 0.0, 0.0]; 2];
    let checks = joint_design_results(&model);
    assert!(checks.iter().any(|(_, label, outcome)| label == "接合部(RC)"
        && matches!(outcome, CheckOutcome::Skipped { reason } if reason.contains("柱 ID 0") && reason.contains("非0XYZ偏心"))));
}

#[test]
fn rc_joint_hoop_recommendation_survives_unavailable_beam_yield() {
    let mut model = joint_design_model();
    model.materials[1].fy = None;
    let checks = joint_design_results(&model);
    assert!(checks.iter().any(|(_, label, outcome)| label == "接合部(RC)"
        && matches!(outcome, CheckOutcome::Skipped { reason } if reason.contains("規格降伏点"))));
    assert!(hoop_recommendation(&checks)
        .is_some_and(|reason| reason.contains("接合部帯筋 D10") && reason.contains(" mm 以下")));
}

#[test]
fn rc_joint_hoop_recommendation_requires_beam_to_fit_the_column_width() {
    let mut model = joint_design_model();
    model.elements[3].end_offsets_mm = [[0.0, 60.0, 0.0]; 2];
    let contained = joint_design_results(&model);
    assert!(hoop_recommendation(&contained).is_some());

    model.elements[3].end_offsets_mm = [[0.0, 150.0, 0.0]; 2];
    let projecting = joint_design_results(&model);
    assert!(hoop_recommendation(&projecting).is_none());
    assert!(projecting.iter().any(|(_, label, outcome)| label == "接合部帯筋(RC)"
        && matches!(outcome, CheckOutcome::Skipped { reason } if reason.contains("取付きが柱断面の範囲に収まらず"))));
}

#[test]
fn 基礎の柱梁接合部は支点条件や配筋にかかわらず一律保留する() {
    let mut model = joint_design_model();
    model.elements.retain(|e| e.id != ElemId(0));
    for (restraint, spring) in [
        (Dof6Mask::PINNED, None),
        (Dof6Mask::FIXED, None),
        (Dof6Mask::FREE, Some([0., 0., 1000., 0., 0., 0.])),
    ] {
        model.nodes[0].restraint = restraint;
        model.nodes[0].support_spring = spring;
        let checks = frame_joint_results(&model);
        let primary: Vec<_> = checks
            .iter()
            .filter(|j| j.kind != JointKind::RcUltimate)
            .collect();
        assert_eq!(primary.len(), 1, "{checks:?}");
        assert_eq!(primary[0].assessment(), crate::CheckAssessment::Unchecked);
        assert!(
            matches!(&primary[0].outcome, CheckOutcome::Skipped {reason} if reason.contains("一律に検定を保留"))
        );
    }
    model.nodes[0].support_spring = None;
    model.elements.retain(|e| e.id.0 < 4);
    model.nodes.retain(|n| n.id != NodeId(1) && n.id.0 < 5);
    for node in &mut model.nodes {
        if matches!(node.id, NodeId(3 | 4)) {
            node.restraint = Dof6Mask::FIXED;
        }
    }
    let Some(SectionShape::RcBeamRect { rebar, .. }) = &mut model.sections[1].shape else {
        unreachable!()
    };
    rebar.top.clear();
    assert!(frame_joint_results(&model).iter().any(|j|
        matches!(&j.outcome, CheckOutcome::Skipped { reason } if reason.contains("一律に検定を保留"))
    ));
}

#[test]
fn 上鉄骨柱と下rc柱の接合部は最上階相当で面内を検定する() {
    let mut model = joint_design_model();
    let mut steel = SectionShape::SteelBox {
        height: 300.0,
        width: 300.0,
        thick: 12.0,
        horizontal_thick: 12.0,
        corner_r: Some(0.0),
    }
    .to_section(SectionId(2), "SC".into());
    steel.material = Some(MaterialId(2));
    steel.frame_use = Some(sepika_core::model::FrameSectionUse::Column);
    model.sections.push(steel);
    model.elements[1].section = Some(SectionId(2));
    model.nodes[2].coord[2] = 7400.0;
    let checks = joint_design_results(&model);
    let result = primary_joint_result(&checks);
    assert!(result.basis.contains("T形") && result.basis.contains("鉄骨柱脚"));
    assert!(result.detail.contains("Hc=1500.00 mm"));
    assert!(hoop_recommendation(&checks).is_some());
    assert!(frame_joint_results(&model).iter().any(|row| matches!(
        row.kind,
        JointKind::RcShear {
            role: RcJointRole::Assessment,
            ..
        }
    )));
    model.nodes[2].coord[0] = 300.0;
    assert!(frame_joint_results(&model)
        .iter()
        .any(|row| row.kind == JointKind::RcInput));
    model.nodes[2].coord = [0.0, 0.0, -3000.0];
    assert!(frame_joint_results(&model)
        .iter()
        .any(|row| row.kind == JointKind::RcInput));
}

#[test]
fn rc_joint_hoop_recommendation_survives_unavailable_shear_concrete() {
    let mut model = joint_design_model();
    let mut upper_concrete = model.materials[0].clone();
    upper_concrete.id = MaterialId(model.materials.len() as u32);
    let mut upper_section = model.sections[0].clone();
    upper_section.id = SectionId(model.sections.len() as u32);
    upper_section.material = Some(upper_concrete.id);
    model.elements[1].section = Some(upper_section.id);
    model.sections.push(upper_section);
    model.materials.push(upper_concrete);
    for (fc, expected_reason) in [
        (Some(30.0), "上下柱で共通するコンクリート"),
        (None, "柱 ID 1 のコンクリート設計基準強度"),
    ] {
        model.materials[3].fc = fc;
        let checks = joint_design_results(&model);
        assert!(checks.iter().any(|(_, label, outcome)| label == "接合部(RC)"
            && matches!(outcome, CheckOutcome::Skipped { reason } if reason.contains(expected_reason))));
        assert!(
            hoop_recommendation(&checks).is_some_and(|reason| reason.contains("接合部帯筋 D10"))
        );
    }
    model.materials[3].fc = Some(24.0);
    model.elements.retain(|elem| elem.id != ElemId(0));
    let checks = joint_design_results(&model);
    assert!(checks.iter().any(|(_, label, outcome)| label == "接合部(RC)"
        && matches!(outcome, CheckOutcome::Skipped { reason } if reason.contains("下側に柱のない接合部"))));
    assert!(hoop_recommendation(&checks).is_some_and(|reason| reason.contains("接合部帯筋 D10")));
}

#[test]
fn rc_joint_load_state_hold_preserves_hoop_recommendation_and_withholds_shear() {
    let mut report = crate::MemberDesignCheckReport {
        joint_checks: frame_joint_results(&joint_design_model()),
        ..Default::default()
    };
    let recommendation = |report: &crate::MemberDesignCheckReport| {
        report
            .joint_checks
            .iter()
            .find(|c| c.is_hoop_recommendation())
            .and_then(|c| match &c.outcome {
                CheckOutcome::Skipped { reason } => Some(reason.clone()),
                _ => None,
            })
    };
    let proposed = recommendation(&report).unwrap();
    assert!(report
        .joint_checks
        .iter()
        .any(|c| matches!(c.kind, JointKind::RcShear { .. })
            && matches!(&c.outcome, CheckOutcome::Checked(result) if result.ratio()>0.0)));
    for row in &mut report.joint_checks {
        row.label.clear();
    }
    report.skip_for_load_state("荷重状態の応答が不足しています");
    assert_eq!(recommendation(&report), Some(proposed));
    assert!(report.joint_checks.iter().any(|c| matches!(c.kind,JointKind::RcShear{..}) && matches!(&c.outcome, CheckOutcome::Skipped{reason} if reason=="荷重状態の応答が不足しています")));
}

#[test]
fn rc_joint_ordinary_exterior_uses_centers_while_qd1_uses_lower_far_face() {
    let mut model = joint_design_model();
    model.elements.retain(|elem| elem.id != ElemId(2));
    let mut far_section = model.sections[0].clone();
    far_section.id = SectionId(model.sections.len() as u32);
    let Some(SectionShape::RcColumnRect { d, .. }) = far_section.shape.as_mut() else {
        unreachable!();
    };
    *d = 1000.0;
    far_section.depth = 1000.0;
    let mut far_node = model.nodes[2].clone();
    far_node.id = NodeId(model.nodes.len() as u32);
    far_node.coord[0] = 6000.0;
    let mut far_column = model.elements[1].clone();
    far_column.id = ElemId(6);
    far_column.nodes = [NodeId(4), far_node.id].into_iter().collect();
    far_column.section = Some(far_section.id);
    model.sections.push(far_section);
    model.nodes.push(far_node);
    model.elements.push(far_column);

    let right_index = model
        .elements
        .iter()
        .position(|elem| elem.id == ElemId(3))
        .unwrap();
    let right_beam = &model.elements[right_index];
    assert_eq!(
        crate::rc::beam_qd1_geometry(&model, &NodeAdjacency::primary_frame(&model), right_beam)
            .unwrap()
            .demand_clear_span_mm()
            .unwrap(),
        5400.0
    );
    let checks = joint_design_results(&model);
    let check = primary_joint_result(&checks);
    assert_eq!(check.components.len(), 1);
    let detail = &check.components[0].detail;
    assert!(
        detail.contains("式（15.11） QDj=813043.9 N")
            && detail.contains("上端引張")
            && !detail.contains("ℓ="),
        "{detail}"
    );

    model.elements[right_index].end_offsets_mm[1] = [-500.0, 0.0, 0.0];
    let checks = joint_design_results(&model);
    assert!(checks.iter().any(|(_, label, outcome)| label == "接合部(RC)（面内）"
        && matches!(outcome, CheckOutcome::Checked(result) if result.basis.contains("偏心の影響は別途照査"))));
    model.elements[right_index].end_offsets_mm[1] = [0.0; 3];

    model.elements[right_index].end_cond[1] = EndCondition::Pinned;
    let checks = joint_design_results(&model);
    assert!(checks.iter().any(|(_, label, outcome)| label == "接合部(RC)"
        && matches!(outcome, CheckOutcome::Skipped { reason } if reason.contains("j端で強軸曲げが解放"))));

    model.elements[right_index].end_cond[1] = EndCondition::Fixed;
    model.elements.last_mut().unwrap().end_offsets_mm = [[200.0, 0.0, 0.0]; 2];
    let checks = joint_design_results(&model);
    assert!(checks.iter().any(|(_, label, outcome)| label == "接合部(RC)"
        && matches!(outcome, CheckOutcome::Skipped { reason } if reason.contains("他端の接続柱に偏心") && reason.contains("柱心間長さ"))));
}

#[test]
fn rc_joint_marks_a_vertical_offset_at_the_adjacent_story_in_the_same_plane() {
    let mut model = joint_design_model();
    let original = primary_joint_result(&joint_design_results(&model)).ratio();
    let mut other_node = model.nodes[4].clone();
    other_node.id = NodeId(model.nodes.len() as u32);
    other_node.coord = [6000.0, 0.0, 6000.0];
    let far = other_node.id;
    let mut neighbor = model.elements[3].clone();
    neighbor.id = ElemId(model.elements.len() as u32);
    neighbor.nodes = [NodeId(2), far].into_iter().collect();
    neighbor.end_offsets_mm = [[0.0, 0.0, 200.0]; 2];
    model.nodes.push(other_node);
    model.elements.push(neighbor);

    let shifted = joint_design_results(&model);
    assert!((primary_joint_result(&shifted).ratio() - original).abs() < 1e-12);
    assert!(shifted.iter().any(|(_, label, outcome)| label == "接合部(RC)（面内）"
        && matches!(outcome, CheckOutcome::Checked(result) if result.basis.contains("隣接層の梁芯に鉛直偏心"))));

    model.nodes[far.index()].coord = [0.0, 6000.0, 6000.0];
    let orthogonal = joint_design_results(&model);
    assert!(orthogonal.iter().any(|(_, label, outcome)| label == "接合部(RC)"
        && matches!(outcome, CheckOutcome::Checked(result) if (result.ratio() - original).abs() < 1e-12)));

    model.nodes[far.index()].coord = [6000.0, 100.0, 6000.0];
    model.elements.last_mut().unwrap().end_offsets_mm = [[0.0, 0.0, 200.0], [0.0, -100.0, 0.0]];
    let inclined = joint_design_results(&model);
    assert!(inclined.iter().any(|(_, label, outcome)| label == "接合部(RC)（面内）"
        && matches!(outcome, CheckOutcome::Checked(result) if result.basis.contains("隣接層の梁芯に鉛直偏心"))));
}

#[test]
fn rc_joint_retains_its_plane_with_reversed_members_and_orthogonal_girder() {
    let mut model = joint_design_model();
    let original = primary_joint_result(&joint_design_results(&model)).ratio();

    for elem in &mut model.elements {
        elem.nodes.reverse();
    }
    model.elements.reverse();
    let reversed = joint_design_results(&model);
    assert!((primary_joint_result(&reversed).ratio() - original).abs() < 1e-12);
    model.elements.sort_by_key(|elem| elem.id.0);

    let mut other_node = model.nodes[4].clone();
    other_node.id = NodeId(model.nodes.len() as u32);
    other_node.coord = [0.0, 6000.0, 3000.0];
    let mut orthogonal = model.elements[3].clone();
    orthogonal.id = ElemId(model.elements.len() as u32);
    orthogonal.nodes = [NodeId(0), other_node.id].into_iter().collect();
    let head = other_node.id;
    model.nodes.push(other_node);
    model.elements.push(orthogonal);
    attach_base_column(&mut model, head);

    let two_planes = joint_design_results(&model);
    assert!(two_planes.iter().any(|(_, label, outcome)| label == "接合部二軸せん断(RC)"
        && matches!(outcome, CheckOutcome::Skipped { reason } if reason.contains("同一の設計加力状態"))));
    let x_plane = two_planes
        .iter()
        .find_map(|(_, label, outcome)| match outcome {
            CheckOutcome::Checked(result) if label.contains("柱局所y方向（面内）") => {
                Some(result)
            }
            _ => None,
        })
        .unwrap();
    assert!((x_plane.ratio() - original).abs() < 1e-12);
    assert!(x_plane.basis.contains("十字形"));
    let y_plane = two_planes
        .iter()
        .find_map(|(_, label, outcome)| match outcome {
            CheckOutcome::Checked(result) if label.contains("柱局所z方向（面内）") => {
                Some(result)
            }
            _ => None,
        })
        .unwrap();
    assert!(y_plane.basis.contains("ト形"));
    assert_eq!(y_plane.components.len(), 1);
    assert!(y_plane.components[0].detail.contains("上端引張"));
}

#[test]
fn rc_joint_half_depth_overlap_is_not_through_reinforcement() {
    let mut model = joint_design_model();
    for (offset_mm, shape, capacity) in
        [(200.0, "十字形", "1785000.0"), (350.0, "ト形", "892500.0")]
    {
        model.elements[3].end_offsets_mm = [[0.0, 0.0, offset_mm]; 2];
        let checks = joint_design_results(&model);
        let result = primary_joint_result(&checks);
        assert!(result.basis.contains(shape), "{}", result.basis);
        assert!(result.basis.contains("偏心の影響は別途照査"));
        assert!(result.basis.contains("梁芯間の柱高さは別途照査"));
        assert!(result.detail.contains(&format!("QAj={capacity} N")));
        assert!(checks.iter().any(|(_, label, outcome)| label == "接合部帯筋(RC)"
            && matches!(outcome, CheckOutcome::Skipped { reason } if reason.contains("配筋範囲と有効脚"))));
    }
}

#[test]
fn rc_joint_assigns_nonoverlapping_beams_to_separate_half_columns() {
    let mut model = joint_design_model();
    let Some(SectionShape::RcBeamRect { b, rebar, .. }) = model.sections[1].shape.as_mut() else {
        unreachable!();
    };
    *b = 280.0;
    rebar.top = vec![3];
    rebar.bottom = vec![2];
    model.sections[1].width = 280.0;
    model.elements[2].end_offsets_mm = [[0.0, -150.0, 0.0]; 2];
    model.elements[3].end_offsets_mm = [[0.0, 150.0, 0.0]; 2];
    let results = joint_design_results(&model);
    let faces: Vec<_> = results
        .iter()
        .filter_map(|(_, label, outcome)| match outcome {
            CheckOutcome::Checked(result) if label.ends_with("（面内）") => Some(result),
            _ => None,
        })
        .collect();
    assert_eq!(faces.len(), 2, "{results:?}");
    for face in faces {
        assert!(face.basis.contains("ト形") && face.basis.contains("偏心の影響は別途照査"));
        assert!(face.detail.contains("bj=290.00 mm"));
        assert_eq!(face.components.len(), 2);
        assert!(face
            .components
            .iter()
            .all(|c| c.detail.contains("式（解15.32）")));
    }
    model.elements[2].end_offsets_mm = [[0.0, -135.0, 0.0]; 2];
    let results = joint_design_results(&model);
    assert!(results.iter().any(|(_, _, outcome)| matches!(outcome,
        CheckOutcome::Skipped { reason } if reason.contains("半断面に収まりません"))));
    assert!(results
        .iter()
        .all(|(_, _, outcome)| matches!(outcome, CheckOutcome::Skipped { .. })));
}

#[test]
fn rc_joint_keeps_a_centered_unequal_width_in_the_through_plane() {
    let mut model = joint_design_model();
    let mut wide = model.sections[1].clone();
    wide.id = SectionId(model.sections.len() as u32);
    let Some(SectionShape::RcBeamRect { b, .. }) = wide.shape.as_mut() else {
        unreachable!();
    };
    *b = 600.0;
    wide.width = 600.0;
    model.elements[3].section = Some(wide.id);
    model.sections.push(wide);
    let Some(SectionShape::RcBeamRect { b, rebar, .. }) = model.sections[1].shape.as_mut() else {
        unreachable!();
    };
    *b = 280.0;
    rebar.top = vec![3];
    rebar.bottom = vec![2];
    model.sections[1].width = 280.0;

    let checks = joint_design_results(&model);
    let result = primary_joint_result(&checks);
    assert!(result.basis.contains("十字形"));
    assert!(!result.basis.contains("偏心"));
    assert!(result.detail.contains("bj=440.00 mm"));
}

#[test]
fn rc_joint_uses_the_column_axes_when_the_whole_frame_is_rotated() {
    let mut model = joint_design_model();
    let expected = primary_joint_result(&joint_design_results(&model)).ratio();
    let rotate = |[x, y, z]: [f64; 3]| [0.6 * x - 0.8 * y, 0.8 * x + 0.6 * y, z];
    for node in &mut model.nodes {
        node.coord = rotate(node.coord);
    }
    for element in &mut model.elements {
        element.local_axis.ref_vector = rotate(element.local_axis.ref_vector);
    }
    let rotated = joint_design_results(&model);
    assert!((primary_joint_result(&rotated).ratio() - expected).abs() < 1e-12);

    model.nodes[4].coord[0] += 100.0;
    model.nodes[6].coord[0] += 100.0;
    let skew = joint_design_results(&model);
    assert!(skew
        .iter()
        .any(|(_, label, outcome)| label.contains("梁 ID 3")
            && matches!(
                outcome, CheckOutcome::Skipped { reason } if reason.contains("斜交")
            )));
}

#[test]
fn rc_joint_with_invalid_beam_rebar_is_skipped() {
    use sepika_core::section_shape::{BeamStirrup, RcBeamRebar, RcRectColumnRebar, RectColumnHoop};

    let col_shape = SectionShape::RcColumnRect {
        b: 600.0,
        d: 600.0,
        rebar: RcRectColumnRebar {
            main_dia: sepika_core::section_shape::RebarSize::DiameterMm(25.0),
            x: vec![4],
            y: vec![4],
            cover: 40.0,
            hoop: RectColumnHoop {
                dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                pitch: 100.0,
                legs_x: 2,
                legs_y: 2,
            },
        },
    };
    let beam_shape = SectionShape::RcBeamRect {
        b: 400.0,
        d: 700.0,
        rebar: RcBeamRebar {
            main_dia: sepika_core::section_shape::RebarSize::DiameterMm(25.0),
            top: vec![0],
            bottom: vec![6],
            cover: 40.0,
            stirrup: BeamStirrup {
                dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                pitch: 100.0,
                legs: 2,
            },
        },
    };
    if let SectionShape::RcBeamRect { b, d, ref rebar } = beam_shape {
        assert!(rebar.validate(b, d).is_err());
    } else {
        unreachable!();
    }
    let model = cross_joint_model(col_shape, beam_shape);

    let col_f: [(f64, [f64; 6]); 2] = [
        (0.0, [0.0, 100_000.0, 0.0, 0.0, 0.0, 0.0]),
        (1.0, [0.0, 100_000.0, 0.0, 0.0, 0.0, 0.0]),
    ];
    let beam_f: [(f64, [f64; 6]); 2] = [
        (0.0, [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
        (1.0, [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]),
    ];
    let member_forces: Vec<(ElemId, ForcesAt)> = vec![
        (ElemId(0), &col_f),
        (ElemId(1), &col_f),
        (ElemId(2), &beam_f),
        (ElemId(3), &beam_f),
    ];

    let checks = collect_joint_checks(&model, &member_forces, LoadTerm::Short);
    for label in ["接合部(RC)", "接合部終局(RC)"] {
        let found = checks
            .iter()
            .find(|(_, l, _)| l == label)
            .unwrap_or_else(|| panic!("{label} が出力されるはず"));
        match &found.2 {
            CheckOutcome::Skipped { reason } => {
                assert!(
                    reason.contains(if label == "接合部(RC)" {
                        "幾何が不整合"
                    } else {
                        "検討目的・設計状態"
                    }),
                    "{label} reason={reason}"
                );
            }
            CheckOutcome::Checked(_) => panic!("{label} は不整合時に検定してはならない"),
        }
    }
}

fn all_wall_outcomes(model: &Model) -> Vec<(NodeId, String, CheckOutcome)> {
    let forces = [(0.0, [-1_000_000.0, 800_000.0, 0.0, 0.0, 0.0, 1.0e9])];
    let columns = [(0.1, [0.0; 6])];
    collect_joint_checks(
        model,
        &[
            (ElemId(0), &forces),
            (ElemId(3), &columns),
            (ElemId(4), &columns),
        ],
        LoadTerm::Short,
    )
}

#[test]
fn horizontal_material_absence_and_invalid_strength_never_fallback() {
    for fy in [
        None,
        Some(0.0),
        Some(-1.0),
        Some(f64::NAN),
        Some(f64::INFINITY),
    ] {
        let mut model = wall_with_columns_model();
        model.materials[1].fy = fy;
        let checks = all_wall_outcomes(&model);
        for label in ["耐震壁(RC)", "耐震壁(RC)せん断非線形"] {
            let outcome = &checks.iter().find(|(_, l, _)| l == label).unwrap().2;
            assert!(
                matches!(outcome, CheckOutcome::Skipped { reason }
                if reason.contains("ID 0") && reason.contains("横筋") && reason.contains("fy")),
                "{outcome:?}"
            );
        }
    }
    for missing_vertical in [false, true] {
        let mut model = wall_with_columns_model();
        model.sections[0].shear_rebar_material = None;
        if missing_vertical {
            model.sections[0].rebar_material = None;
        }
        assert!(all_wall_outcomes(&model).iter().any(|(_,label,outcome)| label == "耐震壁(RC)"
            && matches!(outcome,CheckOutcome::Skipped { reason } if reason.contains("横筋") && reason.contains("未割当"))));
    }
}

#[test]
fn wall_skeleton_accepts_parallel_square_columns_and_rejects_relative_rotation() {
    for global_angle in [0.0_f64, 0.7, 1.9] {
        let rotate = |v: [f64; 3]| {
            let (sin, cos) = global_angle.sin_cos();
            [cos * v[0] - sin * v[1], sin * v[0] + cos * v[1], v[2]]
        };
        let mut accepted_detail = None;
        for (reference, accepted) in [
            ([1.0, 0.0, 0.0], true),
            ([0.0, 1.0, 0.0], true),
            ([1.0, 0.0, 5.0], true),
            ([1.0, 1.0, 0.0], false),
        ] {
            let mut model = wall_with_columns_model();
            for node in &mut model.nodes {
                node.coord = rotate(node.coord);
            }
            for element in &mut model.elements {
                let reference = if element.id == ElemId(3) || element.id == ElemId(4) {
                    reference
                } else {
                    element.local_axis.ref_vector
                };
                element.local_axis.ref_vector = rotate(reference);
            }
            let checks = all_wall_outcomes(&model);
            let allowable = &checks
                .iter()
                .find(|(_, label, _)| label == "耐震壁(RC)")
                .unwrap()
                .2;
            assert_eq!(
                matches!(allowable, CheckOutcome::Checked(_)),
                accepted,
                "{allowable:?}"
            );
            let outcome = &checks
                .iter()
                .find(|(_, label, _)| label == "耐震壁(RC)せん断非線形")
                .unwrap()
                .2;
            if accepted {
                let CheckOutcome::Checked(result) = outcome else {
                    panic!("{outcome:?}");
                };
                let detail = crate::full_detail(result);
                if let Some(expected) = &accepted_detail {
                    assert_eq!(&detail, expected);
                } else {
                    accepted_detail = Some(detail);
                }
            } else {
                assert!(matches!(outcome, CheckOutcome::Skipped { reason }
                    if reason.contains("耐震壁 ID 0")
                    && reason.contains("側柱 ID") && reason.contains("断面方向")));
            }
        }
    }
}

#[test]
fn wall_vertical_material_does_not_control_horizontal_allowable_shear_or_beta() {
    for (name, fy) in [("SD295", 295.0), ("SD345", 345.0)] {
        let mut model = wall_with_columns_model();
        model.materials[1].name = name.into();
        model.materials[1].fy = Some(fy);
        let original = all_wall_outcomes(&model);
        let original_nl = &original
            .iter()
            .find(|(_, l, _)| l == "耐震壁(RC)せん断非線形")
            .unwrap()
            .2;
        assert!(
            matches!(original_nl, CheckOutcome::Checked(_)),
            "{original_nl:?}"
        );
        for vertical in [None, Some(MaterialId(2))] {
            let mut altered = model.clone();
            let mut material = altered.materials[1].clone();
            material.id = MaterialId(2);
            material.name = "SD345".into();
            material.fy = None;
            altered.materials.push(material);
            altered.sections[0].rebar_material = vertical;
            let checks = all_wall_outcomes(&altered);
            assert!(matches!(
                &checks.iter().find(|(_, l, _)| l == "耐震壁(RC)").unwrap().2,
                CheckOutcome::Checked(_)
            ));
            assert_eq!(
                format!(
                    "{:?}",
                    checks
                        .iter()
                        .find(|(_, l, _)| l == "耐震壁(RC)せん断非線形")
                        .unwrap()
                        .2
                ),
                format!("{original_nl:?}")
            );
        }
    }
}

#[test]
fn invalid_bar_spacing_prevents_the_reference_skeleton_but_small_ratios_are_checked() {
    for ratio in [
        None,
        Some(-0.01),
        Some(0.001),
        Some(f64::NAN),
        Some(f64::INFINITY),
    ] {
        let mut model = wall_with_columns_model();
        if let Some(SectionShape::RcWall { thickness, bars }) = &mut model.sections[0].shape {
            bars.horizontal.pitch_mm =
                bars.horizontal.dia.area_mm2() / (*thickness * (ratio.unwrap_or_default()));
        }
        let checks = all_wall_outcomes(&model);
        let short = &checks.iter().find(|(_, l, _)| l == "耐震壁(RC)").unwrap().2;
        if ratio.is_some_and(|value| value.is_finite() && value >= 0.0) {
            assert!(matches!(short, CheckOutcome::Checked(_)));
        } else {
            assert!(matches!(
                short,
                CheckOutcome::Skipped { reason } if reason.contains("横筋比")
            ));
        }
        let forces = [(0.0, [0.0, 800_000.0, 0.0, 0.0, 0.0, 0.0])];
        let long = collect_joint_checks(&model, &[(ElemId(0), &forces)], LoadTerm::Long);
        assert!(matches!(
            &long.iter().find(|(_, l, _)| l == "耐震壁(RC)").unwrap().2,
            CheckOutcome::Checked(_)
        ));
        let skeleton = &checks
            .iter()
            .find(|(_, l, _)| l == "耐震壁(RC)せん断非線形")
            .unwrap()
            .2;
        if ratio == Some(0.001) {
            assert!(matches!(skeleton, CheckOutcome::Checked(_)), "{skeleton:?}");
        } else {
            assert!(matches!(skeleton,CheckOutcome::Skipped {reason} if reason.contains("横筋比")));
        }
    }
}

#[test]
fn common_dispatch_and_direct_entry_report_identical_missing_material() {
    use sepika_element::frame::beam::MemberForces;
    let mut model = wall_with_columns_model();
    model.sections[0].shear_rebar_material = None;
    let rows = vec![(0.0, [0.0, 2_000_000.0, 0.0, 0.0, 0.0, 0.0])];
    let direct = collect_joint_checks(&model, &[(ElemId(0), rows.as_slice())], LoadTerm::Short);
    let report = crate::run_member_design_checks(
        &model,
        &[(ElemId(0), MemberForces { at: rows })],
        &[],
        &crate::MemberDesignCheckOptions {
            term: LoadTerm::Short,
            ..Default::default()
        },
    )
    .unwrap();
    for label in ["耐震壁(RC)", "耐震壁(RC)せん断非線形"] {
        let direct = &direct.iter().find(|(_, l, _)| l == label).unwrap().2;
        let kind = if label.ends_with("せん断非線形") {
            crate::wall_check::WallCheckKind::ReferenceSkeleton
        } else {
            crate::wall_check::WallCheckKind::AllowableShear
        };
        let common = &report
            .wall_checks
            .iter()
            .find(|w| w.kind == kind)
            .unwrap()
            .outcome;
        assert_eq!(format!("{direct:?}"), format!("{common:?}"));
        assert!(
            matches!(common,CheckOutcome::Skipped {reason} if reason.contains("横筋") && reason.contains("ID 0"))
        );
    }
}

#[test]
fn concrete_missing_or_invalid_is_reported_at_wall_entry() {
    for strength in [
        None,
        Some(0.0),
        Some(-1.0),
        Some(f64::NAN),
        Some(f64::INFINITY),
    ] {
        let mut model = wall_with_columns_model();
        model.materials[0].fc = strength;
        let checks = all_wall_outcomes(&model);
        for label in ["耐震壁(RC)", "耐震壁(RC)せん断非線形"] {
            assert!(matches!(&checks.iter().find(|(_,l,_)|l==label).unwrap().2,
                CheckOutcome::Skipped {reason} if reason.contains("ID 0") && reason.contains("コンクリート") && reason.contains("Fc")));
        }
    }
    let mut model = wall_with_columns_model();
    model.sections[0].material = None;
    assert!(all_wall_outcomes(&model).iter().any(|(_,label,outcome)|label=="耐震壁(RC)せん断非線形"
        && matches!(outcome,CheckOutcome::Skipped {reason} if reason.contains("コンクリート") && reason.contains("Fc"))));
}

#[test]
fn wall_main_material_must_have_concrete_category() {
    for category in [
        MaterialCategory::Concrete,
        MaterialCategory::Steel,
        MaterialCategory::Rebar,
    ] {
        let mut model = wall_with_columns_model();
        model.materials[0].category = category;
        let checks = all_wall_outcomes(&model);
        for label in ["耐震壁(RC)", "耐震壁(RC)せん断非線形"] {
            let outcome = &checks
                .iter()
                .find(|(_, current, _)| current == label)
                .unwrap()
                .2;
            if category == MaterialCategory::Concrete {
                assert!(matches!(outcome, CheckOutcome::Checked(_)));
            } else {
                assert!(matches!(outcome, CheckOutcome::Skipped { reason }
                    if reason.contains("耐震壁 ID 0") && reason.contains("主材 ID 0")
                    && reason.contains("コンクリート役割に不適合")));
            }
        }
    }
}

#[test]
fn actual_side_column_missing_inputs_are_not_removed_from_reference_section() {
    for column_id in [ElemId(3), ElemId(4)] {
        for missing in [
            "主材なし",
            "主材不解決",
            "断面なし",
            "断面不解決",
            "形状なし",
        ] {
            let mut model = wall_with_columns_model();
            let mut section = model.sections[1].clone();
            section.id = SectionId(3);
            if missing == "主材なし" {
                section.material = None;
            } else if missing == "主材不解決" {
                section.material = Some(MaterialId(999));
            } else if missing == "形状なし" {
                section.shape = None;
            }
            model.sections.push(section);
            model
                .elements
                .iter_mut()
                .find(|e| e.id == column_id)
                .unwrap()
                .section = match missing {
                "断面なし" => None,
                "断面不解決" => Some(SectionId(999)),
                _ => Some(SectionId(3)),
            };
            let checks = all_wall_outcomes(&model);
            let outcome = &checks
                .iter()
                .find(|(_, label, _)| label == "耐震壁(RC)せん断非線形")
                .unwrap()
                .2;
            assert!(
                matches!(outcome, CheckOutcome::Skipped { reason }
                if (reason.contains("耐震壁 ID 0") || reason.contains("壁 ID [0]"))
                && (reason.contains(&format!("側柱 ID {}", column_id.0)) || reason.contains(&format!("部材 ID [{}]", column_id.0)))
                && reason.contains(if missing.starts_with("主材") || missing.starts_with("断面") { "材料" } else { "断面" })),
                "{missing}: {outcome:?}"
            );
        }
    }
}

#[test]
fn 壁脚の参考骨格は側柱の柱頭だけにある配筋差を含めない() {
    for column in [ElemId(3), ElemId(4)] {
        let mut model = wall_with_columns_model();
        let mut section = model.sections[1].clone();
        let id = SectionId(model.sections.len() as u32);
        section.id = id;
        let Some(SectionShape::RcColumnRect { rebar, .. }) = &mut section.shape else {
            unreachable!()
        };
        rebar.main_dia = sepika_core::section_shape::RebarSize::DiameterMm(10.);
        model.sections.push(section);
        let reference = |model: &Model| {
            all_wall_outcomes(model)
                .into_iter()
                .find(|(_, label, _)| label.ends_with("せん断非線形"))
                .unwrap()
                .2
        };
        model.set_member_end_sections(column, [None, Some(id)]);
        assert!(matches!(reference(&model), CheckOutcome::Checked(_)));
        model.set_member_end_sections(column, [Some(id), None]);
        assert!(
            matches!(reference(&model), CheckOutcome::Skipped { reason } if reason.contains("非対称"))
        );
    }
}

#[test]
fn mixed_side_column_concrete_and_asymmetric_sections_are_outside_reference_scope() {
    for column_id in [ElemId(3), ElemId(4)] {
        let mut single_column = wall_with_columns_model();
        single_column
            .elements
            .retain(|element| element.id != column_id);
        assert!(matches!(&all_wall_outcomes(&single_column).iter()
            .find(|(_, label, _)| label == "耐震壁(RC)せん断非線形").unwrap().2,
            CheckOutcome::Skipped { reason } if reason.contains("片側のみ") && reason.contains("非対称")));
        for change in ["軽量", "主筋", "断面寸法"] {
            let mut model = wall_with_columns_model();
            let mut section = model.sections[1].clone();
            section.id = SectionId(3);
            if change == "軽量" {
                let mut material = model.materials[0].clone();
                material.id = MaterialId(2);
                material.concrete_class = sepika_core::units::ConcreteClass::Lightweight1;
                model.materials.push(material);
                section.material = Some(MaterialId(2));
            } else if let Some(SectionShape::RcColumnRect { b, d, rebar }) = &mut section.shape {
                if change == "主筋" {
                    rebar.main_dia = sepika_core::section_shape::RebarSize::DiameterMm(10.0);
                } else {
                    *b = 700.0;
                    *d = 700.0;
                }
            }
            model.sections.push(section);
            model
                .elements
                .iter_mut()
                .find(|e| e.id == column_id)
                .unwrap()
                .section = Some(SectionId(3));
            let checks = all_wall_outcomes(&model);
            assert!(
                matches!(&checks.iter().find(|(_, label, _)| label == "耐震壁(RC)せん断非線形").unwrap().2,
                CheckOutcome::Skipped { reason } if reason.contains("耐震壁 ID 0")
                    && reason.contains("側柱 ID")
                    && reason.contains(if change == "軽量" { "コンクリート種別" } else { "非対称" }))
            );
        }
    }
}

#[test]
fn reference_requires_side_column_response_and_preserves_allowable_entry() {
    let model = wall_with_columns_model();
    let normal = all_wall_outcomes(&model);
    assert!(matches!(
        &normal
            .iter()
            .find(|(_, l, _)| l.ends_with("せん断非線形"))
            .unwrap()
            .2,
        CheckOutcome::Checked(_)
    ));
    let rows = [(0.0, [-1_000_000.0, 800_000.0, 0.0, 0.0, 0.0, 1.0e9])];
    let wall_only = collect_joint_checks(&model, &[(ElemId(0), &rows)], LoadTerm::Short);
    assert!(
        matches!(&wall_only.iter().find(|(_, l, _)| l.ends_with("せん断非線形")).unwrap().2,
        CheckOutcome::Skipped { reason } if reason.contains("応答不足"))
    );
    assert!(matches!(
        &wall_only
            .iter()
            .find(|(_, l, _)| l == "耐震壁(RC)")
            .unwrap()
            .2,
        CheckOutcome::Checked(_)
    ));
}

#[test]
fn tilted_wall_diagonal_plane_cannot_be_used_for_allowable_shear_or_reference_skeleton() {
    for angle in [0.5_f64, -0.5] {
        let mut model = wall_with_columns_model();
        let (sin, cos) = angle.sin_cos();
        let rotate = |v: [f64; 3]| [v[0], cos * v[1] - sin * v[2], sin * v[1] + cos * v[2]];
        for node in &mut model.nodes {
            node.coord = rotate(node.coord);
        }
        for element in &mut model.elements {
            element.local_axis.ref_vector = rotate(element.local_axis.ref_vector);
        }
        let checks = all_wall_outcomes(&model);
        assert!(matches!(
            &checks
                .iter()
                .find(|(_, label, _)| label == "耐震壁(RC)")
                .unwrap()
                .2,
            CheckOutcome::Skipped { reason } if reason.contains("鉛直") || reason.contains("傾斜する側柱")
        ));
        assert!(
            matches!(&checks.iter().find(|(_, label, _)| label == "耐震壁(RC)せん断非線形").unwrap().2,
            CheckOutcome::Skipped { reason } if reason.contains("鉛直"))
        );
    }
}

#[test]
fn long_concrete_only_output_does_not_require_wall_rebar_material() {
    let mut model = wall_model(None);
    model.sections[0].rebar_material = None;
    model.sections[0].shear_rebar_material = None;
    let rows = [(0.0, [0.0, 500_000.0, 0.0, 0.0, 0.0, 0.0])];
    let checks = collect_joint_checks(&model, &[(ElemId(0), &rows)], LoadTerm::Long);
    assert!(matches!(
        &checks.iter().find(|(_, l, _)| l == "耐震壁(RC)").unwrap().2,
        CheckOutcome::Checked(_)
    ));
    assert!(
        matches!(&checks.iter().find(|(_,l,_)|l=="耐震壁(RC)せん断非線形").unwrap().2,CheckOutcome::Skipped {reason} if reason.contains("横筋"))
    );
}

#[test]
fn changing_vertical_ratio_and_strength_keeps_horizontal_skeleton_unchanged() {
    let mut model = wall_with_columns_model();
    let original = all_wall_outcomes(&model);
    let original = &original
        .iter()
        .find(|(_, l, _)| l == "耐震壁(RC)せん断非線形")
        .unwrap()
        .2;
    let mut vertical = model.materials[1].clone();
    vertical.id = MaterialId(2);
    vertical.name = "SD295".into();
    vertical.fy = Some(295.0);
    model.materials.push(vertical);
    model.sections[0].rebar_material = Some(MaterialId(2));
    if let Some(SectionShape::RcWall { thickness, bars }) = &mut model.sections[0].shape {
        bars.vertical.pitch_mm = bars.vertical.dia.area_mm2() / (*thickness * (0.006));
    }
    let altered = all_wall_outcomes(&model);
    let altered = &altered
        .iter()
        .find(|(_, l, _)| l == "耐震壁(RC)せん断非線形")
        .unwrap()
        .2;
    assert_eq!(format!("{original:?}"), format!("{altered:?}"));
    assert!(matches!(altered, CheckOutcome::Checked(_)));
}

fn status_wall_model() -> (Model, sepika_core::wall_expand::WallExpansionIndex) {
    use sepika_core::ids::{WallPlateId, WallRegionId};
    use sepika_core::model::{WallPlate, WallRegion};
    let mut model = wall_with_columns_model();
    model.elements.retain(|e| e.kind != ElementKind::Wall);
    let mut missing = model.sections[0].clone();
    missing.id = SectionId(3);
    missing.material = None;
    model.sections.push(missing);
    let frames = model.elements.clone();
    for (slot, section) in [0, 3].into_iter().enumerate() {
        let offset = slot as u32 * 4;
        if slot > 0 {
            for source in 0..4 {
                let mut node = model.nodes[source].clone();
                node.id = NodeId(offset + source as u32);
                node.coord[0] += slot as f64 * 5000.0;
                model.nodes.push(node);
            }
            for source in &frames {
                let mut frame = source.clone();
                frame.id = ElemId(model.elements.len() as u32 + 1);
                frame.nodes = source
                    .nodes
                    .iter()
                    .map(|node| NodeId(node.0 + offset))
                    .collect();
                model.elements.push(frame);
            }
        }
        let boundary = [
            NodeId(offset),
            NodeId(offset + 1),
            NodeId(offset + 2),
            NodeId(offset + 3),
        ];
        model.add_enclosed_wall_plate_from_nodes(
            &boundary,
            WallPlate {
                opening_height_uses_beam_tops: false,
                dl_support: None,
                self_weight_shares: vec![],
                id: WallPlateId(0),
                section: Some(SectionId(section)),
                opening_weight: 0.0,
                openings: vec![],
                loads: vec![],
                slit: Default::default(),
            },
        );
        model.wall_regions.push(WallRegion {
            id: WallRegionId(slot as u32),
            name: format!("壁{slot}"),
            boundary: boundary.to_vec(),
            wall_plate_ids: vec![WallPlateId(slot as u32)],
            posts: vec![],
        });
    }
    let (model, index, _) = sepika_core::wall_expand::expand_wall_elements(&model);
    (model, index)
}

#[test]
fn wall_status_candidates_keep_plate_case_kind_and_independent_counts() {
    use crate::wall_check::{WallCheckKind, WallCheckSummary, WallSkipKind};
    use sepika_element::frame::beam::MemberForces;
    let (model, index) = status_wall_model();
    let forces: Vec<_> = model
        .elements
        .iter()
        .map(|e| {
            (
                e.id,
                MemberForces {
                    at: vec![(0.0, [0.0; 6])],
                },
            )
        })
        .collect();
    let report = crate::run_member_design_checks(
        &model,
        &forces,
        &[],
        &crate::MemberDesignCheckOptions {
            wall_index: Some(&index),
            wall_case: "combo:7:DL+E",
            term: LoadTerm::Short,
            ..Default::default()
        },
    )
    .unwrap();
    assert!(report
        .joint_checks
        .iter()
        .all(|row| !row.label.contains("耐震壁")));
    assert_eq!(report.wall_checks.len(), 4);
    for check in &report.wall_checks {
        assert_eq!(check.case, "combo:7:DL+E");
        assert_eq!(index.plate_of(check.elem.unwrap()), check.plate);
    }
    let mut summaries = WallCheckSummary::by_kind(&report.wall_checks);
    let (kind, s) = summaries.next().unwrap();
    assert_eq!(kind, WallCheckKind::AllowableShear);
    assert_eq!((s.n_walls, s.n_ok, s.n_skipped), (2, 1, 1));
    assert_eq!(
        summaries.next().unwrap().0,
        WallCheckKind::ReferenceSkeleton
    );
    assert!(summaries.next().is_none());
    assert_eq!(
        report
            .wall_checks
            .iter()
            .filter(|w| w.plate.unwrap().0 == 1)
            .count(),
        2
    );
    assert!(report
        .wall_checks
        .iter()
        .filter(|w| w.plate.unwrap().0 == 1)
        .all(|w| w.skip_kind == Some(WallSkipKind::MissingInput)));
    let s = WallCheckSummary::from_checks(&report.wall_checks);
    assert!(report
        .wall_checks
        .iter()
        .filter(|w| w.kind == WallCheckKind::ReferenceSkeleton)
        .all(|w| w.skip_kind.is_some()));
    assert_eq!(
        (s.n_walls, s.n_checks, s.n_ok_walls, s.n_skipped_walls),
        (2, 4, 0, 2)
    );
}

#[path = "../../../sepika-solver/tests/support/rc_wall_side_column_model.rs"]
mod rc_wall_side_column_model;

#[test]
fn reference_skeleton_report_caps_horizontal_rebar_and_diagnoses_missing_vertical_input() {
    use crate::wall_check::WallCheckKind;
    use sepika_element::frame::beam::MemberForces;
    let mut model = rc_wall_side_column_model::expanded_model();
    let forces = vec![
        (
            ElemId(4),
            MemberForces {
                at: vec![(0.0, [-400_000.0, 200_000.0, 0.0, 0.0, 0.0, -1.75e9])],
            },
        ),
        (
            ElemId(0),
            MemberForces {
                at: vec![(0.1, [-300_000.0, 0.0, 0.0, 0.0, 0.0, 0.0])],
            },
        ),
        (
            ElemId(1),
            MemberForces {
                at: vec![(0.1, [-500_000.0, 0.0, 0.0, 0.0, 0.0, 0.0])],
            },
        ),
    ];
    for method in [
        sepika_core::model::RcWallShearMethod::ArakawaMin,
        sepika_core::model::RcWallShearMethod::ArakawaMean,
    ] {
        model.stress_cfg.rc_wall_shear_method = method;
        if let Some(SectionShape::RcWall { thickness, bars }) = &mut model.sections[2].shape {
            bars.horizontal.pitch_mm = bars.horizontal.dia.area_mm2() / (*thickness * (0.012));
        }
        let high =
            crate::run_member_design_checks(&model, &forces, &[], &Default::default()).unwrap();
        if let Some(SectionShape::RcWall { thickness, bars }) = &mut model.sections[2].shape {
            bars.horizontal.pitch_mm =
                bars.horizontal.dia.area_mm2() / (*thickness * (0.004 * 270.0 / 180.0));
        }
        let limited =
            crate::run_member_design_checks(&model, &forces, &[], &Default::default()).unwrap();
        let high = high
            .wall_checks
            .iter()
            .find(|w| w.kind == WallCheckKind::ReferenceSkeleton)
            .unwrap();
        let limited = limited
            .wall_checks
            .iter()
            .find(|w| w.kind == WallCheckKind::ReferenceSkeleton)
            .unwrap();
        let (CheckOutcome::Checked(high_check), CheckOutcome::Checked(limited_check)) =
            (&high.outcome, &limited.outcome)
        else {
            panic!("{:?} {:?}", high.outcome, limited.outcome);
        };
        assert_eq!(high_check.ratio(), limited_check.ratio());
        assert!(high_check.components[0].detail.contains("Qu="));
        let high_skeleton = high.reference_skeleton.as_ref().unwrap();
        let limited_skeleton = limited.reference_skeleton.as_ref().unwrap();
        assert_eq!(
            high_skeleton.displacement_points[2].1,
            limited_skeleton.displacement_points[2].1
        );
        assert!(high_skeleton.beta_s > limited_skeleton.beta_s);
    }
    if let Some(SectionShape::RcWall { bars, .. }) = &mut model.sections[2].shape {
        bars.vertical.pitch_mm = 0.;
    }
    let report =
        crate::run_member_design_checks(&model, &forces, &[], &Default::default()).unwrap();
    assert!(report.wall_checks.iter().any(|w| w.kind == WallCheckKind::ReferenceSkeleton && matches!(&w.outcome, CheckOutcome::Skipped { reason } if reason.contains("縦筋比"))));
}

#[test]
fn reference_skeleton_uses_same_face_total_state_and_keeps_allowable_check_on_missing_side() {
    let kind = ElementKind::Beam;
    reference_skeleton_for_frame_representation(kind);
}

fn reference_skeleton_for_frame_representation(kind: ElementKind) {
    use crate::wall_check::WallCheckKind;
    use sepika_element::frame::beam::MemberForces;
    let mut m = rc_wall_side_column_model::expanded_model();
    for frame in &mut m.elements[..4] {
        frame.kind = kind;
    }
    m.stress_cfg.rc_wall_shear_method = sepika_core::model::RcWallShearMethod::ArakawaMin;
    if let Some(SectionShape::RcWall { thickness, bars }) = &mut m.sections[2].shape {
        bars.horizontal.pitch_mm = bars.horizontal.dia.area_mm2() / (*thickness * (0.006));
        bars.vertical.pitch_mm = bars.vertical.dia.area_mm2() / (*thickness * (0.003));
    }
    let mut forces = vec![
        (
            ElemId(4),
            MemberForces {
                at: vec![
                    (0.0, [-400_000.0, 200_000.0, 0.0, 0.0, 0.0, -1.75e9]),
                    (0.5, [-9e9, 200_000.0, 0.0, 0.0, 0.0, 9e15]),
                ],
            },
        ),
        (
            ElemId(0),
            MemberForces {
                at: vec![(0.1, [-300_000.0, 0.0, 0.0, 0.0, 0.0, 0.0])],
            },
        ),
        (
            ElemId(1),
            MemberForces {
                at: vec![(0.1, [-500_000.0, 0.0, 0.0, 0.0, 0.0, 0.0])],
            },
        ),
    ];
    let report = crate::run_member_design_checks(&m, &forces, &[], &Default::default()).unwrap();
    let reference = report
        .wall_checks
        .iter()
        .find(|w| w.kind == WallCheckKind::ReferenceSkeleton)
        .unwrap();
    let CheckOutcome::Checked(check) = &reference.outcome else {
        panic!("{:?}", reference.outcome)
    };
    let detail = &check.components[0].detail;
    for expected in [
        "Nface=1200.0 kN",
        "Mface=-1290.0 kNm",
        "Qface=200.0 kN",
        "A=1332000.0 mm²",
    ] {
        assert!(detail.contains(expected), "{detail}");
    }
    assert!((check.ratio() - 200_000.0 / 2_178_659.633_619_86).abs() < 1e-12);
    assert_eq!(
        reference.shear_method,
        Some(sepika_core::model::RcWallShearMethod::ArakawaMin)
    );
    m.stress_cfg.rc_wall_shear_method = sepika_core::model::RcWallShearMethod::ArakawaMean;
    let report = crate::run_member_design_checks(&m, &forces, &[], &Default::default()).unwrap();
    let reference = report
        .wall_checks
        .iter()
        .find(|w| w.kind == WallCheckKind::ReferenceSkeleton)
        .unwrap();
    let CheckOutcome::Checked(check) = &reference.outcome else {
        panic!("{:?}", reference.outcome)
    };
    assert_eq!(
        reference.shear_method,
        Some(sepika_core::model::RcWallShearMethod::ArakawaMean)
    );
    assert!((check.ratio() - 200_000.0 / 2_848_545.297717935).abs() < 1e-12);
    assert!(check.basis.contains("荒川mean"));
    let mut tension = forces.clone();
    tension[0].1.at[0].1[0] = 1.0;
    tension[1].1.at[0].1[0] = 28_000.0;
    tension[2].1.at[0].1[0] = -28_000.0;
    let report = crate::run_member_design_checks(&m, &tension, &[], &Default::default()).unwrap();
    assert!(report.wall_checks.iter().any(|wall| wall.kind == WallCheckKind::ReferenceSkeleton && wall.skip_kind == Some(crate::wall_check::WallSkipKind::NotApplicable) && matches!(&wall.outcome, CheckOutcome::Skipped { reason } if reason.contains("壁脚faceの圧縮正N/Aが適用範囲外"))));
    forces.pop();
    let report = crate::run_member_design_checks(&m, &forces, &[], &Default::default()).unwrap();
    assert!(report
        .wall_checks
        .iter()
        .filter(|w| w.kind == WallCheckKind::ReferenceSkeleton)
        .all(|w| w.shear_method == Some(sepika_core::model::RcWallShearMethod::ArakawaMean)));
    assert!(report.wall_checks.iter().any(|w| w.kind == WallCheckKind::ReferenceSkeleton && w.skip_kind == Some(crate::wall_check::WallSkipKind::MissingResponse) && matches!(&w.outcome, CheckOutcome::Skipped { reason } if reason.contains("部材 ID 1"))));
    assert!(report
        .wall_checks
        .iter()
        .any(|w| w.kind == WallCheckKind::AllowableShear
            && matches!(w.outcome, CheckOutcome::Checked(_))));
    m.sections[0].frame_use = None;
    let rows: Vec<_> = forces
        .iter()
        .map(|(id, force)| (*id, force.at.as_slice()))
        .collect();
    let checks = collect_joint_checks(&m, &rows, LoadTerm::Short);
    for label in ["耐震壁(RC)", "耐震壁(RC)せん断非線形"] {
        let outcome = &checks
            .iter()
            .find(|(_, current, _)| current == label)
            .unwrap()
            .2;
        let CheckOutcome::Skipped { reason } = outcome else {
            panic!("{outcome:?}")
        };
        assert!(reason.contains("側柱には柱用断面が必要"), "{reason}");
        assert!(reason.contains("部材 ID [0]"), "{reason}");
    }
}

#[test]
fn wall_status_missing_empty_invalid_response_and_self_weight_are_distinct() {
    use crate::wall_check::{WallCheckSummary, WallSkipKind};
    let (mut model, index) = status_wall_model();
    let rc = index
        .generated_elem_ids()
        .find(|id| index.plate_of(*id).unwrap().0 == 0)
        .unwrap();
    for responses in [vec![], vec![(rc, vec![])]] {
        let refs: Vec<_> = responses
            .iter()
            .map(|(id, f)| (*id, f.as_slice()))
            .collect();
        let checks = collect_wall_design_checks(
            &model,
            &refs,
            LoadTerm::Short,
            Some(&index),
            "case:4",
            None,
        );
        assert!(checks
            .iter()
            .filter(|w| w.elem == Some(rc))
            .all(|w| w.skip_kind == Some(WallSkipKind::MissingResponse)));
        assert_eq!(WallCheckSummary::from_checks(&checks).max_ratio, None);
    }
    let response = [(0.0, [f64::NAN; 6])];
    let checks = collect_wall_design_checks(
        &model,
        &[(rc, &response)],
        LoadTerm::Short,
        Some(&index),
        "case:4",
        None,
    );
    assert!(checks
        .iter()
        .filter(|w| w.elem == Some(rc))
        .all(|w| w.skip_kind == Some(WallSkipKind::InvalidInput)));
    model
        .wall_attrs
        .iter_mut()
        .find(|a| a.elem == rc)
        .unwrap()
        .slit
        .beam_face[0] = true;
    let checks =
        collect_wall_design_checks(&model, &[], LoadTerm::Short, Some(&index), "case:4", None);
    assert!(checks
        .iter()
        .filter(|w| w.elem == Some(rc))
        .all(|w| !w.seismic_target && w.skip_kind == Some(WallSkipKind::NotApplicable)));
    let s = WallCheckSummary::from_checks(&checks);
    assert_eq!((s.n_walls, s.n_outside, s.n_skipped), (1, 2, 2));
    assert_eq!(s.max_ratio, None);
}

#[test]
fn wall_status_slit_stays_outside_with_or_without_section() {
    use crate::wall_check::{WallCheckSummary, WallSkipKind};
    let (mut source, _) = status_wall_model();
    source.elements.retain(|e| e.kind != ElementKind::Wall);
    source.wall_attrs.clear();
    source.wall_plates.truncate(1);
    source.wall_regions.truncate(1);
    source.wall_regions[0].wall_plate_ids.truncate(1);
    source.wall_plates[0].slit.beam_face[0] = true;
    for section in [Some(SectionId(0)), None] {
        source.wall_plates[0].section = section;
        let (model, index, _) = sepika_core::wall_expand::expand_wall_elements(&source);
        let checks =
            collect_wall_design_checks(&model, &[], LoadTerm::Short, Some(&index), "case:0", None);
        assert_eq!(checks.len(), 2);
        assert!(checks
            .iter()
            .all(|w| !w.seismic_target && w.skip_kind == Some(WallSkipKind::NotApplicable)));
        let summary = WallCheckSummary::from_checks(&checks);
        assert_eq!(
            (summary.n_walls, summary.n_skipped, summary.n_outside),
            (0, 0, 2)
        );
        assert_eq!(summary.max_ratio, None);
        assert!(checks.iter().all(|w| w.elem.is_some() == section.is_some()));
    }
}

#[test]
fn wall_status_slit_stays_outside_with_invalid_thickness_and_plate_or_attr() {
    use crate::wall_check::{WallCheckSummary, WallSkipKind};
    let (mut source, _) = status_wall_model();
    source.elements.retain(|e| e.kind != ElementKind::Wall);
    source.wall_attrs.clear();
    source.wall_plates.truncate(1);
    source.wall_regions.truncate(1);
    source.wall_regions[0].wall_plate_ids.truncate(1);
    source.wall_plates[0].slit.beam_face[0] = true;
    for thickness in [180.0, -1.0] {
        source.sections[0].thickness = Some(thickness);
        let (expanded, index, _) = sepika_core::wall_expand::expand_wall_elements(&source);
        let wall = expanded
            .elements
            .iter()
            .find(|e| e.kind == ElementKind::Wall)
            .unwrap();
        assert!(!sepika_element::wall::misc_wall::wall_is_seismic(
            wall, &expanded
        ));
        for slit_source in ["plate_and_attr", "plate", "attr"] {
            let mut model = expanded.clone();
            if slit_source == "plate" {
                model
                    .wall_attrs
                    .iter_mut()
                    .for_each(|a| a.slit = Default::default());
            } else if slit_source == "attr" {
                model.wall_plates.clear();
            }
            let checks = collect_wall_design_checks(
                &model,
                &[],
                LoadTerm::Short,
                (slit_source != "attr").then_some(&index),
                "case:0",
                None,
            );
            assert_eq!(checks.len(), 2);
            let expected_kind = if thickness > 0.0 {
                WallSkipKind::NotApplicable
            } else {
                WallSkipKind::InvalidInput
            };
            assert!(checks
                .iter()
                .all(|w| !w.seismic_target && w.skip_kind == Some(expected_kind)));
            assert!(checks.iter().all(|w| w.elem == Some(wall.id)
                && w.plate == (slit_source != "attr").then_some(source.wall_plates[0].id)
                && matches!(w.outcome, CheckOutcome::Skipped { .. })));
            let summary = WallCheckSummary::from_checks(&checks);
            assert_eq!(
                (summary.n_walls, summary.n_skipped, summary.n_outside),
                (0, 0, 2)
            );
            assert_eq!(summary.max_ratio, None);
            if thickness < 0.0 {
                assert!(checks.iter().all(|w| matches!(&w.outcome,
                    CheckOutcome::Skipped { reason } if reason.contains("板厚が不正"))));
            }
        }
    }
}

#[test]
fn wall_status_missing_invalid_fc_and_shape_applicability_are_distinct() {
    use crate::wall_check::WallSkipKind;
    let (base, index) = status_wall_model();
    let response = [(0.0, [0.0; 6])];
    let rc = index
        .generated_elem_ids()
        .find(|id| index.plate_of(*id).unwrap().0 == 0)
        .unwrap();
    for (fc, expected) in [
        (None, WallSkipKind::MissingInput),
        (Some(f64::NAN), WallSkipKind::InvalidInput),
        (Some(-1.0), WallSkipKind::InvalidInput),
    ] {
        let mut model = base.clone();
        model.materials[0].fc = fc;
        let checks = collect_wall_design_checks(
            &model,
            &[(rc, &response)],
            LoadTerm::Long,
            Some(&index),
            "case:0",
            None,
        );
        assert!(checks
            .iter()
            .filter(|w| w.elem == Some(rc))
            .all(|w| w.seismic_target && w.skip_kind == Some(expected)));
    }
    for (fy, expected) in [
        (None, WallSkipKind::MissingInput),
        (Some(f64::NAN), WallSkipKind::InvalidInput),
        (Some(-1.0), WallSkipKind::InvalidInput),
    ] {
        let response = [(0.0, [0.0, 2_000_000.0, 0.0, 0.0, 0.0, 0.0])];
        let mut model = base.clone();
        model.materials[1].fy = fy;
        let checks = collect_wall_design_checks(
            &model,
            &[(rc, &response)],
            LoadTerm::Short,
            Some(&index),
            "case:0",
            None,
        );
        assert!(checks
            .iter()
            .filter(|w| w.elem == Some(rc))
            .all(|w| w.skip_kind == Some(expected)));
    }
    let mut model = base.clone();
    model.sections[0].shape = Some(SectionShape::RcSlab { thickness: 180.0 });
    let checks = collect_wall_design_checks(
        &model,
        &[(rc, &response)],
        LoadTerm::Long,
        Some(&index),
        "case:0",
        None,
    );
    assert!(checks
        .iter()
        .filter(|w| w.elem == Some(rc))
        .all(|w| w.skip_kind == Some(WallSkipKind::NotApplicable)));
    let mut model = base;
    model.materials.push(Material {
        id: MaterialId(2),
        category: MaterialCategory::Steel,
        name: "SN400B".into(),
        ..model.materials[1].clone()
    });
    model.sections[0].material = Some(MaterialId(2));
    let checks = collect_wall_design_checks(
        &model,
        &[(rc, &response)],
        LoadTerm::Long,
        Some(&index),
        "case:0",
        None,
    );
    assert!(checks
        .iter()
        .filter(|w| w.elem == Some(rc))
        .all(|w| w.skip_kind == Some(WallSkipKind::InvalidInput)
            && matches!(&w.outcome, CheckOutcome::Skipped { reason } if reason.contains("重量は荷重として入力"))));
}

#[test]
fn panel_504_check_uses_shape_depth_and_reports_unsupported_beams() {
    let h = |height, width, web_thick, flange_thick| SectionShape::SteelH {
        height,
        width,
        web_thick,
        flange_thick,
        root_r: Some(0.0),
    };
    let mut model = cross_joint_model(h(400.0, 400.0, 13.0, 21.0), h(600.0, 200.0, 11.0, 20.0));
    model.sections[0].frame_use = Some(sepika_core::model::FrameSectionUse::Column);
    model.sections[1].depth = 650.0;
    for section in &mut model.sections {
        section.material = Some(MaterialId(2));
    }
    let forces = [[0.0; 6]; 4];
    let checks = panel_758_checks(&model, &forces, Some([0.0, 100_000_000.0]));
    let result = checks[0].clone().unwrap_checked();
    assert!((result.components[0].ratio - 0.26940244887479575).abs() < 1e-12);
    assert!(result.components[0].detail.contains("Ve=2857660.0 mm3"));
    model.sections[1].shape = Some(SectionShape::SteelPipe {
        outer_dia: 600.0,
        thick: 20.0,
    });
    let expected = sepika_core::panel_zone::resolve_panel_joint(&model, NodeId(0), &model.elements)
        .unwrap_err()
        .to_string();
    let checks = panel_758_checks(&model, &forces, Some([0.0, 100_000_000.0]));
    assert!(checks
        .iter()
        .any(|outcome| matches!(outcome, CheckOutcome::Skipped { reason } if *reason == expected)));
}

#[path = "../../tests/fixtures/rc_wall_cracking_model.rs"]
mod rc_wall_cracking_model;
#[path = "../../tests/fixtures/rc_wall_cracking_reference.rs"]
mod rc_wall_cracking_reference;

#[test]
fn bulk_design_wall_crack_reference_matches_independent_geometry_and_points() {
    use sepika_element::frame::beam::MemberForces;
    let input = rc_wall_cracking_model::input_model(rc_wall_side_column_model::input_model());
    let (mut model, index, _) = sepika_core::wall_expand::expand_wall_elements(&input);
    let wall = model
        .elements
        .iter()
        .find(|e| e.kind == ElementKind::Wall)
        .unwrap();
    let forces = vec![
        (
            wall.id,
            MemberForces {
                at: vec![(0.0, [0.0, 100_000.0, 0.0, 0.0, 0.0, 0.0])],
            },
        ),
        (
            ElemId(0),
            MemberForces {
                at: vec![(0.1, [-6_025_275.701739306, 0.0, 0.0, 0.0, 0.0, 0.0])],
            },
        ),
        (
            ElemId(1),
            MemberForces {
                at: vec![(0.1, [-6_025_275.701739306, 0.0, 0.0, 0.0, 0.0, 0.0])],
            },
        ),
    ];
    let report = crate::run_member_design_checks(
        &model,
        &forces,
        &[],
        &crate::MemberDesignCheckOptions {
            wall_index: Some(&index),
            wall_case: "case:0",
            ..Default::default()
        },
    )
    .unwrap();
    let reference = report
        .wall_checks
        .iter()
        .find(|w| w.kind == crate::wall_check::WallCheckKind::ReferenceSkeleton)
        .unwrap();
    assert!(
        matches!(reference.outcome, CheckOutcome::Checked(_)),
        "{:?}",
        reference
    );
    rc_wall_cracking_reference::assert_reference(reference.reference_skeleton.as_ref().unwrap());
    assert!(report
        .wall_checks
        .iter()
        .filter(|w| w.kind == crate::wall_check::WallCheckKind::AllowableShear)
        .all(|w| w.reference_skeleton.is_none()));
    for change_rebar in [false, true] {
        if let Some(SectionShape::RcColumnRect { b, d, rebar }) = &mut model.sections[0].shape {
            if change_rebar {
                rebar.x = vec![6];
                rebar.y = vec![5];
            } else {
                *b = 800.0;
                *d = 800.0;
            }
        }
        let report =
            crate::run_member_design_checks(&model, &forces, &[], &Default::default()).unwrap();
        let skeleton = report
            .wall_checks
            .iter()
            .find_map(|w| w.reference_skeleton.as_ref())
            .unwrap();
        assert!((skeleton.aw_qc_mm2 - 840_000.0).abs() < 1e-6);
        assert!((skeleton.displacement_points[1].1 - 920_218.95).abs() < 1e-6);
    }
    let mut valid_report =
        crate::run_member_design_checks(&model, &forces, &[], &Default::default()).unwrap();
    assert!(valid_report
        .wall_checks
        .iter()
        .any(|w| w.reference_skeleton.is_some()));
    valid_report.skip_for_load_state("荷重状態不足");
    assert!(valid_report
        .wall_checks
        .iter()
        .all(|w| w.reference_skeleton.is_none()));
    model.wall_attrs[0].openings.push(WallOpening {
        reinforcement: None,
        width: 200.0,
        height: 200.0,
        offset: Some([800.0, 800.0]),
    });
    let mut report =
        crate::run_member_design_checks(&model, &forces, &[], &Default::default()).unwrap();
    let reference = report
        .wall_checks
        .iter()
        .find(|w| w.kind == crate::wall_check::WallCheckKind::ReferenceSkeleton)
        .unwrap();
    assert!(
        matches!(&reference.outcome, CheckOutcome::Skipped {reason} if reason.contains("Qc用開口低減率が未確定")),
        "{:?}",
        reference
    );
    assert!(reference.reference_skeleton.is_none());
    report.skip_for_load_state("荷重状態不足");
    assert!(report
        .wall_checks
        .iter()
        .all(|w| w.reference_skeleton.is_none()));
    model.wall_attrs[0].openings.clear();
    for bad_fc in [
        None,
        Some(0.0),
        Some(-1.0),
        Some(f64::NAN),
        Some(f64::INFINITY),
    ] {
        model.materials[0].fc = bad_fc;
        let report =
            crate::run_member_design_checks(&model, &forces, &[], &Default::default()).unwrap();
        assert!(report
            .wall_checks
            .iter()
            .all(|w| w.reference_skeleton.is_none()));
        assert!(report.wall_checks.iter().any(
            |w| matches!(&w.outcome, CheckOutcome::Skipped { reason } if reason.contains("Fc"))
        ));
    }
    model.materials[0].fc = Some(24.0);
    for bad_t in [0.0, -1.0, f64::NAN, f64::INFINITY] {
        if let Some(SectionShape::RcWall { thickness, .. }) = &mut model.sections[2].shape {
            *thickness = bad_t;
        }
        let report =
            crate::run_member_design_checks(&model, &forces, &[], &Default::default()).unwrap();
        assert!(report
            .wall_checks
            .iter()
            .all(|w| w.reference_skeleton.is_none()));
        assert!(report.wall_checks.iter().any(
            |w| matches!(&w.outcome, CheckOutcome::Skipped { reason } if reason.contains("不正"))
        ));
    }
}

#[test]
fn panel_585_invalid_lower_column_is_not_filtered_before_resolution() {
    let h = SectionShape::SteelH {
        height: 400.0,
        width: 400.0,
        web_thick: 13.0,
        flange_thick: 21.0,
        root_r: Some(0.0),
    };
    let mut base = cross_joint_model(h.clone(), h);
    base.sections[0].frame_use = Some(sepika_core::model::FrameSectionUse::Column);
    for section in &mut base.sections {
        section.material = Some(MaterialId(2));
    }
    let mut lower = base.sections[0].clone();
    lower.id = SectionId(2);
    base.sections.push(lower);
    base.elements[0].section = Some(SectionId(2));
    let zero = [(0.0, [0.0; 6]), (1.0, [0.0; 6])];
    let forces: Vec<_> = (0..4).map(|i| (ElemId(i), zero.as_slice())).collect();
    for missing_section in [false, true] {
        let mut model = base.clone();
        if missing_section {
            model.elements[0].section = None;
        } else {
            model.sections[2].material = None;
        }
        let checks = collect_joint_checks_with_panel_moments(
            &model,
            &forces,
            &[(NodeId(0), [0.0, 1.0e8])],
            LoadTerm::Short,
        );
        let panels: Vec<_> = checks
            .iter()
            .filter(|(node, label, _)| *node == NodeId(0) && label.starts_with("パネルゾーン(S)"))
            .collect();
        assert_eq!(panels.len(), 1);
        assert!(matches!(&panels[0].2, CheckOutcome::Skipped { reason }
            if reason.contains("接合部 ID 0") && reason.contains("ID 0")));
    }
}

#[test]
fn panel_585_flange_axial_forces_survive_legal_element_reordering() {
    let h = |tw| SectionShape::SteelH {
        height: 400.0,
        width: 400.0,
        web_thick: tw,
        flange_thick: 21.0,
        root_r: Some(0.0),
    };
    let mut base = cross_joint_model(h(22.0), h(13.0));
    base.sections[0].frame_use = Some(sepika_core::model::FrameSectionUse::Column);
    for section in &mut base.sections {
        section.material = Some(MaterialId(2));
    }
    let upper_cut = 189.5 / 3000.0;
    let lower_cut = (3000.0 - 189.5) / 3000.0;
    let lower = [
        (0.0, [-1.0e6, 0.0, 0.0, 0.0, 0.0, 0.0]),
        (lower_cut, [-2.0e6, 0.0, 0.0, 0.0, 0.0, 0.0]),
        (1.0, [-3.0e6, 0.0, 0.0, 0.0, 0.0, 0.0]),
    ];
    let other = [
        (0.0, [0.0; 6]),
        (upper_cut, [0.0; 6]),
        (lower_cut, [0.0; 6]),
        (1.0, [0.0; 6]),
    ];
    let forces = vec![
        (ElemId(0), lower.as_slice()),
        (ElemId(1), other.as_slice()),
        (ElemId(2), other.as_slice()),
        (ElemId(3), other.as_slice()),
    ];
    let check = |model: &Model, forces: &[(ElemId, ForcesAt<'_>)]| {
        collect_joint_checks_with_panel_moments(
            model,
            forces,
            &[(NodeId(0), [0.0, 1.0e8])],
            LoadTerm::Short,
        )
        .into_iter()
        .find(|(node, label, _)| *node == NodeId(0) && label == "パネルゾーン(S) 強軸")
        .unwrap()
        .2
        .unwrap_checked()
    };
    let expected = check(&base, &forces);
    let mut reordered = base.clone();
    reordered.elements.reverse();
    for (i, e) in reordered.elements.iter_mut().enumerate() {
        e.id = ElemId(i as u32);
        e.nodes.reverse();
    }
    let reversed_lower = [
        (0.0, lower[2].1),
        (upper_cut, lower[1].1),
        (1.0, lower[0].1),
    ];
    let remapped = vec![
        (ElemId(3), reversed_lower.as_slice()),
        (ElemId(2), other.as_slice()),
        (ElemId(1), other.as_slice()),
        (ElemId(0), other.as_slice()),
    ];
    assert_eq!(check(&reordered, &remapped).ratio(), expected.ratio());
    let zero = vec![
        (ElemId(0), other.as_slice()),
        (ElemId(1), other.as_slice()),
        (ElemId(2), other.as_slice()),
        (ElemId(3), other.as_slice()),
    ];
    let mean_axial_ratio = 1.0e6 / (235.0 * base.sections[0].area);
    let expected_increase = 1.0 / (1.0 - mean_axial_ratio * mean_axial_ratio).sqrt();
    assert!((expected.ratio() / check(&base, &zero).ratio() - expected_increase).abs() < 1e-12);
    let node_only = [(lower[0].0, lower[0].1), (lower[2].0, lower[2].1)];
    let mut omitted_cut = forces;
    omitted_cut[0].1 = &node_only;
    let unavailable = collect_joint_checks_with_panel_moments(
        &base,
        &omitted_cut,
        &[(NodeId(0), [0.0, 1e8])],
        LoadTerm::Short,
    );
    assert!(unavailable.iter().any(|(_, label, outcome)| {
        label == "パネルゾーン(S) 強軸"
            && matches!(outcome, CheckOutcome::Skipped { reason } if reason.contains("フランジ位置") && reason.contains("軸力が未取得"))
    }));
}

#[test]
fn panel_585_orthogonal_nonsteel_beam_keeps_joint_wide_gate_and_invalid_lower_diagnostic() {
    use sepika_core::model::FrameSectionUse;
    use sepika_core::section_shape::{BeamStirrup, RcBeamRebar};
    let h = SectionShape::SteelH {
        height: 400.0,
        width: 400.0,
        web_thick: 13.0,
        flange_thick: 21.0,
        root_r: Some(0.0),
    };
    let rebar = RcBeamRebar {
        main_dia: sepika_core::section_shape::RebarSize::DiameterMm(25.0),
        top: vec![4],
        bottom: vec![4],
        cover: 40.0,
        stirrup: BeamStirrup {
            dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
            pitch: 100.0,
            legs: 2,
        },
    };
    for shape in [SectionShape::RcBeamRect {
        b: 400.0,
        d: 600.0,
        rebar: rebar.clone(),
    }] {
        let mut model = cross_joint_model(h.clone(), h.clone());
        model.sections[0].frame_use = Some(FrameSectionUse::Column);
        for section in &mut model.sections {
            section.material = Some(MaterialId(2));
        }
        let mut far = model.nodes[4].clone();
        far.id = NodeId(5);
        far.coord = [0.0, 6000.0, 3000.0];
        model.nodes.push(far);
        let mut section = shape.to_section(SectionId(2), "Y梁".into());
        section.frame_use = Some(FrameSectionUse::Girder);
        section.material = Some(MaterialId(0));
        section.rebar_material = Some(MaterialId(1));
        section.shear_rebar_material = Some(MaterialId(1));
        model.sections.push(section);
        let mut beam = model.elements[3].clone();
        beam.id = ElemId(4);
        beam.nodes = smallvec::smallvec![NodeId(0), NodeId(5)];
        beam.section = Some(SectionId(2));
        model.elements.push(beam);
        let zero = [(0.0, [0.0; 6]), (1.0, [0.0; 6])];
        let forces: Vec<_> = (0..5).map(|id| (ElemId(id), zero.as_slice())).collect();
        for moments in [vec![], vec![(NodeId(0), [0.0, 1.0e8])]] {
            let checks =
                collect_joint_checks_with_panel_moments(&model, &forces, &moments, LoadTerm::Short);
            assert!(
                !checks
                    .iter()
                    .any(|(node, label, _)| *node == NodeId(0)
                        && label.starts_with("パネルゾーン(S)")),
                "{checks:?}"
            );
            for missing_section in [false, true] {
                let mut invalid = model.clone();
                let mut lower = invalid.sections[0].clone();
                lower.id = SectionId(3);
                lower.material = None;
                invalid.sections.push(lower);
                invalid.elements[0].section = if missing_section {
                    None
                } else {
                    Some(SectionId(3))
                };
                let checks = collect_joint_checks_with_panel_moments(
                    &invalid,
                    &forces,
                    &moments,
                    LoadTerm::Short,
                );
                assert!(
                    checks
                        .iter()
                        .any(|(node, label, outcome)| *node == NodeId(0)
                            && label.starts_with("パネルゾーン(S)")
                            && matches!(outcome,CheckOutcome::Skipped { reason }
                        if reason.contains("接合部 ID 0")&&reason.contains("ID 0"))),
                    "{checks:?}"
                );
            }
        }
    }
}

fn panel_758_model(angle_deg: f64) -> Model {
    let h = |height, width, web_thick, flange_thick| SectionShape::SteelH {
        height,
        width,
        web_thick,
        flange_thick,
        root_r: Some(0.0),
    };
    let mut model = cross_joint_model(
        SectionShape::SteelBox {
            height: 400.0,
            width: 400.0,
            thick: 16.0,
            horizontal_thick: 16.0,
            corner_r: Some(0.0),
        },
        h(600.0, 200.0, 11.0, 20.0),
    );
    model.sections[0].frame_use = Some(sepika_core::model::FrameSectionUse::Column);
    model.sections[0].property_basis.area = sepika_core::model::PropertyBasis::Supplied;
    for sec in &mut model.sections {
        sec.material = Some(MaterialId(2));
    }
    let angle = angle_deg.to_radians();
    for e in &mut model.elements[..2] {
        e.local_axis.ref_vector = [angle.cos(), angle.sin(), 0.0];
    }
    model
}

mod column_beam_ratio;

fn panel_758_checks(
    model: &Model,
    local_forces: &[[f64; 6]],
    direct: Option<[f64; 2]>,
) -> Vec<CheckOutcome> {
    panel_758_collect(model, local_forces, direct)
        .into_iter()
        .filter(|(node, label, _)| *node == NodeId(0) && label.starts_with("パネルゾーン(S)"))
        .map(|(_, _, outcome)| outcome)
        .collect()
}

fn panel_758_collect(
    model: &Model,
    local_forces: &[[f64; 6]],
    direct: Option<[f64; 2]>,
) -> Vec<(NodeId, String, CheckOutcome)> {
    let mut rows = local_forces
        .iter()
        .map(|f| vec![(0.0, *f), (1.0, *f)])
        .collect::<Vec<_>>();
    add_panel_face_fixture_points(model, &mut rows);
    let forces = rows
        .iter()
        .enumerate()
        .map(|(i, r)| (ElemId(i as u32), r.as_slice()))
        .collect::<Vec<_>>();
    let moments = direct.map(|m| vec![(NodeId(0), m)]).unwrap_or_default();
    collect_joint_checks_with_panel_moments(model, &forces, &moments, LoadTerm::Short)
}

fn add_panel_face_fixture_points(model: &Model, rows: &mut [Vec<(f64, [f64; 6])>]) {
    use sepika_core::face_distance::vertical_panel_girder_faces;
    use sepika_core::panel_zone::{panel_joint_planes, steel_panel_face_sections};
    let adjacency = NodeAdjacency::primary_frame(model);
    for elem in &model.elements {
        if let (Some([i, j]), Some(row)) = (
            vertical_panel_girder_faces(model, elem, &adjacency),
            rows.get_mut(elem.id.index()),
        ) {
            for (side, face) in [i, j].into_iter().enumerate() {
                if let Ok(face) = face {
                    row.push((face.position_mm / face.length_mm, row[side].1));
                }
            }
        }
    }
    let node = NodeId(0);
    for flange in panel_joint_planes(model, node, &model.elements)
        .into_iter()
        .flat_map(|plane| plane.beams)
        .filter_map(|beam| beam.flanges.ok())
    {
        let Ok(cuts) = steel_panel_face_sections(model, node, flange, &model.elements) else {
            continue;
        };
        for cut in cuts {
            if let Some(row) = rows.get_mut(cut.element.index()) {
                row.push((cut.position_mm / cut.length_mm, row[0].1));
            }
        }
    }
}

fn panel_758_assert_demands<const N: usize>(checks: &[CheckOutcome], expected: [f64; N]) {
    assert_eq!(checks.len(), N, "{checks:?}");
    for (check, moment) in checks.iter().zip(expected) {
        let check = check.clone().unwrap_checked();
        let actual = check.components[0]
            .detail
            .split("pM=")
            .nth(1)
            .unwrap()
            .split_whitespace()
            .next()
            .unwrap()
            .parse::<f64>()
            .unwrap();
        assert!(
            (actual - moment).abs() <= 0.051,
            "{check:?}, expected={moment}"
        );
    }
}

#[test]
fn panel_2128_saved_short_term_faces_preserve_the_governing_sides_and_load_state() {
    use crate::{run_member_design_checks_from_saved_response, MemberDesignCheckOptions};
    use sepika_core::face_distance::vertical_panel_girder_faces;
    use sepika_core::ids::LoadCaseId;
    use sepika_core::model::{LoadCase, MemberLoad, MemberLoadKind, NodalLoad};
    use sepika_element::frame::beam::MemberForces;
    use sepika_solver::statics::linear::{GirderColumnFaceForces, SteelPanelColumnFaceForce};

    let mut model = panel_758_model(0.0);
    let id = LoadCaseId(1);
    model.load_cases.push(LoadCase {
        id,
        name: "短期".into(),
        origin: Default::default(),
        kind: Default::default(),
        nodal: vec![NodalLoad::manual(
            NodeId(0),
            [100e3, 0.0, 0.0, 0.0, 0.0, 0.0],
        )],
        member: vec![],
    });
    let member_forces = (0..4)
        .map(|id| {
            (
                ElemId(id),
                MemberForces {
                    at: vec![(0.0, [0.0; 6]), (1.0, [0.0; 6])],
                },
            )
        })
        .collect::<Vec<_>>();
    let adjacency = NodeAdjacency::primary_frame(&model);
    let mut girders =
        [(-400e6, &model.elements[2]), (400e6, &model.elements[3])].map(|(moment, beam)| {
            let ends = vertical_panel_girder_faces(&model, beam, &adjacency).unwrap();
            let values = [0.0, 0.0, 0.0, 0.0, 0.0, moment];
            (
                beam.id,
                ends.map(|face| {
                    face.map(|face| GirderColumnFaceForces {
                        face,
                        forces: Ok(values),
                        opposite: None,
                    })
                }),
            )
        });
    let column_cut = |element, position_mm, i, j| SteelPanelColumnFaceForce {
        element: ElemId(element),
        position_mm,
        axial_n: Ok(0.0),
        forces: [i, j].map(|(n, q)| Ok([n, q, 0.0, 0.0, 0.0, 0.0])),
    };
    let compression_n = -0.8 * 235.0 * 24_576.0;
    let mut columns = [
        column_cut(0, 2710.0, (compression_n, -100e3), (0.0, 100e3)),
        column_cut(1, 290.0, (0.0, 0.0), (compression_n, 50e3)),
    ];
    let terms = [(id, 1.0)];
    let checks = |model: &Model, columns: &[_], girders: &[_], moments: &[_]| {
        run_member_design_checks_from_saved_response(
            model,
            &member_forces,
            moments,
            &MemberDesignCheckOptions {
                term: LoadTerm::Short,
                steel_panel_column_face_forces: columns,
                steel_panel_girder_face_forces: girders,
                load: MemberLoadSource::Response(&terms),
                ..Default::default()
            },
        )
        .unwrap()
        .joint_checks
        .into_iter()
        .filter(|row| {
            row.node == NodeId(0)
                && matches!(
                    row.kind,
                    JointKind::Panel {
                        axis: Some(PanelAxis::Strong),
                        ..
                    } | JointKind::PanelSeparateReview(PanelAxis::Strong)
                        | JointKind::PanelScope
                )
        })
        .map(|row| row.outcome)
        .collect::<Vec<_>>()
    };

    // 一方の切断側には強軸だけ、他方には弱軸だけが作用する。両者の最大値は同時に生じない。
    let mut different_sides = [
        column_cut(0, 2710.0, (0.0, 100e3), (0.0, 0.0)),
        column_cut(1, 290.0, (0.0, 0.0), (0.0, 0.0)),
    ];
    different_sides[0].forces[1] = Ok([0.0, 0.0, 100e3, 0.0, 0.0, 0.0]);
    let mut unloaded = girders.clone();
    for (_, ends) in &mut unloaded {
        for end in ends.iter_mut().flatten() {
            end.forces = Ok([0.0; 6]);
        }
    }
    let report = run_member_design_checks_from_saved_response(
        &model,
        &member_forces,
        &[],
        &MemberDesignCheckOptions {
            term: LoadTerm::Short,
            steel_panel_column_face_forces: &different_sides,
            steel_panel_girder_face_forces: &unloaded,
            load: MemberLoadSource::Response(&terms),
            ..Default::default()
        },
    )
    .unwrap();
    let ratios: Vec<_> = report
        .joint_checks
        .into_iter()
        .filter(|row| {
            row.node == NodeId(0) && matches!(row.kind, JointKind::Panel { axis: Some(_), .. })
        })
        .map(|row| row.outcome.unwrap_checked().ratio())
        .collect();
    assert_eq!(ratios.len(), 2, "{ratios:?}");
    for ratio in ratios {
        assert!((ratio - 0.03373914627858674).abs() < 1e-12);
    }

    // 最大曲げモーメント843.5 kN·mを与える組と、検定比が最大になる組が異なる。
    let governing = checks(&model, &columns, &girders, &[]);
    panel_758_assert_demands(&governing, [785.5e6]);
    let ratio = governing[0].clone().unwrap_checked().ratio();
    assert!(
        (ratio - 785.5 / (859.535678838604 * 0.6)).abs() < 1e-10,
        "{ratio}"
    );

    let point = |a| {
        MemberLoad::manual(
            ElemId(3),
            [1.0, 0.0, 0.0],
            MemberLoadKind::Point { a, p: 100e3 },
        )
    };
    model.load_cases[0].member = vec![point(300.0)];
    panel_758_assert_demands(&checks(&model, &columns, &girders, &[]), [785.5e6]);
    model.load_cases[0].member = vec![point(100.0)];
    assert!(matches!(&checks(&model, &columns, &girders, &[])[0],
        CheckOutcome::Skipped {reason} if reason.contains("水平集中部材荷重") && reason.contains("別途照査")));
    let mut unselected = model.load_cases[0].clone();
    unselected.id = LoadCaseId(2);
    model.load_cases.push(unselected);
    model.load_cases[0].member = vec![point(200.0)];
    panel_758_assert_demands(&checks(&model, &columns, &girders, &[]), [785.5e6]);
    girders[1].1[0].as_mut().unwrap().opposite = Some(Err("梁の反対側が未取得".into()));
    columns[1].forces[0] = Err("柱のi端側が未取得".into());
    let partial = checks(&model, &columns, &girders, &[]);
    assert!(partial
        .iter()
        .any(|outcome| matches!(outcome, CheckOutcome::Checked(check) if !check.ok())));
    assert!(partial.iter().any(|outcome| matches!(outcome,
        CheckOutcome::Skipped { reason } if reason.contains("未取得"))));

    let mut panel = model.elements[0].clone();
    panel.id = ElemId(4);
    panel.kind = ElementKind::PanelZone;
    panel.nodes = smallvec::smallvec![NodeId(0)];
    model.elements.push(panel);
    assert!(matches!(&checks(&model, &columns, &girders, &[])[..],
        [CheckOutcome::Skipped {reason}] if reason.contains("パネル要素") && reason.contains("再実行")));
    panel_758_assert_demands(
        &checks(&model, &columns, &girders, &[(NodeId(0), [0.0, 110e6])]),
        [110e6],
    );
}

#[test]
fn panel_758_square_tube_combines_rotated_ratios_in_the_same_load_state() {
    let forces = [
        [0.0; 6],
        [0.0; 6],
        [0.0, 0.0, 0.0, 0.0, 0.0, -200e6],
        [0.0, 0.0, 0.0, 0.0, 0.0, 100e6],
    ];
    let model = panel_758_model(0.0);
    for direct in [None, Some([0.0, 300e6])] {
        let checks = panel_758_checks(&model, &forces, direct);
        panel_758_assert_demands(&checks, [300e6, 0.0]);
        for (result, ratio) in checks.iter().zip([0.3490256511577938, 0.0]) {
            assert!((result.clone().unwrap_checked().ratio() - ratio).abs() < 1e-12);
        }
        for angle in [17.0, 45.0] {
            let mut rotated = panel_758_model(angle);
            let ratios = |m: &Model| {
                panel_758_checks(m, &forces, direct)
                    .into_iter()
                    .map(|o| o.unwrap_checked().ratio())
                    .collect::<Vec<_>>()
            };
            let vector = ratios(&rotated);
            assert_eq!(vector.len(), 3);
            assert!((vector[2] - 0.3490256511577938).abs() < 1e-12);
            rotated.stress_cfg.steel_shear_combination =
                sepika_core::model::SteelShearCombination::AbsoluteSum;
            let sum = ratios(&rotated);
            assert_eq!(sum[..2], vector[..2]);
            let expected = if angle == 45.0 {
                0.4935968094835
            } else {
                0.4358201147763
            };
            assert!((sum[2] - expected).abs() < 1e-10, "{sum:?}");
        }
    }
}

#[test]
fn round_steel_panel_checks_the_resultant_and_is_invariant_to_column_reference_axes() {
    let mut ratios = Vec::new();
    for angle in [0.0, 45.0] {
        let mut model = panel_758_model(angle);
        model.sections[0].shape = Some(SectionShape::SteelPipe {
            outer_dia: 400.0,
            thick: 16.0,
        });
        for motion in [[300e6, 400e6], [500e6, 0.0]] {
            let checks = panel_758_collect(&model, &[[0.0; 6]; 4], Some(motion));
            let result: Vec<_> = checks
                .into_iter()
                .filter(|(_, label, _)| label.starts_with("パネルゾーン(S)"))
                .collect();
            assert_eq!(result.len(), 1);
            assert_eq!(result[0].1, "パネルゾーン(S) 合成");
            let outcome = result[0].2.clone().unwrap_checked();
            assert!(outcome.components[0].detail.contains("pM=500000000.0 N*mm"));
            ratios.push(outcome.ratio());
        }
    }
    assert!(ratios.iter().all(|ratio| *ratio == ratios[0]));
}

#[test]
fn circular_panel_does_not_adopt_a_certified_plate_grade() {
    let mut model = panel_758_model(0.0);
    model.sections[0].shape = Some(SectionShape::SteelPipe {
        outer_dia: 400.0,
        thick: 20.0,
    });
    for name in ["SA440", "TMCP440", "LY225"] {
        model.materials[2].name = name.into();
        model.materials[2].fy = Some(440.0);
        let checks = panel_758_collect(&model, &[[0.0; 6]; 4], Some([0.0, 500e6]));
        assert!(checks.iter().any(|(node, _, outcome)| {
            *node == NodeId(0) && matches!(outcome, CheckOutcome::Skipped { reason }
                if reason.contains(name) && (reason.contains("円形鋼管") || reason.contains("鋼板製品")))
        }), "{name}: {checks:?}");
    }
}

#[test]
fn 片側柱は解析msなしでは材端力だけで検定しない() {
    let mut model = panel_758_model(0.0);
    model.elements.retain(|element| element.id != ElemId(1));
    let mut forces = [[0.0; 6]; 4];
    forces[2][5] = 300e6;
    let outcomes = panel_758_collect(&model, &forces, None);
    let joint_outcomes: Vec<_> = outcomes
        .iter()
        .filter(|(node, _, _)| *node == NodeId(0))
        .collect();
    assert!(matches!(
        joint_outcomes.as_slice(),
        [(_, label, CheckOutcome::Skipped { reason })]
            if label == "仕口パネル（S） 適用範囲" && reason.contains("解析MS応答")
    ));
}

#[test]
fn 片側柱は軸力全量を使い下柱に代わる鉛直支点があれば反力と平均する() {
    use sepika_solver::statics::linear::SupportReactions;
    let mut model = panel_758_model(0.);
    model.elements.remove(1);
    let check = |model: &Model, rz: &[f64], missing: bool| {
        let mut forces = vec![vec![(0., [0.; 6]), (1., [0.; 6])]; 4];
        add_panel_face_fixture_points(model, &mut forces);
        if missing {
            forces[0].truncate(2);
        } else {
            forces[0][2].1[0] = -3_465_216.;
        }
        let rows = forces
            .iter()
            .enumerate()
            .map(|(i, r)| (ElemId(i as u32), r.as_slice()))
            .collect::<Vec<_>>();
        let reactions = SupportReactions {
            nodes: rz
                .iter()
                .map(|z| {
                    (
                        model
                            .foundations
                            .sites
                            .first()
                            .map_or(NodeId(0), |f| f.support),
                        [0., 0., *z, 0., 0., 0.],
                    )
                })
                .collect(),
            total_n: [0.; 3],
        };
        collect_joint_checks_impl(
            model,
            &rows,
            &[(NodeId(0), [0., 300e6])],
            PanelFaceInputs {
                reactions: Some(&reactions),
                ..Default::default()
            },
            LoadTerm::Short,
            &mut vec![],
        )
        .into_iter()
        .find(|row| row.node == NodeId(0) && row.label == "パネルゾーン(S) 強軸")
        .unwrap()
        .outcome
    };
    let ratio = |model: &Model, rz: &[f64]| {
        let out = check(model, rz, false);
        let CheckOutcome::Checked(result) = out else {
            panic!("{out:?}")
        };
        result.ratio()
    };
    // 400角・板厚16 mm、断面積24576 mm²、F=235 N/mm²。実柱の軸力比0.6。
    assert!((ratio(&model, &[]) - 0.436282064).abs() < 1e-8);
    model.nodes[1].coord[2] = 6000.;
    assert!((ratio(&model, &[]) - 0.436282064).abs() < 1e-8);
    model.nodes[0].restraint = Dof6Mask::FIXED;
    assert!((ratio(&model, &[1_155_072.]) - 0.380818206).abs() < 1e-8);
    assert!((ratio(&model, &[-1_155_072.]) - 0.356222814).abs() < 1e-8);
    assert!((ratio(&model, &[-3_465_216.]) - 0.349025651).abs() < 1e-8);
    for rz in [&[][..], &[f64::NAN], &[1., 2.]] {
        assert!(
            matches!(check(&model,rz,false),CheckOutcome::Skipped{reason} if reason.contains("支点反力"))
        );
    }
    assert!(
        matches!(check(&model,&[1.],true),CheckOutcome::Skipped{reason} if reason.contains("軸力が未取得"))
    );
    model.nodes[0].restraint = Dof6Mask::FREE;
    model.nodes[0].support_spring = Some([0., 0., 5000., 0., 0., 0.]);
    model.elements[0].nodes.reverse();
    assert!((ratio(&model, &[1_155_072.]) - 0.380818206).abs() < 1e-8);

    let mut mismatched = model.clone();
    mismatched.sections[0] = model.sections[0].with_surface_radius(Some(40.)).unwrap();
    mismatched.sections[0].property_basis.area = sepika_core::model::PropertyBasis::Shape;
    for has_support in [true, false] {
        if !has_support {
            mismatched.nodes[0].support_spring = None;
        }
        let rz = if has_support { &[1_155_072.][..] } else { &[] };
        assert!(
            matches!(check(&mismatched, rz, false), CheckOutcome::Skipped { reason }
            if reason.contains("形状算定") && reason.contains("一致しません"))
        );
    }

    use sepika_core::model::{Foundation, FoundationKind, SupportSpec};
    let mut support = model.nodes[0].clone();
    support.id = NodeId(model.nodes.len() as u32);
    support.coord[0] += 200.;
    let site = Foundation {
        center: NodeId(0),
        support: support.id,
        kind: FoundationKind::Spread,
        mark: "S1".into(),
        offset_mm: [200., 0.],
    };
    model.nodes[0].support_spring = None;
    model.foundations.specs.insert(
        "S1".into(),
        SupportSpec {
            restraint: support.restraint,
            spring: support.support_spring,
        },
    );
    model.nodes.push(support);
    model.constraints.push(site.link());
    model.foundations.sites.push(site);
    assert!((ratio(&model, &[1_155_072.]) - 0.380818206).abs() < 1e-8);
    assert!(
        matches!(check(&model,&[],false),CheckOutcome::Skipped{reason} if reason.contains("支点反力"))
    );
}

#[test]
fn panel_758_signed_addition_cancellation_and_column_shear_are_counted_once() {
    let mut model = panel_758_model(45.0);
    model.sections[0].shape = Some(SectionShape::SteelPipe {
        outer_dia: 400.0,
        thick: 16.0,
    });
    let mut node = model.nodes[4].clone();
    node.id = NodeId(5);
    node.coord = [0.0, 6000.0, 3000.0];
    model.nodes.push(node);
    let mut beam = model.elements[3].clone();
    beam.id = ElemId(4);
    beam.nodes = smallvec::smallvec![NodeId(0), NodeId(5)];
    model.elements.push(beam);
    let mut forces = vec![[0.0, 50e3, 30e3, 0.0, 0.0, 0.0]; 2];
    forces.extend([
        [0.0, 0.0, 0.0, 0.0, 0.0, -200e6],
        [0.0, 0.0, 0.0, 0.0, 0.0, 100e6],
        [0.0, 0.0, 0.0, 0.0, 0.0, -100e6],
    ]);
    let [strong, weak] = [170421356.23730952_f64, 265442712.47461903];
    let expected = [strong.hypot(weak)];
    let checks = panel_758_checks(&model, &forces, None);
    panel_758_assert_demands(&checks, expected);
    let c = std::f64::consts::FRAC_1_SQRT_2;
    panel_758_assert_demands(
        &panel_758_checks(
            &model,
            &forces,
            Some([(-strong + weak) * c, (strong + weak) * c]),
        ),
        expected,
    );
    for f in &mut forces {
        for value in f {
            *value = -*value;
        }
    }
    panel_758_assert_demands(&panel_758_checks(&model, &forces, None), expected);
    forces[0] = [0.0; 6];
    forces[1] = [0.0; 6];
    forces[2][5] = -100e6;
    forces[3][5] = 100e6;
    forces[4][5] = -200e6;
    panel_758_assert_demands(
        &panel_758_checks(&model, &forces, None),
        [282842712.47461903],
    );
    forces[2][5] = 100e6;
    forces[3][5] = 100e6;
    forces[4][5] = 0.0;
    panel_758_assert_demands(&panel_758_checks(&model, &forces, None), [0.0]);
}

#[test]
fn panel_758_building_z_rotation_preserves_both_paths_and_does_not_mutate_model() {
    let mut model = panel_758_model(0.0);
    let forces = [
        [0.0; 6],
        [0.0; 6],
        [0.0, 0.0, 0.0, 0.0, 0.0, -200e6],
        [0.0, 0.0, 0.0, 0.0, 0.0, 100e6],
    ];
    let expected = panel_758_checks(&model, &forces, None);
    let (s, c) = 30.0_f64.to_radians().sin_cos();
    let rotate = |v: [f64; 3]| [c * v[0] - s * v[1], s * v[0] + c * v[1], v[2]];
    for node in &mut model.nodes {
        node.coord = rotate(node.coord);
    }
    for element in &mut model.elements {
        element.local_axis.ref_vector = rotate(element.local_axis.ref_vector);
    }
    let before = format!("{model:?}");
    for direct in [None, Some([-150e6, 259807621.1353316])] {
        let checks = panel_758_checks(&model, &forces, direct);
        for (actual, expected) in checks.iter().zip(&expected) {
            assert!(
                (actual.clone().unwrap_checked().ratio()
                    - expected.clone().unwrap_checked().ratio())
                .abs()
                    < 1e-12
            );
        }
    }
    assert_eq!(format!("{model:?}"), before);
}

#[test]
fn panel_758_different_depths_are_independent_only_on_separate_column_axes() {
    let mut model = panel_758_model(0.0);
    let mut section = model.sections[1].clone();
    section.id = SectionId(2);
    if let Some(SectionShape::SteelH { height, .. }) = &mut section.shape {
        *height = 500.0;
    }
    model.sections.push(section);
    let mut node = model.nodes[4].clone();
    node.id = NodeId(5);
    node.coord = [0.0, 6000.0, 3000.0];
    model.nodes.push(node);
    let mut beam = model.elements[3].clone();
    beam.id = ElemId(4);
    beam.section = Some(SectionId(2));
    beam.nodes = smallvec::smallvec![NodeId(0), NodeId(5)];
    model.elements.push(beam);
    let forces = [[0.0; 6]; 5];
    assert!(panel_758_checks(&model, &forces, None)
        .iter()
        .all(|o| matches!(o, CheckOutcome::Checked(_))));
    let direct = panel_758_checks(&model, &forces, Some([0.0, 0.0]));
    assert!(matches!(direct[0], CheckOutcome::Checked(_)));
    assert!(
        matches!(&direct[1],CheckOutcome::Skipped{reason} if reason.contains("共通db=580")&&reason.contains("db=480"))
    );
    for e in &mut model.elements[..2] {
        e.local_axis.ref_vector = [1.0, 1.0, 0.0];
    }
    for direct in [None, Some([0.0, 0.0])] {
        assert!(panel_758_checks(&model,&forces,direct).iter().all(|o|matches!(o,CheckOutcome::Skipped{reason} if reason.contains("構面間のフランジ位置が不一致"))));
    }
    model.elements[3].section = Some(SectionId(2));
    assert!(panel_758_checks(&model, &forces, Some([0.0, 0.0]))
        .iter()
        .all(|o| matches!(o,CheckOutcome::Skipped{reason} if reason.contains("上位置差=50"))));
    let original_reason =
        sepika_core::panel_zone::resolve_panel_joint(&model, NodeId(0), &model.elements)
            .unwrap_err()
            .to_string();
    assert!(panel_758_checks(&model, &forces, Some([0.0, 0.0]))
        .iter()
        .all(|o| matches!(o,CheckOutcome::Skipped{reason} if *reason==original_reason)));
}

#[test]
fn panel_758_inclined_steel_columns_use_face_forces_only() {
    let forces = [[0.0; 6]; 4];
    for nz in [0.8_f64, 0.1] {
        let mut model = panel_758_model(0.0);
        let nx = (1.0 - nz * nz).sqrt();
        model.nodes[1].coord = [-3000.0 * nx, 0.0, 3000.0 - 3000.0 * nz];
        model.nodes[2].coord = [3000.0 * nx, 0.0, 3000.0 + 3000.0 * nz];
        let checks = panel_758_checks(&model, &forces, None);
        assert_eq!(checks.len(), 2);
        assert!(checks.iter().all(|o| matches!(o, CheckOutcome::Checked(result) if result.basis.contains("鉛直パネル仮定"))), "{checks:?}");
        // 解析MS応答による傾斜柱の検定は本判断で拡張しない。
        let ms = Some([200e6 * nz, 100e6]);
        let outcomes = panel_758_collect(&model, &forces, ms);
        assert!(
            outcomes.iter().any(|(_, label, outcome)| {
                label == "仕口パネル（S） 適用範囲"
                    && matches!(outcome, CheckOutcome::Skipped { reason }
                    if reason.contains("解析MS") && reason.contains("未対応"))
            }),
            "{outcomes:?}"
        );
        assert!(!outcomes.iter().any(|(_, label, outcome)| {
            label.starts_with("パネルゾーン(S)") && matches!(outcome, CheckOutcome::Checked(_))
        }));
    }
}

#[test]
fn panel_758_missing_and_nonfinite_inputs_never_become_zero_demand() {
    let model = panel_758_model(45.0);
    let mut forces = [[0.0; 6]; 4];
    forces[2][5] = f64::NAN;
    assert!(panel_758_checks(&model, &forces, None)
        .iter()
        .all(|o| matches!(o,CheckOutcome::Skipped{reason} if reason.contains("有限"))));
    for moment in [[f64::NAN, 0.0], [0.0, f64::INFINITY]] {
        assert!(panel_758_checks(&model, &[[0.0; 6]; 4], Some(moment))
            .iter()
            .all(|o| matches!(o,CheckOutcome::Skipped{reason} if reason.contains("有限"))));
    }
    let zero = [(0.0, [0.0; 6]), (1.0, [0.0; 6])];
    for missing in [0, 1, 2, 3] {
        let forces = (0..4)
            .filter(|i| *i != missing)
            .map(|i| (ElemId(i), zero.as_slice()))
            .collect::<Vec<_>>();
        let checks = collect_joint_checks(&model, &forces, LoadTerm::Short);
        assert!(checks.iter().filter(|(_,label,_)|label.starts_with("パネルゾーン(S)")).all(|(_,_,o)|matches!(o,CheckOutcome::Skipped{reason} if (reason.contains("検定用応力が未取得") || reason.contains("の軸力が未取得")))));
    }
}

#[test]
fn panel_758_legal_end_reversal_and_duplicate_force_rows_preserve_checks() {
    let mut model = panel_758_model(45.0);
    let forces = [
        [0.0, 50e3, 30e3, 0.0, 0.0, 0.0],
        [0.0, 50e3, 30e3, 0.0, 0.0, 0.0],
        [0.0, 0.0, 0.0, 0.0, 0.0, -200e6],
        [0.0, 0.0, 0.0, 0.0, 0.0, 100e6],
    ];
    let expected = panel_758_checks(&model, &forces, None);
    for e in &mut model.elements {
        e.nodes.reverse();
    }
    let reversed = forces.map(|f| [f[0], -f[1], f[2], f[3], -f[4], f[5]]);
    let checks = panel_758_checks(&model, &reversed, None);
    for (actual, expected) in checks.iter().zip(&expected) {
        assert!(
            (actual.clone().unwrap_checked().ratio() - expected.clone().unwrap_checked().ratio())
                .abs()
                < 1e-12
        );
    }
    let mut rows = reversed
        .iter()
        .map(|f| vec![(0.0, *f), (1.0, *f)])
        .collect::<Vec<_>>();
    add_panel_face_fixture_points(&model, &mut rows);
    let mut inputs = rows
        .iter()
        .enumerate()
        .map(|(i, r)| (ElemId(i as u32), r.as_slice()))
        .collect::<Vec<_>>();
    inputs.extend(inputs.clone());
    let duplicated = collect_joint_checks(&model, &inputs, LoadTerm::Short)
        .into_iter()
        .filter(|(_, l, _)| l.starts_with("パネルゾーン(S)"))
        .map(|(_, _, o)| o)
        .collect::<Vec<_>>();
    assert_eq!(format!("{checks:?}"), format!("{duplicated:?}"));
}

#[test]
fn steel_h_and_round_panel_yield_require_the_resistance_plates_actual_thickness() {
    let forces = [[0.0; 6]; 4];
    for (shape, actual_thickness, label) in [
        (
            SectionShape::SteelH {
                height: 400.0,
                width: 400.0,
                web_thick: 13.0,
                flange_thick: 21.0,
                root_r: Some(0.0),
            },
            13.0,
            "強軸",
        ),
        (
            SectionShape::SteelPipe {
                outer_dia: 400.0,
                thick: 12.0,
            },
            12.0,
            "合成",
        ),
    ] {
        let mut model = panel_758_model(0.0);
        let mut column = shape.to_section(SectionId(0), "適用条件試験柱".into());
        column.frame_use = model.sections[0].frame_use;
        column.material = model.sections[0].material;
        model.sections[0] = column;
        let check = |model: &Model| {
            panel_758_collect(model, &forces, Some([0.0, 300e6]))
                .into_iter()
                .find(|(_, name, _)| name == &format!("パネルゾーン(S) {label}"))
                .unwrap()
                .2
        };
        let expected = check(&model).unwrap_checked().ratio();
        model.sections[0].panel_thickness = Some(actual_thickness);
        assert_eq!(check(&model).unwrap_checked().ratio(), expected);
        if label == "強軸" {
            let section = SectionId(model.sections.len() as u32);
            let mut explicit = model.sections[0].clone();
            explicit.id = section;
            model.sections[0].panel_thickness = None;
            model.sections.push(explicit);
            for index in [0, 1] {
                model.elements[index].section = Some(section);
                assert_eq!(check(&model).unwrap_checked().ratio(), expected);
                model.elements[index].section = Some(SectionId(0));
            }
        }
        model.sections[0].panel_thickness = Some(8.0);
        assert!(matches!(check(&model), CheckOutcome::Skipped { reason }
            if reason.contains(&format!("有効パネル板厚 8 mm が実板厚 {actual_thickness} mm と異なり"))));
    }
}

#[test]
fn panel_758_inclined_upper_column_uses_vertical_lower_column_but_rejects_ms() {
    let mut model = panel_758_model(0.0);
    model.nodes[2].coord = [3000.0, 0.0, 4500.0];
    let checks = panel_758_checks(&model, &[[0.0; 6]; 4], None);
    assert_eq!(checks.len(), 2);
    assert!(
        checks
            .iter()
            .all(|o| matches!(o,CheckOutcome::Checked(r) if r.detail.contains("材軸方向"))),
        "{checks:?}"
    );
    let ms = panel_758_collect(&model, &[[0.; 6]; 4], Some([0., 300e6]));
    assert!(
        ms.iter().any(
            |(_, _, o)| matches!(o,CheckOutcome::Skipped{reason} if reason.contains("解析MS"))
        ),
        "{ms:?}"
    );
}

#[test]
fn panel_758_all_source_plane_errors_are_preserved_without_virtual_checks() {
    let mut model = panel_758_model(45.0);
    let mut short = model.sections[1].clone();
    short.id = SectionId(2);
    if let Some(SectionShape::SteelH { height, .. }) = &mut short.shape {
        *height = 500.0;
    }
    model.sections.push(short);
    let mut pipe = model.sections[1].clone();
    pipe.id = SectionId(3);
    pipe.shape = Some(SectionShape::SteelPipe {
        outer_dia: 600.0,
        thick: 20.0,
    });
    model.sections.push(pipe);
    for (coord, section) in [
        ([0.0, 6000.0, 3000.0], 1),
        ([0.0, -6000.0, 3000.0], 2),
        ([6000.0, 6000.0, 3000.0], 3),
    ] {
        let mut node = model.nodes[4].clone();
        node.id = NodeId(model.nodes.len() as u32);
        node.coord = coord;
        let mut beam = model.elements[3].clone();
        beam.id = ElemId(model.elements.len() as u32);
        beam.section = Some(SectionId(section));
        beam.nodes = smallvec::smallvec![NodeId(0), node.id];
        model.nodes.push(node);
        model.elements.push(beam);
    }
    let reasons = sepika_core::panel_zone::panel_joint_planes(&model, NodeId(0), &model.elements)
        .iter()
        .filter_map(|plane| {
            let members = model.elements.iter().filter(|e| {
                e.nodes.contains(&NodeId(0))
                    && (e.section == Some(SectionId(0))
                        || plane.beams.iter().any(|b| b.element == e.id))
            });
            sepika_core::panel_zone::resolve_panel_joint(&model, NodeId(0), members)
                .err()
                .map(|e| e.to_string())
        })
        .collect::<Vec<_>>();
    assert_eq!(reasons.len(), 2);
    for direct in [None, Some([0.0, 0.0])] {
        let checks = panel_758_checks(&model, &[[0.0; 6]; 7], direct);
        assert!(checks
            .iter()
            .all(|o| matches!(o, CheckOutcome::Skipped { .. })));
        for original in &reasons {
            assert!(
                checks
                    .iter()
                    .any(|o| matches!(o,CheckOutcome::Skipped{reason} if reason==original)),
                "{checks:?}"
            );
        }
    }
    model.elements[3].section = Some(SectionId(2));
    let checks = panel_758_checks(&model, &[[0.0; 6]; 7], None);
    assert!(checks
        .iter()
        .all(|o| matches!(o, CheckOutcome::Skipped { .. })));
    assert_eq!(checks.len(), 3);
}

#[test]
fn panel_758_tiny_vertical_component_rejects_standard_yield_even_with_ms() {
    let mut model = panel_758_model(0.0);
    model.nodes[1].coord = [-3000.0, 0.0, 3000.0 - 1e-9];
    model.nodes[2].coord = [3000.0, 0.0, 3000.0 + 1e-9];
    let checks = panel_758_checks(&model, &[[0.0; 6]; 4], Some([100e6, 200e6]));
    assert_eq!(checks.len(), 1);
    assert!(checks
        .iter()
        .all(|o| matches!(o,CheckOutcome::Skipped{reason} if reason.contains("鉛直成分"))));
}

#[test]
fn panel_601_missing_selected_steel_column_shape_stops_public_batch() {
    let mut model = panel_758_model(0.0);
    let mut upper = model.sections[0].clone();
    upper.id = SectionId(2);
    model.sections.push(upper);
    model.elements[1].section = Some(SectionId(2));
    model.sections[0].shape = None;
    model.sections[0].thickness = Some(50.0);
    model.materials[2].name = "SS400".into();
    model.materials[2].fy = Some(310.0);

    assert!(crate::material_strength::section_steel_f(
        &model.sections[0],
        model.element_material(&model.elements[0]),
    )
    .is_ok());
    let error = crate::run_member_design_checks(&model, &[], &[], &Default::default()).unwrap_err();
    assert!(error.contains("接合部 0 採用柱 0"), "{error}");
    assert!(error.contains("形状"), "{error}");
}

#[test]
fn panel_601_standard_h_requires_single_yield_strength_and_uses_the_product_grade() {
    let mut model = panel_758_model(0.0);
    model.materials[2].name = "SS400".into();
    model.materials[2].fy = Some(999.0);
    model.sections[0].shape = Some(SectionShape::SteelH {
        height: 400.0,
        width: 300.0,
        web_thick: 40.0,
        flange_thick: 50.0,
        root_r: Some(0.0),
    });
    let result = |model: &Model| panel_758_checks(model, &[[0.0; 6]; 4], Some([100e6, 200e6]));
    let different_strengths = result(&model);
    assert!(
        matches!(&different_strengths[..], [CheckOutcome::Skipped { reason }]
        if reason.contains("抵抗板の基準強度Fが一致しません"))
    );
    if let Some(SectionShape::SteelH { flange_thick, .. }) = &mut model.sections[0].shape {
        *flange_thick = 40.0;
    }
    let first = result(&model);
    model.materials[2].name = "直接鋼材".into();
    model.materials[2].fy = Some(235.0);
    let direct = result(&model);
    assert_eq!(first.len(), 1);
    assert_eq!(direct.len(), 1);
    assert!(matches!(first[0], CheckOutcome::Checked(_)));
    assert!(matches!(&direct[0], CheckOutcome::Skipped { reason }
        if reason.contains("直接鋼材") && reason.contains("対応リスト")));
}

#[test]
fn equal_thickness_square_steel_panel_checks_yield_on_both_column_axes() {
    let mut model = panel_892_model(24_576.0);
    if let Some(SectionShape::SteelH { height, .. }) = &mut model.sections[1].shape {
        *height = 520.0;
    }
    model.sections[1].depth = 520.0;
    let demand_nmm = 742_000_000.0;
    let capacities_nmm = [[0.0, demand_nmm], [demand_nmm, 0.0]]
        .into_iter()
        .map(|moment| {
            let checks = panel_758_checks(&model, &[[0.0; 6]; 4], Some(moment));
            assert_eq!(checks.len(), 2, "{checks:?}");
            demand_nmm
                / checks
                    .into_iter()
                    .map(|outcome| outcome.unwrap_checked().ratio())
                    .fold(0.0, f64::max)
        })
        .collect::<Vec<_>>();
    let expected_nmm = 740_979_033.481_555;
    assert!(
        capacities_nmm
            .iter()
            .all(|&actual| (actual - expected_nmm).abs() < 1e-5),
        "{capacities_nmm:?}"
    );
}

fn panel_892_model(area_mm2: f64) -> Model {
    let mut model = panel_758_model(0.0);
    model.sections[0].shape = Some({
        SectionShape::SteelBox {
            height: 400.0,
            width: 400.0,
            thick: 16.0,
            horizontal_thick: 16.0,
            corner_r: Some(0.0),
        }
    });
    model.sections[0].area = area_mm2;
    model.materials[2].name = "STKR400".into();
    model.materials[2].fy = Some(235.0);
    model
}

fn panel_892_checks(model: &Model, compression_n: f64, direct: bool) -> Vec<CheckOutcome> {
    let mut forces = [[0.0; 6]; 4];
    forces[0][0] = -compression_n;
    forces[1][0] = -compression_n;
    forces[2][5] = -1e8;
    panel_758_checks(model, &forces, direct.then_some([0.0, 1e8]))
}

#[test]
fn 仕口パネルは接続側の柱断面積を形状算定のときだけ照合する() {
    use sepika_core::model::PropertyBasis;

    let mut model = panel_892_model(24_576.0);
    let mut end = model.sections[0].clone();
    end.id = SectionId(2);
    end.name = "C2".into();
    end.property_basis.area = PropertyBasis::Shape;
    model
        .sections
        .push(end.with_surface_radius(Some(40.0)).unwrap());
    model.sections[0].shape = Some(SectionShape::SteelBox {
        height: 400.0,
        width: 400.0,
        thick: 12.0,
        horizontal_thick: 12.0,
        corner_r: Some(0.0),
    });
    model.sections[0].area = 18_624.0;
    model.set_member_end_sections(ElemId(0), [None, Some(SectionId(2))]);
    model.set_member_end_sections(ElemId(1), [Some(SectionId(2)), None]);
    let mut forces = [[0.0; 6]; 4];
    forces[0][0] = -1e6;
    forces[1][0] = -1e6;
    forces[2][5] = -846e6;
    for moment in [None, Some([0.0, 846e6])] {
        let mut model = model.clone();
        let check = |model: &Model| panel_758_checks(model, &forces, moment);
        let result = check(&model).remove(0).unwrap_checked();
        assert!((result.ratio() - 1.0005).abs() < 0.00005);
        assert!(result.components[0].detail.contains("n=0.1796"));
        assert!(result.detail.contains("pMp=966977638.7"));

        model.sections[2].area = 24_576.0;
        let checks = check(&model);
        assert_eq!(checks.len(), 2);
        for outcome in checks {
            assert!(matches!(outcome, CheckOutcome::Skipped { reason }
                if reason.contains("接合部 ID 0") && reason.contains("断面 2")
                    && reason.contains("形状算定") && reason.contains("一致しません")));
        }

        model.sections[2].property_basis.area = PropertyBasis::Supplied;
        let result = check(&model).remove(0).unwrap_checked();
        assert!((result.ratio() - 0.9993).abs() < 0.00005);
        assert!(result.components[0].detail.contains("n=0.1731"));
    }
}

#[test]
fn panel_892_actual_positive_area_matches_independent_capacity_for_steel() {
    {
        for direct in [false, true] {
            let [compressed_ratio, unreduced_ratio] =
                [0.134_340_035_766_691_1, 0.116_341_883_719_264_6];
            for (area, compression, expected_n, expected_ratio) in [
                (5e-10, 5.875e-8, "0.5000", compressed_ratio),
                (1e-9, 1.175e-7, "0.5000", compressed_ratio),
                (24576.0, 2_887_680.0, "0.5000", compressed_ratio),
                (24576.0, 0.0, "0.0000", unreduced_ratio),
                (24576.0, -2_887_680.0, "0.5000", compressed_ratio),
            ] {
                let model = panel_892_model(area);
                let checks = panel_892_checks(&model, compression, direct);
                assert_eq!(checks.len(), 2, "{checks:?}");
                for (index, outcome) in checks.into_iter().enumerate() {
                    let result = outcome.unwrap_checked();
                    let expected = if index == 0 { expected_ratio } else { 0.0 };
                    assert!(
                        (result.ratio() - expected).abs() < 1e-12,
                        "direct={direct}, A={area}, {result:?}"
                    );
                    assert!(result.components[0]
                        .detail
                        .contains(&format!("n={expected_n}")));
                }
            }
            for compression in [5_775_360.0, 11_550_720.0] {
                let checks = panel_892_checks(&panel_892_model(24576.0), compression, direct);
                assert_eq!(checks.len(), 2);
                for result in checks {
                    let result = result.unwrap_checked();
                    assert_eq!(result.ratio(), f64::INFINITY);
                    assert!(result.components[0].detail.contains("pMy=0.0"));
                }
            }
        }
    }
}

#[test]
fn panel_892_invalid_area_capacity_and_unrepresentable_ratio_are_skipped_with_reason() {
    let subnormal = f64::from_bits(1);
    {
        for direct in [false, true] {
            for (area, compression, reason, expected_count) in [
                (0.0, 0.0, "断面積A", 1),
                (-1.0, 0.0, "断面積A", 1),
                (f64::NAN, 0.0, "断面積A", 1),
                (f64::INFINITY, 0.0, "断面積A", 1),
                (f64::NEG_INFINITY, 0.0, "断面積A", 1),
                (1e307, 0.0, "基準軸耐力F×A", 2),
                (subnormal, f64::MAX, "軸力比N/(F×A)", 2),
                (1e300, subnormal, "軸力比N/(F×A)", 2),
                (24576.0, f64::NAN, "軸力は有限値", 2),
                (24576.0, f64::INFINITY, "軸力は有限値", 2),
            ] {
                let mut model = panel_892_model(area);
                if area == 1e307 {
                    model.materials[2].young = 1.0;
                }
                let checks = panel_892_checks(&model, compression, direct);
                assert_eq!(checks.len(), expected_count, "{checks:?}");
                for check in checks {
                    assert!(
                        matches!(check, CheckOutcome::Skipped { reason: ref actual }
                        if actual.contains("接合部 ID 0") && actual.contains(reason)),
                        "direct={direct}, A={area}, N={compression}: {check:?}"
                    );
                }
            }
        }
    }
}

#[test]
fn steel_panel_uses_both_signed_column_face_forces() {
    let model = panel_892_model(24_576.0);
    let demand = Some([0.0, 1e8]);
    for ([lower, upper], expected) in [
        ([-3_000_000.0, 3_000_000.0], "0.0000"),
        ([-3_000_000.0, -2_775_360.0], "0.5000"),
        ([2_775_360.0, 3_000_000.0], "0.5000"),
    ] {
        let mut forces = [[0.0; 6]; 4];
        forces[0][0] = lower;
        forces[1][0] = upper;
        let checks = panel_758_checks(&model, &forces, demand);
        assert_eq!(checks.len(), 2, "{checks:?}");
        for outcome in checks {
            assert!(outcome.unwrap_checked().components[0]
                .detail
                .contains(&format!("n={expected}")));
        }
    }
    let checks = panel_758_checks(&model, &[[0.0; 6]], demand);
    assert!(
        matches!(&checks[..], [CheckOutcome::Skipped { reason }, CheckOutcome::Skipped { .. }] if reason.contains("軸力") || reason.contains("応力が未取得"))
    );
}

fn reinforced_wall_group() -> Model {
    use sepika_core::model::{OpeningBar, OpeningReinforcement};
    use sepika_core::section_shape::StandardRebar;
    let mut model = continuous_wall_model(&[4000.0]);
    for node in &mut model.nodes {
        if node.coord[2] > 0.0 {
            node.coord[2] = 4000.0
        } else {
            node.restraint = Dof6Mask::FIXED
        }
    }
    model.stories[1].elevation = Some(4000.0);
    model.materials[0].fc = Some(24.0);
    model.sections[0].thickness = Some(200.0);
    if let Some(SectionShape::RcWall { thickness, bars }) = &mut model.sections[0].shape {
        *thickness = 200.0;
        bars.vertical.pitch_mm = 71.33 / (200.0 * 0.006);
        bars.horizontal.pitch_mm = bars.vertical.pitch_mm;
    }
    let mut opening = opening_at(1200.0, 1000.0, 1400.0, 1500.0);
    let bars = |count| {
        vec![OpeningBar {
            size: StandardRebar::D16,
            count,
            grade: "SD345".into(),
        }]
    };
    opening.reinforcement = Some(Box::new(OpeningReinforcement {
        double_layer: true,
        edges: std::array::from_fn(|_| bars(2)),
        corner_bars: std::array::from_fn(|_| bars(4)),
        ..Default::default()
    }));
    set_wall_openings(&mut model, vec![opening]);
    model
}

#[test]
fn continuous_wall_projects_once_and_checks_limits_before_grouping() {
    let mut m = reinforced_wall_group();
    let verify = |m: &Model, qa: f64| {
        let checks = continuous_wall_checks(m, LoadTerm::Long, &[500000.0, 400000.0]);
        assert_eq!(checks.len(), 2);
        for check in checks {
            let CheckOutcome::Checked(row) = check else {
                panic!("{check:?}")
            };
            assert!((row.ratio() - 900000.0 / qa).abs() < 1e-5, "{row:?}");
        }
    };
    verify(&m, 941700.0);
    let mut other = m.wall_attrs[0].clone();
    other.elem = ElemId(5);
    m.wall_attrs.push(other);
    verify(&m, 870160.0);
    for attr in &mut m.wall_attrs {
        attr.openings[0].width = 1500.0;
        attr.openings[0].height = 1600.0;
    }
    verify(&m, 739680.0);
    m.wall_attrs[0].openings[0].height = 1700.0;
    let checks = continuous_wall_checks(&m, LoadTerm::Long, &[500000.0, 400000.0]);
    assert!(
        !checks.is_empty()
            && checks
                .iter()
                .all(|r| matches!(r, CheckOutcome::Skipped { .. })),
        "{checks:?}"
    );
}

#[test]
fn continuous_wall_keeps_both_reinforcement_checks_when_shears_cancel() {
    let mut m = reinforced_wall_group();
    let bars = m.wall_attrs[0].openings[0].reinforcement.as_mut().unwrap();
    bars.corner_bars[0][0].count = 1;
    let mut section = m.sections[0].clone();
    section.id = SectionId(3);
    if let Some(SectionShape::RcWall { thickness, bars }) = &mut section.shape {
        bars.vertical.pitch_mm = bars.vertical.dia.area_mm2() / (*thickness * (0.004));
    }
    m.sections.push(section);
    m.elements[5].section = Some(SectionId(3));
    let verify = |m: &Model| {
        let rows = continuous_wall_checks(m, LoadTerm::Short, &[460000.0, -130000.0]);
        let CheckOutcome::Checked(row) = &rows[0] else {
            panic!("{rows:?}")
        };
        let find = |scope: &str, expr: &str| {
            row.components
                .iter()
                .find(|c| c.detail.contains(scope) && c.detail.contains(expr))
                .unwrap()
        };
        let whole = find("全体", "(19.13)");
        let span = find("スパン", "(19.13)");
        assert!((whole.ratio - 0.61608).abs() < 0.001, "{whole:?}");
        assert!((span.ratio - 1.60548).abs() < 0.001, "{span:?}");
        assert!(!row.ok());
        row.clone()
    };
    let row = verify(&m);
    assert!(row
        .components
        .iter()
        .any(|c| c.detail.contains("全体") && c.detail.contains("p・ft=1.38000")));
    assert!(row
        .components
        .iter()
        .any(|c| c.detail.contains("スパン") && c.detail.contains("p・ft=2.07000")));
    m.sections[3].rebar_material = None;
    assert!(verify(&m).detail.contains("未確認"));
}

#[test]
fn continuous_wall_requires_consistent_layers_and_checks_near_column_at_299_mm() {
    let mut m = reinforced_wall_group();
    let check = |m: &Model| continuous_wall_checks(m, LoadTerm::Short, &[100.0, 100.0]).remove(0);
    m.wall_attrs[0].openings[0].offset = Some([599.0, 1500.0]);
    assert!(
        matches!(check(&m),CheckOutcome::Checked(row) if !row.ok() && row.components.iter().any(|c|c.detail.contains("近接柱")))
    );
    m.wall_attrs[0].openings[0].offset = Some([600.0, 1500.0]);
    assert!(matches!(check(&m), CheckOutcome::Checked(_)));
    m.wall_attrs[0].openings[0]
        .reinforcement
        .as_mut()
        .unwrap()
        .double_layer = false;
    assert!(
        matches!(check(&m),CheckOutcome::Checked(row) if !row.ok() && row.components.iter().any(|c|c.detail.contains("単配筋")))
    );
}

#[test]
fn continuous_wall_sums_aligned_storeys_and_holds_partial_overlap() {
    use sepika_core::ids::StoryId;
    let mut m = reinforced_wall_group();
    m.stories.push(sepika_core::model::Story::new(
        StoryId(2),
        "F2".into(),
        Some(8000.0),
        Some(0.0),
    ));
    for n in [3, 2, 5] {
        let mut node = m.nodes[n].clone();
        node.id = NodeId(m.nodes.len() as u32);
        node.coord[2] = 8000.0;
        m.nodes.push(node);
    }
    for (source, nodes) in [
        (0, vec![3, 2, 7, 6]),
        (5, vec![2, 5, 8, 7]),
        (2, vec![6, 7]),
        (2, vec![7, 8]),
        (3, vec![3, 6]),
        (3, vec![2, 7]),
        (3, vec![5, 8]),
    ] {
        let mut e = m.elements[source].clone();
        e.id = ElemId(m.elements.len() as u32);
        e.nodes = nodes.into_iter().map(NodeId).collect();
        m.elements.push(e);
    }
    let mut upper = m.wall_attrs[0].clone();
    upper.elem = ElemId(9);
    upper.openings[0].height = 1400.0;
    m.wall_attrs.push(upper);
    let run =
        |m: &Model| continuous_wall_checks(m, LoadTerm::Long, &[500000.0, 400000.0]).remove(0);
    let result = run(&m);
    assert!(
        matches!(&result,CheckOutcome::Checked(row) if (row.ratio()-900000.0/878920.0).abs()<1e-8),
        "{result:?}"
    );
    m.wall_attrs[1].openings[0].offset = Some([1401.0, 1500.0]);
    assert!(matches!(run(&m),CheckOutcome::Skipped{reason} if reason.contains("水平範囲")));
    m.wall_attrs.remove(0);
    assert!(matches!(run(&m),CheckOutcome::Skipped{reason} if reason.contains("無開口階")));
    m.wall_attrs.clear();
    assert!(matches!(run(&m), CheckOutcome::Checked(_)));
}

#[test]
fn continuous_wall_distinguishes_missing_bars_from_zero_resistance_and_counts_irregular_rows() {
    let mut m = reinforced_wall_group();
    let mut right = m.wall_attrs[0].clone();
    right.elem = ElemId(5);
    right.openings[0].offset = Some([1400.0, 2000.0]);
    m.wall_attrs.push(right);
    let run =
        |m: &Model| continuous_wall_checks(m, LoadTerm::Short, &[460000.0, -130000.0]).remove(0);
    let result = run(&m);
    let CheckOutcome::Checked(row) = result else {
        panic!("{result:?}")
    };
    assert!(row.detail.contains("2400.0×1500.0"));
    assert!(row.components.iter().any(|c| c.detail.contains("全体")
        && c.detail.contains("(19.15)")
        && c.detail.contains("分母係数=3")));
    m.wall_attrs[1].openings[0].reinforcement = None;
    assert!(matches!(run(&m),CheckOutcome::Skipped{reason} if reason.contains("未入力")));
    m.wall_attrs[0].openings[0]
        .reinforcement
        .as_mut()
        .unwrap()
        .corner_bars[0]
        .clear();
    assert!(
        matches!(run(&m),CheckOutcome::Checked(row) if !row.ok() && row.detail.contains("未入力") && row.components.iter().any(|c|c.detail.contains("抵抗なし")))
    );
}
