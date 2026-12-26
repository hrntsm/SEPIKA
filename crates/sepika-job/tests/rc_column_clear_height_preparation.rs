use sepika_core::ids::{ElemId, MaterialId, NodeId, SectionId};
use sepika_core::model::{FrameSectionUse, Model, PanelZoneMode, Section};
use sepika_core::section_shape::{BeamStirrup, RcBeamRebar, RebarSize, SectionShape};

#[path = "../../sepika-design-jp/tests/fixtures/rc_column_axial_boundary_model.rs"]
mod input;

fn girder_section(id: u32, depth_mm: f64) -> Section {
    let shape = SectionShape::RcBeamRect {
        b: 400.0,
        d: depth_mm,
        rebar: RcBeamRebar {
            main_dia: RebarSize::DiameterMm(22.0),
            top: vec![3],
            bottom: vec![3],
            cover: 40.0,
            stirrup: BeamStirrup {
                dia: RebarSize::DiameterMm(10.0),
                pitch: 100.0,
                legs: 2,
            },
        },
    };
    let mut section = shape.to_section(SectionId(id), format!("G{id}"));
    section.frame_use = Some(FrameSectionUse::Girder);
    section.material = Some(MaterialId(0));
    section.rebar_material = Some(MaterialId(1));
    section.shear_rebar_material = Some(MaterialId(1));
    section
}

fn add_girder(model: &mut Model, column_end: NodeId, far: [f64; 3], depth_mm: f64) -> ElemId {
    let id = ElemId(model.elements.len() as u32);
    let section_id = SectionId(model.sections.len() as u32);
    model.sections.push(girder_section(section_id.0, depth_mm));
    let mut node = model.node(column_end).unwrap().clone();
    node.id = NodeId(model.nodes.len() as u32);
    node.coord = far;
    node.restraint = Default::default();
    let far_id = node.id;
    model.nodes.push(node);
    let mut girder = model.elements[0].clone();
    girder.id = id;
    girder.nodes = [column_end, far_id].into_iter().collect();
    girder.section = Some(section_id);
    girder.local_axis.ref_vector = [0.0, 0.0, 1.0];
    girder.rigid_zone = Default::default();
    girder.end_offsets_mm = [[0.0; 3]; 2];
    girder.plastic_zone = None;
    girder.spring = None;
    model.elements.push(girder);
    id
}

fn model_with_top_girder(depth_mm: f64) -> Model {
    let mut model = input::column_model(false, 0.0);
    model.panel_zone = PanelZoneMode::None;
    add_girder(&mut model, NodeId(1), [3000.0, 0.0, 3000.0], depth_mm);
    model
}

fn preparation_error(model: &mut Model) -> String {
    let before = bincode::serialize(model).unwrap();
    let error = sepika_job::prepare_model_for_analysis(model, &Default::default(), None)
        .err()
        .expect("準備計算は拒否する");
    assert_eq!(
        bincode::serialize(model).unwrap(),
        before,
        "入力モデルを変更しない"
    );
    error.to_string()
}

#[test]
fn confirmed_girder_face_supplies_the_rc_column_clear_height_to_preparation() {
    let mut model = model_with_top_girder(600.0);
    let report = sepika_job::prepare_model_for_analysis(&mut model, &Default::default(), None)
        .expect("接続大梁の実面から内法高さを確認できる");
    assert!(report.panels.is_empty());
    // 柱脚は直交部材がなく距離ゼロを確認、柱頭は梁せい600の内側面まで300。
    assert_eq!(model.elements[0].rigid_zone.face_i, Some(0.0));
    assert_eq!(model.elements[0].rigid_zone.face_j, Some(300.0));
    let adjacency = sepika_core::adjacency::NodeAdjacency::primary_frame(&model);
    let faces =
        sepika_core::face_distance::rc_column_check_faces(&model, &model.elements[0], &adjacency)
            .unwrap();
    let j = faces.ends[1].as_ref().unwrap().as_ref().unwrap();
    assert_eq!(j.position_mm, 2700.0);
    assert_eq!(
        sepika_design_jp::rc::rc_member_clear_span(&model.elements[0], &model).unwrap(),
        2700.0
    );
}

#[test]
fn unconfirmed_girder_contact_rejects_preparation_with_member_and_reason() {
    let mut model = model_with_top_girder(600.0);
    // 大梁が柱軸から外れて接触しない。剛域フェース距離は公称値で埋まるため、
    // 準備計算の内法長さだけでは検出できない未確認を実面の解決で拒否する。
    model.elements[1].end_offsets_mm[0] = [0.0, 1000.0, 0.0];
    let error = preparation_error(&mut model);
    assert!(error.contains("RC柱"), "{error}");
    assert!(error.contains("部材 ID 0"), "{error}");
    assert!(error.contains("内法高さを確認できません"), "{error}");
    assert!(
        error.contains("大梁 ID 1") && error.contains("接触しません"),
        "{error}"
    );
}

#[test]
fn zero_and_negative_clear_height_reject_preparation_with_member_and_reason() {
    for (column_length_mm, expected_fragment) in [
        (300.0, "正の内法長さが成立しません"),
        (200.0, "正の内法長さが成立しません"),
    ] {
        let mut model = input::column_model(false, 0.0);
        model.panel_zone = PanelZoneMode::None;
        model.nodes[1].coord[2] = column_length_mm;
        add_girder(
            &mut model,
            NodeId(1),
            [3000.0, 0.0, column_length_mm],
            600.0,
        );
        let error = preparation_error(&mut model);
        assert!(error.contains("部材 ID 0"), "{error}");
        assert!(error.contains(expected_fragment), "{error}");
        assert!(
            error.contains(&format!("材軸長 {column_length_mm} mm")),
            "{error}"
        );
    }
}

#[test]
fn reversed_faces_reject_preparation_with_member_and_reason() {
    let mut model = input::column_model(false, 0.0);
    model.panel_zone = PanelZoneMode::None;
    model.nodes[1].coord[2] = 1000.0;
    add_girder(&mut model, NodeId(0), [-3000.0, 0.0, 0.0], 1200.0);
    add_girder(&mut model, NodeId(1), [3000.0, 0.0, 1000.0], 1200.0);
    let error = preparation_error(&mut model);
    assert!(error.contains("部材 ID 0"), "{error}");
    assert!(error.contains("正の内法長さが成立しません"), "{error}");
    assert!(error.contains("i端フェース距離 600 mm"), "{error}");
    assert!(error.contains("j端フェース距離 600 mm"), "{error}");
}

#[test]
fn nonfinite_face_rejects_preparation_with_member_and_reason() {
    let mut model = model_with_top_girder(600.0);
    let girder = &mut model.sections[1];
    if let Some(SectionShape::RcBeamRect { d, .. }) = girder.shape.as_mut() {
        *d = f64::INFINITY;
    }
    girder.depth = f64::INFINITY;
    girder.property_basis.area = sepika_core::model::PropertyBasis::Supplied;
    let error = preparation_error(&mut model);
    assert!(error.contains("部材 ID 0"), "{error}");
    assert!(error.contains("有限な非負値ではありません"), "{error}");
}
