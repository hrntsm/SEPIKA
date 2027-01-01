use crate::frame_members::{beam, node};
use sepika_core::dof::Dof6Mask;
use sepika_core::ids::{MaterialId, NodeId, SectionId, StoryId};
use sepika_core::model::{ElementData, Material, MaterialCategory, Model, Node, Section, Story};
use sepika_core::section_shape::{RcRectColumnRebar, RectColumnHoop, SectionShape};

/// 基部の床（階の列の先頭）。階は床であり、その先頭が基部であることは
/// `Model::layers` が依拠する不変条件のため、テストのモデルにも必ず置く。
pub(super) fn base_story(node_ids: Vec<NodeId>) -> Story {
    Story {
        wall_weights: Vec::new(),
        level_kind: Default::default(),
        structure: Default::default(),
        id: StoryId(0),
        name: "1F".to_string(),
        elevation: Some(0.0),
        sl_offset_mm: Some(0.0),
        node_ids,
        seismic_weight: None,
        weight_override: None,
        dynamic_mass: None,
        standard_floor_load: None,
        column_finish_area_weight: 0.0,
        fireproof: Default::default(),
    }
}

pub(crate) fn frame_member(id: u32, i: u32, j: u32) -> ElementData {
    let mut member = beam(id, i, j);
    member.section = Some(SectionId(0));
    member.local_axis.ref_vector = [1.0, 0.0, 0.0];
    member
}

pub(crate) fn cantilever() -> Model {
    Model {
        nodes: vec![
            Node {
                restraint: Dof6Mask::FIXED,
                ..node(0, [0.0; 3])
            },
            Node {
                story: Some(StoryId(1)),
                ..node(1, [0.0, 0.0, 3000.0])
            },
        ],
        elements: vec![frame_member(0, 0, 1)],
        ..Default::default()
    }
}

/// 高さ 3 m、柱脚固定の鋼柱。降伏強度 [N/mm²]、上階の地震用重量 [N]。
pub(crate) fn steel_column_model(fy_mpa: Option<f64>, seismic_weight_n: f64) -> Model {
    let mut model = cantilever();
    model.nodes[1].restraint = Dof6Mask(0b100000);
    Model {
        sections: vec![Section {
            frame_use: Some(sepika_core::model::FrameSectionUse::Column),
            id: SectionId(0),
            name: "col".to_string(),
            area: 10000.0,
            iy: 8.333e6,
            iz: 8.333e6,
            j: 1.0e6,
            depth: 100.0,
            width: 100.0,
            as_y: 0.0,
            as_z: 0.0,
            floor: None,
            panel_thickness: None,
            thickness: None,
            shape: None,
            material: Some(MaterialId(0)),
            rebar_material: None,
            shear_rebar_material: None,
            property_basis: Default::default(),
        }],
        materials: vec![Material {
            approved_rebar: Default::default(),
            strength_factor: None,
            concrete_class: Default::default(),
            id: MaterialId(0),
            name: "steel".to_string(),
            category: MaterialCategory::Steel,
            young: 205000.0,
            poisson: 0.3,
            density: 0.0,
            shear: None,
            fc: None,
            fy: fy_mpa,
        }],
        stories: vec![
            base_story(vec![]),
            Story {
                id: StoryId(1),
                name: "2F".to_string(),
                elevation: Some(3000.0),
                seismic_weight: Some(seismic_weight_n),
                ..base_story(vec![NodeId(1)])
            },
        ],
        ..model
    }
}

/// 増分解析用に既定の荷重ケースと組合せを設定する。
pub(crate) fn single_column_model(fy: f64, seismic_weight: f64) -> Model {
    Model {
        load_cases: sepika_core::model::default_load_cases(),
        combinations: sepika_core::model::default_combinations(),
        ultimate_gravity_combination: Some(0),
        ..steel_column_model(Some(fy), seismic_weight)
    }
}

pub(crate) fn with_rc_column_section(mut model: Model) -> (Model, RcRectColumnRebar, f64, f64) {
    let rebar = RcRectColumnRebar {
        main_dia: sepika_core::section_shape::RebarSize::DiameterMm(25.0),
        x: vec![5],
        y: vec![3],
        cover: 40.0,
        hoop: RectColumnHoop {
            dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
            pitch: 100.0,
            legs_x: 2,
            legs_y: 2,
        },
    };
    let (b, d) = (400.0, 600.0);
    let shape = SectionShape::RcColumnRect {
        b,
        d,
        rebar: rebar.clone(),
    };
    let mut sec = shape.to_section(SectionId(0), "RC-400x600".into());
    sec.material = Some(MaterialId(0));
    sec.rebar_material = Some(MaterialId(1));
    sec.shear_rebar_material = Some(MaterialId(2));
    let mat = Material {
        approved_rebar: Default::default(),
        strength_factor: None,
        concrete_class: Default::default(),
        id: MaterialId(0),
        name: "rc".to_string(),
        category: MaterialCategory::Concrete,
        young: 23000.0,
        poisson: 0.2,
        density: 0.0,
        shear: None,
        fc: Some(24.0),
        fy: None,
    };
    let rebar_mat = Material {
        id: MaterialId(1),
        name: "SD345".to_string(),
        category: MaterialCategory::Rebar,
        young: 205000.0,
        poisson: 0.3,
        fc: None,
        fy: Some(345.0),
        ..mat
    };
    let shear_mat = Material {
        id: MaterialId(2),
        name: "SD295A".to_string(),
        fy: Some(295.0),
        ..rebar_mat
    };
    model.sections = vec![sec];
    model.materials = vec![mat, rebar_mat, shear_mat];
    (model, rebar, b, d)
}

/// SD345 の主筋と SD295A の帯筋を持つ RC 矩形柱。
pub(super) fn rc_hinge_model() -> (Model, RcRectColumnRebar, f64, f64) {
    let (mut model, rebar, b, d) = with_rc_column_section(single_column_model(235.0, 1_000_000.0));
    model.sections[0].frame_use = Some(sepika_core::model::FrameSectionUse::Column);
    model.nodes[1].story = None;
    model.nodes[1].restraint = Dof6Mask::FREE;
    (model, rebar, b, d)
}
