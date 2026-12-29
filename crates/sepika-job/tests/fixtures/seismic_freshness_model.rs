use sepika_core::dof::Dof6Mask;
use sepika_core::ids::{ElemId, LoadCaseId, MaterialId, NodeId, SectionId};
use sepika_core::model::*;

const SLAB_VOLUME_MM3: f64 = 1_200_000_000.0;
const BOUNDARY_BEAM_VOLUME_MM3: f64 = 1_200_000_000.0;

pub fn two_storeys_with_weightless_steel_girders() -> Model {
    let mut model = Model {
        stories: [0.0, 12500.0, 25000.0]
            .into_iter()
            .enumerate()
            .map(|(i, fl)| {
                Story::new(
                    sepika_core::ids::StoryId(i as u32),
                    format!("{}F", i + 1),
                    Some(fl),
                    Some(0.0),
                )
            })
            .collect(),
        ..Default::default()
    };
    for (id, coord) in [
        [0.0, 0.0, 0.0],
        [6000.0, 0.0, 0.0],
        [0.0, 0.0, 12500.0],
        [6000.0, 0.0, 12500.0],
        [0.0, 0.0, 25000.0],
        [6000.0, 0.0, 25000.0],
    ]
    .into_iter()
    .enumerate()
    {
        model.nodes.push(Node {
            id: NodeId(id as u32),
            coord,
            restraint: if id < 2 {
                Dof6Mask::FIXED
            } else {
                Dof6Mask::FREE
            },
            mass: None,
            story: None,
            support_spring: None,
        });
    }
    model.materials.push(Material {
        id: MaterialId(0),
        name: "Fc24".into(),
        category: MaterialCategory::Concrete,
        young: 23000.0,
        poisson: 0.2,
        density: 2.4e-9,
        shear: None,
        fc: Some(24.0),
        fy: None,
        concrete_class: Default::default(),
        approved_rebar: Default::default(),
        strength_factor: None,
    });
    let mut slab_material = model.materials[0].clone();
    slab_material.id = MaterialId(1);
    model.materials.push(slab_material);
    model.materials.push(Material {
        id: MaterialId(2),
        name: "SD345".into(),
        category: MaterialCategory::Rebar,
        young: 205000.0,
        poisson: 0.3,
        density: 7.85e-9,
        shear: None,
        fc: None,
        fy: Some(345.0),
        concrete_class: Default::default(),
        approved_rebar: Default::default(),
        strength_factor: None,
    });
    let mut steel = model.materials[2].clone();
    steel.id = MaterialId(3);
    steel.name = "S大梁自重0".into();
    steel.category = MaterialCategory::Steel;
    steel.density = 0.0;
    model.materials.push(steel);
    use sepika_core::section_shape::{
        BeamStirrup, RcBeamRebar, RcRectColumnRebar, RebarSize, RectColumnHoop, SectionShape,
    };
    let mut section = SectionShape::RcColumnRect {
        b: 300.0,
        d: 300.0,
        rebar: RcRectColumnRebar {
            main_dia: sepika_core::section_shape::RebarSize::DiameterMm(22.0),
            x: vec![3],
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
    .to_section(SectionId(0), "RC柱".into());
    section.material = Some(MaterialId(0));
    section.rebar_material = Some(MaterialId(2));
    section.shear_rebar_material = Some(MaterialId(2));
    section.frame_use = Some(FrameSectionUse::Column);
    model.sections.push(section);
    let mut section = SectionShape::SteelH {
        height: 400.0,
        width: 300.0,
        web_thick: 10.0,
        flange_thick: 15.0,
        root_r: Some(0.0),
    }
    .to_section(SectionId(1), "S大梁自重0".into());
    section.material = Some(MaterialId(3));
    section.frame_use = Some(FrameSectionUse::Girder);
    model.sections.push(section);
    let mut slab_section = sepika_core::section_shape::SectionShape::RcSlab { thickness: 100.0 }
        .to_section(SectionId(2), "床版".into());
    slab_section.frame_use = Some(sepika_core::model::FrameSectionUse::Slab);
    slab_section.material = Some(MaterialId(1));
    model.sections.push(slab_section);
    for (id, (i, j, section)) in [
        (0, 2, 0),
        (1, 3, 0),
        (2, 4, 0),
        (3, 5, 0),
        (2, 3, 1),
        (4, 5, 1),
    ]
    .into_iter()
    .enumerate()
    {
        let elem = ElemId(id as u32);
        model.elements.push(ElementData {
            id: elem,
            kind: ElementKind::Beam,
            nodes: [NodeId(i), NodeId(j)].into_iter().collect(),
            section: Some(SectionId(section)),
            local_axis: LocalAxis {
                ref_vector: if section == 0 {
                    [1.0, 0.0, 0.0]
                } else {
                    [0.0, 0.0, 1.0]
                },
            },
            end_cond: [EndCondition::Fixed; 2],
            force_regime: ForceRegime::default(),
            rigid_zone: Default::default(),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            plastic_zone: None,
            spring: None,
        });
    }
    model.load_cases.push(LoadCase {
        origin: Default::default(),
        id: LoadCaseId(0),
        name: DL_CASE_NAME.into(),
        kind: LoadCaseKind::Dead,
        nodal: [2, 3, 4, 5]
            .into_iter()
            .map(|id| {
                let frame_volume = if id < 4 { 2250000000.0 } else { 1125000000.0 };
                let self_weight = (frame_volume + SLAB_VOLUME_MM3 + BOUNDARY_BEAM_VOLUME_MM3)
                    * 2.4e-9
                    * sepika_core::units::GRAVITY_MM_S2;
                NodalLoad::manual(
                    NodeId(id),
                    [0.0, 0.0, -(100000.0 - self_weight) / 2.0, 0.0, 0.0, 0.0],
                )
            })
            .collect(),
        member: Vec::new(),
    });
    let mut border = SectionShape::RcBeamRect {
        b: 300.0,
        d: 400.0,
        rebar: RcBeamRebar {
            main_dia: RebarSize::DiameterMm(19.0),
            top: vec![2],
            bottom: vec![2],
            cover: 40.0,
            stirrup: BeamStirrup {
                dia: RebarSize::DiameterMm(10.0),
                pitch: 100.0,
                legs: 2,
            },
        },
    }
    .to_section(SectionId(3), "床境界梁".into());
    let mut border_material = model.materials[0].clone();
    border_material.id = MaterialId(4);
    border_material.name = "床境界梁用コンクリート".into();
    border.material = Some(border_material.id);
    border.frame_use = Some(FrameSectionUse::Girder);
    border.rebar_material = Some(MaterialId(2));
    border.shear_rebar_material = Some(MaterialId(2));
    model.materials.push(border_material);
    model.sections.push(border);
    for (id, [a, b]) in [[NodeId(2), NodeId(3)], [NodeId(4), NodeId(5)]]
        .into_iter()
        .enumerate()
    {
        let mut far = [a, b];
        for node in &mut far {
            let mut new_node = model.nodes[node.index()].clone();
            new_node.id = NodeId(model.nodes.len() as u32);
            new_node.coord[1] += 2000.0;
            *node = new_node.id;
            model.nodes.push(new_node);
        }
        for pair in [[b, far[1]], [far[1], far[0]], [far[0], a]] {
            let mut beam = model.elements[4 + id].clone();
            beam.id = ElemId(model.elements.len() as u32);
            beam.nodes = pair.into_iter().collect();
            beam.section = Some(SectionId(3));
            beam.end_offsets_mm = [[0.0, 0.0, -200.0]; 2];
            model.elements.push(beam);
        }
        let slab_id = model.add_enclosed_slab_from_nodes(
            &[a, b, far[1], far[0]],
            SlabPlate {
                datum: Default::default(),
                fixed_reinforcement: None,
                top_reinforcement: None,
                section: Some(SectionId(2)),
                loads: Vec::new(),
                usage: None,
                method: DistributionMethod::TriTrapezoid,
                one_way: None,
            },
        );
        model.slabs[slab_id.index()].reference_story =
            Some(sepika_core::ids::StoryId(id as u32 + 1));
        model.slabs[slab_id.index()].vertical_eccentricity_mm = Some(0.0);
    }
    model
}

pub fn two_storeys_with_manual_floor_weight() -> Model {
    let mut model = two_storeys_with_weightless_steel_girders();
    model.slabs.clear();
    model.floor_assignment_regions = Default::default();
    model.elements.truncate(6);
    model.nodes.truncate(6);
    let floor_weight_n =
        (SLAB_VOLUME_MM3 + BOUNDARY_BEAM_VOLUME_MM3) * 2.4e-9 * sepika_core::units::GRAVITY_MM_S2;
    for load in &mut model.load_cases[0].nodal {
        load.values[2] -= floor_weight_n / 2.0;
    }
    model
}

pub fn expected_weights(density: f64, finish: f64, seismic_live: f64) -> [f64; 2] {
    let gamma = (density - 2.4e-9) * sepika_core::units::GRAVITY_MM_S2;
    [
        100000.0 + 2250000000.0 * gamma + 12000000.0 * (finish + seismic_live),
        100000.0 + 1125000000.0 * gamma + 12000000.0 * (finish + seismic_live),
    ]
}
