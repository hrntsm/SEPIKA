use sepika_core::dof::Dof;
use sepika_core::ids::{ElemId, LoadCaseId, NodeId, SectionId};
use sepika_core::model::{
    FrameSectionUse, LoadCase, LoadCaseKind, LoadCombination, MemberLoad, MemberLoadKind, Model,
    NodalLoad, SecondaryMember, SecondaryMemberAnchor, SecondaryMemberEnds, SupportMemberId,
    LL_FRAME_CASE_NAME,
};

use super::combined_column;

pub const BEAM: ElemId = ElemId(0);
pub const DEAD: LoadCaseId = LoadCaseId(0);
pub const LENGTH_MM: f64 = 8_000.0;
pub const SECOND_BEAM: ElemId = ElemId(1);
pub const SPLIT_MM: f64 = 4_800.0;

pub fn split_cantilever(mut model: Model, split_mm: f64) -> Model {
    let mut joint = model.nodes[1].clone();
    joint.id = NodeId(2);
    joint.coord[0] = split_mm;
    model.nodes.push(joint);
    let mut second = model.elements[0].clone();
    second.id = SECOND_BEAM;
    second.nodes[0] = NodeId(2);
    model.elements[0].nodes[1] = NodeId(2);
    model.elements.push(second);
    model
}

pub fn cantilever(tip_n: f64, tip_my_nmm: f64, load: Option<MemberLoadKind>) -> Model {
    let mut model = combined_column::cantilever(0.0, 0.0, 0.0);
    model.sections[0].frame_use = Some(FrameSectionUse::Girder);
    model.nodes[1].coord = [LENGTH_MM, 0.0, 0.0];
    model.nodes[1].restraint.set_fixed(Dof::Uy);
    model.nodes[1].restraint.set_fixed(Dof::Rx);
    model.elements[0].local_axis.ref_vector = [0.0, 0.0, 1.0];
    model.elements[0].rigid_zone.face_i = Some(0.0);
    model.elements[0].rigid_zone.face_j = Some(0.0);
    model.materials[0].name = "SN400B".into();
    model.materials[0].fy = None;
    model.materials[0].shear = Some(79_000.0);
    model.load_cases[0].name = "長期試験荷重".into();
    model.load_cases[0].nodal = vec![NodalLoad::manual(
        NodeId(1),
        [0.0, 0.0, tip_n, 0.0, tip_my_nmm, 0.0],
    )];
    model.load_cases[0].member = load
        .into_iter()
        .map(|kind| MemberLoad::manual(BEAM, [0.0, 0.0, 1.0], kind))
        .collect();
    model.combinations = vec![];
    model
}

pub fn short_point_combination() -> Model {
    let mut model = cantilever(22_500.0, 0.0, None);
    let snow = LoadCaseId(11);
    let live = LoadCaseId(12);
    model.load_cases.extend([
        LoadCase {
            id: snow,
            name: "積雪試験荷重".into(),
            kind: LoadCaseKind::Snow,
            origin: Default::default(),
            nodal: vec![],
            member: vec![MemberLoad::manual(
                BEAM,
                [0.0, 0.0, 1.0],
                MemberLoadKind::Point {
                    a: LENGTH_MM / 4.0,
                    p: -40_000.0,
                },
            )],
        },
        LoadCase {
            id: live,
            name: LL_FRAME_CASE_NAME.into(),
            kind: LoadCaseKind::Live,
            origin: Default::default(),
            nodal: vec![],
            member: vec![],
        },
    ]);
    model.combinations = vec![LoadCombination {
        id: sepika_core::ids::LoadCombinationId(0),
        display_only: false,
        name: "G+P+S".into(),
        terms: vec![(DEAD, 1.0), (live, 1.0), (snow, 1.0)],
    }];
    model
}

pub fn cantilever_with_axial_point_at_j_face() -> Model {
    let mut model = cantilever(20_000.0, 0.0, None);
    model.nodes[1].coord[0] = 8_395.6;
    model.elements[0].rigid_zone.face_j = Some(498.3);
    model.load_cases[0].member.push(MemberLoad::manual(
        BEAM,
        [1.0, 0.0, 0.0],
        MemberLoadKind::Point {
            a: 7_897.3,
            p: -150_000.0,
        },
    ));
    model
}

pub const UNLOADED: LoadCaseId = LoadCaseId(1);

pub fn nodal_only_cases() -> Model {
    let mut model = cantilever(12_500.0, 0.0, None);
    let mut unloaded = model.load_cases[0].clone();
    unloaded.id = UNLOADED;
    unloaded.name = "無載荷試験ケース".into();
    unloaded.nodal.clear();
    model.load_cases.push(unloaded);
    model
}

pub fn simply_supported_with_middle_brace(point_mm: f64, load_n: f64) -> Model {
    use sepika_core::dof::Dof6Mask;

    let mut model = cantilever(
        0.0,
        0.0,
        Some(MemberLoadKind::Point {
            a: point_mm,
            p: -load_n,
        }),
    );
    for node in &mut model.nodes {
        node.restraint = Dof6Mask::PINNED;
        node.restraint.set_fixed(Dof::Rx);
    }
    model.load_cases[0].nodal.clear();
    add_brace(&mut model, 0.5);
    model
}

pub fn add_brace(model: &mut Model, position: f64) {
    let section = if let Some(section) = model
        .sections
        .iter()
        .find(|section| section.frame_use == Some(FrameSectionUse::Beam))
    {
        section.id
    } else {
        let mut section = model.sections[0].clone();
        section.id = SectionId(model.sections.len() as u32);
        section.name = "補剛小梁".into();
        model.secondary_beam_bolts.insert(
            section.name.clone(),
            sepika_core::model::SecondaryBeamBoltConnection {
                count: 2,
                ..Default::default()
            },
        );
        section.frame_use = Some(FrameSectionUse::Beam);
        let id = section.id;
        model.sections.push(section);
        id
    };
    let id = model.alloc_secondary_member_id();
    model.unassigned_beams.push(SecondaryMember {
        id,
        section: Some(section),
        ends: SecondaryMemberEnds::Cantilever {
            support: SecondaryMemberAnchor {
                support: SupportMemberId::Primary(BEAM),
                position,
            },
            free_end_vector: [0.0, 1000.0],
        },
        ..Default::default()
    });
}
