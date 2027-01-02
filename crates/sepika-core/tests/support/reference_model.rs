use sepika_core::{
    dof::{Dof, Dof6Mask},
    ids::{NodeId, StoryId},
    model::*,
};

pub fn baseline() -> Model {
    Model {
        nodes: (0..3)
            .map(|i| Node {
                id: NodeId(i),
                coord: [i as f64 * 1000., 0., 0.],
                restraint: Dof6Mask::FREE,
                mass: None,
                story: None,
                support_spring: None,
            })
            .collect(),
        stories: vec![Story::new(StoryId(0), "base".into(), Some(0.), None)],
        load_cases: default_load_cases(),
        ..Default::default()
    }
}

pub fn record(m: &mut Model) -> &mut SeismicWeightGeneration {
    m.seismic_weight_generation
        .get_or_insert(SeismicWeightGeneration {
            input_key: vec![],
            output_key: vec![],
            released_nodes: Vec::new(),
            master_coupling_t_mm: Vec::new(),
            former_masters: Vec::new(),
            calculated_weights: vec![],
            automatic_node_stories: Vec::new(),
            automatic_diaphragms: vec![],
            automatic_master_restraints: vec![],
        })
}

fn diaphragm(story: u32, master: u32, slave: u32) -> Constraint {
    Constraint::rigid_diaphragm(StoryId(story), NodeId(master), vec![NodeId(slave)])
}

fn link(master: u32, slave: u32) -> Constraint {
    Constraint::RigidLink {
        master: NodeId(master),
        slaves: vec![NodeId(slave)],
        dofs: Dof6Mask::FIXED,
    }
}

fn mpc(master: u32, term: u32) -> Constraint {
    Constraint::Mpc {
        master: NodeId(master),
        terms: vec![(NodeId(term), Dof::Ux, 1.)],
    }
}

type SetReference = fn(&mut Model, u32);

pub const NODE_REFERENCES: &[(&str, SetReference)] = &[
    ("story.nodes", |m, id| {
        m.stories[0].node_ids.push(NodeId(id))
    }),
    ("diaphragm.master", |m, id| {
        m.constraints.push(diaphragm(0, id, 1))
    }),
    ("diaphragm.slave", |m, id| {
        m.constraints.push(diaphragm(0, 0, id))
    }),
    ("link.master", |m, id| m.constraints.push(link(id, 1))),
    ("link.slave", |m, id| m.constraints.push(link(0, id))),
    ("mpc.master", |m, id| m.constraints.push(mpc(id, 1))),
    ("mpc.term", |m, id| m.constraints.push(mpc(0, id))),
    ("nodal.manual", |m, id| {
        m.load_cases[0]
            .nodal
            .push(NodalLoad::manual(NodeId(id), [1., 0., 0., 0., 0., 0.]))
    }),
    ("nodal.auto", |m, id| {
        m.load_cases[0]
            .nodal
            .push(NodalLoad::auto(NodeId(id), [1., 0., 0., 0., 0., 0.]))
    }),
    ("generated_masters", |m, id| {
        m.generated_masters.push(NodeId(id))
    }),
    ("record.released_node", |m, id| {
        record(m).released_nodes.push(ReleasedNodeWeight {
            node: NodeId(id),
            weight_n: 100.,
            lumped_mass_t: 0.01,
        })
    }),
    ("record.automatic.node", |m, id| {
        record(m)
            .automatic_node_stories
            .push((NodeId(id), StoryId(0)))
    }),
    ("record.master_coupling", |m, id| {
        record(m).master_coupling_t_mm.push((NodeId(id), [1., 2.]))
    }),
    ("record.new_master", |m, id| {
        record(m).former_masters.push((NodeId(id), NodeId(0)))
    }),
    ("record.former_master", |m, id| {
        record(m).former_masters.push((NodeId(0), NodeId(id)))
    }),
    ("record.master_restraint", |m, id| {
        record(m)
            .automatic_master_restraints
            .push((NodeId(id), Dof6Mask::FIXED))
    }),
    ("record.diaphragm.master", |m, id| {
        record(m).automatic_diaphragms.push(diaphragm(0, id, 1))
    }),
    ("record.diaphragm.slave", |m, id| {
        record(m).automatic_diaphragms.push(diaphragm(0, 0, id))
    }),
    ("record.link.master", |m, id| {
        record(m).automatic_diaphragms.push(link(id, 1))
    }),
    ("record.link.slave", |m, id| {
        record(m).automatic_diaphragms.push(link(0, id))
    }),
    ("record.mpc.master", |m, id| {
        record(m).automatic_diaphragms.push(mpc(id, 1))
    }),
    ("record.mpc.term", |m, id| {
        record(m).automatic_diaphragms.push(mpc(0, id))
    }),
];

pub const STORY_REFERENCES: &[(&str, SetReference)] = &[
    ("node.story", |m, id| m.nodes[0].story = Some(StoryId(id))),
    ("diaphragm.story", |m, id| {
        m.constraints.push(diaphragm(id, 0, 1))
    }),
    ("nodal.seismic.story", |m, id| {
        m.load_cases[0].nodal.push(NodalLoad::seismic_ai(
            StoryId(id),
            NodeId(0),
            [1., 0., 0., 0., 0., 0.],
        ))
    }),
    ("record.calculated.story", |m, id| {
        record(m).calculated_weights.push((StoryId(id), 1.))
    }),
    ("record.automatic.story", |m, id| {
        record(m)
            .automatic_node_stories
            .push((NodeId(0), StoryId(id)))
    }),
    ("record.diaphragm.story", |m, id| {
        record(m).automatic_diaphragms.push(diaphragm(id, 0, 1))
    }),
];
