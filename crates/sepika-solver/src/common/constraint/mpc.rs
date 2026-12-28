use super::*;
use sepika_core::{dof::Dof6Mask, ids::StoryId};
use std::collections::BTreeMap;

const COMPONENTS: [Dof; DOF_PER_NODE] = [Dof::Ux, Dof::Uy, Dof::Uz, Dof::Rx, Dof::Ry, Dof::Rz];

/// 指定した多点拘束の対象成分に最後に割り当てられた条件。
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MpcSource {
    Specified,
    OtherMpc,
    RigidLink,
    Diaphragm,
    Inactive,
}

/// 一つの多点拘束を対象成分ごとに分けたもの。指定項は元の順序、縮約後の項は節点・成分順。
#[derive(Debug)]
pub struct PreparedMpc {
    pub target: NodeId,
    pub dof: Dof,
    pub specified: Vec<(NodeId, f64)>,
    pub source: MpcSource,
    /// 縮約後の変位変換。自由度が有効で項が空の場合、対象成分は 0。
    pub reduced: Vec<(NodeId, Dof, f64)>,
}

#[derive(Debug)]
pub struct PreparedSlave {
    pub node: NodeId,
    /// この拘束が変位変換の行を最終的に割り当てた成分。参照先の固定で変位が 0 になる成分も含む。
    pub adopted: Dof6Mask,
}

#[derive(Debug)]
pub struct PreparedDiaphragm {
    pub story: StoryId,
    pub master: NodeId,
    pub dofs: Dof6Mask,
    pub slaves: Vec<PreparedSlave>,
}

#[derive(Debug)]
pub struct PreparedLink {
    pub master: NodeId,
    pub dofs: Dof6Mask,
    pub slaves: Vec<PreparedSlave>,
}

#[derive(Default)]
pub(crate) struct PreparedConstraints {
    pub diaphragms: Vec<PreparedDiaphragm>,
    pub links: Vec<PreparedLink>,
    pub mpcs: Vec<PreparedMpc>,
}

impl Reducer {
    pub(crate) fn prepared_constraints(model: &Model) -> PreparedConstraints {
        let mut result = PreparedConstraints::default();
        if model.constraints.is_empty() {
            return result;
        }
        let map = DofMap::build(model);
        let mut assigned = vec![usize::MAX; map.n_active()];
        if model
            .constraints
            .iter()
            .any(|c| matches!(c, Constraint::Mpc { .. }))
        {
            let reducer =
                Self::build_observing_rows(model, &map, |row, index, _| assigned[row] = index);
            result.mpcs = reducer.prepared_mpcs(model, &map, &assigned);
        } else {
            Self::assign_rows(model, &map, |row, index, _| assigned[row] = index);
        }
        for (index, c) in model.constraints.iter().enumerate() {
            let targets = |slaves: &[NodeId]| {
                slaves
                    .iter()
                    .map(|&node| {
                        let mut adopted = Dof6Mask::FREE;
                        for dof in COMPONENTS {
                            if map
                                .active(node.index() * DOF_PER_NODE + dof as usize)
                                .is_some_and(|row| assigned[row as usize] == index)
                            {
                                adopted.set_fixed(dof);
                            }
                        }
                        PreparedSlave { node, adopted }
                    })
                    .collect()
            };
            match c {
                Constraint::RigidDiaphragm {
                    story,
                    master,
                    slaves,
                    ..
                } => {
                    let mut dofs = Dof6Mask::FREE;
                    for dof in [Dof::Ux, Dof::Uy, Dof::Rz] {
                        dofs.set_fixed(dof);
                    }
                    result.diaphragms.push(PreparedDiaphragm {
                        story: *story,
                        master: *master,
                        dofs,
                        slaves: targets(slaves),
                    });
                }
                Constraint::RigidLink {
                    master,
                    slaves,
                    dofs,
                } => result.links.push(PreparedLink {
                    master: *master,
                    dofs: *dofs,
                    slaves: targets(slaves),
                }),
                Constraint::Mpc { .. } => {}
            }
        }
        result
    }

    fn prepared_mpcs(&self, model: &Model, map: &DofMap, assigned: &[usize]) -> Vec<PreparedMpc> {
        let mut rows = Vec::new();
        for (index, c) in model.constraints.iter().enumerate() {
            // Mpc の master は式の左辺で、剛体連結の master とは参照方向が逆。
            let Constraint::Mpc { master, terms } = c else {
                continue;
            };
            for dof in COMPONENTS {
                let specified: Vec<_> = terms
                    .iter()
                    .filter(|t| t.1 == dof)
                    .map(|&(n, _, coef)| (n, coef))
                    .collect();
                if specified.is_empty() {
                    continue;
                }
                let mut source = MpcSource::Inactive;
                let mut reduced = Vec::new();
                if let Some(active) = map.active(master.index() * DOF_PER_NODE + dof as usize) {
                    let row = active as usize;
                    let winner = assigned[row];
                    source = match model.constraints[winner] {
                        Constraint::Mpc { .. } if index == winner => MpcSource::Specified,
                        Constraint::Mpc { .. } => MpcSource::OtherMpc,
                        Constraint::RigidLink { .. } => MpcSource::RigidLink,
                        Constraint::RigidDiaphragm { .. } => MpcSource::Diaphragm,
                    };
                    let mut sums = BTreeMap::new();
                    for &(column, factor) in &self.t_rows[row] {
                        let free = self.free_dof_of(column).expect("縮約列の元自由度");
                        let global = map.global(free as u32);
                        *sums.entry(global).or_insert(0.) += factor;
                    }
                    for (global, factor) in sums {
                        if factor != 0. {
                            reduced.push((
                                NodeId((global / DOF_PER_NODE) as u32),
                                COMPONENTS[global % DOF_PER_NODE],
                                factor,
                            ));
                        }
                    }
                }
                rows.push(PreparedMpc {
                    target: *master,
                    dof,
                    specified,
                    source,
                    reduced,
                });
            }
        }
        rows
    }
}
