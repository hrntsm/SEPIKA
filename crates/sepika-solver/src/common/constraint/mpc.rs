use super::*;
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

impl Reducer {
    pub(crate) fn prepared_mpcs(model: &Model) -> Vec<PreparedMpc> {
        if !model
            .constraints
            .iter()
            .any(|c| matches!(c, Constraint::Mpc { .. }))
        {
            return vec![];
        }
        let map = DofMap::build(model);
        let mut assigned = HashMap::new();
        let reducer = Self::build_observing_rows(model, &map, |row, index, _| {
            if matches!(model.constraints[index], Constraint::Mpc { .. })
                || assigned.contains_key(&row)
            {
                assigned.insert(row, index);
            }
        });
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
                    let winner = assigned[&row];
                    source = match model.constraints[winner] {
                        Constraint::Mpc { .. } if index == winner => MpcSource::Specified,
                        Constraint::Mpc { .. } => MpcSource::OtherMpc,
                        Constraint::RigidLink { .. } => MpcSource::RigidLink,
                        Constraint::RigidDiaphragm { .. } => MpcSource::Diaphragm,
                    };
                    let mut sums = BTreeMap::new();
                    for &(column, factor) in &reducer.t_rows[row] {
                        let free = reducer.free_dof_of(column).expect("縮約列の元自由度");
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
