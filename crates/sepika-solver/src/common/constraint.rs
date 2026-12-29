use std::collections::{HashMap, HashSet};

use crate::common::csc_cache::CscCache;
use faer::sparse::SparseColMat;
use sepika_core::dof::{Dof, DofMap, DOF_PER_NODE};
use sepika_core::ids::NodeId;
use sepika_core::model::{Constraint, Model};
use sepika_math::sparse::{assemble_csc, Triplet};

mod mpc;
pub use mpc::{MpcSource, PreparedDiaphragm, PreparedLink, PreparedMpc};

pub struct Reducer {
    pub t_rows: Vec<Vec<(usize, f64)>>,
    pub n_indep: usize,
    pub n_free: usize,
    /// 縮約空間の自由度番号 → 自由 DOF 空間の自由度番号（`n_indep` 長）。
    indep_free: Vec<usize>,
}

/// 実支持位置から柱芯への剛体変位変換の並進・回転連成項（行、列、mm）。
pub(crate) fn foundation_terms([x, y]: [f64; 2]) -> [(usize, usize, f64); 4] {
    [(0, 5, y), (1, 5, -x), (2, 3, -y), (2, 4, x)]
}

impl Reducer {
    /// 自由度が 1 つもないモデル向けの空の縮約（全長 0）。
    pub fn empty() -> Self {
        Reducer {
            t_rows: Vec::new(),
            n_indep: 0,
            n_free: 0,
            indep_free: Vec::new(),
        }
    }

    pub fn build(model: &Model, dofmap: &DofMap) -> Self {
        Self::build_observing_rows(model, dofmap, |_, _, _| {})
    }

    /// 採用された剛体リンク・多点拘束で、縮約後にも節点間の参照が残る節点を返す。
    pub fn explicit_constraint_linked_nodes(model: &Model) -> HashSet<NodeId> {
        if !model
            .constraints
            .iter()
            .any(|c| matches!(c, Constraint::RigidLink { .. } | Constraint::Mpc { .. }))
        {
            return HashSet::new();
        }
        let dofmap = DofMap::build(model);
        let mut explicit_rows = HashMap::new();
        let reducer = Self::build_observing_rows(model, &dofmap, |row, _, explicit_terms| {
            if let Some(terms) = explicit_terms {
                explicit_rows.insert(row, terms.to_vec());
            } else {
                explicit_rows.remove(&row);
            }
        });
        let node_of = |free: usize| {
            let global = dofmap.global(free as u32);
            dofmap
                .is_node_dof(global)
                .then_some(NodeId((global / DOF_PER_NODE) as u32))
        };
        let mut linked = HashSet::new();
        let mut final_terms = HashMap::new();
        let mut assigned_terms = HashMap::new();
        for (free, assigned_row) in explicit_rows {
            let Some(node) = node_of(free) else {
                continue;
            };
            final_terms.clear();
            for &(reduced, coefficient) in &reducer.t_rows[free] {
                *final_terms.entry(reduced).or_insert(0.0) += coefficient;
            }
            final_terms.retain(|&reduced, coefficient| {
                if *coefficient == 0.0 {
                    return false;
                }
                let Some(other) = reducer
                    .free_dof_of(reduced)
                    .and_then(node_of)
                    .filter(|&other| other != node)
                else {
                    return false;
                };
                linked.extend([node, other]);
                true
            });
            for (reference, coefficient) in assigned_row {
                *assigned_terms.entry(reference).or_insert(0.0) += coefficient;
            }
            for (reference, coefficient) in assigned_terms.drain() {
                if coefficient != 0.0
                    && final_terms.keys().any(|&reduced| {
                        reducer.t_rows[reference]
                            .iter()
                            .filter(|&&(index, _)| index == reduced)
                            .map(|&(_, coefficient)| coefficient)
                            .sum::<f64>()
                            != 0.0
                    })
                {
                    linked.extend(node_of(reference));
                }
            }
        }
        linked
    }

    fn build_observing_rows(
        model: &Model,
        dofmap: &DofMap,
        mut row_assigned: impl FnMut(usize, usize, Option<&[(usize, f64)]>),
    ) -> Self {
        let n_free = dofmap.n_active();

        let mut t_rows: Vec<Vec<(usize, f64)>> = (0..n_free).map(|i| vec![(i, 1.0)]).collect();

        Self::assign_rows(model, dofmap, |row, index, terms| {
            t_rows[row] = terms;
            let explicit = !matches!(model.constraints[index], Constraint::RigidDiaphragm { .. });
            row_assigned(row, index, explicit.then_some(t_rows[row].as_slice()));
        });
        Self::reduce_rows(t_rows)
    }

    fn assign_rows(
        model: &Model,
        dofmap: &DofMap,
        mut assign: impl FnMut(usize, usize, Vec<(usize, f64)>),
    ) {
        let n_nodes = model.nodes.len();
        for (index, constraint) in model.constraints.iter().enumerate() {
            if let Constraint::Mpc { master, terms } = constraint {
                let slave_node = master.index();
                if slave_node >= n_nodes {
                    continue;
                }
                for d in 0..DOF_PER_NODE {
                    let sg = slave_node * DOF_PER_NODE + d;
                    if let Some(sa) = dofmap.active(sg) {
                        let s_idx = sa as usize;
                        let mut has_term = false;
                        let mut row = Vec::new();
                        for &(m_node, m_dof, coef) in terms {
                            if m_dof as usize == d {
                                has_term = true;
                                if m_node.index() >= n_nodes {
                                    continue;
                                }
                                let mg = m_node.index() * DOF_PER_NODE + d;
                                if let Some(ma) = dofmap.active(mg) {
                                    row.push((ma as usize, coef));
                                }
                            }
                        }
                        if has_term {
                            assign(s_idx, index, row);
                        }
                    }
                }
            }
        }

        for (index, constraint) in model.constraints.iter().enumerate() {
            if let Constraint::RigidLink {
                master,
                slaves,
                dofs,
            } = constraint
            {
                let mi = master.index();
                if mi >= n_nodes {
                    continue;
                }
                for &slave in slaves {
                    let si = slave.index();
                    if si >= n_nodes {
                        continue;
                    }
                    for dof in [Dof::Ux, Dof::Uy, Dof::Uz, Dof::Rx, Dof::Ry, Dof::Rz] {
                        if dofs.is_fixed(dof) {
                            let d = dof as usize;
                            let sg = si * DOF_PER_NODE + d;
                            let mg = mi * DOF_PER_NODE + d;
                            if let Some(sa) = dofmap.active(sg) {
                                let s_idx = sa as usize;
                                let mut row = match dofmap.active(mg) {
                                    Some(ma) => vec![(ma as usize, 1.0)],
                                    None => Vec::new(),
                                };
                                if let Some(site) = model
                                    .foundations
                                    .at(*master)
                                    .filter(|f| f.rigid() && f.center == slave)
                                {
                                    for (r, col, v) in foundation_terms(site.offset_mm) {
                                        if r == d && v != 0. {
                                            if let Some(j) = dofmap.active(mi * DOF_PER_NODE + col)
                                            {
                                                row.push((j as usize, v));
                                            }
                                        }
                                    }
                                }
                                assign(s_idx, index, row);
                            }
                        }
                    }
                }
            }
        }

        for (index, constraint) in model.constraints.iter().enumerate() {
            if let Constraint::RigidDiaphragm { master, slaves, .. } = constraint {
                let mi = master.index();
                let Some(master) = model.nodes.get(mi) else {
                    continue;
                };
                let [mx, my, _] = master.coord;
                let master_rz = dofmap.active(mi * DOF_PER_NODE + Dof::Rz as usize);
                for &slave in slaves {
                    let si = slave.index();
                    // 柱芯の変位は同じ剛床に属する実支点を介して決まる。柱芯の変換行は上書きしない。
                    if model.foundations.rigid_center(slave) {
                        continue;
                    }
                    let Some(slave) = model.nodes.get(si) else {
                        continue;
                    };
                    let [sx, sy, _] = slave.coord;
                    for (dof, lever_arm_mm) in [(Dof::Ux, -(sy - my)), (Dof::Uy, sx - mx)] {
                        let d = dof as usize;
                        let Some(slave_translation) = dofmap.active(si * DOF_PER_NODE + d) else {
                            continue;
                        };
                        let mut row = Vec::new();
                        if let Some(master_translation) = dofmap.active(mi * DOF_PER_NODE + d) {
                            row.push((master_translation as usize, 1.0));
                        }
                        if let Some(master_rz) = master_rz {
                            row.push((master_rz as usize, lever_arm_mm));
                        }
                        let s_idx = slave_translation as usize;
                        assign(s_idx, index, row);
                    }
                    let slave_rz = dofmap.active(si * DOF_PER_NODE + Dof::Rz as usize);
                    if let (Some(slave_rz), Some(master_rz)) = (slave_rz, master_rz) {
                        let s_idx = slave_rz as usize;
                        assign(s_idx, index, vec![(master_rz as usize, 1.0)]);
                    }
                }
            }
        }
    }

    fn reduce_rows(mut t_rows: Vec<Vec<(usize, f64)>>) -> Self {
        let n_free = t_rows.len();
        let mut is_indep = vec![false; t_rows.len()];
        for (i, row) in t_rows.iter().enumerate() {
            if row.len() == 1 && row[0].0 == i && (row[0].1 - 1.0).abs() < 1e-12 {
                is_indep[i] = true;
            }
        }

        fn merge(row: &mut Vec<(usize, f64)>, idx: usize, coef: f64) {
            if let Some(e) = row.iter_mut().find(|(j, _)| *j == idx) {
                e.1 += coef;
            } else {
                row.push((idx, coef));
            }
        }
        let max_pass = t_rows.len() + 1;
        for _ in 0..max_pass {
            let mut changed = false;
            for i in 0..t_rows.len() {
                if is_indep[i] {
                    continue;
                }
                if t_rows[i].iter().any(|&(j, _)| j != i && !is_indep[j]) {
                    let old = std::mem::take(&mut t_rows[i]);
                    let mut newrow: Vec<(usize, f64)> = Vec::new();
                    for (j, c) in old {
                        if is_indep[j] || j == i {
                            merge(&mut newrow, j, c);
                        } else {
                            let sub = t_rows[j].clone();
                            for (k, ck) in sub {
                                merge(&mut newrow, k, c * ck);
                            }
                        }
                    }
                    newrow.retain(|&(_, c)| c.abs() > 1e-15);
                    t_rows[i] = newrow;
                    changed = true;
                }
            }
            if !changed {
                break;
            }
        }

        let mut new_indep = vec![usize::MAX; t_rows.len()];
        let mut counter = 0usize;
        for i in 0..t_rows.len() {
            if is_indep[i] {
                new_indep[i] = counter;
                counter += 1;
            }
        }
        for row in &t_rows {
            for &(idx, _) in row {
                if new_indep[idx] == usize::MAX {
                    new_indep[idx] = counter;
                    counter += 1;
                }
            }
        }

        let remapped: Vec<Vec<(usize, f64)>> = t_rows
            .into_iter()
            .map(|row| {
                row.into_iter()
                    .map(|(idx, val)| (new_indep[idx], val))
                    .collect()
            })
            .collect();

        let mut indep_free = vec![usize::MAX; counter];
        for (i, &r) in new_indep.iter().enumerate() {
            if r != usize::MAX {
                indep_free[r] = i;
            }
        }

        Reducer {
            t_rows: remapped,
            n_indep: counter,
            n_free,
            indep_free,
        }
    }

    /// 縮約空間の自由度 `reduced` に対応する自由 DOF 空間の自由度番号。
    /// 範囲外・対応不明は `None`。
    pub fn free_dof_of(&self, reduced: usize) -> Option<usize> {
        self.indep_free
            .get(reduced)
            .copied()
            .filter(|&i| i != usize::MAX)
    }

    /// 拘束縮約 Tᵀ·K·T を計算する。
    pub fn reduce_k(&self, k_free: &SparseColMat<usize, f64>) -> SparseColMat<usize, f64> {
        assemble_csc(self.n_indep, self.reduce_k_triplets(k_free))
    }

    /// [`Self::reduce_k`] と同じ triplet 列（Tᵀ·K·T の非ゼロ要素、加算前）を返す。
    fn reduce_k_triplets(&self, k_free: &SparseColMat<usize, f64>) -> Vec<Triplet> {
        let mut triplets = Vec::new();
        self.reduce_k_triplets_into(k_free, &mut triplets);
        triplets
    }

    /// [`Self::reduce_k_triplets`] の結果を呼び出し側の既存バッファへ書き込む版。
    /// 計算内容・順序は [`Self::reduce_k_triplets`] と同一（ビット完全一致）。
    fn reduce_k_triplets_into(&self, k_free: &SparseColMat<usize, f64>, out: &mut Vec<Triplet>) {
        out.clear();
        let col_ptr = k_free.col_ptr();
        let row_idx = k_free.row_idx();
        let values = k_free.val();
        let ncols = k_free.ncols();
        for j in 0..ncols {
            let tj_list = &self.t_rows[j];
            if tj_list.is_empty() {
                continue;
            }
            for pos in col_ptr[j]..col_ptr[j + 1] {
                let i = row_idx[pos];
                let v = values[pos];
                if v == 0.0 {
                    continue;
                }
                let ti_list = &self.t_rows[i];
                if ti_list.is_empty() {
                    continue;
                }
                for &(a, ta) in ti_list {
                    for &(b, tb) in tj_list {
                        out.push(Triplet {
                            row: a,
                            col: b,
                            val: ta * v * tb,
                        });
                    }
                }
            }
        }
    }

    /// [`Self::reduce_k`] のキャッシュ版。結果は常に [`Self::reduce_k`] とビット一致する。
    pub fn reduce_k_cached(
        &self,
        k_free: &SparseColMat<usize, f64>,
        cache: &mut CscCache,
    ) -> SparseColMat<usize, f64> {
        let triplets = self.reduce_k_triplets(k_free);
        cache.assemble(self.n_indep, &triplets)
    }

    /// [`Self::reduce_k_cached`] の参照返し版。結果は常に [`Self::reduce_k`] とビット一致する。
    pub fn reduce_k_cached_ref<'a>(
        &self,
        k_free: &SparseColMat<usize, f64>,
        cache: &'a mut CscCache,
        buf: &mut Vec<Triplet>,
    ) -> &'a SparseColMat<usize, f64> {
        self.reduce_k_triplets_into(k_free, buf);
        cache.assemble_ref(self.n_indep, buf)
    }

    /// [`Self::reduce_f`] の結果を呼び出し側の既存バッファへ書き込む版。
    /// `f_red` の長さは `self.n_indep` でなければならない。
    /// 計算順序は [`Self::reduce_f`] と同一（ビット完全一致）。
    pub fn reduce_f_into(&self, f_free: &[f64], f_red: &mut [f64]) {
        for v in f_red.iter_mut() {
            *v = 0.0;
        }
        for i in 0..self.n_free {
            if f_free[i] != 0.0 {
                for &(a, ta) in &self.t_rows[i] {
                    f_red[a] += ta * f_free[i];
                }
            }
        }
    }

    pub fn reduce_f(&self, f_free: &[f64]) -> Vec<f64> {
        let mut f_red = vec![0.0; self.n_indep];
        self.reduce_f_into(f_free, &mut f_red);
        f_red
    }

    /// [`Self::expand_u`] の結果を呼び出し側の既存バッファへ書き込む版。
    /// `u_free` の長さは `self.n_free` でなければならない。
    /// 計算順序は [`Self::expand_u`] と同一（ビット完全一致）。
    pub fn expand_u_into(&self, u_indep: &[f64], u_free: &mut [f64]) {
        for i in 0..self.n_free {
            u_free[i] = 0.0;
            for &(a, ta) in &self.t_rows[i] {
                u_free[i] += ta * u_indep[a];
            }
        }
    }

    pub fn expand_u(&self, u_indep: &[f64]) -> Vec<f64> {
        let mut u_free = vec![0.0; self.n_free];
        self.expand_u_into(u_indep, &mut u_free);
        u_free
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sepika_core::dof::Dof6Mask;
    use sepika_core::ids::{ElemId, MaterialId, NodeId, SectionId, StoryId};
    use sepika_core::model::MaterialCategory;
    use sepika_core::model::{
        Constraint, ElementData, ElementKind, LocalAxis, Material, Model, Node, Section,
    };

    fn make_3node_model() -> Model {
        Model {
            nodes: vec![
                Node {
                    id: NodeId(0),
                    coord: [0.0, 0.0, 0.0],
                    restraint: Dof6Mask::FIXED,
                    mass: None,
                    story: None,
                    support_spring: None,
                },
                Node {
                    id: NodeId(1),
                    coord: [0.0, 1000.0, 0.0],
                    restraint: Dof6Mask::FREE,
                    mass: None,
                    story: None,
                    support_spring: None,
                },
                Node {
                    id: NodeId(2),
                    coord: [1000.0, 1000.0, 0.0],
                    restraint: Dof6Mask::FREE,
                    mass: None,
                    story: None,
                    support_spring: None,
                },
            ],
            // 全節点に要素を接続する（要素が接続しない節点は DofMap が解析自由度
            // から除外するため、拘束縮約のテスト対象にならない）。
            elements: (0..2)
                .map(|i| ElementData {
                    id: ElemId(i),
                    kind: ElementKind::Beam,
                    nodes: smallvec::smallvec![NodeId(i), NodeId(i + 1)],
                    section: Some(SectionId(0)),
                    local_axis: LocalAxis {
                        ref_vector: [0.0, 0.0, 1.0],
                    },
                    end_cond: [
                        sepika_core::model::EndCondition::Fixed,
                        sepika_core::model::EndCondition::Fixed,
                    ],
                    force_regime: sepika_core::model::ForceRegime::default(),
                    rigid_zone: Default::default(),
                    end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
                    plastic_zone: None,
                    spring: None,
                })
                .collect(),
            sections: vec![Section {
                frame_use: None,
                id: SectionId(0),
                name: "sec".to_string(),
                area: 100.0,
                iy: 1000.0,
                iz: 1000.0,
                j: 100.0,
                depth: 100.0,
                width: 100.0,
                as_y: 83.33,
                as_z: 83.33,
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
                name: "mat".to_string(),
                category: MaterialCategory::Steel,
                young: 1000.0,
                poisson: 0.3,
                density: 0.0,
                shear: None,
                fc: None,
                fy: None,
            }],
            ..Default::default()
        }
    }

    #[test]
    fn 多点拘束の指定項と連鎖展開後の係数を成分ごとに区別する() {
        let mut m = make_3node_model();
        m.nodes[0].restraint = Dof6Mask::FREE;
        m.constraints = vec![
            Constraint::Mpc {
                master: NodeId(1),
                terms: vec![(NodeId(0), Dof::Uz, -2.)],
            },
            Constraint::Mpc {
                master: NodeId(2),
                terms: vec![
                    (NodeId(1), Dof::Uz, 0.25),
                    (NodeId(0), Dof::Rx, 1.),
                    (NodeId(0), Dof::Uz, 1.5),
                    (NodeId(0), Dof::Rx, -1.),
                ],
            },
        ];
        let rows = Reducer::prepared_constraints(&m, &DofMap::build(&m)).mpcs;
        assert_eq!(rows.len(), 3);
        assert_eq!(rows[1].target, NodeId(2));
        assert_eq!(rows[1].dof, Dof::Uz);
        assert_eq!(rows[1].specified, [(NodeId(1), 0.25), (NodeId(0), 1.5)]);
        assert_eq!(rows[1].source, MpcSource::Specified);
        assert_eq!(rows[1].reduced, [(NodeId(0), Dof::Uz, 1.)]);
        assert_eq!(rows[2].dof, Dof::Rx);
        assert_eq!(rows[2].source, MpcSource::Specified);
        assert!(rows[2].reduced.is_empty());
    }

    #[test]
    fn 対象の自由度なしと参照先固定によるゼロを区別する() {
        let mut m = make_3node_model();
        m.constraints = vec![
            Constraint::Mpc {
                master: NodeId(0),
                terms: vec![(NodeId(1), Dof::Ux, 1.)],
            },
            Constraint::Mpc {
                master: NodeId(2),
                terms: vec![(NodeId(0), Dof::Ux, 0.5)],
            },
        ];
        let rows = Reducer::prepared_constraints(&m, &DofMap::build(&m)).mpcs;
        assert_eq!(rows[0].source, MpcSource::Inactive);
        assert_eq!(rows[1].source, MpcSource::Specified);
        assert!(rows[1].reduced.is_empty());
    }

    #[test]
    fn 重複した多点拘束は最終指定と剛体連結と剛床による上書きを区別する() {
        let mut m = make_3node_model();
        let mpc = Constraint::Mpc {
            master: NodeId(2),
            terms: vec![(NodeId(1), Dof::Uy, -3.)],
        };
        m.constraints = vec![mpc.clone(), mpc];
        assert_eq!(
            Reducer::prepared_constraints(&m, &DofMap::build(&m)).mpcs[0].source,
            MpcSource::OtherMpc
        );
        m.constraints.push(Constraint::RigidLink {
            master: NodeId(1),
            slaves: vec![NodeId(2)],
            dofs: Dof6Mask::PINNED,
        });
        let rows = Reducer::prepared_constraints(&m, &DofMap::build(&m)).mpcs;
        assert_eq!(rows[1].source, MpcSource::RigidLink);
        assert_eq!(rows[1].reduced, [(NodeId(1), Dof::Uy, 1.)]);
        m.constraints.push(Constraint::rigid_diaphragm(
            StoryId(0),
            NodeId(1),
            vec![NodeId(2)],
        ));
        let result = Reducer::prepared_constraints(&m, &DofMap::build(&m));
        assert_eq!(result.links[0].slaves[0].adopted, Dof6Mask(0b000100));
        let rows = result.mpcs;
        assert_eq!(rows[0].source, MpcSource::Diaphragm);
        assert_eq!(
            rows[1].reduced,
            [(NodeId(1), Dof::Uy, 1.), (NodeId(1), Dof::Rz, 1000.)]
        );
    }

    #[test]
    fn 多点拘束がなくても固定と競合を節点ごとの採用成分に反映する() {
        let mut m = make_3node_model();
        m.nodes[1].restraint.set_fixed(Dof::Uy);
        m.constraints = vec![
            Constraint::rigid_diaphragm(StoryId(0), NodeId(1), vec![NodeId(2)]),
            Constraint::RigidLink {
                master: NodeId(0),
                slaves: vec![NodeId(1), NodeId(2)],
                dofs: Dof6Mask::PINNED,
            },
        ];
        let result = Reducer::prepared_constraints(&m, &DofMap::build(&m));
        let link = &result.links[0];
        assert_eq!(link.dofs, Dof6Mask::PINNED);
        assert_eq!(link.slaves[0].adopted, Dof6Mask(0b000101));
        assert_eq!(link.slaves[1].adopted, Dof6Mask(0b000100));
        assert_eq!(result.diaphragms[0].slaves[0].adopted, Dof6Mask(0b100011));
        m.constraints.push(Constraint::RigidLink {
            master: NodeId(1),
            slaves: vec![NodeId(2)],
            dofs: Dof6Mask::PINNED,
        });
        let result = Reducer::prepared_constraints(&m, &DofMap::build(&m));
        assert_eq!(result.links[0].slaves[1].adopted, Dof6Mask::FREE);
        assert_eq!(result.links[1].slaves[0].adopted, Dof6Mask(0b000100));
    }

    #[test]
    fn test_no_constraint_identity() {
        let model = make_3node_model();
        let dofmap = DofMap::build(&model);
        let reducer = Reducer::build(&model, &dofmap);
        assert_eq!(reducer.n_indep, reducer.n_free);
        for i in 0..reducer.n_free {
            assert_eq!(reducer.t_rows[i], vec![(i, 1.0)]);
        }
    }

    #[test]
    fn explicit_constraint_nodes_follow_the_winning_reduced_row() {
        let mut model = make_3node_model();
        model.nodes[0].restraint = Dof6Mask::FREE;
        let mut dofs = Dof6Mask::FREE;
        dofs.set_fixed(Dof::Ux);
        let link = |master| Constraint::RigidLink {
            master,
            slaves: vec![NodeId(2)],
            dofs,
        };
        let floor = Constraint::rigid_diaphragm(StoryId(0), NodeId(1), vec![NodeId(2)]);
        let mpc = Constraint::Mpc {
            master: NodeId(2),
            terms: vec![(NodeId(0), Dof::Ux, 2.0)],
        };
        for (constraints, winner, linked) in [
            (
                vec![link(NodeId(0)), link(NodeId(1))],
                link(NodeId(1)),
                HashSet::from([NodeId(1), NodeId(2)]),
            ),
            (
                vec![link(NodeId(1)), mpc],
                link(NodeId(1)),
                HashSet::from([NodeId(1), NodeId(2)]),
            ),
            (vec![floor.clone(), link(NodeId(0))], floor, HashSet::new()),
        ] {
            model.constraints = vec![winner];
            let reference = Reducer::build(&model, &DofMap::build(&model));
            model.constraints = constraints;
            let reducer = Reducer::build(&model, &DofMap::build(&model));
            assert_eq!(reducer.n_indep, reference.n_indep);
            assert_eq!(reducer.t_rows, reference.t_rows);
            let displacements: Vec<_> = (1..=reference.n_indep).map(|i| i as f64).collect();
            assert_eq!(
                reducer.expand_u(&displacements),
                reference.expand_u(&displacements)
            );
            assert_eq!(Reducer::explicit_constraint_linked_nodes(&model), linked);
        }
    }

    #[test]
    fn test_rigid_diaphragm_master_recovers_translation_and_torsion() {
        let mut model = make_3node_model();
        let mut rep_restraint = Dof6Mask::FREE;
        rep_restraint.set_fixed(Dof::Uz);
        rep_restraint.set_fixed(Dof::Rx);
        rep_restraint.set_fixed(Dof::Ry);
        let master_coord = [500.0, 1000.0, 0.0];
        model.nodes.push(Node {
            id: NodeId(3),
            coord: master_coord,
            restraint: rep_restraint,
            mass: None,
            story: None,
            support_spring: None,
        });
        model.constraints.push(Constraint::rigid_diaphragm(
            StoryId(0),
            NodeId(3),
            vec![NodeId(1), NodeId(2)],
        ));
        let dofmap = DofMap::build(&model);
        let reducer = Reducer::build(&model, &dofmap);

        let g_master_ux = 3 * DOF_PER_NODE;
        let g_master_uy = 3 * DOF_PER_NODE + 1;
        let g_master_rz = 3 * DOF_PER_NODE + 5;
        let a_ux = dofmap.active(g_master_ux).unwrap() as usize;
        let a_uy = dofmap.active(g_master_uy).unwrap() as usize;
        let a_rz = dofmap.active(g_master_rz).unwrap() as usize;
        let idx_ux = reducer.t_rows[a_ux][0].0;
        let idx_uy = reducer.t_rows[a_uy][0].0;
        let idx_rz = reducer.t_rows[a_rz][0].0;

        let (gx, gy, gtheta) = (2.0, -1.5, 0.002);
        let mut u_indep = vec![0.0; reducer.n_indep];
        u_indep[idx_ux] = gx;
        u_indep[idx_uy] = gy;
        u_indep[idx_rz] = gtheta;

        let u_free = reducer.expand_u(&u_indep);

        for &slave in &[NodeId(1), NodeId(2)] {
            let si = slave.index();
            let dx = model.nodes[si].coord[0] - master_coord[0];
            let dy = model.nodes[si].coord[1] - master_coord[1];
            let expected_ux = gx - dy * gtheta;
            let expected_uy = gy + dx * gtheta;
            let a_slave_ux = dofmap.active(si * DOF_PER_NODE).unwrap() as usize;
            let a_slave_uy = dofmap.active(si * DOF_PER_NODE + 1).unwrap() as usize;
            assert!(
                (u_free[a_slave_ux] - expected_ux).abs() < 1e-9,
                "ix: got={} want={}",
                u_free[a_slave_ux],
                expected_ux
            );
            assert!(
                (u_free[a_slave_uy] - expected_uy).abs() < 1e-9,
                "iy: got={} want={}",
                u_free[a_slave_uy],
                expected_uy
            );
        }
    }

    #[test]
    fn test_rigid_link_master_constraints_propagate_to_slave() {
        for fixed_master in [false, true] {
            let mut model = make_3node_model();
            if fixed_master {
                model.nodes[1].restraint = Dof6Mask::FIXED;
            }
            model.constraints.push(Constraint::RigidLink {
                master: NodeId(1),
                slaves: vec![NodeId(2)],
                dofs: Dof6Mask::FIXED,
            });
            let dofmap = DofMap::build(&model);
            let reducer = Reducer::build(&model, &dofmap);
            assert_eq!(reducer.n_indep, reducer.n_free - DOF_PER_NODE);
            let u_indep: Vec<_> = (0..reducer.n_indep).map(|i| (i + 1) as f64).collect();
            let u_free = reducer.expand_u(&u_indep);
            for d in 0..DOF_PER_NODE {
                let slave = dofmap.active(2 * DOF_PER_NODE + d).unwrap() as usize;
                let expected = dofmap
                    .active(DOF_PER_NODE + d)
                    .map_or(0.0, |a| u_free[a as usize]);
                assert_eq!(
                    u_free[slave], expected,
                    "fixed_master={fixed_master}, dof={d}"
                );
                if fixed_master {
                    assert!(reducer.t_rows[slave].is_empty());
                }
            }
        }
    }

    #[test]
    fn test_mpc_fixed_master_forces_slave_to_zero() {
        let mut model = make_3node_model();
        model.constraints.push(Constraint::Mpc {
            master: NodeId(2),
            terms: vec![(NodeId(0), sepika_core::dof::Dof::Ux, 0.5)],
        });
        let dofmap = DofMap::build(&model);
        let reducer = Reducer::build(&model, &dofmap);
        let sa = dofmap.active(2 * DOF_PER_NODE).unwrap() as usize;
        assert!(
            reducer.t_rows[sa].is_empty(),
            "slave Ux should reduce to zero, got {:?}",
            reducer.t_rows[sa]
        );
    }

    #[test]
    fn test_dangling_constraint_reference_does_not_panic() {
        let mut model = make_3node_model();
        model.constraints.push(Constraint::rigid_diaphragm(
            StoryId(0),
            NodeId(99),
            vec![NodeId(1)],
        ));
        model.constraints.push(Constraint::RigidLink {
            master: NodeId(1),
            slaves: vec![NodeId(98)],
            dofs: Dof6Mask::FIXED,
        });
        model.constraints.push(Constraint::Mpc {
            master: NodeId(97),
            terms: vec![(NodeId(1), sepika_core::dof::Dof::Ux, 1.0)],
        });
        let dofmap = DofMap::build(&model);
        let reducer = Reducer::build(&model, &dofmap);
        assert_eq!(reducer.n_indep, reducer.n_free);
    }

    #[test]
    fn test_chained_mpc_constraints_compose_transitively() {
        let mut model = make_3node_model();
        model.nodes[0].restraint = Dof6Mask::FREE;
        model.constraints.push(Constraint::Mpc {
            master: NodeId(1),
            terms: vec![(NodeId(0), sepika_core::dof::Dof::Ux, 1.0)],
        });
        model.constraints.push(Constraint::Mpc {
            master: NodeId(2),
            terms: vec![(NodeId(1), sepika_core::dof::Dof::Ux, 1.0)],
        });
        let dofmap = DofMap::build(&model);
        let reducer = Reducer::build(&model, &dofmap);

        let a0 = dofmap.active(0).unwrap() as usize;
        let a1 = dofmap.active(DOF_PER_NODE).unwrap() as usize;
        let a2 = dofmap.active(2 * DOF_PER_NODE).unwrap() as usize;

        assert_eq!(reducer.t_rows[a0].len(), 1);
        let idx0 = reducer.t_rows[a0][0].0;
        let mut u_indep = vec![0.0; reducer.n_indep];
        u_indep[idx0] = 1.0;
        let u_free = reducer.expand_u(&u_indep);

        assert!((u_free[a0] - 1.0).abs() < 1e-12, "node0.Ux={}", u_free[a0]);
        assert!(
            (u_free[a1] - 1.0).abs() < 1e-12,
            "node1.Ux={} should follow node0",
            u_free[a1]
        );
        assert!(
            (u_free[a2] - 1.0).abs() < 1e-12,
            "node2.Ux={} should follow node0 transitively",
            u_free[a2]
        );
        assert_eq!(reducer.n_indep, reducer.n_free - 2);
    }
}
