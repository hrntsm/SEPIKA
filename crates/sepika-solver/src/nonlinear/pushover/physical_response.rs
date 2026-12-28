use std::sync::Arc;

use crate::common::assemble::equivalent_nodal_load_or_zero;
use crate::common::constraint::Reducer;
use crate::common::linear_load::PhysicalLoadLedger;
use sepika_core::dof::DofMap;
use sepika_core::model::{LoadCase, MemberLoadKind, Model};
use sepika_element::behavior::{Ctx, ElementBehavior, LoadedFrameResponse};

pub(crate) fn fixed_dofs(model: &Model, dofmap: &DofMap) -> Arc<[[bool; 6]]> {
    // 解析用Reducerの公開配列は変更されうるため、記録の固定自由度判定には共有しない。
    let reducer = Reducer::build(model, dofmap);
    (0..model.nodes.len())
        .map(|node| {
            std::array::from_fn(|d| {
                dofmap
                    .active(node * 6 + d)
                    .is_none_or(|active| reducer.t_rows[active as usize].is_empty())
            })
        })
        .collect()
}

pub(crate) struct PhysicalStep {
    pub(crate) element_nodal: Vec<Vec<(usize, [f64; 6])>>,
    pub(super) support: Vec<[f64; 6]>,
    pub(super) fixed_dofs: Arc<[[bool; 6]]>,
    pub(super) source: LoadCase,
    pub(super) reference: LoadCase,
}

impl PhysicalStep {
    #[allow(clippy::too_many_arguments)]
    pub(super) fn recover(
        model: &Model,
        dofmap: &DofMap,
        fixed_dofs: Arc<[[bool; 6]]>,
        behaviors: &[Box<dyn ElementBehavior>],
        responses: &[Option<LoadedFrameResponse>],
        total_disp: &[f64],
        source: LoadCase,
        reference: LoadCase,
    ) -> Result<Self, String> {
        let ledger = PhysicalLoadLedger::new(model, &source)
            .map_err(|e| format!("増分解析の物理応答: {e}"))?;
        if behaviors.len() != model.elements.len() || responses.len() != behaviors.len() {
            return Err("増分解析の物理応答: 要素数と応答数が一致しません".into());
        }
        for case in [&source, &reference] {
            for load in &case.nodal {
                if model.node(load.node).is_none() || load.values.iter().any(|v| !v.is_finite()) {
                    return Err(format!(
                        "増分解析の物理応答: 荷重節点 {} の参照または値が不正です",
                        load.node.0
                    ));
                }
            }
            for load in &case.member {
                let error =
                    |reason| format!("要素 ID {} の増分解析物理荷重: {reason}", load.elem.0);
                let elem = model
                    .element(load.elem)
                    .ok_or_else(|| error("荷重対象がありません".into()))?;
                if elem.nodes.len() != 2 {
                    return Err(error("部材荷重の対象は2節点要素に限ります".into()));
                }
                load.validate_direction().map_err(error)?;
                load.validate_extent(model.member_length(elem))
                    .map_err(error)?;
                let finite = match load.kind {
                    MemberLoadKind::Point { p, .. } => p.is_finite(),
                    MemberLoadKind::Distributed { w1, w2, .. } => w1.is_finite() && w2.is_finite(),
                };
                if !finite {
                    return Err(error("荷重強度が非有限です".into()));
                }
            }
        }
        let full = dofmap.including_restrained_node_dofs();
        let mut element_nodal = Vec::with_capacity(behaviors.len());
        for ((elem, behavior), response) in model.elements.iter().zip(behaviors).zip(responses) {
            let error =
                |reason: &str| format!("要素 ID {} の増分解析物理応答: {reason}", elem.id.0);
            let mut nodal = std::collections::BTreeMap::<usize, [f64; 6]>::new();
            if behavior.owns_frame_member_loads() {
                let response = response
                    .as_ref()
                    .ok_or_else(|| error("荷重所有応答がありません"))?;
                for (end, node) in elem.nodes.iter().enumerate() {
                    if node.index() >= model.nodes.len() {
                        return Err(error("節点がありません"));
                    }
                    let values = nodal.entry(node.index()).or_default();
                    values.copy_from_slice(&response.nodal_residual.data[end * 6..end * 6 + 6]);
                }
            } else {
                let force = behavior.internal_force(&Ctx { model });
                let mapping = behavior.global_dofs(&full);
                if force.data.len() != mapping.len() || force.data.iter().any(|v| !v.is_finite()) {
                    return Err(error("確定内力の成分数または値が不正です"));
                }
                for (&active, value) in mapping.iter().zip(&force.data) {
                    if active == usize::MAX {
                        continue;
                    }
                    if active >= full.n_active() {
                        return Err(error("物理自由度対応が範囲外です"));
                    }
                    let global = full.global(active as u32);
                    if full.is_node_dof(global) {
                        nodal.entry(global / 6).or_default()[global % 6] += value;
                    }
                }
                let equivalent =
                    equivalent_nodal_load_or_zero(model, elem, ledger.member_loads(elem.id));
                for (end, node) in elem.nodes.iter().take(2).enumerate() {
                    for d in 0..6 {
                        nodal.entry(node.index()).or_default()[d] -= equivalent.data[end * 6 + d];
                    }
                }
            }
            element_nodal.push(nodal.into_iter().collect());
        }
        Self::from_nodal(
            model,
            dofmap,
            fixed_dofs,
            total_disp,
            element_nodal,
            source,
            reference,
        )
    }

    pub(crate) fn from_nodal(
        model: &Model,
        dofmap: &DofMap,
        fixed_dofs: Arc<[[bool; 6]]>,
        total_disp: &[f64],
        element_nodal: Vec<Vec<(usize, [f64; 6])>>,
        source: LoadCase,
        reference: LoadCase,
    ) -> Result<Self, String> {
        let mut residual = vec![[0.0; 6]; model.nodes.len()];
        for load in &source.nodal {
            let values = residual
                .get_mut(load.node.index())
                .ok_or("物理応答の荷重節点がありません")?;
            for d in 0..6 {
                values[d] -= load.values[d];
            }
        }
        for forces in &element_nodal {
            for &(node, force) in forces {
                for d in 0..6 {
                    residual[node][d] += force[d];
                }
            }
        }
        // 柱芯の残差を剛体変位変換の転置で実支点へ集約する。固定自由度の反力も含む。
        for f in model.foundations.sites.iter().filter(|f| f.rigid()) {
            let r = std::mem::take(&mut residual[f.center.index()]);
            let s = &mut residual[f.support.index()];
            for i in 0..6 {
                s[i] += r[i];
            }
            for (row, col, v) in crate::common::constraint::foundation_terms(f.offset_mm) {
                s[col] += v * r[row];
            }
        }
        let mut support = vec![[0.; 6]; model.nodes.len()];
        for (ni, values) in support.iter_mut().enumerate() {
            for (d, value) in values.iter_mut().enumerate() {
                *value = match dofmap.active(ni * 6 + d) {
                    Some(active) if !fixed_dofs[ni][d] => {
                        let k = model.nodes[ni]
                            .support_spring
                            .map_or(0., |spring| spring[d]);
                        if k == 0. {
                            0.
                        } else {
                            -k * total_disp.get(active as usize).copied().ok_or_else(|| {
                                "増分解析の物理応答: 支持ばね変位がありません".to_string()
                            })?
                        }
                    }
                    _ => residual[ni][d],
                };
                if !value.is_finite() {
                    return Err("増分解析の物理応答: 支持反力が非有限です".into());
                }
            }
        }
        Ok(Self {
            element_nodal,
            support,
            fixed_dofs,
            source,
            reference,
        })
    }

    pub(crate) fn support_rows(&self, model: &Model) -> Vec<(sepika_core::ids::NodeId, [f64; 6])> {
        let structural = sepika_core::dof::structural_nodes(model);
        model
            .nodes
            .iter()
            .enumerate()
            .filter_map(|(i, n)| {
                let spring = n.support_spring.is_some_and(|k| k.iter().any(|v| *v != 0.));
                (structural[i]
                    && (self.fixed_dofs[i].contains(&true) || spring)
                    && !model.foundations.rigid_center(n.id))
                .then_some((n.id, self.support[i]))
            })
            .collect()
    }

    pub(super) fn support_above(&self, model: &Model, z: f64, d: usize) -> f64 {
        self.support_on(d, |node| model.nodes[node].coord[2] > z)
    }

    pub(crate) fn support_on(&self, axis: usize, contains: impl Fn(usize) -> bool) -> f64 {
        self.support
            .iter()
            .enumerate()
            .filter(|(node, _)| contains(*node))
            .map(|(_, force)| force[axis])
            .sum()
    }
}

pub(super) fn load_above(
    model: &Model,
    source: &LoadCase,
    z: f64,
    d: usize,
) -> Result<f64, String> {
    let mut sum = 0.;
    for load in &source.nodal {
        let node = model
            .node(load.node)
            .ok_or_else(|| "増分解析: 荷重節点がありません".to_string())?;
        if node.coord[2] > z {
            sum += load.values[d];
        }
    }
    for load in &source.member {
        let elem = model
            .element(load.elem)
            .ok_or_else(|| format!("要素 ID {} の増分解析: 荷重対象がありません", load.elem.0))?;
        if elem.nodes.len() != 2 {
            return Err(format!(
                "要素 ID {} の増分解析: 部材荷重の節点数が不正です",
                elem.id.0
            ));
        }
        let pi = model
            .node(elem.nodes[0])
            .ok_or("増分解析: 部材荷重節点がありません")?;
        let pj = model
            .node(elem.nodes[1])
            .ok_or("増分解析: 部材荷重節点がありません")?;
        let [pi, pj] = model
            .primary_frame_axis_ends(elem)?
            .unwrap_or([pi.coord, pj.coord]);
        let length = sepika_core::geom::vec3::dist(pi, pj);
        load.validate_direction()?;
        load.validate_extent(length)?;
        let dz = pj[2] - pi[2];
        let x = if dz == 0. {
            0.
        } else {
            (z - pi[2]) / dz * length
        };
        let magnitude = match load.kind {
            MemberLoadKind::Point { a, p } => {
                let above = if dz > 0. {
                    a >= x
                } else if dz < 0. {
                    a < x
                } else {
                    pi[2] > z
                };
                if above {
                    p
                } else {
                    0.
                }
            }
            MemberLoadKind::Distributed { a, b, w1, w2 } => {
                let (lo, hi) = if dz > 0. {
                    (a.max(x).min(b), b)
                } else if dz < 0. {
                    (a, b.min(x).max(a))
                } else if pi[2] > z {
                    (a, b)
                } else {
                    (a, a)
                };
                let wlo = w1 + (w2 - w1) * ((lo - a) / (b - a));
                let whi = w1 + (w2 - w1) * ((hi - a) / (b - a));
                (hi - lo) * (wlo + whi) * 0.5
            }
        };
        let norm = sepika_core::geom::vec3::norm(load.dir);
        sum += magnitude * load.dir[d] / norm;
    }
    if !sum.is_finite() {
        return Err("増分解析: 切断片外力が非有限です".into());
    }
    Ok(sum)
}
