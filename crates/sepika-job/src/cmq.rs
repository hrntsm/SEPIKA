//! 主架構大梁の部材荷重と剛域を考慮した CMQ 応答。
use sepika_core::{
    ids::ElemId,
    model::{LoadCase, MemberLoad, MemberLoadKind, Model},
};
use sepika_element::frame::member_load::{cmq_with_rigid_zone, LoadedFrameSection};
use std::collections::HashMap;

fn is_primary_beam_for_cmq(model: &Model, elem: &sepika_core::model::ElementData) -> bool {
    if elem.kind != sepika_core::model::ElementKind::Beam || elem.nodes.len() != 2 {
        return false;
    }
    let (n0, n1) = (elem.nodes[0], elem.nodes[1]);
    let (Some(c0), Some(c1)) = (
        model.nodes.get(n0.index()).map(|n| n.coord),
        model.nodes.get(n1.index()).map(|n| n.coord),
    ) else {
        return true;
    };
    let tol = sepika_core::geom::MEMBER_AXIS_TOL_MM;
    let near = |p: [f64; 3], q: [f64; 3]| sepika_core::geom::vec3::dist(p, q) <= tol;
    let is_materialized_beam = model.beams().any(|sm| {
        model
            .secondary_member_end_points(sm)
            .is_some_and(|(a, b)| (near(a, c0) && near(b, c1)) || (near(a, c1) && near(b, c0)))
    });
    !is_materialized_beam
}

/// 主架構の大梁1本に作用する荷重。
pub struct CmqElemGroup {
    pub elem: ElemId,
    pub ref_vec: [f64; 3],
    pub loads: Vec<(MemberLoadKind, [f64; 3])>,
}

/// 大梁だけを対象に、部材荷重が最初に現れた順で返す。
pub fn group_member_loads_by_elem(model: &Model, case: &LoadCase) -> Vec<CmqElemGroup> {
    let mut order: Vec<ElemId> = Vec::new();
    let mut groups: HashMap<ElemId, CmqElemGroup> = HashMap::new();
    for ml in &case.member {
        let Some(elem) = model.element(ml.elem) else {
            continue;
        };
        if !is_primary_beam_for_cmq(model, elem) {
            continue;
        }
        let group = groups.entry(ml.elem).or_insert_with(|| {
            order.push(ml.elem);
            CmqElemGroup {
                elem: ml.elem,
                ref_vec: elem.local_axis.ref_vector,
                loads: Vec::new(),
            }
        });
        group.loads.push((ml.kind.clone(), ml.dir));
    }
    order
        .into_iter()
        .filter_map(|id| groups.remove(&id))
        .collect()
}

/// 部材荷重を局所単位軸へ投影する。軸と逆向きを正とし、荷重位置 [mm] は変えない。
pub fn project_load(kind: MemberLoadKind, dir: [f64; 3], axis: [f64; 3]) -> MemberLoadKind {
    let dl = (dir[0] * dir[0] + dir[1] * dir[1] + dir[2] * dir[2]).sqrt();
    let s = if dl < 1e-12 {
        0.0
    } else {
        -(dir[0] * axis[0] + dir[1] * axis[1] + dir[2] * axis[2]) / dl
    };
    match kind {
        MemberLoadKind::Point { a, p } => MemberLoadKind::Point { a, p: p * s },
        MemberLoadKind::Distributed { a, b, w1, w2 } => MemberLoadKind::Distributed {
            a,
            b,
            w1: w1 * s,
            w2: w2 * s,
        },
    }
}

/// M・Q図の折れ線サンプリング位置 ξ∈[0,1] を返す。
/// 等分割に加え、`loads` に含まれる区間分布荷重の両端 a/L, b/L・集中荷重の a/L を
/// 折れ点として正確に出すため追加する。
pub fn cmq_m_sample_xis(loads: &[MemberLoadKind], l: f64) -> Vec<f64> {
    const N: usize = 32;
    let mut xis: Vec<f64> = (0..=N).map(|k| k as f64 / N as f64).collect();
    if l > 1e-9 {
        for load in loads {
            match *load {
                MemberLoadKind::Point { a, .. } => {
                    let xi = (a / l).clamp(0.0, 1.0);
                    xis.push(xi);
                    if xi < 1.0 {
                        xis.push((a.next_up() / l).next_up().min(1.0));
                    }
                }
                MemberLoadKind::Distributed { a, b, .. } => {
                    xis.push((a / l).clamp(0.0, 1.0));
                    xis.push((b / l).clamp(0.0, 1.0));
                }
            }
        }
    }
    xis.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    xis.dedup_by(|a, b| *a == *b);
    xis
}

/// 応力図の張り出し面（部材局所座標のどちらの軸へ図を出すか）。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DiagramPlane {
    /// 局所 ey 面（せい方向。強軸曲げ Mz・強軸せん断 Qy・N・Mx）
    Ey,
    /// 局所 ez 面（幅方向。弱軸曲げ My・弱軸せん断 Qz）
    Ez,
}

impl DiagramPlane {
    /// 部材の全長比 ξ における曲げ [N·mm]、せん断力 [N]。
    pub fn moment_shear(self, section: &LoadedFrameSection, xi: f64) -> Result<(f64, f64), String> {
        let f = section.at(xi)?;
        Ok(match self {
            Self::Ey => (f[5], f[1]),
            Self::Ez => (-f[4], f[2]),
        })
    }

    /// 両端固定モーメント [N·mm]。i端、j端の順。
    pub fn fixed_end_moments(self, section: &LoadedFrameSection) -> Result<(f64, f64), String> {
        Ok((
            -self.moment_shear(section, 0.0)?.0,
            self.moment_shear(section, 1.0)?.0,
        ))
    }
}

impl CmqElemGroup {
    /// 剛域を考慮した部材応答と実材軸の両端座標 [mm] を返す。
    pub fn response(&self, model: &Model) -> Result<(LoadedFrameSection, [[f64; 3]; 2]), String> {
        let data = model.element(self.elem).ok_or("対象の大梁がありません")?;
        let loads = self
            .loads
            .iter()
            .map(|(kind, dir)| MemberLoad::manual(self.elem, *dir, kind.clone()))
            .collect::<Vec<_>>();
        let response = cmq_with_rigid_zone(model, data, &loads)?;
        let ends = model
            .primary_frame_axis_ends(data)
            .map_err(|e| e.to_string())?
            .unwrap_or_else(|| {
                [
                    model.nodes[data.nodes[0].index()].coord,
                    model.nodes[data.nodes[1].index()].coord,
                ]
            });
        Ok((response.section, ends))
    }
}
