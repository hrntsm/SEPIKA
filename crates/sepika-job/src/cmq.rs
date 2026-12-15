//! 主架構大梁の部材荷重と剛域を考慮した CMQ 応答。
use sepika_core::{
    ids::ElemId,
    model::{LoadCase, MemberLoad, MemberLoadKind, Model},
};
use sepika_element::frame::member_load::cmq_with_rigid_zone;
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

/// 部材荷重が最初に現れた順で、対象の大梁ごとにまとめる。
fn grouped_loads(
    model: &Model,
    case: &LoadCase,
    include: impl Fn(ElemId) -> bool,
) -> Vec<(ElemId, Vec<MemberLoad>)> {
    let mut groups = Vec::<(ElemId, Vec<MemberLoad>)>::new();
    let mut indices = HashMap::new();
    for load in &case.member {
        let index = indices.entry(load.elem).or_insert_with(|| {
            let elem = model.element(load.elem)?;
            if !include(load.elem) || !is_primary_beam_for_cmq(model, elem) {
                return None;
            }
            groups.push((load.elem, Vec::new()));
            Some(groups.len() - 1)
        });
        if let Some(i) = *index {
            groups[i].1.push(load.clone());
        }
    }
    groups
}
/// M・Q図の折れ線サンプリング位置 ξ∈[0,1] を返す。
/// 等分割に加え、`loads` に含まれる区間分布荷重の両端 a/L, b/L・集中荷重の a/L を
/// 折れ点として正確に出すため追加する。
fn sample_xis(loads: &[MemberLoad], l: f64) -> Vec<f64> {
    const N: usize = 32;
    let mut xis: Vec<f64> = (0..=N).map(|k| k as f64 / N as f64).collect();
    if l > 1e-9 {
        for load in loads {
            match load.kind {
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

/// 大梁の実材軸両端 [mm] と局所軸ごとの節点変位ゼロの応答。
pub struct CmqTrace {
    pub elem: ElemId,
    pub ends: [[f64; 3]; 2],
    pub plane: DiagramPlane,
    pub axis: [f64; 3],
    /// 両端固定モーメント [N·mm]（i端、j端）。
    pub c: (f64, f64),
    /// 全長比 ξ と曲げモーメント [N·mm]。
    pub moments: Vec<(f64, f64)>,
    /// 全長比 ξ とせん断力 [N]。
    pub shears: Vec<(f64, f64)>,
    /// 標本点での曲げモーメントの最大絶対値 [N·mm]。
    pub max_m: f64,
    /// 標本点でのせん断力の最大絶対値 [N]。
    pub max_q: f64,
}

/// 選択した大梁の CMQ 応答を荷重の出現順、指定面の順で返す。
/// 対象部材の応答を取得できない場合、部分的な結果は返さない。
pub fn cmq_traces(
    model: &Model,
    case: &LoadCase,
    planes: &[DiagramPlane],
    include: impl Fn(ElemId) -> bool,
) -> Result<Vec<CmqTrace>, String> {
    let mut traces = Vec::new();
    for (elem, loads) in grouped_loads(model, case, include) {
        let data = model.element(elem).ok_or("対象の大梁がありません")?;
        let section = cmq_with_rigid_zone(model, data, &loads)?.section;
        let ends = model
            .primary_frame_axis_ends(data)
            .map_err(|e| e.to_string())?
            .unwrap_or_else(|| {
                [
                    model.nodes[data.nodes[0].index()].coord,
                    model.nodes[data.nodes[1].index()].coord,
                ]
            });
        let axes = sepika_core::geom::vec3::local_frame_axes(
            ends[0],
            ends[1],
            data.local_axis.ref_vector,
        )?;
        let xis = sample_xis(&loads, sepika_core::geom::vec3::dist(ends[0], ends[1]));
        let start = traces.len();
        for &plane in planes {
            traces.push(CmqTrace {
                elem,
                ends,
                plane,
                axis: match plane {
                    DiagramPlane::Ey => axes[1],
                    DiagramPlane::Ez => axes[2],
                },
                c: (0.0, 0.0),
                moments: Vec::with_capacity(xis.len()),
                shears: Vec::with_capacity(xis.len()),
                max_m: 0.0,
                max_q: 0.0,
            });
        }
        for xi in xis {
            let f = section.at(xi)?;
            for trace in &mut traces[start..] {
                let (m, q) = match trace.plane {
                    DiagramPlane::Ey => (f[5], f[1]),
                    DiagramPlane::Ez => (-f[4], f[2]),
                };
                if xi == 0.0 {
                    trace.c.0 = -m;
                } else if xi == 1.0 {
                    trace.c.1 = m;
                }
                trace.moments.push((xi, m));
                trace.shears.push((xi, q));
                trace.max_m = trace.max_m.max(m.abs());
                trace.max_q = trace.max_q.max(q.abs());
            }
        }
    }
    Ok(traces)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sampling_keeps_the_point_load_jump_and_both_ends_of_a_distributed_load() {
        let load = |kind| MemberLoad::manual(ElemId(0), [0.0, -1.0, 0.0], kind);
        let loads = [
            load(MemberLoadKind::Point {
                a: 500.0,
                p: 1000.0,
            }),
            load(MemberLoadKind::Distributed {
                a: 117.0,
                b: 412.0,
                w1: 0.0,
                w2: 1000.0,
            }),
        ];
        let xis = sample_xis(&loads, 1000.0);
        assert!(xis.contains(&0.117) && xis.contains(&0.412));
        assert!(xis.contains(&0.5));
        assert!(xis.iter().any(|&xi| xi > 0.5 && xi < 0.500000000001));
        assert!(xis.windows(2).all(|pair| pair[0] < pair[1]));
    }
}
