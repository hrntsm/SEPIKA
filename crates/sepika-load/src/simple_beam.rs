//! 部材荷重による全長単純梁の端せん断。
use sepika_core::ids::{ElemId, LoadCaseId};
use sepika_core::model::{ElementData, MemberLoad, MemberLoadKind, Model};
use std::collections::HashMap;

/// 実材軸の両端を支点とする単純梁の端せん断 `[N]`。RC 梁は係数付きで端別合成する。
/// 空terms・参照不明ケースはRC結果なし。有効な無荷重・相殺・Qy直交は0を返す。
/// 算定対象の RC 梁で局所基底を解決できなければ、部材 ID と理由を含む `Err` を返す。
pub fn simple_beam_q0_by_terms(
    model: &Model,
    terms: &[(LoadCaseId, f64)],
) -> Result<HashMap<ElemId, f64>, String> {
    let mut map = HashMap::new();
    for (id, factor) in terms {
        for (elem, q) in other_beam_q0_by_elem(model, *id) {
            *map.entry(elem).or_insert(0.0) += q * factor;
        }
    }
    map.extend(rc_beam_q0_by_terms(model, terms, &model.elements)?);
    Ok(map)
}

/// 1 荷重ケースの部材荷重から、単純梁支持の端部せん断 Q0 `[N]` を算定する。
/// RC 梁は符号付き local Qy 端反力の最大絶対値とし、入力不足の部材は返さない。
/// その他の部材は荷重ごとに材軸直交成分の端反力を絶対値で加算する。
/// 算定対象の RC 梁で局所基底を解決できなければ、部材 ID と理由を含む `Err` を返す。
pub fn simple_beam_q0_by_elem(
    model: &Model,
    lc: LoadCaseId,
) -> Result<HashMap<ElemId, f64>, String> {
    let mut map = other_beam_q0_by_elem(model, lc);
    map.extend(rc_beam_q0_by_terms(model, &[(lc, 1.0)], &model.elements)?);
    Ok(map)
}

fn is_rc_beam(model: &Model, elem: &ElementData) -> bool {
    matches!(
        model.element_section(elem).and_then(|s| s.shape.as_ref()),
        Some(sepika_core::section_shape::SectionShape::RcBeamRect { .. })
    ) && sepika_core::structure_kind::member_structure_kind(model, elem)
        == sepika_core::structure_kind::StructureKind::Rc
}

fn rc_beam_geometry(model: &Model, elem: &ElementData) -> Result<Option<(f64, [f64; 3])>, String> {
    use sepika_core::geom::vec3;
    if model.element_material(elem).is_none() {
        return Ok(None);
    }
    if elem.nodes.len() != 2 {
        return Ok(None);
    }
    let Some(ni) = model.nodes.get(elem.nodes[0].index()) else {
        return Ok(None);
    };
    let Some(nj) = model.nodes.get(elem.nodes[1].index()) else {
        return Ok(None);
    };
    let [p_i, p_j] = model
        .primary_frame_axis_ends(elem)?
        .unwrap_or([ni.coord, nj.coord]);
    let length_mm = vec3::dist(p_i, p_j);
    if p_i.iter().chain(&p_j).any(|v| !v.is_finite()) || length_mm == 0.0 {
        return vec3::local_frame_axes(p_i, p_j, elem.local_axis.ref_vector)
            .map(|_| None)
            .map_err(|reason| format!("部材 ID {} の局所座標: {reason}", elem.id.0));
    }
    if !length_mm.is_finite() || length_mm <= 1e-9 {
        return Ok(None);
    }
    let frame = vec3::local_frame_axes(p_i, p_j, elem.local_axis.ref_vector)
        .map_err(|reason| format!("部材 ID {} の局所座標: {reason}", elem.id.0))?;
    Ok(Some((length_mm, frame[1])))
}

/// 指定したモデル内の RC 梁について、符号付き端反力を組合せた Q0 [N] を返す。
/// 端反力を確定できない梁は除き、局所基底を解決できない場合はエラーとする。
pub fn rc_beam_q0_by_terms(
    model: &Model,
    terms: &[(LoadCaseId, f64)],
    elements: &[ElementData],
) -> Result<HashMap<ElemId, f64>, String> {
    if terms.is_empty() {
        return Ok(HashMap::new());
    }
    for (id, factor) in terms {
        if !factor.is_finite() || !model.load_cases.iter().any(|case| case.id == *id) {
            return Ok(HashMap::new());
        }
    }
    let mut reactions: HashMap<ElemId, Option<(f64, f64)>> = HashMap::new();
    for elem in elements.iter().filter(|elem| is_rc_beam(model, elem)) {
        reactions.insert(elem.id, rc_beam_geometry(model, elem)?.map(|_| (0.0, 0.0)));
    }
    for (id, factor) in terms {
        let Some(case) = model.load_cases.iter().find(|case| case.id == *id) else {
            return Ok(HashMap::new());
        };
        for load in &case.member {
            let Some(elem) = model.element(load.elem) else {
                return Ok(HashMap::new());
            };
            let Some(acc) = reactions.get_mut(&elem.id) else {
                continue;
            };
            let geometry = rc_beam_geometry(model, elem)?;
            let contribution = geometry.and_then(|(length_mm, ey)| {
                let (total_n, moment_n_mm, projection) =
                    rc_q0_load_resultants(load, length_mm, ey)?;
                let rj_n = moment_n_mm / length_mm;
                let ri_n = (total_n - rj_n) * projection * factor;
                let rj_n = rj_n * projection * factor;
                (ri_n.is_finite() && rj_n.is_finite()).then_some((ri_n, rj_n))
            });
            *acc = acc.zip(contribution).and_then(|((ri, rj), (di, dj))| {
                let sum = (ri + di, rj + dj);
                (sum.0.is_finite() && sum.1.is_finite()).then_some(sum)
            });
        }
    }
    Ok(reactions
        .into_iter()
        .filter_map(|(id, reactions)| reactions.map(|(ri, rj)| (id, ri.abs().max(rj.abs()))))
        .collect())
}

fn rc_q0_load_resultants(
    load: &MemberLoad,
    length_mm: f64,
    ey: [f64; 3],
) -> Option<(f64, f64, f64)> {
    use sepika_core::geom::vec3;
    if !load.dir.iter().all(|v| v.is_finite()) {
        return None;
    }
    let dir_norm = vec3::norm(load.dir);
    if !dir_norm.is_finite() || dir_norm <= 0.0 {
        return None;
    }
    let projection = vec3::dot(vec3::scale(load.dir, 1.0 / dir_norm), ey);
    let (total_n, moment_n_mm) = match load.kind {
        MemberLoadKind::Point { a, p } => {
            if !a.is_finite() || !p.is_finite() {
                return None;
            }
            (p, p * a.clamp(0.0, length_mm))
        }
        MemberLoadKind::Distributed { a, b, w1, w2 } => {
            if ![a, b, w1, w2].iter().all(|v| v.is_finite()) {
                return None;
            }
            let a = a.clamp(0.0, length_mm);
            let b = b.clamp(0.0, length_mm);
            if b <= a {
                return Some((0.0, 0.0, projection));
            }
            let h_mm = b - a;
            let total_n = (w1 + w2) * h_mm / 2.0;
            let moment_n_mm = a * total_n + h_mm * h_mm * (w1 + 2.0 * w2) / 6.0;
            (total_n, moment_n_mm)
        }
    };
    (total_n.is_finite() && moment_n_mm.is_finite() && projection.is_finite()).then_some((
        total_n,
        moment_n_mm,
        projection,
    ))
}

fn other_beam_q0_by_elem(model: &Model, lc: LoadCaseId) -> HashMap<ElemId, f64> {
    let mut acc: HashMap<ElemId, (f64, f64)> = HashMap::new();
    let Some(case) = model.load_cases.iter().find(|c| c.id == lc) else {
        return HashMap::new();
    };
    for ml in &case.member {
        let Some(elem) = model.element(ml.elem) else {
            continue;
        };
        if is_rc_beam(model, elem) {
            continue;
        }
        if elem.nodes.len() < 2 {
            continue;
        }
        let (Some(n0), Some(n1)) = (
            model.nodes.get(elem.nodes[0].index()),
            model.nodes.get(elem.nodes[elem.nodes.len() - 1].index()),
        ) else {
            continue;
        };
        let dx = [
            n1.coord[0] - n0.coord[0],
            n1.coord[1] - n0.coord[1],
            n1.coord[2] - n0.coord[2],
        ];
        let l = (dx[0] * dx[0] + dx[1] * dx[1] + dx[2] * dx[2]).sqrt();
        if l <= 0.0 {
            continue;
        }
        let e = [dx[0] / l, dx[1] / l, dx[2] / l];
        let dn = (ml.dir[0] * ml.dir[0] + ml.dir[1] * ml.dir[1] + ml.dir[2] * ml.dir[2]).sqrt();
        if dn <= 0.0 {
            continue;
        }
        let d = [ml.dir[0] / dn, ml.dir[1] / dn, ml.dir[2] / dn];
        let ax = d[0] * e[0] + d[1] * e[1] + d[2] * e[2];
        let trans = (1.0 - ax * ax).max(0.0).sqrt();
        if trans <= 1e-12 {
            continue;
        }
        if let MemberLoadKind::Distributed { a, b, .. } = ml.kind {
            if b.clamp(0.0, l) <= a.clamp(0.0, l) {
                continue;
            }
        }
        let (ri, rj) = static_reactions(&ml.kind, l);
        let entry = acc.entry(ml.elem).or_default();
        entry.0 += trans * ri.abs();
        entry.1 += trans * rj.abs();
    }
    acc.into_iter()
        .map(|(k, (ri, rj))| (k, ri.max(rj)))
        .collect()
}

/// 符号付き反力 [N] を (i端, j端) の順で返す。位置・支間は [mm]。
/// 支間≤0は0。点位置・分布区間を支間内へ制限し、空区間は0とする。
pub(crate) fn static_reactions(kind: &MemberLoadKind, len: f64) -> (f64, f64) {
    if len <= 0.0 {
        return (0.0, 0.0);
    }
    match *kind {
        MemberLoadKind::Point { a, p } => {
            let a = a.clamp(0.0, len);
            let ri = p * (len - a) / len;
            let rj = p * a / len;
            (ri, rj)
        }
        MemberLoadKind::Distributed { a, b, w1, w2 } => {
            let a = a.max(0.0);
            let b = b.min(len);
            if b <= a {
                return (0.0, 0.0);
            }
            let span = b - a;
            let total = (w1 + w2) / 2.0 * span;
            let first_moment = a * total + span * span * (w1 + 2.0 * w2) / 6.0;
            let rj = first_moment / len;
            let ri = total - rj;
            (ri, rj)
        }
    }
}
