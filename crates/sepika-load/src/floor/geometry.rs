//! 幾何ヘルパ（境界座標取得・距離・矩形判定・面積）。
//!
//! - [`boundary_coords`] — スラブ境界節点の座標列を取得する
//! - [`dist3`] — 3次元2点間のユークリッド距離
//! - [`slab_dimensions`] — 矩形判定と辺順の寸法 `(lx, ly)`
//! - [`edge_len`] — 多角形の辺 i の長さ
//! - [`point_in_slab_boundary`] — 点がスラブ境界多角形の内部または辺上にあるか

use sepika_core::model::{Model, Slab};

pub(crate) fn boundary_coords(model: &Model, slab: &Slab) -> Option<Vec<[f64; 3]>> {
    let region = model.slab_assignment_region(slab.id)?;
    let mut coords: Vec<_> = model
        .support_boundary_segments(&region.boundary)?
        .into_iter()
        .map(|(a, _)| a)
        .collect();
    if !coords.iter().flatten().all(|v| v.is_finite()) {
        return None;
    }
    for coord in &mut coords {
        coord[2] = 0.0;
    }
    Some(coords)
}

/// 矩形床の支持材の内面間距離 [mm]。境界頂点 0→1、0→3 の順。
/// 単一の支持面を定められない場合は理由を返す。
pub fn slab_clear_spans_mm(model: &Model, slab: &Slab) -> Result<[f64; 2], String> {
    slab_design_spans_mm(model, slab, sepika_core::model::SlabSpanBasis::Clear)
}

/// 矩形床の梁芯間または内法 [mm] を境界頂点 0→1、0→3 の順で返す。
/// どちらも支持材の配置と正の内法を確認できる場合に限る。
pub fn slab_design_spans_mm(
    model: &Model,
    slab: &Slab,
    basis: sepika_core::model::SlabSpanBasis,
) -> Result<[f64; 2], String> {
    use sepika_core::geom::{vec3, MEMBER_AXIS_TOL_MM as TOL};
    use sepika_core::model::SupportMemberId;
    let p = model.resolved_slab_placement(slab.id)?;
    let pts = &p.top_boundary;
    slab_dimensions_of(pts).ok_or("四辺のある矩形床に限ります")?;
    let axis = |i| vec3::unit_from(pts[0], pts[i]).ok_or("床板の方向が不明です");
    let axes = [axis(1)?, axis(3)?];
    let mut centers = [[0.; 2]; 2];
    let mut faces = [[0.; 2]; 2];
    let mut extents = [[[0.; 2]; 2]; 2];
    for (k, edges) in [[3, 1], [0, 2]].into_iter().enumerate() {
        for (side, edge) in edges.into_iter().enumerate() {
            let support = p.support_boundary[edge].support;
            if let SupportMemberId::Primary(id) = support {
                let section = model.element(id).and_then(|e| e.section);
                if model
                    .member_end_sections(id)
                    .into_iter()
                    .flatten()
                    .any(|s| Some(s) != section)
                {
                    return Err("端部別断面の支持面は未対応です".into());
                }
            }
            let (beam, _) = model.slab_contact_placement(support)?;
            let [a, b] = beam.actual_ends;
            let normal = axes[k];
            if (a[2] - b[2]).abs() > TOL || vec3::dot(vec3::sub(b, a), normal).abs() > TOL {
                return Err("支持材が水平でないか、床板の辺と平行ではありません".into());
            }
            let [bottom, top] = beam.section_projection_range_mm([0., 0., 1.])?;
            if a[2] + top < p.bottom_z_mm - TOL || a[2] + bottom > p.top_z_mm + TOL {
                return Err("支持材と床板が高さ方向に離れています".into());
            }
            let range = beam.section_projection_range_mm(normal)?;
            if range[1] - range[0] <= TOL {
                return Err("支持材の幅を特定できません".into());
            }
            centers[k][side] = vec3::dot(vec3::sub(a, pts[0]), normal);
            faces[k][side] = centers[k][side] + range[1 - side];
            let [u, v] = [a, b].map(|q| vec3::dot(vec3::sub(q, pts[0]), axes[1 - k]));
            extents[1 - k][side] = [u.min(v), u.max(v)];
        }
    }
    for ([lo, hi], sides) in faces.into_iter().zip(extents) {
        if !(hi - lo).is_finite()
            || hi - lo <= TOL
            || sides.iter().any(|[a, b]| *a > lo + TOL || *b < hi - TOL)
        {
            return Err("正の内法または支持材の有効範囲を確認できません".into());
        }
    }
    let limits = match basis {
        sepika_core::model::SlabSpanBasis::BeamCenter => centers,
        sepika_core::model::SlabSpanBasis::Clear => faces,
    };
    let spans_mm = limits.map(|[lo, hi]| hi - lo);
    if spans_mm.iter().any(|s| !s.is_finite() || *s <= TOL) {
        return Err(format!("正の{}スパンを確認できません", basis.label()));
    }
    Ok(spans_mm)
}

/// 2 点間の距離 [mm]。算定の情報源は `sepika-core` に置く。
pub(crate) use sepika_core::geom::vec3::dist as dist3;

/// 矩形の寸法 `[mm]` を辺 0→1、0→3 の順で返す。閉合・直交・面積の相対許容は 1e-6。
/// 寸法を採用できない境界は `None`。水平性・単純性・支持参照の検査は呼出し側が行う。
pub fn slab_dimensions(model: &Model, slab: &Slab) -> Option<(f64, f64)> {
    slab_dimensions_of(&boundary_coords(model, slab)?)
}

/// [`slab_dimensions`] の座標列版（境界座標が手元にある場合はこちらを使う）。
pub fn slab_dimensions_of(coords: &[[f64; 3]]) -> Option<(f64, f64)> {
    if coords.len() != 4 {
        return None;
    }
    if !coords.iter().flatten().all(|x| x.is_finite()) {
        return None;
    }
    let local: [[f64; 3]; 4] =
        std::array::from_fn(|e| sepika_core::geom::vec3::sub(coords[e], coords[0]));
    let u = local[1];
    let v = local[3];
    let norm = |p: [f64; 3]| p[0].hypot(p[1]).hypot(p[2]);
    let lx = norm(u);
    let ly = norm(v);
    if !lx.is_finite() || !ly.is_finite() || lx <= 1e-9 || ly <= 1e-9 {
        return None;
    }
    let closure = norm(std::array::from_fn(|i| local[2][i] - u[i] - v[i])) / lx.max(ly);
    let dot = (0..3).map(|i| (u[i] / lx) * (v[i] / ly)).sum::<f64>().abs();
    let area_vector: [f64; 3] = std::array::from_fn(|i| {
        let j = (i + 1) % 3;
        let k = (i + 2) % 3;
        (0..4)
            .map(|e| local[e][j] * local[(e + 1) % 4][k] - local[e][k] * local[(e + 1) % 4][j])
            .sum::<f64>()
            / 2.
    });
    let area = norm(area_vector);
    let rectangle_area = lx * ly;
    let area_error = (area - rectangle_area).abs() / area;
    if !closure.is_finite()
        || closure > 1e-6
        || !dot.is_finite()
        || dot > 1e-6
        || !area.is_finite()
        || area <= 0.
        || !rectangle_area.is_finite()
        || !area_error.is_finite()
        || area_error > 1e-6
    {
        return None;
    }
    Some((lx, ly))
}

pub(crate) fn edge_len(coords: &[[f64; 3]], i: usize) -> f64 {
    let n = coords.len();
    dist3(coords[i], coords[(i + 1) % n])
}

/// 点がスラブ境界多角形（XY 平面投影）の内部または辺上にあるか。
///
/// 床スラブは水平（Z 一定）を仮定し、境界節点の XY 座標のみで判定する。
/// レイキャストは辺上の点を内側にしないため、辺からの距離が 1 mm 以内なら辺上として含める。
/// 小梁中点がスラブ縁に乗っているとき、検定対象から落ちないようにするためである。
pub fn point_in_slab_boundary(model: &Model, slab: &Slab, p: [f64; 2]) -> bool {
    let Some(coords) = boundary_coords(model, slab) else {
        return false;
    };
    if coords.len() < 3 {
        return false;
    }
    let poly: Vec<[f64; 2]> = coords.iter().map(|c| [c[0], c[1]]).collect();
    sepika_core::geom::polygon::contains_including_boundary(&poly, p)
}
