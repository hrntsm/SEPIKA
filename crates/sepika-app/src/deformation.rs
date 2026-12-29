//! 解析結果から作る変形表示用の派生データ。

use sepika_core::geom::vec3;
use sepika_core::model::{ElementData, Model, SecondaryMember};
use sepika_element::frame::{deflection::BeamDeflection, eccentric::end_displacements};

/// 節点変位 [mm, rad] の並進成分の最大絶対値 [mm]。空なら 0。
pub fn max_translation_mm(disp: &[[f64; 6]]) -> f64 {
    disp.iter()
        .flat_map(|d| &d[..3])
        .fold(0.0_f64, |m, v| m.max(v.abs()))
}

/// 偏心を反映した i, j 端の変位 [mm, rad]。対応する節点変位がなければ `None`。
fn physical_end_displacements(elem: &ElementData, disp: &[[f64; 6]]) -> Option<[[f64; 6]; 2]> {
    let nodal = [
        *disp.get(elem.nodes.first()?.index())?,
        *disp.get(elem.nodes.get(1)?.index())?,
    ];
    Some(end_displacements(nodal, elem.end_offsets_mm))
}

/// 変形前の実材軸両端 [mm] と節点変位 [mm, rad] から表示用の梁たわみ曲線を作る。
/// 節点変位の欠落や局所軸の不成立で `None`。
pub fn beam_display_curve(
    elem: &ElementData,
    [p_i, p_j]: [[f64; 3]; 2],
    disp: &[[f64; 6]],
) -> Option<BeamDeflection> {
    let [d_i, d_j] = physical_end_displacements(elem, disp)?;
    BeamDeflection::new(p_i, p_j, d_i, d_j, elem.local_axis.ref_vector)
}

/// 実材軸の両端座標 [mm]。変位があれば指定倍率を掛けて加える。
pub fn primary_display_ends(
    model: &Model,
    elem: &ElementData,
    disp: Option<&[[f64; 6]]>,
    scale: f64,
) -> Option<[[f64; 3]; 2]> {
    let reference = [
        model.node(*elem.nodes.first()?)?.coord,
        model.node(*elem.nodes.get(1)?)?.coord,
    ];
    let mut ends = if elem.end_offsets_mm == [[0.0; 3]; 2] {
        reference
    } else {
        model
            .primary_frame_axis_ends(elem)
            .ok()?
            .unwrap_or(reference)
    };
    if let Some(disp) = disp {
        let displacement = physical_end_displacements(elem, disp)?;
        for side in 0..2 {
            for axis in 0..3 {
                ends[side][axis] += scale * displacement[side][axis];
            }
        }
    }
    Some(ends)
}

/// 二次部材の両端に一致するモデル節点の添字。対応する節点が無ければ `None`。
pub fn secondary_end_node_indices(model: &Model, sm: &SecondaryMember) -> Option<[usize; 2]> {
    let (a, b) = model.secondary_member_end_points(sm)?;
    let tol = sepika_core::geom::MEMBER_AXIS_TOL_MM;
    let find = |p: [f64; 3]| {
        model
            .nodes
            .iter()
            .position(|n| vec3::dist(n.coord, p) <= tol)
    };
    Some([find(a)?, find(b)?])
}

fn interpolate_unreferenced_disp(
    model: &Model,
    mut disp: Vec<[f64; 6]>,
    use_beam_hermite: bool,
) -> Vec<[f64; 6]> {
    let n = model.nodes.len().min(disp.len());

    let mut referenced = sepika_core::dof::structural_nodes(model);
    referenced.truncate(n);
    referenced.resize(n, false);
    if referenced.iter().all(|&r| r) {
        return disp;
    }

    struct AnchorSeg {
        a: usize,
        b: usize,
        beam: bool,
        ref_vec: [f64; 3],
    }
    let segments: Vec<AnchorSeg> = model
        .elements
        .iter()
        .filter(|e| e.nodes.len() == 2)
        .map(|e| AnchorSeg {
            a: e.nodes[0].index(),
            b: e.nodes[1].index(),
            beam: e.kind == sepika_core::model::ElementKind::Beam,
            ref_vec: e.local_axis.ref_vector,
        })
        .filter(|s| s.a < n && s.b < n)
        .collect();

    let anchor_tol = (model_bbox_size(model) * 1e-3).max(1e-9);

    let mut finalized = referenced.clone();
    let mut proj_disp = vec![[0.0_f64; 6]; n];
    let mut proj_ok = vec![false; n];
    for i in 0..n {
        if referenced[i] {
            continue;
        }
        let p = model.nodes[i].coord;
        let mut best: Option<(f64, usize, f64)> = None;
        for (si, s) in segments.iter().enumerate() {
            let pa = model.nodes[s.a].coord;
            let pb = model.nodes[s.b].coord;
            let ab = [pb[0] - pa[0], pb[1] - pa[1], pb[2] - pa[2]];
            let len2 = ab[0] * ab[0] + ab[1] * ab[1] + ab[2] * ab[2];
            let t = if len2 < 1e-12 {
                0.0
            } else {
                (((p[0] - pa[0]) * ab[0] + (p[1] - pa[1]) * ab[1] + (p[2] - pa[2]) * ab[2]) / len2)
                    .clamp(0.0, 1.0)
            };
            let q = [pa[0] + ab[0] * t, pa[1] + ab[1] * t, pa[2] + ab[2] * t];
            let d2 = (p[0] - q[0]).powi(2) + (p[1] - q[1]).powi(2) + (p[2] - q[2]).powi(2);
            if best.is_none_or(|(bd, _, _)| d2 < bd) {
                best = Some((d2, si, t));
            }
        }
        if let Some((d2, si, t)) = best {
            let s = &segments[si];
            let (da, db) = (disp[s.a], disp[s.b]);
            let interp: [f64; 6] = if s.beam && use_beam_hermite {
                let Some(hermite) = BeamDeflection::new(
                    model.nodes[s.a].coord,
                    model.nodes[s.b].coord,
                    da,
                    db,
                    s.ref_vec,
                ) else {
                    continue;
                };
                let hermite = hermite.disp_at(t);
                std::array::from_fn(|k| match k {
                    0..=2 => hermite[k],
                    _ => da[k] * (1.0 - t) + db[k] * t,
                })
            } else {
                std::array::from_fn(|k| da[k] * (1.0 - t) + db[k] * t)
            };
            proj_disp[i] = interp;
            proj_ok[i] = true;
            if d2.sqrt() <= anchor_tol {
                disp[i] = interp;
                finalized[i] = true;
            }
        }
    }

    let mut sec_adj: Vec<Vec<usize>> = vec![Vec::new(); n];
    for sm in model.beams().chain(model.posts()) {
        let Some([a, b]) = secondary_end_node_indices(model, sm) else {
            continue;
        };
        if a < n && b < n {
            sec_adj[a].push(b);
            sec_adj[b].push(a);
        }
    }
    let node_dist = |a: usize, b: usize| vec3::dist(model.nodes[a].coord, model.nodes[b].coord);

    let mut best_dist = vec![f64::INFINITY; n];
    let mut src_disp = vec![[0.0_f64; 6]; n];
    let mut has_source = vec![false; n];
    for u in 0..n {
        if !finalized[u] {
            continue;
        }
        for &j in &sec_adj[u] {
            if finalized[j] {
                continue;
            }
            let d = node_dist(u, j);
            if d < best_dist[j] {
                best_dist[j] = d;
                src_disp[j] = disp[u];
                has_source[j] = true;
            }
        }
    }
    loop {
        let mut pick: Option<(usize, f64)> = None;
        for i in 0..n {
            if finalized[i] || !has_source[i] {
                continue;
            }
            if pick.is_none_or(|(_, bd)| best_dist[i] < bd) {
                pick = Some((i, best_dist[i]));
            }
        }
        let Some((u, _)) = pick else { break };
        disp[u] = src_disp[u];
        finalized[u] = true;
        for &j in &sec_adj[u] {
            if finalized[j] {
                continue;
            }
            let d = node_dist(u, j);
            if d < best_dist[j] {
                best_dist[j] = d;
                src_disp[j] = disp[u];
                has_source[j] = true;
            }
        }
    }

    for i in 0..n {
        if !finalized[i] && proj_ok[i] {
            disp[i] = proj_disp[i];
        }
    }
    disp
}

// 剛床代表節点の Uz は数値上の拘束で 0 のため、表示時だけ従属節点の平均で補う。
fn fill_diaphragm_master_disp_for_display(model: &Model, mut disp: Vec<[f64; 6]>) -> Vec<[f64; 6]> {
    let n = model.nodes.len().min(disp.len());
    for c in &model.constraints {
        let sepika_core::model::Constraint::RigidDiaphragm { master, slaves, .. } = c else {
            continue;
        };
        let mi = master.index();
        if mi >= n {
            continue;
        }
        let mut sum = 0.0_f64;
        let mut cnt = 0.0_f64;
        for sl in slaves {
            let si = sl.index();
            if si < n {
                sum += disp[si][2];
                cnt += 1.0;
            }
        }
        if cnt >= 0.5 {
            disp[mi][2] = sum / cnt;
        }
    }
    disp
}

/// 表示専用の節点変位 [mm, rad]。解析・検定には使用しない。
/// 主架構に接続しない節点を補間し、剛床代表節点の鉛直変位を従属節点平均で補う。
/// 梁上は `use_beam_hermite` が真なら Hermite 曲線、偽なら弦に追従する。
pub fn display_disp(model: &Model, raw: Vec<[f64; 6]>, use_beam_hermite: bool) -> Vec<[f64; 6]> {
    let d = interpolate_unreferenced_disp(model, raw, use_beam_hermite);
    fill_diaphragm_master_disp_for_display(model, d)
}

/// 梁の弦からの最大たわみが指定のスパン比を超えない倍率の上限。制約する梁がなければ `None`。
pub fn beam_deflection_scale_limit(
    model: &Model,
    disp: &[[f64; 6]],
    span_fraction: f64,
) -> Option<f64> {
    /// たわみ評価の内部サンプル点数（両端を除く分割）。
    const SAMPLES: usize = 9;

    let n = model.nodes.len().min(disp.len());
    let mut limit: Option<f64> = None;
    for elem in &model.elements {
        if elem.kind != sepika_core::model::ElementKind::Beam || elem.nodes.len() != 2 {
            continue;
        }
        let a = elem.nodes[0].index();
        let b = elem.nodes[1].index();
        if a >= n || b >= n {
            continue;
        }
        let p_i = model.nodes[a].coord;
        let p_j = model.nodes[b].coord;
        let l = vec3::dist(p_i, p_j);
        if l < 1e-9 {
            continue;
        }
        let (d_i, d_j) = (disp[a], disp[b]);
        let Some(bd) = BeamDeflection::new(p_i, p_j, d_i, d_j, elem.local_axis.ref_vector) else {
            continue;
        };
        let mut max_dev = 0.0_f64;
        for k in 1..SAMPLES {
            let xi = k as f64 / SAMPLES as f64;
            let h = bd.disp_at(xi);
            let dev = ((h[0] - (d_i[0] * (1.0 - xi) + d_j[0] * xi)).powi(2)
                + (h[1] - (d_i[1] * (1.0 - xi) + d_j[1] * xi)).powi(2)
                + (h[2] - (d_i[2] * (1.0 - xi) + d_j[2] * xi)).powi(2))
            .sqrt();
            max_dev = max_dev.max(dev);
        }
        if max_dev > 1e-12 {
            let lim = span_fraction * l / max_dev;
            limit = Some(limit.map_or(lim, |cur: f64| cur.min(lim)));
        }
    }
    limit
}

/// モデルのバウンディングボックス（min, max）。空なら原点を返す。
pub fn model_bbox(model: &Model) -> ([f64; 3], [f64; 3]) {
    if model.nodes.is_empty() {
        return ([0.0; 3], [0.0; 3]);
    }
    let mut min = [f64::MAX; 3];
    let mut max = [f64::MIN; 3];
    for n in &model.nodes {
        for k in 0..3 {
            min[k] = min[k].min(n.coord[k]);
            max[k] = max[k].max(n.coord[k]);
        }
    }
    (min, max)
}

/// モデルのバウンディングボックス対角線長 [mm]。空なら 1。
pub fn model_bbox_size(model: &Model) -> f64 {
    if model.nodes.is_empty() {
        return 1.0;
    }
    let (min, max) = model_bbox(model);
    vec3::dist(min, max)
}

#[cfg(test)]
#[path = "../tests/support/deformation_model.rs"]
mod deformation_model;

#[cfg(test)]
mod tests {
    use super::*;
    use deformation_model::{test_beam, test_node};
    use sepika_core::{ids::NodeId, model::SecondaryMemberKind};

    #[test]
    fn 偏心先の並進には節点回転を含め最大並進には回転成分を含めない() {
        let mut beam = test_beam(0, 0, 1);
        beam.end_offsets_mm = [[0.0, 0.0, 100.0], [0.0, -200.0, 0.0]];
        let disp = [
            [0.001, 0.0, 0.0, 0.0, 0.01, 0.0],
            [0.0, -0.002, 0.0, 0.01, 0.0, 0.0],
        ];
        assert_eq!(max_translation_mm(&disp), 0.002);
        assert_eq!(
            physical_end_displacements(&beam, &disp),
            Some([
                [1.001, 0.0, 0.0, 0.0, 0.01, 0.0],
                [0.0, -0.002, -2.0, 0.01, 0.0, 0.0]
            ])
        );
        assert!(physical_end_displacements(&beam, &disp[..1]).is_none());
    }

    /// 補間テスト用の二次部材（小梁）を作る。両端は節点 `i`・`j` の座標。
    fn test_secondary(model: &Model, i: u32, j: u32) -> SecondaryMember {
        SecondaryMember {
            display_local_axis: None,
            id: sepika_core::ids::SecondaryMemberId(i),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            gravity_end_shares: None,
            post_distances: None,
            lateral_bracing_exclusions: None,
            kind: SecondaryMemberKind::Beam,
            ends: sepika_core::model::SecondaryMemberEnds::Detached([
                model.nodes[i as usize].coord,
                model.nodes[j as usize].coord,
            ]),
            section: None,
            name: String::new(),
        }
    }

    #[test]
    fn 主架構に接続する節点の変位は補間で変更されない() {
        let mut model = Model::default();
        model.nodes.push(test_node(0, [0.0, 0.0, 0.0]));
        model.nodes.push(test_node(1, [6000.0, 0.0, 0.0]));
        model.elements.push(test_beam(0, 0, 1));

        let disp = vec![
            [1.0, 2.0, 3.0, 0.1, 0.2, 0.3],
            [4.0, 5.0, 6.0, 0.4, 0.5, 0.6],
        ];
        let out = interpolate_unreferenced_disp(&model, disp.clone(), true);
        assert_eq!(out, disp);
    }

    #[test]
    fn 大梁スパン中間の未参照節点は梁のエルミート変位で追従する() {
        // 梁はHermite曲線で描くため、直付き節点を線形補間すると描画曲線から離れる。
        let mut model = Model::default();
        model.nodes.push(test_node(0, [0.0, 0.0, 0.0]));
        model.nodes.push(test_node(1, [8000.0, 0.0, 0.0]));
        model.nodes.push(test_node(2, [2000.0, 0.0, 0.0]));
        model.elements.push(test_beam(0, 0, 1));

        let disp = vec![
            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            [4.0, 8.0, -12.0, 0.0, 0.0, 0.0],
            [0.0; 6],
        ];
        let out = interpolate_unreferenced_disp(&model, disp, true);
        // 端部回転ゼロの梁の1/4点では、軸変位の補間係数は0.25、直交変位は0.15625。
        assert!((out[2][0] - 1.0).abs() < 1e-12, "X={}", out[2][0]);
        assert!((out[2][1] - 8.0 * 0.15625).abs() < 1e-12, "Y={}", out[2][1]);
        assert!(
            (out[2][2] + 12.0 * 0.15625).abs() < 1e-12,
            "Z={}",
            out[2][2]
        );
    }

    #[test]
    fn 大梁スパン中間の未参照節点は内部たわみオフで線形補間になる() {
        let mut model = Model::default();
        model.nodes.push(test_node(0, [0.0, 0.0, 0.0]));
        model.nodes.push(test_node(1, [8000.0, 0.0, 0.0]));
        model.nodes.push(test_node(2, [2000.0, 0.0, 0.0]));
        model.elements.push(test_beam(0, 0, 1));

        let disp = vec![
            [0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            [4.0, 8.0, -12.0, 0.0, 0.0, 0.0],
            [0.0; 6],
        ];
        let out = interpolate_unreferenced_disp(&model, disp, false);
        assert!((out[2][0] - 1.0).abs() < 1e-12, "X={}", out[2][0]);
        assert!((out[2][1] - 2.0).abs() < 1e-12, "Y={}", out[2][1]);
        assert!((out[2][2] + 3.0).abs() < 1e-12, "Z={}", out[2][2]);
    }

    #[test]
    fn 梁上の未参照節点は梁の描画曲線に厳密一致する() {
        let mut model = Model::default();
        model.nodes.push(test_node(0, [0.0, 0.0, 0.0]));
        model.nodes.push(test_node(1, [6000.0, 0.0, 0.0]));
        model.nodes.push(test_node(2, [3000.0, 0.0, 0.0]));
        model.elements.push(test_beam(0, 0, 1));

        let d_i = [0.0, 0.0, 0.0, 0.0, 0.0, 0.01];
        let d_j = [0.0, 0.0, 0.0, 0.0, 0.0, -0.01];
        let disp = vec![d_i, d_j, [0.0; 6]];
        let out = interpolate_unreferenced_disp(&model, disp, true);

        let beam = &model.elements[0];
        let ends = primary_display_ends(&model, beam, None, 0.0).unwrap();
        let poly = beam_display_curve(beam, ends, &out)
            .unwrap()
            .polyline(1.0, 12);
        let curve_disp = [poly[6][0] - 3000.0, poly[6][1] - 0.0, poly[6][2] - 0.0];
        for k in 0..3 {
            assert!(
                (out[2][k] - curve_disp[k]).abs() < 1e-9,
                "軸 {k}: 補間 {} と曲線 {} が不一致",
                out[2][k],
                curve_disp[k]
            );
        }
        assert!(
            out[2][1].abs() > 1.0,
            "Hermite たわみが出ていない: {}",
            out[2][1]
        );
    }

    #[test]
    fn 梁軸から外れた未参照節点も最寄り線分の射影位置で補間される() {
        let mut model = Model::default();
        model.nodes.push(test_node(0, [0.0, 0.0, 0.0]));
        model.nodes.push(test_node(1, [4000.0, 0.0, 0.0]));
        model.nodes.push(test_node(2, [2000.0, 500.0, 0.0]));
        model.elements.push(test_beam(0, 0, 1));

        let disp = vec![[0.0; 6], [10.0, 0.0, 0.0, 0.0, 0.0, 0.0], [0.0; 6]];
        let out = interpolate_unreferenced_disp(&model, disp, true);
        assert!((out[2][0] - 5.0).abs() < 1e-12);
    }

    #[test]
    fn 主架構の線材がなければ未参照節点の変位はゼロのまま() {
        let mut model = Model::default();
        model.nodes.push(test_node(0, [0.0, 0.0, 0.0]));
        model.nodes.push(test_node(1, [1000.0, 0.0, 0.0]));
        let out = interpolate_unreferenced_disp(&model, vec![[0.0; 6]; 2], true);
        assert!(out.iter().all(|v| v.iter().all(|&x| x == 0.0)));
    }

    #[test]
    fn 剛床マスター節点の変位は補間で上書きされない() {
        // 剛床マスターは要素に非接続でも解析自由度を持つため、補間で変位を上書きできない。
        let mut model = Model::default();
        model.nodes.push(test_node(0, [0.0, 0.0, 0.0]));
        model.nodes.push(test_node(1, [8000.0, 0.0, 0.0]));
        model.nodes.push(test_node(2, [4000.0, 0.0, 0.0]));
        model.elements.push(test_beam(0, 0, 1));
        model
            .constraints
            .push(sepika_core::model::Constraint::rigid_diaphragm(
                sepika_core::ids::StoryId(0),
                NodeId(2),
                vec![NodeId(0), NodeId(1)],
            ));

        let disp = vec![
            [0.0; 6],
            [10.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            [7.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        ];
        let out = interpolate_unreferenced_disp(&model, disp.clone(), true);
        assert_eq!(out, disp);
    }

    #[test]
    fn 大梁に直付きしない二次部材の先端は接続先を辿って追従する() {
        // 最寄り線分だけなら先端が別梁G2へ追従してしまう配置を使う。
        let mut model = Model::default();
        model.nodes.push(test_node(0, [0.0, 0.0, 0.0]));
        model.nodes.push(test_node(1, [8000.0, 0.0, 0.0]));
        model.nodes.push(test_node(2, [2000.0, 0.0, 0.0]));
        model.nodes.push(test_node(3, [2000.0, 4000.0, 0.0]));
        model.nodes.push(test_node(4, [0.0, 5000.0, 0.0]));
        model.nodes.push(test_node(5, [8000.0, 5000.0, 0.0]));
        model.elements.push(test_beam(0, 0, 1));
        model.elements.push(test_beam(1, 4, 5));
        model.unassigned_beams.push(test_secondary(&model, 2, 3));

        let disp = vec![
            [0.0; 6],
            [100.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            [0.0; 6],
            [0.0; 6],
            [0.0; 6],
            [0.0; 6],
        ];
        let out = interpolate_unreferenced_disp(&model, disp, true);
        assert!((out[2][0] - 25.0).abs() < 1e-9, "node2={:?}", out[2]);
        assert!((out[3][0] - 25.0).abs() < 1e-9, "node3={:?}", out[3]);
    }

    #[test]
    fn 二次部材の連鎖でも主架構に近い側から順に追従する() {
        // 単純射影なら終端が別梁G2へ追従してしまうため、連鎖の必要な配置を使う。
        let mut model = Model::default();
        model.nodes.push(test_node(0, [0.0, 0.0, 0.0]));
        model.nodes.push(test_node(1, [4000.0, 0.0, 0.0]));
        model.nodes.push(test_node(2, [4000.0, 2000.0, 0.0]));
        model.nodes.push(test_node(3, [4000.0, 4000.0, 0.0]));
        model.nodes.push(test_node(4, [0.0, 5000.0, 0.0]));
        model.nodes.push(test_node(5, [8000.0, 5000.0, 0.0]));
        model.elements.push(test_beam(0, 0, 1));
        model.elements.push(test_beam(1, 4, 5));
        model.unassigned_beams.push(test_secondary(&model, 1, 2));
        model.unassigned_beams.push(test_secondary(&model, 2, 3));

        let disp = vec![
            [8.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            [8.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            [0.0; 6],
            [0.0; 6],
            [0.0; 6],
            [0.0; 6],
        ];
        let out = interpolate_unreferenced_disp(&model, disp, true);
        assert!((out[2][0] - 8.0).abs() < 1e-9, "node2={:?}", out[2]);
        assert!((out[3][0] - 8.0).abs() < 1e-9, "node3={:?}", out[3]);
    }

    #[test]
    fn 剛床マスターの鉛直変位はスレーブ平均で補完される() {
        let mut model = Model::default();
        model.nodes.push(test_node(0, [0.0, 0.0, 3000.0]));
        model.nodes.push(test_node(1, [6000.0, 0.0, 3000.0]));
        model.nodes.push(test_node(2, [3000.0, 0.0, 3000.0]));
        model
            .constraints
            .push(sepika_core::model::Constraint::rigid_diaphragm(
                sepika_core::ids::StoryId(0),
                NodeId(2),
                vec![NodeId(0), NodeId(1)],
            ));
        let disp = vec![
            [1.0, 0.0, -4.0, 0.0, 0.0, 0.0],
            [1.0, 0.0, -6.0, 0.0, 0.0, 0.0],
            [1.0, 0.0, 0.0, 0.0, 0.0, 0.02],
        ];
        let out = display_disp(&model, disp, true);
        assert!((out[2][2] + 5.0).abs() < 1e-12, "Uz={}", out[2][2]);
        assert!((out[2][0] - 1.0).abs() < 1e-12, "Ux={}", out[2][0]);
        assert!((out[2][5] - 0.02).abs() < 1e-12, "Rz={}", out[2][5]);
    }

    #[test]
    fn 梁の内部たわみで変形スケール上限が算定される() {
        // 等大逆向きの端部回転で、9分割の最大たわみは中央に最も近い2点で6000×0.01×20/81 mm。
        let mut model = Model::default();
        model.nodes.push(test_node(0, [0.0, 0.0, 0.0]));
        model.nodes.push(test_node(1, [6000.0, 0.0, 0.0]));
        model.elements.push(test_beam(0, 0, 1));
        let disp = vec![
            [0.0, 0.0, 0.0, 0.0, 0.0, 0.01],
            [0.0, 0.0, 0.0, 0.0, 0.0, -0.01],
        ];
        let limit = beam_deflection_scale_limit(&model, &disp, 0.1).expect("上限が算定される");
        assert!((limit - 40.5).abs() < 1e-9, "limit={}", limit);
    }

    #[test]
    fn 変位ゼロなら梁スケール上限は無し() {
        let mut model = Model::default();
        model.nodes.push(test_node(0, [0.0, 0.0, 0.0]));
        model.nodes.push(test_node(1, [6000.0, 0.0, 0.0]));
        model.elements.push(test_beam(0, 0, 1));
        let disp = vec![[0.0; 6], [0.0; 6]];
        assert!(beam_deflection_scale_limit(&model, &disp, 0.1).is_none());
    }
}
