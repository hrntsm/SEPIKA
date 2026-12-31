//! 主架構が囲む閉領域（床領域・壁領域の境界）の検出。
//!
//! 床領域は「大梁で囲まれた領域ごとに 1 つ」、壁領域は「柱と梁が囲む鉛直構面内の
//! 閉領域ごとに 1 つ」と定める。本モジュールは、その閉領域を主架構のトポロジーから
//! 求める半辺（有向辺）面走査エンジン（`scan_faces`）を共有し、床（[`floor`]）と
//! 壁（[`wall`]）がそれぞれ「対象部材の絞り込み」と「2 次元への射影」を用意して
//! 同じ走査に載せる。
//!
//! # 面走査エンジン（`scan_faces`）
//!
//! 1. **半辺**（有向辺）の一覧を作る。同じ節点対に複数の部材があっても、最初の 1 本だけを採る
//!    （重複部材は面を増やさない）。
//! 2. 3 本以上の出辺がある節点では、接続先を射影した座標の方位角の昇順に並べる。
//! 3. 半辺 `u→v` の次を「`v` のまわりで `v→u` の 1 つ手前（時計回りに次）」とすると、
//!    内部を左に見て一周する閉路が得られる（定型の面走査）。
//! 4. 得られた閉路すべてを、符号付き面積つきで返す。**どれが外周面かの判別は呼び出し側が行う。**
//!    床は「符号付き面積が負」で判別できる（グローバル XY・+Z を上とする固定の向きで
//!    常に判定できるため）。壁は局所座標 `(s, z)` の水平方向 `s` が構面ごとに任意に決まり、
//!    床と同じ絶対符号の規則を機械的に流用できるとは限らないため、[`wall`] が自身で
//!    判別方法を持つ（[`wall`] のモジュールドキュメント参照）。
//!
//! `proj` が `None` を返す節点を含む閉路は捨てる。

use crate::ids::{ElemId, NodeId};

pub mod floor;
pub mod wall;

pub use floor::{
    crossing_beams, generate_region_boundaries, scan_region_boundaries, RegionBoundary,
    RegionBoundaryScan,
};
pub use wall::{
    generate_wall_region_boundaries, scan_wall_region_boundaries, WallRegionBoundary,
    WallRegionBoundaryScan,
};

/// 面走査の入力となる 1 本の部材（無向の辺。半辺は本モジュールが内部で作る）。
pub(crate) struct Edge<T = ElemId> {
    pub a: NodeId,
    pub b: NodeId,
    pub elem: T,
}

/// 面走査で見つかった 1 つの閉路。
pub(crate) struct Face<T = ElemId> {
    pub boundary: Vec<NodeId>,
    pub edges: Vec<T>,
    /// `proj` が返す 2D 座標系での符号付き面積（シューレース公式）。
    /// 外周面の判別は呼び出し側が行う（モジュールドキュメント参照）。
    pub signed_area: f64,
}

/// 半辺（有向辺）をたどる面走査エンジン。モジュールドキュメント参照。
///
/// 戻り値は `(検出した閉路の一覧, 閉じなかった走査の数)`。後者は各半辺の後続が
/// 一意に定まる不変条件の番人であり、0 でなければ呼び出し側のグラフ構築に誤りがある。
/// 閉路の順序は開始半辺の安定順（`(NodeId, NodeId)` の辞書順）。
pub(crate) fn scan_faces<P, T: Copy>(edges: &[Edge<T>], proj: P) -> (Vec<Face<T>>, usize)
where
    P: Fn(NodeId) -> Option<[f64; 2]>,
{
    let mut half = Vec::with_capacity(edges.len() * 2);
    for &Edge { a, b, elem } in edges {
        if a != b {
            half.push(Edge { a, b, elem });
            half.push(Edge { a: b, b: a, elem });
        }
    }
    let key = |i: usize| (half[i].a, half[i].b);
    let mut starts: Vec<_> = (0..half.len()).collect();
    // 同じ節点対の往復には、重複除去後も入力の先頭にある同一の部材が必要。
    starts.sort_by_key(|&i| key(i));
    starts.dedup_by_key(|i| key(*i));
    let mut successor = half_edge_successors(&half, &starts, &proj);

    let mut faces = Vec::new();
    let mut unclosed = 0;
    for start in starts {
        if successor[start].is_none() {
            continue;
        }
        let mut boundary = Vec::new();
        let mut face_edges = Vec::new();
        let mut cur = start;
        let mut closed = false;
        while let Some(next) = successor[cur].take() {
            boundary.push(half[cur].a);
            face_edges.push(half[cur].elem);
            cur = next;
            if cur == start {
                closed = true;
                break;
            }
        }
        if !closed {
            unclosed += 1;
            continue;
        }
        if boundary.len() < 3 {
            continue;
        }
        let pts: Vec<[f64; 2]> = boundary.iter().filter_map(|&n| proj(n)).collect();
        if pts.len() != boundary.len() {
            continue;
        }
        faces.push(Face {
            signed_area: crate::geom::polygon::signed_area(&pts),
            boundary,
            edges: face_edges,
        });
    }

    (faces, unclosed)
}

/// 時計回りの次の辺を選べるように、出辺を方位角の巡回順に並べる。射影できない点は末尾に置く。
pub(crate) fn sort_outgoing_by_angle<T>(
    outgoing: &mut [T],
    origin: [f64; 2],
    project: impl Fn(&T) -> Option<[f64; 2]>,
) {
    // 出辺が 2 本なら、どちらを先に置いても巡回順の直前はもう一方。
    if outgoing.len() <= 2 {
        return;
    }
    let angle = |edge: &T| match project(edge) {
        Some(p) => (p[1] - origin[1]).atan2(p[0] - origin[0]),
        None => f64::MAX,
    };
    outgoing.sort_by(|a, b| angle(a).total_cmp(&angle(b)));
}

/// 節点対の辞書順に並ぶ半辺を始点ごとにまとめ、各入辺から時計回りで次に進む出辺を返す。
fn half_edge_successors<T>(
    half: &[Edge<T>],
    starts: &[usize],
    proj: &impl Fn(NodeId) -> Option<[f64; 2]>,
) -> Vec<Option<usize>> {
    let mut successor = vec![None; half.len()];
    let mut by_angle = Vec::new();
    for outgoing in starts.chunk_by(|&i, &j| half[i].a == half[j].a) {
        by_angle.clear();
        by_angle.extend_from_slice(outgoing);
        if let Some(origin) = proj(half[outgoing[0]].a) {
            sort_outgoing_by_angle(&mut by_angle, origin, |&i| proj(half[i].b));
        }
        let mut previous = *by_angle.last().expect("出辺が一つ以上ある節点");
        for &i in &by_angle {
            // 元の配列では部材ごとに往復を続けて格納するため、最下位ビットだけが異なる。
            let reverse = i ^ 1;
            successor[reverse] = Some(previous);
            previous = i;
        }
    }
    successor
}
