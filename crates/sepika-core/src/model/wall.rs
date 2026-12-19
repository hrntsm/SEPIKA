//! 壁関連の型（開口・壁属性・雑壁・鉄骨 属性など）。

use super::*;
use crate::geom::vec3::{dot, norm, sub, unit};

/// 複数開口の取り扱い（耐震壁の開口。RC 規準）。
/// 建物全体で一律に選択する（`Model::multi_opening_mode`）。
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum MultiOpeningMode {
    /// 既定の包絡。水平投影が離れている場合に適用する。
    #[default]
    DefaultEnvelope,
    /// 等価開口を明示指定する。
    Equivalent,
    /// 包絡を明示指定する。
    Envelope,
    /// 水平に離れた二開口を、自動で包絡開口または等価開口にまとめる。
    Auto,
}

/// 開口補強に有効な同径・同材種の異形鉄筋。
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct OpeningBar {
    pub size: crate::section_shape::StandardRebar,
    pub count: u32,
    pub grade: String,
}

impl OpeningBar {
    /// 短期許容引張力 [N]。本数または材種が不正なら None。
    pub fn tension_n(&self) -> Option<f64> {
        if self.count == 0 || !self.grade.starts_with("SD") {
            return None;
        }
        let (_, ft) = crate::material_grade::rebar_tension_limits(
            &self.grade,
            self.size.nominal_diameter_mm(),
        )?;
        Some(self.size.area_mm2() * f64::from(self.count) * ft)
    }
}

/// 有効範囲と定着を確認した開口補強筋。辺は左・右・下・上、隅は左下・右下・左上・右上の順。
#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct OpeningReinforcement {
    pub double_layer: bool,
    /// 付加曲げに算入する各辺の追加筋。
    pub edges: [Vec<OpeningBar>; 4],
    /// 各隅の斜め筋。
    pub diagonals: [Vec<OpeningBar>; 4],
    /// 斜張力に算入する各隅の縦横筋の合計（有効な追加筋を含む）。
    pub corner_bars: [Vec<OpeningBar>; 4],
}

/// 壁の個別開口（耐震壁の複数開口の取り扱い。RC 規準）。
///
/// 寸法は壁面内で定義する: `width`=壁長さ方向の開口長さ l0 `[mm]`、
/// `height`=壁高さ方向の開口高さ h0 `[mm]`。
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct WallOpening {
    /// 設計者が指定した有効筋。未指定と明示的な補強なしを区別する。
    #[serde(default)]
    pub reinforcement: Option<Box<OpeningReinforcement>>,
    /// 開口長さ l0 `[mm]`（壁長さ方向）。
    pub width: f64,
    /// 開口高さ h0 `[mm]`（壁高さ方向）。
    pub height: f64,
    /// 開口左下の位置 `[mm]`（壁面内: [壁始端からの水平距離, 壁下端からの高さ]）。
    /// 壁版では必須。未入力（None）は入力検査で拒否する。
    #[serde(default)]
    pub offset: Option<[f64; 2]>,
}

impl WallOpening {
    /// 個別開口の面積和 [mm²]。重複部分も開口ごとに数える。
    pub fn total_area_mm2(openings: &[Self]) -> f64 {
        openings.iter().map(Self::area).sum()
    }

    /// 正の有限寸法、有限な左下・右上位置と、指定した補強筋の本数・材種を確認する。
    pub fn validate(&self) -> Result<(), &'static str> {
        if let Some(r) = &self.reinforcement {
            if r.edges
                .iter()
                .chain(&r.diagonals)
                .chain(&r.corner_bars)
                .flatten()
                .any(|bar| bar.tension_n().is_none())
            {
                return Err("開口補強筋の本数または異形鉄筋の材種が不正です");
            }
        }
        if self.offset.is_none() {
            return Err("開口の左下位置を入力してください");
        }
        if self.rect().is_none() || !self.area().is_finite() {
            return Err("開口の寸法は有限の正値、位置は有限値が必要です");
        }
        Ok(())
    }

    /// 開口面積 `[mm²]`。
    pub fn area(&self) -> f64 {
        (self.width * self.height).max(0.0)
    }

    /// 壁面内の矩形 (x0, z0, x1, z1)。位置不明（offset=None）は None。
    pub fn rect(&self) -> Option<[f64; 4]> {
        let [x, z] = self.offset?;
        let rect = [x, z, x + self.width, z + self.height];
        (self.width > 0.0 && self.height > 0.0 && rect.iter().all(|v| v.is_finite()))
            .then_some(rect)
    }

    /// 2開口の包絡開口（外接矩形）。どちらかの位置が不明なら None。
    pub fn envelope(&self, other: &WallOpening) -> Option<WallOpening> {
        let a = self.rect()?;
        let b = other.rect()?;
        let x0 = a[0].min(b[0]);
        let z0 = a[1].min(b[1]);
        let x1 = a[2].max(b[2]);
        let z1 = a[3].max(b[3]);
        Some(WallOpening {
            reinforcement: None,
            width: x1 - x0,
            height: z1 - z0,
            offset: Some([x0, z0]),
        })
    }
}

/// 壁要素（`ElementKind::Wall`）の壁属性
/// （壁自重（固定荷重）の開口、柱際スリット、および
/// 剛性計算の開口低減・耐震壁判定に用いる個別開口寸法。RC 規準）。
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct WallAttr {
    pub elem: ElemId,
    /// 開口面積の合計 `[mm²]`。壁自重から ρ·t·開口面積·g を控除する。
    /// `openings`（個別開口）が非空の場合はそちらの面積和を優先し、
    /// 本フィールドは無視される（`total_opening_area` 参照）。
    #[serde(default)]
    pub opening_area: f64,
    /// 開口部（サッシ等）の重量 `[N]`。控除後に加算する。
    #[serde(default)]
    pub opening_weight: f64,
    /// 耐震スリット。
    #[serde(default)]
    pub slit: super::WallSlit,
    /// 個別開口の寸法リスト。非空の場合、開口の面積評価に用いる。
    #[serde(default)]
    pub openings: Vec<WallOpening>,
    /// 仕上げ・増打ちの面荷重強度 [N/mm²]。**躯体の自重は含まない。**
    #[serde(default)]
    pub finish_intensity: f64,
}

impl WallAttr {
    /// 開口の合計面積 `[mm²]`。個別開口 `openings` が非空ならその面積和、
    /// 空なら `opening_area` を返す（全消費側はこのメソッドを経由すること）。
    pub fn total_opening_area(&self) -> f64 {
        if self.openings.is_empty() {
            self.opening_area.max(0.0)
        } else {
            WallOpening::total_area_mm2(&self.openings)
        }
    }

    /// 個別開口の (l0, h0) ペア列。個別開口が未入力（面積のみ）なら None。
    /// 面積ゼロの開口は除外する。
    pub fn opening_dims(&self) -> Option<Vec<(f64, f64)>> {
        Self::dims_of(&self.openings)
    }

    fn dims_of(openings: &[WallOpening]) -> Option<Vec<(f64, f64)>> {
        if openings.is_empty() {
            return None;
        }
        let dims: Vec<(f64, f64)> = openings
            .iter()
            .filter(|o| o.area() > 0.0)
            .map(|o| (o.width, o.height))
            .collect();
        if dims.is_empty() {
            None
        } else {
            Some(dims)
        }
    }
}

/// S 造部材の座屈長さと横補剛の検定用属性。
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SteelDesignAttr {
    pub elem: ElemId,
    /// 横座屈長さの直接入力 (始端, 中央, 終端) `[mm]`。鋼大梁の検定では使用しない。
    #[serde(default)]
    pub lb_direct: Option<(f64, f64, f64)>,
    /// 等間隔横補剛の本数。鋼大梁の検定では使用しない。
    #[serde(default)]
    pub lateral_brace_count: Option<u32>,
    /// 強軸まわり座屈長さの直接入力 lk_y `[mm]`（正の有限値。None は未指定）
    #[serde(default)]
    pub lk_y_direct: Option<f64>,
    /// 弱軸まわり座屈長さの直接入力 lk_z `[mm]`（正の有限値。None は未指定）
    #[serde(default)]
    pub lk_z_direct: Option<f64>,
    /// 一般H形鋼柱の両実材端支持と中間横補剛なしを確認したときの入力条件。
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub column_lateral_buckling_end_supports: Option<super::ColumnEndSupports>,
}

impl SteelDesignAttr {
    /// 座屈長さ・横補剛に関する指定がないかを返す。
    pub fn is_empty(&self) -> bool {
        self.lb_direct.is_none()
            && self.lateral_brace_count.is_none()
            && self.column_lateral_buckling_end_supports.is_none()
            && self.lk_y_direct.is_none()
            && self.lk_z_direct.is_none()
    }
}

/// 柱の座屈長さ `[mm]` を強軸、弱軸の順で返す。未指定軸には節点間距離の1.2倍を用いる。
pub fn column_buckling_lengths_mm(
    node_span_mm: f64,
    strong_mm: Option<f64>,
    weak_mm: Option<f64>,
) -> (f64, f64) {
    let default_mm = 1.2 * node_span_mm;
    (
        strong_mm.unwrap_or(default_mm),
        weak_mm.unwrap_or(default_mm),
    )
}

/// 制振ダンパーの種別（各制振部材の力学モデル）。
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub enum DamperKind {
    /// マクスウェル要素（バネ Kd と粘性ダッシュポットの直列。速度依存型）。
    #[default]
    Maxwell,
    /// 履歴型（弾塑性バイリニア）ダンパー。
    HystereticBilinear,
}

fn default_damper_qy() -> f64 {
    50_000.0
}
fn default_damper_k2_ratio() -> f64 {
    0.02
}

/// 制振ダンパー要素（`ElementKind::Damper`）の特性（各制振部材の力学モデル）。
///
/// - **マクスウェル（速度依存型）:** バネ剛性 `Kd` と粘性ダッシュポット
///   （力 `Fc=C0·sign(V)·|V|^α`）の直列。α=1 で線形粘性。`relief_velocity`
///   （リリーフ速度 Vr）を指定すると、Vr 超過域で減衰係数比 `c2_ratio` による
///   リリーフ特性（オイルダンパーのバイパス弁による頭打ち特性）を折れ線で
///   近似する（`element/src/springs/damper/maxwell.rs` 参照）。
/// - **履歴型バイリニア:** 初期軸剛性 `Kd`（=k1）、降伏軸力 `qy`、第2剛性比 `k2_ratio`
///   （k2=k2_ratio·k1）の弾塑性軸ばね（変位依存。静的・動的いずれでも作用）。
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct DamperProps {
    /// ダンパー種別。
    pub kind: DamperKind,
    /// バネ剛性 Kd [N/mm]（履歴型では初期軸剛性 k1）。
    pub kd: f64,
    /// 粘性係数 C0 [N·(s/mm)^α]（マクスウェルのみ）。
    pub c0: f64,
    /// 速度指数 α（1.0 で線形粘性。マクスウェルのみ）。
    pub alpha: f64,
    /// 降伏軸力 qy `[N]`（履歴型のみ）。
    #[serde(default = "default_damper_qy")]
    pub qy: f64,
    /// 第2剛性比 k2/k1（履歴型のみ）。
    #[serde(default = "default_damper_k2_ratio")]
    pub k2_ratio: f64,
    /// リリーフ速度 Vr [mm/s]（マクスウェルのみ）。
    /// `None`（既定）はリリーフ特性なし。
    #[serde(default)]
    pub relief_velocity: Option<f64>,
    /// リリーフ後の減衰係数比 C2/C1。`relief_velocity` が `Some` の場合のみ意味を持つ。
    #[serde(default)]
    pub c2_ratio: Option<f64>,
}

impl Default for DamperProps {
    fn default() -> Self {
        DamperProps {
            kind: DamperKind::Maxwell,
            kd: 100_000.0,
            c0: 1_000.0,
            alpha: 1.0,
            qy: default_damper_qy(),
            k2_ratio: default_damper_k2_ratio(),
            relief_velocity: None,
            c2_ratio: None,
        }
    }
}

/// 制振ダンパーの属性（要素 ID と特性の対、`Model::damper_attrs`）。
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct DamperAttr {
    pub elem: ElemId,
    pub props: DamperProps,
}

/// 名前付き制振ダンパー定義（`Model::damper_defs`）。
///
/// 「断面を選ぶように制振要素を選んで部材に割当てる」UX の土台となる、
/// 再利用可能なダンパー諸元のプリセット。`ElemId` への参照は持たず、
/// 部材への割当時は `props` の値をコピーして `Model::damper_attrs` へ入れる
/// 設計とする（`DamperAttr` 同様、割当は値のコピーであり参照ではない）。
/// そのため本定義を更新・削除しても、既に割り当て済みの部材（`damper_attrs`）は
/// 影響を受けない。
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct DamperDef {
    /// 定義名（製品名・型式等、利用者が識別するための表示名）。
    pub name: String,
    /// ダンパー特性。
    pub props: DamperProps,
}

/// 壁の芯々面積へ乗じる内法係数。寸法は境界辺順の柱梁の幅・せい `[mm]`。
/// 4節点以外は1、辺の断面が不明ならその辺の控除は0とする。
pub fn wall_clear_area_factor(pts: &[[f64; 3]], edge_dimensions: &[Option<[f64; 2]>; 4]) -> f64 {
    if pts.len() != 4 {
        return 1.0;
    }
    let n = 4usize;
    let mut l_len = 0.0;
    let mut l_cnt = 0u32;
    let mut h_len = 0.0;
    let mut h_cnt = 0u32;
    let mut l_deduct = 0.0;
    let mut h_deduct = 0.0;
    for i in 0..n {
        let (pa, pb) = (pts[i], pts[(i + 1) % n]);
        let dz = (pb[2] - pa[2]).abs();
        let dh = ((pb[0] - pa[0]).powi(2) + (pb[1] - pa[1]).powi(2)).sqrt();
        let len = (dz * dz + dh * dh).sqrt();
        if len <= 0.0 {
            continue;
        }
        if dz > dh {
            h_len += len;
            h_cnt += 1;
            if let Some([width, depth]) = edge_dimensions[i] {
                l_deduct += width.min(depth).max(0.0) / 2.0;
            }
        } else {
            l_len += len;
            l_cnt += 1;
            if let Some([_, depth]) = edge_dimensions[i] {
                h_deduct += depth.max(0.0) / 2.0;
            }
        }
    }
    if l_cnt == 0 || h_cnt == 0 {
        return 1.0;
    }
    let l = l_len / l_cnt as f64;
    let h = h_len / h_cnt as f64;
    if l <= 0.0 || h <= 0.0 {
        return 1.0;
    }
    let fl = ((l - l_deduct) / l).clamp(0.0, 1.0);
    let fh = ((h - h_deduct) / h).clamp(0.0, 1.0);
    (fl * fh).clamp(0.0, 1.0)
}

/// 壁エレメント（4 節点）の幾何。
///
/// 節点は入力順に依らず標高 z で下辺 2 節点・上辺 2 節点に分ける。上辺は
/// 下辺 a→b 軸への符号付き射影の小さい方を a として対応付ける。壁長 `lw` は上下辺長さの平均とする。
pub struct WallElementGeometry {
    /// 下辺の 2 節点（a→b）
    pub bottom: [NodeId; 2],
    /// 上辺の 2 節点（下辺 a に対応する側が先）
    pub top: [NodeId; 2],
    /// 下辺長さ
    pub lw_bottom: f64,
    /// 上辺長さ
    pub lw_top: f64,
    /// 壁長 lw = (下辺長 + 上辺長)/2（台形壁に対応）
    pub lw: f64,
    /// 壁高さ h（上下辺の中点間距離）
    pub h: f64,
    /// 下辺の軸方向単位ベクトル（a→b）
    pub ex_bottom: [f64; 3],
    /// 下辺中点
    pub bottom_center: [f64; 3],
    /// 上辺中点
    pub top_center: [f64; 3],
}

/// 壁エレメント（4 節点）の幾何を算定する（[`WallElementGeometry`]）。
///
/// 4 節点未満・節点参照が欠落・退化（辺長や高さが 0）の場合は `None`。
pub fn wall_element_geometry(data: &ElementData, model: &Model) -> Option<WallElementGeometry> {
    if data.nodes.len() < 4 {
        return None;
    }
    let ids: Vec<NodeId> = data.nodes.iter().take(4).copied().collect();
    let coords: Vec<[f64; 3]> = ids
        .iter()
        .map(|nid| model.nodes.get(nid.index()).map(|n| n.coord))
        .collect::<Option<Vec<_>>>()?;

    let mut order: Vec<usize> = (0..4).collect();
    order.sort_by(|&a, &b| coords[a][2].total_cmp(&coords[b][2]));
    let (b0, b1, t0, t1) = (order[0], order[1], order[2], order[3]);

    let (pa, pb) = (coords[b0], coords[b1]);
    let ex_bot = unit(sub(pb, pa))?;
    let (ta, tb) = {
        let d0 = dot(sub(coords[t0], pa), ex_bot);
        let d1 = dot(sub(coords[t1], pa), ex_bot);
        if d0 <= d1 {
            (t0, t1)
        } else {
            (t1, t0)
        }
    };

    let lw_bot = norm(sub(pb, pa));
    let lw_top = norm(sub(coords[tb], coords[ta]));
    let bc = crate::geom::vec3::midpoint(pa, pb);
    let tc = crate::geom::vec3::midpoint(coords[ta], coords[tb]);
    let h = norm(sub(tc, bc));
    if lw_bot <= 0.0 || lw_top <= 0.0 || h <= 0.0 {
        return None;
    }
    Some(WallElementGeometry {
        bottom: [ids[b0], ids[b1]],
        top: [ids[ta], ids[tb]],
        lw_bottom: lw_bot,
        lw_top,
        lw: 0.5 * (lw_bot + lw_top),
        h,
        ex_bottom: ex_bot,
        bottom_center: bc,
        top_center: tc,
    })
}
