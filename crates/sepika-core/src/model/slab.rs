//! 床板（スラブ）。
//!
//! 床領域（[`FloorRegion`]、[`super::region`]）は大梁の 1 スパン区画そのもので、
//! 版の仕様は持たない。版の仕様（厚さ・材料・仕上げ荷重・室用途）は本モジュールの
//! [`Slab`] が持つ。1 つの床領域は、床領域内が小梁でさらに細かい打設単位に
//! 分かれていれば複数の [`Slab`] を持ちうる（[`FloorRegion::slab_ids`]）。
//! 片持ちスラブ・バルコニー・出隅はどの床領域からも参照されない、独立した [`Slab`]
//! として存在する。
//!
//! - [`Slab`] — 床板本体（形状＋版仕様）。
//! - [`SlabShape`] — 床板の形（大梁または小梁で囲まれた領域 / 主架構に取り付く領域）。
//! - [`SlabPlate`] — 版の仕様（断面・仕上げ荷重・室用途・分配方法）。
//! - [`DistributionMethod`] — 床荷重の分配方法。
//! - [`AreaLoad`] — 面荷重。
//! - [`OneWayDir`] — 一方向スラブの伝達方向。
//! - [`LoadPurpose`] — 積載荷重の用途（床用／小梁用／大梁・柱・基礎用／地震力用。令85条1項）。
//! - [`SlabUsage`] — 室用途（令別表第1 の積載荷重プリセット）。

use super::*;

/// 片持ちスラブ先端辺の実長あたりの線荷重。強度は N/mm、方向は全体座標。
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct SlabTipLoad {
    pub case: crate::ids::LoadCaseId,
    pub intensity: f64,
    pub direction: TipLoadDirection,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum TipLoadDirection {
    PosX,
    NegX,
    PosY,
    NegY,
    PosZ,
    NegZ,
}

impl TipLoadDirection {
    pub fn vector(self) -> [f64; 3] {
        match self {
            Self::PosX => [1.0, 0.0, 0.0],
            Self::NegX => [-1.0, 0.0, 0.0],
            Self::PosY => [0.0, 1.0, 0.0],
            Self::NegY => [0.0, -1.0, 0.0],
            Self::PosZ => [0.0, 0.0, 1.0],
            Self::NegZ => [0.0, 0.0, -1.0],
        }
    }
}

/// 上端配筋の実配置。未対応の配筋・継手がある場合は配筋全体を未確認とする。
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct SlabTopReinforcement {
    /// 梁と一体打ちの床版区画に付ける打設区分。同じ区分は同一打設を表す。
    pub monolithic_pour: String,
    /// 直線で継手のない実筋の全長。同じ実筋は始点を含む床板1枚だけに登録する。
    pub straight_bars: Vec<SlabStraightBar>,
}

/// 両端が直線定着された、継手のない異形鉄筋。
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct SlabStraightBar {
    /// 両端の鉄筋中心の全体座標 [mm]。
    pub ends_mm: [[f64; 3]; 2],
    pub size: crate::section_shape::StandardRebar,
    /// 鉄筋の材種名。
    pub grade: String,
    /// QD1の降伏曲げに用いる降伏点 [N/mm²]。
    pub yield_strength_n_mm2: f64,
    /// 実降伏強度の上昇を考慮した付着照査用の確認済み応力度 [N/mm²]。未確認は None。
    #[serde(default)]
    pub bond_yield_strength_n_mm2: Option<f64>,
}

/// 床板の版（仕様）。
#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct SlabPlate {
    /// 上端実配筋。未確認の None と、配筋一覧が確認済みで空の Some を区別する。
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub top_reinforcement: Option<SlabTopReinforcement>,
    /// スラブ断面（符号・板厚・コンクリート材料）。
    ///
    /// **板厚と自重はこの断面から解決する**（[`Model::slab_plate_thickness`]・
    /// [`Model::slab_self_weight_intensity`]）。板厚を床板と断面の両方に持たせると
    /// 同じ数値の持ち主が 2 つになるため、床板側は断面を指すだけとする。
    ///
    /// `None` は未割当。板厚も自重も定まらないため、解析前チェックが止める
    /// （もっともらしい既定厚で補うと、床の自重が過小なまま長期応力が出る）。
    #[serde(default)]
    pub section: Option<crate::ids::SectionId>,
    /// 仕上げ等の面荷重。
    #[serde(default)]
    pub loads: Vec<AreaLoad>,
    /// 室用途（令別表第1）。`Some` のとき積載荷重（LL）を用途別に自動算定する。
    /// `None` は積載荷重を持たない（`loads` の固定荷重のみ）。
    #[serde(default)]
    pub usage: Option<SlabUsage>,
    /// 床荷重の分配方法。
    pub method: DistributionMethod,
    /// 一方向スラブの伝達方向。`None` は境界辺 0・2 が負担する既定。
    #[serde(default)]
    pub one_way: Option<OneWayDir>,
}

impl SlabPlate {
    /// 仕上げ等の面荷重強度 [N/mm²]（`loads` の合算）。**版自身の自重は含まない。**
    pub fn finish_intensity(&self) -> f64 {
        self.loads.iter().map(|l| l.value).sum()
    }

    /// 用途別の積載荷重（LL）の面荷重強度 [N/mm²]。`usage` 未設定なら 0。
    /// 床用・小梁用・大梁用・地震用の 4 区分を `purpose` で選ぶ。
    pub fn live_intensity(&self, purpose: LoadPurpose) -> f64 {
        self.usage.map(|u| u.live_load(purpose)).unwrap_or(0.0)
    }
}

/// 床板の形。
///
/// 囲まれた床板の境界は床板自身に持たず、[`Model::slab_assignment_region`] が返す
/// 床板割当領域から解決する（[`Slab::boundary_coords`] 等）。
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum SlabShape {
    /// 大梁または小梁で囲まれた領域（境界は床板割当領域が保持する）。
    Enclosed,
    /// 主架構に取り付く領域（片持ち・バルコニー・出隅）。
    Attached {
        /// 取付き先。荷重の出口は取付き先の種類ごとに決まる（[`RegionAnchor`] 参照）。
        anchor: RegionAnchor,
        /// 張り出し量 `[mm]`。意味は取付き先の種類で決まる（[`RegionAnchor`] 参照）。
        extent: [f64; 2],
    },
}

/// 床板。大梁または小梁で囲まれた版、または主架構に取り付く版
/// （片持ち・バルコニー・出隅）ごとに 1 つ。
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Slab {
    /// 床板 ID（`Model::slabs` の配列インデックスと一致すること）。
    pub id: SlabId,
    pub shape: SlabShape,
    pub plate: SlabPlate,
    /// 床上面の基準階。未入力は未解決。
    pub reference_story: Option<StoryId>,
    /// 階FLから床上面への鉛直差 `[mm]`。上向き正、未入力と0を区別する。
    pub vertical_eccentricity_mm: Option<f64>,
    #[serde(default)]
    pub tip_loads: Vec<SlabTipLoad>,
}

impl Slab {
    pub fn supports_tip_loads(&self) -> bool {
        matches!(
            self.shape,
            SlabShape::Attached {
                anchor: RegionAnchor::Line {
                    transfer: LoadTransfer::Anchor,
                    ..
                },
                ..
            }
        )
    }
    /// 取り付く床板か。
    pub fn is_attached(&self) -> bool {
        matches!(self.shape, SlabShape::Attached { .. })
    }

    /// 境界の節点列。**大梁または小梁で囲まれた床板のみ**（取り付く床板は
    /// 自由端に節点を持たないため `None`）。囲まれた床板は割当領域から解決する。
    pub fn boundary_nodes(&self, model: &Model) -> Option<Vec<NodeId>> {
        match self.shape {
            SlabShape::Enclosed => {
                let region = model.slab_assignment_region(self.id)?;
                model.floor_assignment_region_nodes(region.id)
            }
            SlabShape::Attached { .. } => None,
        }
    }

    /// 荷重伝達用の支持境界座標 `[mm]`。床上面とは区別し、支持参照を解決できなければ `None`。
    pub fn boundary_coords(&self, model: &Model) -> Option<Vec<[f64; 3]>> {
        match self.shape {
            SlabShape::Enclosed => {
                let region = model.slab_assignment_region(self.id)?;
                model.assignment_region_boundary_coords(&region.boundary)
            }
            SlabShape::Attached { .. } => {
                self.boundary_coords_with(model, |n| model.nodes.get(n.index()).map(|n| n.coord))
            }
        }
    }

    /// 支持節点座標を差し替えた支持境界 `[mm]`。床上面の表示には `surface_coords_with` を使う。
    /// 線取付きの重複端点は未変形時の頂点対応を保つ。支持参照を引けなければ `None`。
    pub fn boundary_coords_with(
        &self,
        model: &Model,
        coord_of: impl Fn(NodeId) -> Option<[f64; 3]>,
    ) -> Option<Vec<[f64; 3]>> {
        match &self.shape {
            SlabShape::Enclosed => {
                let nodes = self.boundary_nodes(model)?;
                nodes.iter().map(|n| coord_of(*n)).collect()
            }
            SlabShape::Attached { anchor, extent } => match anchor {
                RegionAnchor::Line { nodes, span, .. } => {
                    let boundary = |a: [f64; 3], b: [f64; 3]| {
                        let lerp = |t: f64| std::array::from_fn(|i| a[i] + (b[i] - a[i]) * t);
                        let p0: [f64; 3] = lerp(span[0].clamp(0.0, 1.0));
                        let p1: [f64; 3] = lerp(span[1].clamp(0.0, 1.0));
                        let (dx, dy) = (b[0] - a[0], b[1] - a[1]);
                        let len = (dx * dx + dy * dy).sqrt();
                        if len <= f64::EPSILON {
                            return None;
                        }
                        let n = [-dy / len, dx / len];
                        Some([
                            p0,
                            p1,
                            [p1[0] + n[0] * extent[1], p1[1] + n[1] * extent[1], p1[2]],
                            [p0[0] + n[0] * extent[0], p0[1] + n[1] * extent[0], p0[2]],
                        ])
                    };
                    let model_boundary = boundary(
                        model.nodes.get(nodes[0].index())?.coord,
                        model.nodes.get(nodes[1].index())?.coord,
                    )?;
                    let display_boundary = boundary(coord_of(nodes[0])?, coord_of(nodes[1])?)?;
                    let mut indices: Vec<_> = (0..4).collect();
                    indices.dedup_by(|a, b| {
                        crate::geom::vec3::dist(model_boundary[*a], model_boundary[*b])
                            <= crate::geom::vec3::ZERO_TOL
                    });
                    if indices.len() > 2
                        && crate::geom::vec3::dist(
                            model_boundary[indices[0]],
                            model_boundary[*indices.last()?],
                        ) <= crate::geom::vec3::ZERO_TOL
                    {
                        indices.pop();
                    }
                    Some(indices.into_iter().map(|i| display_boundary[i]).collect())
                }

                RegionAnchor::Point(nid) => {
                    let p = coord_of(*nid)?;
                    Some(vec![
                        p,
                        [p[0] + extent[0], p[1], p[2]],
                        [p[0] + extent[0], p[1] + extent[1], p[2]],
                        [p[0], p[1] + extent[1], p[2]],
                    ])
                }
                RegionAnchor::FloorRegion { .. } => None,
            },
        }
    }

    /// 境界の辺 `k` の両端節点。荷重分配の結果（`LoadTarget::Edge`）を主架構の梁へ
    /// 結びつけるために使う。
    ///
    /// 大梁または小梁で囲まれた床板は割当領域境界の頂点 `k`→`k+1`、
    /// 取り付く床板（線）は辺 0 が取付き線そのもの（それ以外の辺は自由端なので `None`）。
    /// 取り付く床板（点）は辺を持たない。
    pub fn edge_nodes(&self, model: &Model, k: usize) -> Option<[NodeId; 2]> {
        match &self.shape {
            SlabShape::Enclosed => {
                let nodes = self.boundary_nodes(model)?;
                let n = nodes.len();
                (n >= 3 && k < n).then(|| [nodes[k], nodes[(k + 1) % n]])
            }
            SlabShape::Attached { anchor, .. } => match anchor {
                RegionAnchor::Line { nodes, .. } if k == 0 => Some(*nodes),
                RegionAnchor::Line { .. } | RegionAnchor::Point(_) => None,
                RegionAnchor::FloorRegion { .. } => None,
            },
        }
    }

    /// 床板を代表する節点。大梁または小梁で囲まれた床板は境界の先頭、
    /// 取り付く床板は取付き先の節点。
    pub fn reference_node(&self, model: &Model) -> Option<NodeId> {
        match &self.shape {
            SlabShape::Enclosed => self.boundary_nodes(model)?.first().copied(),
            SlabShape::Attached { anchor, .. } => match anchor {
                RegionAnchor::Line { nodes, .. } => Some(nodes[0]),
                RegionAnchor::Point(n) => Some(*n),
                RegionAnchor::FloorRegion { .. } => None,
            },
        }
    }

    /// 支持境界の平均Z `[mm]`。床上面Zとは区別し、境界を引けなければ `None`。
    pub fn level(&self, model: &Model) -> Option<f64> {
        let coords = self.boundary_coords(model)?;
        if coords.is_empty() {
            return None;
        }
        Some(coords.iter().map(|c| c[2]).sum::<f64>() / coords.len() as f64)
    }

    /// 分配方法。
    pub fn method(&self) -> DistributionMethod {
        self.plate.method
    }

    /// 一方向スラブの伝達方向。
    pub fn one_way(&self) -> Option<OneWayDir> {
        self.plate.one_way
    }

    /// 用途別の積載荷重（LL）の面荷重強度 [N/mm²]。用途未設定は 0。
    /// 床用・小梁用・大梁用・地震用の 4 区分を `purpose` で選ぶ。
    pub fn live_intensity(&self, purpose: LoadPurpose) -> f64 {
        self.plate.live_intensity(purpose)
    }

    /// 版の断面（未割当は `None`）。
    pub fn section(&self) -> Option<crate::ids::SectionId> {
        self.plate.section
    }

    /// 室用途（未設定は `None`）。
    pub fn usage(&self) -> Option<SlabUsage> {
        self.plate.usage
    }

    /// 取り付く床板の設計スパン `[mm]`（張り出し量の絶対値の大きい方）。
    /// 大梁または小梁で囲まれた床板、値が非有限、または 0 以下のときは `None`。
    pub fn attached_design_span(&self) -> Option<f64> {
        match &self.shape {
            SlabShape::Enclosed => None,
            SlabShape::Attached { extent, .. } => {
                let span = extent[0].abs().max(extent[1].abs());
                (span.is_finite() && span > 0.0).then_some(span)
            }
        }
    }
}

/// 境界辺から二次部材の支持部材を選ぶときの期待種別。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum BoundarySecondaryKind {
    /// 床領域の境界辺。両端支持の小梁（[`Model::beams`]）だけを選ぶ。
    Beam,
    /// 壁領域の境界辺。両端支持の間柱（[`Model::posts`]）だけを選ぶ。
    Post,
}

impl Model {
    /// 厚さを持つ床板が部材の両端に対応するかを返す。
    pub fn beam_has_attached_slab(&self, elem: &super::ElementData) -> bool {
        if elem.nodes.len() < 2 || (self.floor_regions.is_empty() && self.slabs.is_empty()) {
            return false;
        }
        let n0 = elem.nodes[0];
        let n1 = elem.nodes[elem.nodes.len() - 1];

        let mut referenced = std::collections::HashSet::new();
        for region in &self.floor_regions {
            referenced.extend(region.slab_ids.iter().copied());
            let has_thickness = region
                .slab_ids
                .iter()
                .filter_map(|&id| self.slab(id))
                .any(|s| self.slab_plate_thickness(s).is_some());
            if has_thickness && region.boundary.contains(&n0) && region.boundary.contains(&n1) {
                return true;
            }
        }
        self.slabs.iter().any(|s| {
            if referenced.contains(&s.id) || self.slab_plate_thickness(s).is_none() {
                return false;
            }
            if let Some(b) = s.boundary_nodes(self) {
                b.contains(&n0) && b.contains(&n1)
            } else if let Some([a, b]) = s.edge_nodes(self, 0) {
                (a == n0 && b == n1) || (a == n1 && b == n0)
            } else {
                false
            }
        })
    }

    /// 床板 ID から床板を引く。存在しなければ `None`。
    pub fn slab(&self, id: SlabId) -> Option<&Slab> {
        match self.slabs.get(id.index()) {
            Some(s) if s.id == id => Some(s),
            _ => self.slabs.iter().find(|s| s.id == id),
        }
    }

    /// 床板の版へ割り当てた断面。未割当・ダングリングは `None`。
    pub fn slab_section(&self, slab: &Slab) -> Option<&Section> {
        slab.section()
            .and_then(|sid| self.sections.get(sid.index()))
    }

    /// 版の板厚 `[mm]`。断面の [`Section::thickness`] をそのまま返す。
    ///
    /// 断面が未割当、または断面が板厚を持たない（板状でない形状を割り当てた）場合は `None`。
    /// **建物一律の [`Model::slab_thickness`] へは退かない**。あちらは「剛性計算に見込む
    /// スラブ厚」であり、既定の 0 は「スラブ協力幅による梁剛性増大を見込まない」を意味する
    /// 別概念のためである。
    pub fn slab_plate_thickness(&self, slab: &Slab) -> Option<f64> {
        self.slab_section(slab)
            .and_then(|s| s.thickness)
            .filter(|t| *t > 0.0)
    }

    /// 床板の主材料。断面未割当・材料未割当は `None`。
    /// 対応する材料を解決できなければ `None`。
    pub fn slab_plate_material(&self, slab: &Slab) -> Option<&Material> {
        self.slab_section(slab)
            .and_then(|s| s.material)
            .and_then(|id| self.materials.get(id.index()))
    }

    /// 版の自重の面荷重強度 `[N/mm²]`（板厚 × 主材料の設計単位体積重量）。
    /// 板厚または主材料を解決できなければ `None`。
    pub fn slab_self_weight_intensity(&self, slab: &Slab) -> Option<f64> {
        let t = self.slab_plate_thickness(slab)?;
        let mat = self.slab_plate_material(slab)?;
        Some(t * mat.design_unit_weight_n_per_mm3())
    }

    /// 床板本体の物理質量相当面荷重 [N/mm²]。仕上げ・積載・先端荷重は含まない。
    /// 版の断面・材料を解決できない、板厚が非有限・非正、密度が非有限・負ならエラー。
    pub fn slab_physical_self_weight_intensity(&self, slab: &Slab) -> Result<f64, String> {
        let thickness_mm = self
            .slab_plate_thickness(slab)
            .filter(|t| t.is_finite())
            .ok_or_else(|| {
                format!(
                    "床板 {}: 断面の板厚が未解決、非有限または非正です",
                    slab.id.0
                )
            })?;
        let material = self
            .slab_plate_material(slab)
            .ok_or_else(|| format!("床板 {}: 物理自重の材料を解決できません", slab.id.0))?;
        let density_t_per_mm3 = material.density;
        if !density_t_per_mm3.is_finite() || density_t_per_mm3 < 0.0 {
            return Err(format!(
                "材料 {}、床板 {}: 物理密度が非有限または負です（入力ρ={} t/mm³）",
                material.id.0, slab.id.0, density_t_per_mm3
            ));
        }
        let weight_n_per_mm2 = thickness_mm * density_t_per_mm3 * crate::units::GRAVITY_MM_S2;
        if !weight_n_per_mm2.is_finite() {
            return Err(format!("床板 {}: 物理自重の面荷重が非有限です", slab.id.0));
        }
        Ok(weight_n_per_mm2)
    }

    /// 床板の設計自重の参照と密度を検査し、床板 ID と計算目的付きで拒否する。
    pub fn validate_slab_design_self_weight(
        &self,
        slab: &Slab,
        purpose: &str,
    ) -> Result<(), String> {
        if self.slab_section(slab).is_none() {
            return Err(format!(
                "床板 {}: 断面が未割当です。板厚が定まらないと自重が算定できません。",
                slab.id.0
            ));
        }
        let material = self
            .slab_plate_material(slab)
            .filter(|_| self.slab_plate_thickness(slab).is_some())
            .ok_or_else(|| {
                format!(
                    "床板 {}: 断面の材料または板厚が定まりません。自重が算定できません。",
                    slab.id.0
                )
            })?;
        material.validate_design_self_weight(&format!("床板 {}", slab.id.0), purpose)
    }

    /// 固定荷重（DL）の面荷重強度 [N/mm²]（版の自重 ＋ 仕上げ等）。
    ///
    /// 自重が算定できない版（断面・主材料が未割当）は仕上げ分だけを返す。
    /// 解析前チェックがこの状態を止めるため、ここでは既定厚で補わない。
    pub fn slab_dead_intensity(&self, slab: &Slab) -> f64 {
        self.slab_self_weight_intensity(slab).unwrap_or(0.0) + slab.plate.finish_intensity()
    }

    /// 用途に応じた合成面荷重強度 [N/mm²]（固定 DL ＋ 積載 LL(purpose)）。
    /// 床スラブは `Floor`、小梁は `Beam`、長期骨組は `Frame`、地震用重量は `Seismic`。
    pub fn slab_intensity(&self, slab: &Slab, purpose: LoadPurpose) -> f64 {
        self.slab_dead_intensity(slab) + slab.plate.live_intensity(purpose)
    }

    /// 境界節点で囲まれた床板を 1 枚追加し、境界辺を支持部材とする床板割当領域へ割り当てる。
    ///
    /// 同じ境界でまだ版が割り当たっていない（未設定または版なし）床板割当領域が既にあれば
    /// それを再利用し、境界が重複する領域を増やさない。一致が無ければ境界辺ごとに、
    /// 既存の 2 節点梁または既存の二次部材を支持部材として使い、
    /// どちらも無ければ 2 節点梁を追加して新しい領域を作る。テスト・フィクスチャで
    /// 支持部材を明示せずに囲まれた床板を作るための補助。
    pub fn add_enclosed_slab_from_nodes(
        &mut self,
        boundary: &[NodeId],
        plate: SlabPlate,
    ) -> SlabId {
        assert!(boundary.len() >= 3, "境界は 3 節点以上");
        if let Some(id) = self.assign_enclosed_slab_to_matching_region(boundary, plate.clone()) {
            return id;
        }
        let mut support_boundary = Vec::with_capacity(boundary.len());
        for i in 0..boundary.len() {
            let a = boundary[i];
            let b = boundary[(i + 1) % boundary.len()];
            let support = self.resolve_boundary_support(a, b, BoundarySecondaryKind::Beam);
            let span = match self.support_member_nodes(support) {
                Some([n0, n1]) if n0 == b && n1 == a => [1.0, 0.0],
                _ => [0.0, 1.0],
            };
            support_boundary.push(SupportBoundary { support, span });
        }
        let slab_id = SlabId(self.slabs.len() as u32);
        self.slabs.push(Slab {
            id: slab_id,
            shape: SlabShape::Enclosed,
            plate,
            reference_story: None,
            vertical_eccentricity_mm: None,
            tip_loads: Vec::new(),
        });
        let region_id = FloorPlateAssignmentRegionId(self.floor_assignment_regions.next_free_id());
        self.floor_assignment_regions
            .regions
            .push(FloorPlateAssignmentRegion {
                id: region_id,
                boundary: support_boundary,
                assignment: PlateAssignment::Plate(slab_id),
            });
        slab_id
    }

    /// 境界節点に一致する、まだ版が割り当たっていない（未設定または版なし）床板割当領域へ
    /// 床板を割り当てる。一致が無ければ `None`。
    ///
    /// 版なし（利用者が明示的に版を置かないと決めた状態）の領域も対象に含めるのは、
    /// 同じ境界の領域が既にあるのに新しい領域を追加すると境界が重複して `validate` に
    /// 落ちるためである。小梁などで分割済みの割当領域へ床板を作るテスト・フィクスチャ用の補助。
    pub fn assign_enclosed_slab_to_matching_region(
        &mut self,
        boundary: &[NodeId],
        plate: SlabPlate,
    ) -> Option<SlabId> {
        let mut key: Vec<u32> = boundary.iter().map(|n| n.0).collect();
        key.sort_unstable();
        let region_id = self
            .floor_assignment_regions
            .regions
            .iter()
            .find(|region| {
                region.assignment.plate().is_none()
                    && self
                        .floor_assignment_region_nodes(region.id)
                        .is_some_and(|nodes| {
                            let mut k: Vec<u32> = nodes.iter().map(|n| n.0).collect();
                            k.sort_unstable();
                            k == key
                        })
            })
            .map(|region| region.id)?;
        let slab_id = SlabId(self.slabs.len() as u32);
        self.slabs.push(Slab {
            id: slab_id,
            shape: SlabShape::Enclosed,
            plate,
            reference_story: None,
            vertical_eccentricity_mm: None,
            tip_loads: Vec::new(),
        });
        self.floor_assignment_regions
            .get_mut(region_id)
            .expect("直前に確保した割当領域")
            .assignment = PlateAssignment::Plate(slab_id);
        Some(slab_id)
    }

    /// 境界辺の両端節点に対応する支持部材を返す。既存の梁 → 既存の二次部材 →
    /// 2 節点梁の新設、の順に解決する。二次部材は `kind` の種別かつ両端支持
    /// [`SecondaryMemberEnds::Supported`] のものだけを支持部材にし、荷重の伝達経路を
    /// 持たない `Detached` と片持ちの `Cantilever` は支持部材にしない。
    pub(crate) fn resolve_boundary_support(
        &mut self,
        a: NodeId,
        b: NodeId,
        kind: BoundarySecondaryKind,
    ) -> SupportMemberId {
        let same_pair = |nodes: &[NodeId]| {
            nodes.len() == 2
                && ((nodes[0] == a && nodes[1] == b) || (nodes[0] == b && nodes[1] == a))
        };
        if let Some(e) = self
            .elements
            .iter()
            .find(|e| e.kind == ElementKind::Beam && same_pair(&e.nodes))
        {
            return SupportMemberId::Primary(e.id);
        }
        let tol = crate::geom::MEMBER_AXIS_TOL_MM;
        let secondary = match (self.node(a).map(|n| n.coord), self.node(b).map(|n| n.coord)) {
            (Some(ca), Some(cb)) => {
                let near = |p: [f64; 3], q: [f64; 3]| crate::geom::vec3::dist(p, q) <= tol;
                let supported_near = |m: &SecondaryMember| {
                    matches!(m.ends, SecondaryMemberEnds::Supported(_))
                        && self.secondary_member_end_points(m).is_some_and(|(p0, p1)| {
                            (near(p0, ca) && near(p1, cb)) || (near(p0, cb) && near(p1, ca))
                        })
                };
                match kind {
                    BoundarySecondaryKind::Beam => self.beams().find(|m| supported_near(m)),
                    BoundarySecondaryKind::Post => {
                        self.posts().chain(self.beams()).find(|m| supported_near(m))
                    }
                }
                .map(|m| m.id)
            }
            _ => None,
        };
        if let Some(id) = secondary {
            return SupportMemberId::Secondary(id);
        }
        SupportMemberId::Primary(self.push_boundary_beam(a, b))
    }

    /// 境界辺の支持部材が無いときに 2 節点梁を新設して返す。
    fn push_boundary_beam(&mut self, a: NodeId, b: NodeId) -> ElemId {
        let id = ElemId(
            self.elements
                .iter()
                .map(|e| e.id.0)
                .max()
                .map_or(0, |m| m + 1),
        );
        self.elements.push(ElementData {
            id,
            kind: ElementKind::Beam,
            nodes: [a, b].into_iter().collect(),
            section: None,
            local_axis: LocalAxis {
                ref_vector: [0.0, 0.0, 1.0],
            },
            end_cond: [EndCondition::Fixed, EndCondition::Fixed],
            force_regime: ForceRegime::default(),
            rigid_zone: Default::default(),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            plastic_zone: None,
            spring: None,
        });
        id
    }
}

/// 床荷重の分配方法。既定は三角形・台形分配。
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum DistributionMethod {
    #[default]
    TriTrapezoid,
    OneWay,
    TributaryArea,
}

/// 積載荷重の用途（令85条1項・令別表第1）。`Floor`（床用）と `Beam`（小梁用）は (い) 欄「床の構造計算を
/// する場合」に、`Frame`（大梁・柱・基礎用）は (ろ) 欄、`Seismic`（地震力用）は (は) 欄に対応する。床スラブ
/// 検定・小梁検定・長期骨組解析・地震用重量の算定に用い、官庁営繕「建築構造設計基準」等は (い) 欄を「床版又は小梁計算用」と整理する。
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum LoadPurpose {
    Floor,
    Beam,
    Frame,
    Seismic,
}

/// 室の用途（積載荷重プリセット）。`live_load` で用途別の積載荷重 [N/mm²] を返す。
/// `Custom` は 4 区分（床用／小梁用／大梁・柱・基礎用／地震力用）を直接持つ（内部単位 N/mm²）。
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum SlabUsage {
    /// 住宅の居室、住宅以外の建築物における寝室又は病室。
    Residential,
    /// 事務室、会議室及び食堂。
    Office,
    /// 研究室（値は事務室に同じ。実況に応じて算定する）。
    ResearchRoom,
    /// 教室。
    Classroom,
    /// 百貨店又は店舗の売場。
    Store,
    /// 劇場・映画館等の客席又は集会室（固定席の場合）。
    AssemblyFixed,
    /// 同上（その他の場合）。
    AssemblyOther,
    /// 廊下・玄関・階段（劇場・集会場・売場等に連絡するもの）。
    Corridor,
    /// 法務局登記書庫（法務省型鋼製書架 W型8段6連を配置した場合）。
    RegistryArchive,
    /// 一般書庫、倉庫等（通常の階高の室に満載の書架を配置した場合）。
    GeneralArchive,
    /// 移動書架を設置する書庫、電算室の空調機室、用具庫等（一般書庫の1.5倍程度）。
    MobileArchive,
    /// 一般実験室（化学系）。
    LabChemistry,
    /// 一般実験室（物理系）。
    LabPhysics,
    /// 電算室（床版・小梁計算用は電算室用既製床の耐荷重、他は令85条の店舗の売場を準用）。
    ComputerRoom,
    /// 機械室（床版・小梁計算用は機械の平均的な重量、他は令85条の店舗の売場を準用）。
    MachineRoom,
    /// 体育館、武道場等（令85条の劇場等〔その他〕を準用）。
    Gymnasium,
    /// 自動車車庫及び自動車通路。
    Garage,
    /// 片持形式のバルコニー、庇等（令85条のバルコニーを準用）。
    Balcony,
    /// 屋上広場（常時人が使用する場合。学校・百貨店の類を除く）。
    RoofResidential,
    /// 屋上広場（常時人が使用する場合。学校・百貨店の類）。
    RoofStore,
    /// 屋上（通常人が使用しない場合）。
    RoofUnused,
    /// 屋上（鉄骨造体育館、武道場等）。短期荷重として扱い、床版・小梁計算用のみ
    /// 作業荷重を見込む。大梁・柱・基礎計算用および地震力計算用は 0。
    RoofSteelGym,
    /// 任意入力（床用／小梁用／大梁・柱・基礎用／地震力用、いずれも N/mm²）。
    Custom {
        floor: f64,
        beam: f64,
        frame: f64,
        seismic: f64,
    },
}

impl SlabUsage {
    /// 用途別の積載荷重 [N/mm²]。任意入力以外では床用と小梁用は同じ値を返す。
    pub fn live_load(self, purpose: LoadPurpose) -> f64 {
        let (floor, frame, seismic) = match self {
            SlabUsage::Residential => (1800.0, 1300.0, 600.0),
            SlabUsage::Office => (2900.0, 1800.0, 800.0),
            SlabUsage::ResearchRoom => (2900.0, 1800.0, 800.0),
            SlabUsage::Classroom => (2300.0, 2100.0, 1100.0),
            SlabUsage::Store => (2900.0, 2400.0, 1300.0),
            SlabUsage::AssemblyFixed => (2900.0, 2600.0, 1600.0),
            SlabUsage::AssemblyOther => (3500.0, 3200.0, 2100.0),
            SlabUsage::Corridor => (3500.0, 3200.0, 2100.0),
            SlabUsage::RegistryArchive => (5900.0, 4900.0, 3900.0),
            SlabUsage::GeneralArchive => (7800.0, 6900.0, 4900.0),
            SlabUsage::MobileArchive => (11800.0, 10300.0, 7400.0),
            SlabUsage::LabChemistry => (3900.0, 2400.0, 1600.0),
            SlabUsage::LabPhysics => (4900.0, 3900.0, 2500.0),
            SlabUsage::ComputerRoom => (4900.0, 2400.0, 1300.0),
            SlabUsage::MachineRoom => (4900.0, 2400.0, 1300.0),
            SlabUsage::Gymnasium => (3500.0, 3200.0, 2100.0),
            SlabUsage::Garage => (5400.0, 3900.0, 2000.0),
            SlabUsage::Balcony => (1800.0, 1300.0, 600.0),
            SlabUsage::RoofResidential => (1800.0, 1300.0, 600.0),
            SlabUsage::RoofStore => (2900.0, 2400.0, 1300.0),
            SlabUsage::RoofUnused => (980.0, 600.0, 400.0),
            SlabUsage::RoofSteelGym => (980.0, 0.0, 0.0),
            SlabUsage::Custom {
                floor,
                beam,
                frame,
                seismic,
            } => {
                return match purpose {
                    LoadPurpose::Floor => floor,
                    LoadPurpose::Beam => beam,
                    LoadPurpose::Frame => frame,
                    LoadPurpose::Seismic => seismic,
                };
            }
        };
        let v_n_per_m2 = match purpose {
            LoadPurpose::Floor | LoadPurpose::Beam => floor,
            LoadPurpose::Frame => frame,
            LoadPurpose::Seismic => seismic,
        };
        v_n_per_m2 * 1e-6
    }
}

#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct AreaLoad {
    pub kind: String,
    pub value: f64,
}

/// 一方向スラブの荷重伝達方向（床ごとに指定。床荷重の分配における伝達方向〔X〕〔Y〕）。
/// `Short` は矩形床の短辺方向へ伝達し、X・Y スパンが同じ場合は入力不備とする。
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum OneWayDir {
    X,
    Y,
    Short,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_usage_table_values_n_per_mm2() {
        // 令別表第1: 事務室 = 床用 2900 / 大梁用 1800 / 地震用 800 [N/m²]。
        // 令85条1項の (い) 欄は「床の構造計算をする場合」で床版と小梁を分けないため、小梁用は床用と同じ値。
        let o = SlabUsage::Office;
        for (purpose, expected_n_per_mm2) in [
            (LoadPurpose::Floor, 2.9e-3),
            (LoadPurpose::Beam, 2.9e-3),
            (LoadPurpose::Frame, 1.8e-3),
            (LoadPurpose::Seismic, 0.8e-3),
        ] {
            assert!((o.live_load(purpose) - expected_n_per_mm2).abs() < 1e-16);
        }
        assert_eq!(
            o.live_load(LoadPurpose::Beam),
            o.live_load(LoadPurpose::Floor)
        );
        let r = SlabUsage::Residential;
        assert!((r.live_load(LoadPurpose::Floor) - 1800e-6).abs() < 1e-12);
        assert_eq!(
            r.live_load(LoadPurpose::Beam),
            r.live_load(LoadPurpose::Floor)
        );
        assert!((r.live_load(LoadPurpose::Frame) - 1300e-6).abs() < 1e-12);
        assert!((r.live_load(LoadPurpose::Seismic) - 600e-6).abs() < 1e-12);
        // 国交省営繕基準（令和3年度版）で追加した室用途の値（[N/m²]）。
        let cases: &[(SlabUsage, f64, f64, f64)] = &[
            (SlabUsage::ResearchRoom, 2900.0, 1800.0, 800.0),
            (SlabUsage::RegistryArchive, 5900.0, 4900.0, 3900.0),
            (SlabUsage::GeneralArchive, 7800.0, 6900.0, 4900.0),
            (SlabUsage::MobileArchive, 11800.0, 10300.0, 7400.0),
            (SlabUsage::LabChemistry, 3900.0, 2400.0, 1600.0),
            (SlabUsage::LabPhysics, 4900.0, 3900.0, 2500.0),
            (SlabUsage::ComputerRoom, 4900.0, 2400.0, 1300.0),
            (SlabUsage::MachineRoom, 4900.0, 2400.0, 1300.0),
            (SlabUsage::Gymnasium, 3500.0, 3200.0, 2100.0),
            (SlabUsage::Balcony, 1800.0, 1300.0, 600.0),
            (SlabUsage::RoofUnused, 980.0, 600.0, 400.0),
            (SlabUsage::RoofSteelGym, 980.0, 0.0, 0.0),
        ];
        for &(u, floor, frame, seismic) in cases {
            assert!((u.live_load(LoadPurpose::Floor) - floor * 1e-6).abs() < 1e-12);
            assert_eq!(
                u.live_load(LoadPurpose::Beam),
                u.live_load(LoadPurpose::Floor)
            );
            assert!((u.live_load(LoadPurpose::Frame) - frame * 1e-6).abs() < 1e-12);
            assert!((u.live_load(LoadPurpose::Seismic) - seismic * 1e-6).abs() < 1e-12);
        }

        for u in [
            SlabUsage::Residential,
            SlabUsage::Office,
            SlabUsage::ResearchRoom,
            SlabUsage::Classroom,
            SlabUsage::Store,
            SlabUsage::AssemblyFixed,
            SlabUsage::AssemblyOther,
            SlabUsage::Corridor,
            SlabUsage::RegistryArchive,
            SlabUsage::GeneralArchive,
            SlabUsage::MobileArchive,
            SlabUsage::LabChemistry,
            SlabUsage::LabPhysics,
            SlabUsage::ComputerRoom,
            SlabUsage::MachineRoom,
            SlabUsage::Gymnasium,
            SlabUsage::Garage,
            SlabUsage::Balcony,
            SlabUsage::RoofResidential,
            SlabUsage::RoofStore,
            SlabUsage::RoofUnused,
            SlabUsage::RoofSteelGym,
        ] {
            let f = u.live_load(LoadPurpose::Floor);
            let j = u.live_load(LoadPurpose::Beam);
            let g = u.live_load(LoadPurpose::Frame);
            let s = u.live_load(LoadPurpose::Seismic);
            assert!(
                f == j && f >= g && g >= s,
                "床用=小梁用≥大梁用≥地震用: {u:?}"
            );
        }
    }

    #[test]
    fn test_usage_custom_is_internal_units() {
        let c = SlabUsage::Custom {
            floor: 3.0e-3,
            beam: 2.5e-3,
            frame: 2.0e-3,
            seismic: 1.0e-3,
        };
        let c: SlabUsage = rmp_serde::from_slice(&rmp_serde::to_vec_named(&c).unwrap()).unwrap();
        assert_eq!(c.live_load(LoadPurpose::Floor), 3.0e-3);
        assert_eq!(c.live_load(LoadPurpose::Beam), 2.5e-3);
        assert_eq!(c.live_load(LoadPurpose::Frame), 2.0e-3);
        assert_eq!(c.live_load(LoadPurpose::Seismic), 1.0e-3);
    }

    /// 任意入力の 4 値が、合成面荷重（固定 DL ＋ 積載 LL）として用途別に使い分けられる。
    /// 固定 DL は仕上げ荷重 5.0 kN/m² のみ（断面未割当なので自重は 0）。
    #[test]
    fn test_slab_intensity_uses_purpose_specific_live_load() {
        let model = Model::default();
        let slab = Slab {
            id: crate::ids::SlabId(0),
            shape: SlabShape::Enclosed,
            plate: SlabPlate {
                top_reinforcement: None,
                section: None,
                loads: vec![AreaLoad {
                    kind: "DL".into(),
                    value: 5.0e-3,
                }],
                usage: Some(SlabUsage::Custom {
                    floor: 3.0e-3,
                    beam: 2.5e-3,
                    frame: 1.8e-3,
                    seismic: 0.8e-3,
                }),
                method: DistributionMethod::default(),
                one_way: None,
            },
            reference_story: None,
            vertical_eccentricity_mm: None,
            tip_loads: Vec::new(),
        };
        assert!((model.slab_intensity(&slab, LoadPurpose::Floor) - 8.0e-3).abs() < 1e-12);
        assert!((model.slab_intensity(&slab, LoadPurpose::Beam) - 7.5e-3).abs() < 1e-12);
        assert!((model.slab_intensity(&slab, LoadPurpose::Frame) - 6.8e-3).abs() < 1e-12);
        assert!((model.slab_intensity(&slab, LoadPurpose::Seismic) - 5.8e-3).abs() < 1e-12);
    }
}
