//! 壁版の仕様と割当領域による境界。

use super::*;

/// 壁版割当領域に割り当てる壁版。
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(deny_unknown_fields)]
pub struct WallPlate {
    /// 境界辺順の自重負担率。空は支持先未指定。指定時は非負・有限で総和 1。
    #[serde(default)]
    pub self_weight_shares: Vec<f64>,
    /// 壁版 ID（`Model::wall_plates` の配列インデックスと一致すること）。
    pub id: WallPlateId,
    /// 断面（板厚・材料・開口低減の解決元）。`None` は未割当（自重 0。解析前
    /// チェックが止める。モジュール doc 参照）。
    #[serde(default)]
    pub section: Option<SectionId>,
    /// 開口面積の合計 `[mm²]`（[`super::WallAttr::opening_area`] の後継）。
    /// `openings`（個別開口）が非空の場合はそちらの面積和を優先し、本フィールドは
    /// 無視される（[`WallPlate::total_opening_area`] 参照）。
    #[serde(default)]
    pub opening_area: f64,
    /// 開口部（サッシ等）の重量 `[N]`（[`super::WallAttr::opening_weight`] の後継）。
    /// 開口面積控除後の自重に加算する。
    #[serde(default)]
    pub opening_weight: f64,
    /// 個別開口の寸法リスト（[`super::WallOpening`]）。自重控除・開口周比・
    /// 耐震壁検定の開口供給に使う。壁エレメントを生成しない壁版でも、
    /// 自重控除には意味を持つため共通で持たせる。非空の場合は面積評価を
    /// 優先する（`opening_area` へのフォールバック規約は `WallAttr` と同じ）。
    #[serde(default)]
    pub openings: Vec<WallOpening>,
    /// 仕上げ・増打ち等の面荷重（[`super::AreaLoad`]）。**版自身の躯体自重は
    /// 含まない**（躯体は `section` から求める）。モジュール doc 参照。
    #[serde(default)]
    pub loads: Vec<AreaLoad>,
    /// 耐震スリット（辺ごとの縁切り）。[`WallSlit`] 参照。
    #[serde(default)]
    pub slit: WallSlit,
    /// DLの梁支持方式。任意辺負担率との同時指定は不可。
    #[serde(default)]
    pub dl_support: Option<WallDlSupport>,
}

/// 壁版の4辺の縁切り。切れた辺へ剛性・自重を伝えない。
/// 4節点の囲まれた壁版に適用し、いずれかの辺が切れていれば耐震壁にしない。
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct WallSlit {
    /// 柱際（左右の鉛直辺）。添字は [`WallPlate::column_face_nodes`] が返す
    /// 2 節点に対応する。
    #[serde(default)]
    pub column_face: [bool; 2],
    /// 梁際（0: 下辺、1: 上辺）。
    #[serde(default)]
    pub beam_face: [bool; 2],
}

impl WallSlit {
    /// いずれかの辺が切れているか。耐震壁の成立判定に用いる。
    pub fn any(&self) -> bool {
        self.column_face
            .iter()
            .chain(self.beam_face.iter())
            .any(|&s| s)
    }

    /// 上下の梁際がともに切れているか。
    pub fn both_beam_faces(&self) -> bool {
        self.beam_face[0] && self.beam_face[1]
    }
}

impl WallPlate {
    /// 要素にならない囲まれた壁版の自重負担率が指定済みかつ妥当か。
    ///
    /// 負担率の要素数は、支持先の解決に使う壁版割当領域の境界辺数と一致していればよい
    /// （境界の頂点にモデル節点が無い場合も、支持部材は割当領域から引けるため）。
    pub fn has_valid_self_weight_shares(&self, model: &Model) -> bool {
        let boundary_len = model
            .wall_plate_assignment_region(self.id)
            .map(|region| region.boundary.len());
        boundary_len.is_some_and(|len| {
            len >= 3
                && self.self_weight_shares.len() == len
                && self
                    .self_weight_shares
                    .iter()
                    .all(|r| r.is_finite() && *r >= 0.0)
                && (self.self_weight_shares.iter().sum::<f64>() - 1.0).abs() <= 1e-9
        })
    }

    /// 柱・梁で囲まれた壁版（`Enclosed`）の境界が、壁エレメントを組み立てられる形か。
    /// 割当領域から解決した境界がちょうど4節点のときだけ `true`。
    ///
    /// 5節点以上や3節点以下は要素を生成しない。壁エレメントは下辺2節点・
    /// 上辺2節点を前提とした剛体変換の定式化であり、任意の多角形へ一般化する
    /// ことは定式化そのものを崩すため行わない。
    pub fn has_quad_boundary(&self, model: &Model) -> bool {
        self.boundary_nodes(model)
            .is_some_and(|boundary| boundary.len() == 4)
    }

    /// 柱際スリット [`WallSlit::column_face`] の添字に対応する境界節点。
    ///
    /// 柱際の鉛直辺は、境界のうち標高の低い 2 節点（下辺）から立ち上がる。
    /// そこで下辺の 2 節点を**境界の並び順**で返し、`column_face[0]` を
    /// 1 つ目、`[1]` を 2 つ目の柱際に対応させる。
    ///
    /// **添字の対応規則はここ 1 か所に置く。** 剛性算入
    /// （`sepika_element::wall::misc_wall`）が袖壁を辺ごとに評価するとき、および GUI が
    /// どちらのスリットかを節点番号で示すときに、同じ並びを見る必要があるためである。
    ///
    /// 境界が 4 節点でない壁版・節点を引けない壁版は `None`。
    pub fn column_face_nodes(&self, model: &Model) -> Option<[NodeId; 2]> {
        let boundary = self.boundary_nodes(model)?;
        if boundary.len() != 4 {
            return None;
        }
        let z: Vec<f64> = boundary
            .iter()
            .map(|n| model.nodes.get(n.index()).map(|nd| nd.coord[2]))
            .collect::<Option<_>>()?;
        let mut order: Vec<usize> = (0..4).collect();
        order.sort_by(|&a, &b| z[a].total_cmp(&z[b]));
        let mut bottom = [order[0], order[1]];
        bottom.sort_unstable();
        Some([boundary[bottom[0]], boundary[bottom[1]]])
    }

    /// 割当領域の境界の節点列。節点で表せない境界では None。
    pub fn boundary_nodes(&self, model: &Model) -> Option<Vec<NodeId>> {
        let region = model.wall_plate_assignment_region(self.id)?;
        model.wall_assignment_region_nodes(region.id)
    }

    /// 割当領域の境界多角形の座標列 [mm]。支持参照を解決できなければ None。
    pub fn boundary_coords(&self, model: &Model) -> Option<Vec<[f64; 3]>> {
        let region = model.wall_plate_assignment_region(self.id)?;
        model.assignment_region_boundary_coords(&region.boundary)
    }

    /// 節点座標を差し替えた境界多角形 [mm]。節点を解決できなければ None。
    pub fn boundary_coords_with(
        &self,
        model: &Model,
        coord_of: impl Fn(NodeId) -> Option<[f64; 3]>,
    ) -> Option<Vec<[f64; 3]>> {
        self.boundary_nodes(model)?
            .into_iter()
            .map(coord_of)
            .collect()
    }

    /// 壁版の面積 [mm²]。境界を解決できなければ 0。
    pub fn area(&self, model: &Model) -> f64 {
        self.boundary_coords(model)
            .map(|pts| crate::geom::polygon::area_3d(&pts))
            .unwrap_or(0.0)
    }

    /// 開口の合計面積 `[mm²]`。個別開口 `openings` が非空ならその面積和、
    /// 空なら `opening_area` を返す（`WallAttr::total_opening_area` と同じ規約。
    /// 全消費側はこのメソッドを経由すること）。
    pub fn total_opening_area(&self) -> f64 {
        if self.openings.is_empty() {
            self.opening_area.max(0.0)
        } else {
            self.openings.iter().map(WallOpening::area).sum()
        }
    }

    /// 仕上げ・増打ち等の面荷重強度 [N/mm²]（`loads` の合算）。
    /// **版自身の躯体自重は含まない**（[`super::SlabPlate::finish_intensity`] と同じ規約）。
    pub fn finish_intensity(&self) -> f64 {
        self.loads.iter().map(|l| l.value).sum()
    }
}

impl Model {
    /// 壁版 ID から壁版を引く。存在しなければ `None`。
    pub fn wall_plate(&self, id: WallPlateId) -> Option<&WallPlate> {
        match self.wall_plates.get(id.index()) {
            Some(p) if p.id == id => Some(p),
            _ => self.wall_plates.iter().find(|p| p.id == id),
        }
    }

    /// 境界節点で囲まれた壁版を 1 枚追加し、境界辺を支持部材とする壁版割当領域へ
    /// 割り当てる。渡した `plate` の `id` と `shape` は無視し、`Enclosed` とする。
    ///
    /// 境界辺ごとに、既存の 2 節点梁または既存の二次部材を支持部材として使い、
    /// どちらも無ければ 2 節点梁を追加する。テスト・フィクスチャで支持部材を
    /// 明示せずに囲まれた壁版を作るための補助。
    pub fn add_enclosed_wall_plate_from_nodes(
        &mut self,
        boundary: &[NodeId],
        plate: WallPlate,
    ) -> WallPlateId {
        assert!(boundary.len() >= 3, "境界は 3 節点以上");
        let mut support_boundary = Vec::with_capacity(boundary.len());
        for i in 0..boundary.len() {
            let a = boundary[i];
            let b = boundary[(i + 1) % boundary.len()];
            let support = self.resolve_boundary_support(a, b, BoundarySecondaryKind::Post);
            let span = match self.support_member_nodes(support) {
                Some([n0, n1]) if n0 == b && n1 == a => [1.0, 0.0],
                _ => [0.0, 1.0],
            };
            support_boundary.push(SupportBoundary { support, span });
        }
        let plate_id = WallPlateId(self.wall_plates.len() as u32);
        self.wall_plates.push(WallPlate {
            id: plate_id,
            ..plate
        });
        let region_id = WallPlateAssignmentRegionId(self.wall_assignment_regions.next_free_id());
        self.wall_assignment_regions
            .regions
            .push(WallPlateAssignmentRegion {
                id: region_id,
                boundary: support_boundary,
                assignment: PlateAssignment::Plate(plate_id),
            });
        plate_id
    }

    /// 境界節点に一致する未設定の壁版割当領域へ壁版を割り当てる。一致が無ければ `None`。
    /// 間柱などで分割済みの割当領域へ壁版を作るテスト・フィクスチャ用の補助。
    pub fn assign_enclosed_wall_plate_to_matching_region(
        &mut self,
        boundary: &[NodeId],
        plate: WallPlate,
    ) -> Option<WallPlateId> {
        let mut key: Vec<u32> = boundary.iter().map(|n| n.0).collect();
        key.sort_unstable();
        let region_id = self
            .wall_assignment_regions
            .regions
            .iter()
            .find(|region| {
                region.assignment.is_unset()
                    && self
                        .wall_assignment_region_nodes(region.id)
                        .is_some_and(|nodes| {
                            let mut k: Vec<u32> = nodes.iter().map(|n| n.0).collect();
                            k.sort_unstable();
                            k == key
                        })
            })
            .map(|region| region.id)?;
        let plate_id = WallPlateId(self.wall_plates.len() as u32);
        self.wall_plates.push(WallPlate {
            id: plate_id,
            ..plate
        });
        self.wall_assignment_regions
            .get_mut(region_id)
            .expect("直前に確保した割当領域")
            .assignment = PlateAssignment::Plate(plate_id);
        Some(plate_id)
    }

    /// 壁版が**壁領域全体を覆う 4 節点の壁版**か。
    ///
    /// 壁エレメント（`sepika_core::wall_expand`）を生成できるのはこの形の壁版だけ
    /// である。壁エレメントは下辺 2 節点・上辺 2 節点を両端ピンの剛梁で結ぶ
    /// 4 節点 24 自由度モデルなので、
    ///
    /// - 壁領域の境界が 5 節点以上（上下の大梁が中間節点で分割されている等）なら、
    ///   剛梁が四隅しか結ばず、中間節点が壁にめり込む向きへ動けてしまう。
    /// - 壁領域が間柱で複数の壁版へ分割されているなら、壁版ごとに要素を作ると
    ///   1 本の長い壁柱が複数の細い壁柱に割れる。
    ///
    /// いずれも定式化の前提が崩れるため、覆っていない壁版は要素にしない
    /// （＝壁エレメントにならない壁版になる。異常ではない）。
    ///
    /// **判定はここ 1 か所に置く。** 要素生成（`wall_expand`）・自重の分配
    /// （`sepika_load::wall_plate_load`）・フレーム内雑壁の剛性算入
    /// （`sepika_element`）が同じ答えを見る必要があるためである。
    pub fn wall_plate_covers_region(&self, plate: &WallPlate) -> bool {
        let Some(boundary) = plate.boundary_nodes(self) else {
            return false;
        };
        if boundary.len() != 4 {
            return false;
        }
        self.wall_regions
            .iter()
            .filter(|r| r.wall_plate_ids.contains(&plate.id))
            .any(|r| r.boundary.len() == 4 && r.boundary.iter().all(|n| boundary.contains(n)))
    }

    /// 壁版から壁エレメント（`ElementKind::Wall`）が生成されるか。
    ///
    /// 壁領域全体を覆う 4 節点であること（[`Model::wall_plate_covers_region`]）に
    /// 加えて断面の割当を要する。鋼材を主材料とする壁版は解析要素化しない。
    ///
    /// `covers_region` と両者を取り違えると
    /// 「断面未割当の壁版が、要素でもなく壁エレメントにならない壁版でもない」という
    /// どこからも扱われない状態が生まれる。要素が生成されるかを問うときは
    /// 必ず本メソッドを使うこと。
    ///
    /// **生成の可否を決めるのはここ 1 か所である。** `wall_expand` の生成ゲート・
    /// 3D ビューの壁版描画（要素として描かれる壁版を除くため）・
    /// モデルタブ「壁版」の「解析要素」列が同じ答えを見る。
    pub fn wall_plate_becomes_element(&self, plate: &WallPlate) -> bool {
        self.wall_plate_covers_region(plate)
            && plate.section.is_some()
            && !self.wall_plate_uses_steel(plate)
    }

    /// 壁版へ割り当てた断面。未割当・ダングリングは `None`。
    pub fn wall_plate_section(&self, plate: &WallPlate) -> Option<&Section> {
        plate.section.and_then(|sid| self.sections.get(sid.index()))
    }

    /// 壁版の板厚 `[mm]`（断面の [`Section::thickness`]。[`Model::slab_plate_thickness`]
    /// と同じ規約）。断面未割当、または断面が板厚を持たない場合は `None`。
    pub fn wall_plate_thickness(&self, plate: &WallPlate) -> Option<f64> {
        self.wall_plate_section(plate)
            .and_then(|s| s.thickness)
            .filter(|t| *t > 0.0)
    }

    /// 壁版の主材料。断面未割当・材料未割当は `None`。
    pub fn wall_plate_material(&self, plate: &WallPlate) -> Option<&Material> {
        self.wall_plate_section(plate)
            .and_then(|s| s.material)
            .and_then(|mid| self.materials.get(mid.index()))
    }

    /// 壁版の自重 `[N]`。躯体（開口控除後の正味面積 × 板厚 × 主材料の設計単位体積重量）
    /// ＋ 仕上げ・増打ち（正味面積 × [`WallPlate::finish_intensity`]）
    /// ＋ 開口部（サッシ等）の重量。
    /// 支持・材料・開口を解決できない場合は None。
    pub fn wall_plate_self_weight(&self, plate: &WallPlate, model_for_area: &Model) -> Option<f64> {
        self.wall_plate_self_weight_with(plate, model_for_area, false)
    }

    /// 壁版の物理質量相当の重量 `[N]`（質量行列・動的解析用）。躯体の単位体積重量だけ
    /// RC壁はSectionMassPropertiesの標準RC密度、その他は保存物理密度を使い、仕上げ等は設計と同じ。
    pub fn wall_plate_physical_weight(
        &self,
        plate: &WallPlate,
        model_for_area: &Model,
    ) -> Option<f64> {
        self.wall_plate_self_weight_with(plate, model_for_area, true)
    }

    fn wall_plate_self_weight_with(
        &self,
        plate: &WallPlate,
        model_for_area: &Model,
        physical: bool,
    ) -> Option<f64> {
        let weight = model_for_area.wall_weight(plate).ok()?;
        Some(if physical {
            weight.totals.physical_n
        } else {
            weight.totals.design_n
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ids::{MaterialId, NodeId, SectionId, WallPlateId};

    fn model_with_nodes(pts: &[[f64; 3]]) -> Model {
        let mut m = Model::default();
        for (i, p) in pts.iter().enumerate() {
            m.nodes.push(Node {
                id: NodeId(i as u32),
                coord: *p,
                restraint: Default::default(),
                mass: None,
                story: None,
                support_spring: None,
            });
        }
        m
    }

    // 独立面積fixtureの境界は、寸法ゼロを明示した支持材である。
    fn assign_zero_boundary_dimensions(m: &mut Model) {
        let template = model_with_wall_section();
        if m.materials.is_empty() {
            m.materials.push(template.materials[0].clone());
        }
        let mut section = template.sections[0].clone();
        section.id = SectionId(m.sections.len() as u32);
        section.width = 0.0;
        section.depth = 0.0;
        section.area = 0.0;
        section.thickness = None;
        let id = section.id;
        m.sections.push(section);
        for elem in &mut m.elements {
            elem.section = Some(id);
        }
    }

    /// 囲まれた壁版の仕様のみを持つ雛形（境界は割当領域が持つ）。
    fn enclosed_plate() -> WallPlate {
        WallPlate {
            dl_support: None,
            self_weight_shares: Vec::new(),
            id: WallPlateId(0),
            section: None,
            opening_area: 0.0,
            opening_weight: 0.0,
            openings: Vec::new(),
            loads: vec![],
            slit: WallSlit::default(),
        }
    }

    /// `wall_plate_becomes_element` は断面の有無まで見る。壁領域を覆っていても
    /// 断面が無ければ要素にならないため、3D ビューは壁版として描く必要がある。
    #[test]
    fn test_becomes_element_requires_section() {
        let mut m = model_with_nodes(&[
            [0.0, 0.0, 0.0],
            [4000.0, 0.0, 0.0],
            [4000.0, 0.0, 3000.0],
            [0.0, 0.0, 3000.0],
        ]);
        let boundary = vec![NodeId(0), NodeId(1), NodeId(2), NodeId(3)];
        m.add_enclosed_wall_plate_from_nodes(&boundary, enclosed_plate());
        m.wall_regions.push(crate::model::WallRegion {
            id: crate::ids::WallRegionId(0),
            name: String::new(),
            boundary,
            wall_plate_ids: vec![WallPlateId(0)],
            posts: Vec::new(),
        });

        assert!(m.wall_plate_covers_region(&m.wall_plates[0]));
        assert!(!m.wall_plate_becomes_element(&m.wall_plates[0]));

        m.wall_plates[0].section = Some(SectionId(0));
        assert!(m.wall_plate_becomes_element(&m.wall_plates[0]));
    }

    /// `has_quad_boundary` は境界がちょうど4節点の `Enclosed` 壁版のみ `true`。
    /// 5節点以上（T字取り付き等）・3節点以下 は `false`
    /// （Q6=C。壁エレメントの定式化を崩す一般化は行わない）。
    #[test]
    fn test_has_quad_boundary() {
        let mut m = model_with_nodes(&[
            [0.0, 0.0, 0.0],
            [4000.0, 0.0, 0.0],
            [4000.0, 0.0, 3000.0],
            [0.0, 0.0, 3000.0],
            [2000.0, 0.0, 3000.0],
        ]);
        let quad = m.add_enclosed_wall_plate_from_nodes(
            &[NodeId(0), NodeId(1), NodeId(2), NodeId(3)],
            enclosed_plate(),
        );
        assert!(m.wall_plate(quad).unwrap().has_quad_boundary(&m));

        let pentagon = m.add_enclosed_wall_plate_from_nodes(
            &[NodeId(0), NodeId(1), NodeId(2), NodeId(4), NodeId(3)],
            enclosed_plate(),
        );
        assert!(
            !m.wall_plate(pentagon).unwrap().has_quad_boundary(&m),
            "5節点は false"
        );

        let triangle = m.add_enclosed_wall_plate_from_nodes(
            &[NodeId(0), NodeId(1), NodeId(2)],
            enclosed_plate(),
        );
        assert!(
            !m.wall_plate(triangle).unwrap().has_quad_boundary(&m),
            "3節点は false"
        );
    }

    /// 断面が無い壁版の躯体自重は 0 になる（既定厚では補わない）。仕上げ・増打ちは
    /// 断面に依らないので、断面が無くてもそのまま計上する。ここで丸ごと `None` を
    /// 返すと、入力された仕上げの重さが黙って落ちる。
    #[test]
    fn test_self_weight_without_section_counts_only_finish() {
        let mut m = model_with_nodes(&[
            [0.0, 0.0, 0.0],
            [4000.0, 0.0, 0.0],
            [4000.0, 0.0, 3000.0],
            [0.0, 0.0, 3000.0],
        ]);
        m.add_enclosed_wall_plate_from_nodes(
            &[NodeId(0), NodeId(1), NodeId(2), NodeId(3)],
            enclosed_plate(),
        );
        assign_zero_boundary_dimensions(&mut m);
        let p = &m.wall_plates[0];
        assert_eq!(m.wall_plate_self_weight(p, &m), Some(0.0));

        m.wall_plates[0].loads.push(AreaLoad {
            kind: "増打ち".into(),
            value: 1.0e-3,
        });
        let p = &m.wall_plates[0];
        let w = m.wall_plate_self_weight(p, &m).expect("自重が求まる");
        assert!((w - 1.0e-3 * 4000.0 * 3000.0).abs() < 1e-6, "{w}");
    }

    /// 仕上げ・増打ちも躯体と同じ正味面積（開口控除後）に乗る。
    #[test]
    fn test_finish_load_deducts_opening_area() {
        let mut m = model_with_nodes(&[
            [0.0, 0.0, 0.0],
            [4000.0, 0.0, 0.0],
            [4000.0, 0.0, 3000.0],
            [0.0, 0.0, 3000.0],
        ]);
        m.add_enclosed_wall_plate_from_nodes(
            &[NodeId(0), NodeId(1), NodeId(2), NodeId(3)],
            enclosed_plate(),
        );
        assign_zero_boundary_dimensions(&mut m);
        m.wall_plates[0].opening_area = 2.0e6;
        m.wall_plates[0].loads.push(AreaLoad {
            kind: "仕上げ".into(),
            value: 1.0e-3,
        });
        let p = &m.wall_plates[0];
        let w = m.wall_plate_self_weight(p, &m).expect("自重が求まる");
        assert!((w - 1.0e-3 * (4000.0 * 3000.0 - 2.0e6)).abs() < 1e-6, "{w}");
    }

    #[test]
    fn test_self_weight_deducts_opening_area() {
        let mut m = model_with_wall_section();
        m.add_enclosed_wall_plate_from_nodes(
            &[NodeId(0), NodeId(1), NodeId(2), NodeId(3)],
            enclosed_plate(),
        );
        assign_zero_boundary_dimensions(&mut m);
        m.wall_plates[0].section = Some(SectionId(0));
        m.wall_plates[0].openings = vec![WallOpening {
            width: 900.0,
            height: 1200.0,
            offset: Some([1550.0, 0.0]),
        }];
        let p = &m.wall_plates[0];
        let gross_area = 4000.0 * 3000.0;
        let opening_area = 900.0 * 1200.0;
        let expected = 150.0 * 2.4e-9 * (gross_area - opening_area) * crate::units::GRAVITY_MM_S2;
        let w = m.wall_plate_self_weight(p, &m).expect("自重が求まる");
        assert!(
            (w - expected).abs() / expected < 1e-9,
            "自重 {w}（期待値 {expected}）"
        );
    }

    fn model_with_wall_section() -> Model {
        let mut m = model_with_nodes(&[
            [0.0, 0.0, 0.0],
            [4000.0, 0.0, 0.0],
            [4000.0, 0.0, 3000.0],
            [0.0, 0.0, 3000.0],
        ]);
        m.materials.push(Material {
            strength_factor: None,
            concrete_class: Default::default(),
            id: MaterialId(0),
            name: "Fc24".into(),
            category: MaterialCategory::Concrete,
            young: 23000.0,
            poisson: 0.2,
            density: 2.4e-9,
            shear: None,
            fc: Some(24.0),
            fy: None,
        });
        m.sections.push(Section {
            frame_use: None,
            id: SectionId(0),
            name: "壁 t150".into(),
            area: 150.0 * 3000.0,
            iy: 1.0,
            iz: 1.0,
            j: 1.0,
            depth: 3000.0,
            width: 150.0,
            as_y: 1.0,
            as_z: 1.0,
            floor: None,
            panel_thickness: None,
            thickness: Some(150.0),
            shape: None,
            material: Some(MaterialId(0)),
            rebar_material: None,
            shear_rebar_material: None,
            property_basis: Default::default(),
        });
        m
    }

    /// `openings`（個別開口）が空の場合は `opening_area`（合計面積のみ入力）に
    /// フォールバックする（`WallAttr::total_opening_area` と同じ規約）。
    #[test]
    fn test_total_opening_area_falls_back_to_opening_area_field() {
        let p = WallPlate {
            dl_support: None,
            self_weight_shares: Vec::new(),
            id: WallPlateId(0),
            section: None,
            opening_area: 999.0,
            opening_weight: 0.0,
            openings: Vec::new(),
            loads: vec![],
            slit: WallSlit::default(),
        };
        assert!((p.total_opening_area() - 999.0).abs() < 1e-9);
    }

    /// 開口部（サッシ等）の重量は、開口面積控除後の自重に加算する。
    #[test]
    fn test_self_weight_adds_opening_weight() {
        let mut m = model_with_wall_section();
        m.add_enclosed_wall_plate_from_nodes(
            &[NodeId(0), NodeId(1), NodeId(2), NodeId(3)],
            enclosed_plate(),
        );
        assign_zero_boundary_dimensions(&mut m);
        m.wall_plates[0].section = Some(SectionId(0));
        m.wall_plates[0].opening_weight = 1234.0;
        let p = &m.wall_plates[0];
        let gross_area = 4000.0 * 3000.0;
        let base = 150.0 * 2.4e-9 * gross_area * crate::units::GRAVITY_MM_S2;
        let expected = base + 1234.0;
        let w = m.wall_plate_self_weight(p, &m).expect("自重が求まる");
        assert!(
            (w - expected).abs() / expected < 1e-9,
            "自重 {w}（期待値 {expected}）"
        );
    }
}
