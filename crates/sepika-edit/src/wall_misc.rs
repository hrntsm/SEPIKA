//! 壁（雑壁・壁属性）およびその他の編集コマンド。

use super::*;
use sepika_core::ids::*;

pub struct SetStandardFloorLoad {
    pub story: StoryId,
    pub load: Option<sepika_core::model::StandardFloorLoad>,
}

impl EditCommand for SetStandardFloorLoad {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let Some(story) = model.stories.iter_mut().find(|s| s.id == self.story) else {
            return Box::new(Noop);
        };
        let old = story.standard_floor_load;
        story.standard_floor_load = self.load;
        Box::new(SetStandardFloorLoad {
            story: self.story,
            load: old,
        })
    }

    fn label(&self) -> &str {
        "標準床荷重変更"
    }
}

/// 階の地震用重量の手入力（`weight_override`）変更。設定値は実効値
/// （`seismic_weight`）へも反映するため、解析・設計側は `seismic_weight` だけを
/// 読めばよい。`weight` に `None` を渡すと手入力を解除する（`seismic_weight` は
/// 次の準備計算で自動算定値へ戻る）。逆操作は変更前の両値への復元。
/// 存在しない `StoryId` は Noop。
pub struct SetStoryWeight {
    pub story: StoryId,
    pub weight: Option<f64>,
}

impl EditCommand for SetStoryWeight {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let idx = self.story.index();
        if idx >= model.stories.len() || model.stories[idx].id != self.story {
            return Box::new(Noop);
        }
        let story = &mut model.stories[idx];
        let old = RestoreStoryWeight {
            story: self.story,
            weight_override: story.weight_override,
            seismic_weight: story.seismic_weight,
        };
        story.weight_override = self.weight;
        if let Some(w) = self.weight {
            story.seismic_weight = Some(w);
        }
        Box::new(old)
    }

    fn label(&self) -> &str {
        "階地震重量変更"
    }
}

/// [`SetStoryWeight`] の逆操作。手入力値と実効値の両方を変更前へ戻す。
pub struct RestoreStoryWeight {
    pub story: StoryId,
    pub weight_override: Option<f64>,
    pub seismic_weight: Option<f64>,
}

impl EditCommand for RestoreStoryWeight {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let idx = self.story.index();
        if idx >= model.stories.len() || model.stories[idx].id != self.story {
            return Box::new(Noop);
        }
        let story = &mut model.stories[idx];
        let old = RestoreStoryWeight {
            story: self.story,
            weight_override: story.weight_override,
            seismic_weight: story.seismic_weight,
        };
        story.weight_override = self.weight_override;
        story.seismic_weight = self.seismic_weight;
        Box::new(old)
    }

    fn label(&self) -> &str {
        "階地震重量変更の取り消し"
    }
}

/// 荷重ケース種別（`LoadCaseKind`）変更（レビュー §1.7: 地震用重量に使う
/// 荷重ケースを並び順ではなく種別で明示的に選べるようにする）。
/// 存在しない `LoadCaseId` は Noop。
pub struct SetLoadCaseKind {
    pub id: LoadCaseId,
    pub kind: sepika_core::model::LoadCaseKind,
}

impl EditCommand for SetLoadCaseKind {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let idx = self.id.index();
        if idx >= model.load_cases.len() || model.load_cases[idx].id != self.id {
            return Box::new(Noop);
        }
        let old = model.load_cases[idx].kind;
        if old == self.kind {
            return Box::new(Noop);
        }
        model.load_cases[idx].kind = self.kind;
        crate::load_case::retain_load_case_input_origin(
            model,
            idx,
            true,
            Box::new(SetLoadCaseKind {
                id: self.id,
                kind: old,
            }),
        )
    }

    fn label(&self) -> &str {
        "荷重ケース種別変更"
    }
}

/// スラブ荷重を専用の荷重ケースへ同期する（レビュー §1.1: 面荷重→大梁
/// 分配の結果を応力解析の荷重ケースへ接続する）。
///
/// `name` で既存ケースを探し、見つかれば `kind` を指定値に固定した上で
/// **自動生成分（`LoadSource::Auto`）だけを** `nodal`/`member` で置き換える。
/// 利用者が同じケースへ手入力した荷重（`LoadSource::Manual`）は順序を保って
/// 残る（逆操作は置換前の `LoadCase` 全体の
/// 復元、[`RestoreLoadCaseContent`]）。見つからなければ [`AddLoadCase`] と同じ
/// 「末尾に `LoadCaseId(len)`」の規則で新規ケースを追加する（逆操作は
/// 既存の [`DeleteLoadCase`] をそのまま再利用できる）。
///
/// `kind` は同期先ケースの種別を指定する（床固定荷重・自重は `Dead`、
/// 床積載荷重は `Live` など。令85条1項の DL/LL 分離に用いる）。
///
/// 呼び出し側（`sepika-app::App::sync_gravity_load_cases_action`）は、計算結果が
/// 既存ケースの内容と変わらない場合はこのコマンドを発行しない（undo 履歴を
/// 汚さないための冪等性は呼び出し側の責務）。
pub struct SyncSlabLoadsToCase {
    pub name: String,
    pub kind: sepika_core::model::LoadCaseKind,
    pub nodal: Vec<sepika_core::model::NodalLoad>,
    pub member: Vec<sepika_core::model::MemberLoad>,
}

impl EditCommand for SyncSlabLoadsToCase {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        use sepika_core::model::LoadCase;

        if !self
            .nodal
            .iter()
            .all(|l| crate::refs::node_exists(model, l.node))
            || !self
                .member
                .iter()
                .all(|l| crate::refs::elem_exists(model, l.elem))
        {
            return Box::new(Noop);
        }
        if let Some(idx) = model.load_cases.iter().position(|lc| lc.name == self.name) {
            let old = model.load_cases[idx].clone();
            model.load_cases[idx].apply_generated_kind(self.kind);
            model.load_cases[idx].replace_auto_loads(self.nodal.clone(), self.member.clone());
            Box::new(RestoreLoadCaseContent { old })
        } else {
            let new_id = LoadCaseId(model.load_cases.len() as u32);
            let mut case = LoadCase {
                origin: sepika_core::model::LoadCaseOrigin::Generated,
                id: new_id,
                name: self.name.clone(),
                kind: self.kind,
                nodal: Vec::new(),
                member: Vec::new(),
            };
            case.replace_auto_loads(self.nodal.clone(), self.member.clone());
            model.load_cases.push(case);
            Box::new(DeleteLoadCase { id: new_id })
        }
    }

    fn label(&self) -> &str {
        "荷重ケースの同期"
    }
}

/// [`SyncSlabLoadsToCase`] が既存ケースを置換したときの逆操作。
pub struct RestoreLoadCaseContent {
    pub old: sepika_core::model::LoadCase,
}

impl EditCommand for RestoreLoadCaseContent {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let idx = self.old.id.index();
        if idx >= model.load_cases.len() || model.load_cases[idx].id != self.old.id {
            return Box::new(Noop);
        }
        let replaced = std::mem::replace(&mut model.load_cases[idx], self.old.clone());
        Box::new(RestoreLoadCaseContent { old: replaced })
    }

    fn label(&self) -> &str {
        "荷重ケース内容の復元"
    }
}

/// 荷重計算条件（`LoadCfg`）を全置換する。`None` は「既定値扱い」を意味する
/// （`Model.load_cfg` の規約どおり）。逆操作は置換前の値への復元。
pub struct SetLoadCfg {
    pub cfg: Option<sepika_core::model::LoadCfg>,
}

impl EditCommand for SetLoadCfg {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let old = std::mem::replace(&mut model.load_cfg, self.cfg.clone());
        Box::new(SetLoadCfg { cfg: old })
    }

    fn label(&self) -> &str {
        "荷重計算条件変更"
    }
}

/// 複数開口の取り扱い（`Model::multi_opening_mode`）を建物一律に変更する。
/// 逆操作は変更前のモードへの [`SetMultiOpeningMode`] 再実行（[`SetLoadCfg`]
/// と同様の対称パターン）。値が変化しない場合も同じ型を返す（Noop 相当。
/// 既存の値置換系コマンドの慣習どおり、同値判定による分岐は行わない）。
pub struct SetMultiOpeningMode {
    pub mode: sepika_core::model::MultiOpeningMode,
}

impl EditCommand for SetMultiOpeningMode {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let old = std::mem::replace(&mut model.multi_opening_mode, self.mode);
        Box::new(SetMultiOpeningMode { mode: old })
    }

    fn label(&self) -> &str {
        "複数開口の取り扱い変更"
    }
}

/// 部材のねじり剛性の扱い（`Model::girder_torsion`）を建物一律に変更する。
///
/// 既定は「線材（梁・柱）の i 端ねじれをピン（解放）」で、`Keep` にすると
/// 全部材でねじり剛性 GJ/L を保持する。剛性そのものが変わるため、呼び出し側は
/// 実行後に結果を陳腐化させること（UI は `staleness.mark_edited`）。
/// 逆操作は変更前のモードへの再実行（[`SetMultiOpeningMode`] と同じ対称パターン）。
pub struct SetGirderTorsion {
    pub mode: sepika_core::model::GirderTorsionMode,
}

impl EditCommand for SetGirderTorsion {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let old = std::mem::replace(&mut model.girder_torsion, self.mode);
        Box::new(SetGirderTorsion { mode: old })
    }

    fn label(&self) -> &str {
        "部材ねじり剛性の扱い変更"
    }
}

/// 仕口パネルのモデル化（`Model::panel_zone`）を建物一律に変更する。
///
/// 既定は「モデル化する」で、`None` にすると接合部を剛節点として扱う従来の
/// モデル化へ戻る。パネル要素の生成有無と接合部の剛性が変わるため、呼び出し側は
/// 実行後に結果を陳腐化させること（UI は `staleness.mark_edited`）。
/// 逆操作は変更前のモードへの再実行（[`SetGirderTorsion`] と同じ対称パターン）。
pub struct SetPanelZoneMode {
    pub mode: sepika_core::model::PanelZoneMode,
}

impl EditCommand for SetPanelZoneMode {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let old = std::mem::replace(&mut model.panel_zone, self.mode);
        Box::new(SetPanelZoneMode { mode: old })
    }

    fn label(&self) -> &str {
        "仕口パネルのモデル化変更"
    }
}

/// 階種別を変更する。
/// 存在しない `StoryId` は Noop。
pub struct SetStoryLevelKind {
    pub story: StoryId,
    pub level_kind: sepika_core::model::StoryLevelKind,
}

impl EditCommand for SetStoryLevelKind {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let idx = self.story.index();
        if idx >= model.stories.len() || model.stories[idx].id != self.story {
            return Box::new(Noop);
        }
        if model.stories[idx].level_kind == self.level_kind {
            return Box::new(Noop);
        }
        let before = crate::story::snapshot(model);
        model.stories[idx].level_kind = self.level_kind;
        Box::new(before)
    }

    fn label(&self) -> &str {
        "階種別変更"
    }
}

/// 床板の一方向伝達方向（`one_way`）変更。逆操作は変更前の値への復元。
/// 存在しない `SlabId` は Noop。
pub struct SetSlabOneWay {
    pub id: SlabId,
    pub one_way: Option<sepika_core::model::OneWayDir>,
}

impl EditCommand for SetSlabOneWay {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let idx = self.id.index();
        if idx >= model.slabs.len() || model.slabs[idx].id != self.id {
            return Box::new(Noop);
        }
        let old = model.slabs[idx].plate.one_way;
        model.slabs[idx].plate.one_way = self.one_way;
        Box::new(SetSlabOneWay {
            id: self.id,
            one_way: old,
        })
    }

    fn label(&self) -> &str {
        "床板伝達方向変更"
    }
}

/// 床領域の表示名変更。逆操作は変更前の名前への復元。
/// 存在しない `FloorRegionId` は Noop。
pub struct SetFloorRegionName {
    pub id: FloorRegionId,
    pub name: String,
}

impl EditCommand for SetFloorRegionName {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let idx = self.id.index();
        if idx >= model.floor_regions.len() || model.floor_regions[idx].id != self.id {
            return Box::new(Noop);
        }
        let old = std::mem::replace(&mut model.floor_regions[idx].name, self.name.clone());
        if old == self.name {
            return Box::new(Noop);
        }
        Box::new(SetFloorRegionName {
            id: self.id,
            name: old,
        })
    }

    fn label(&self) -> &str {
        "床領域名変更"
    }
}

/// 取り付く床板（片持ちスラブ・バルコニー・出隅）の追加。末尾に追加する。
/// 逆操作は末尾の床板削除（[`crate::DeleteSlab`]）。
///
/// 張り出し量 `[mm]` は符号付きで、取付き線 `nodes[0]`→`nodes[1]` の左側を正とする。
/// 不正な取付き参照・幾何・支持先はモデルを変更せず、床板 ID と理由付きで拒否する。
pub struct AddAttachedSlab {
    pub anchor: sepika_core::model::RegionAnchor,
    pub extent: [f64; 2],
    pub plate: sepika_core::model::SlabPlate,
}

impl EditCommand for AddAttachedSlab {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        use sepika_core::model::{Slab, SlabShape};

        if let Some(reason) = crate::refs::rc_plate_section_error(
            model,
            self.plate.section,
            sepika_core::model::FrameSectionUse::Slab,
            SlabId(model.slabs.len() as u32),
        ) {
            return Box::new(RejectedEdit(reason));
        }
        if !crate::refs::plate_section_ref_ok(model, self.plate.section) {
            return Box::new(Noop);
        }
        let id = SlabId(model.slabs.len() as u32);
        let slab = Slab {
            id,
            shape: SlabShape::Attached {
                anchor: self.anchor,
                extent: self.extent,
            },
            plate: self.plate.clone(),
            reference_story: None,
            vertical_eccentricity_mm: None,
            tip_loads: Vec::new(),
        };
        if let Err(error) = model.validate_attached_slab_placement(&slab) {
            return Box::new(RejectedEdit(error.to_string()));
        }
        model.slabs.push(slab);
        Box::new(crate::DeleteSlab { id })
    }

    fn label(&self) -> &str {
        "取り付く床板追加"
    }
}

/// 取り付く床板の張り出し量 `extent` `[mm]` を変更する。逆操作は変更前の値への復元。
/// 対象が取り付く床板でない、存在しない `SlabId` は Noop。
/// 不正な幾何・支持先はモデルを変更せず、床板 ID と理由付きで拒否する。
pub struct SetAttachedExtent {
    pub id: SlabId,
    pub extent: [f64; 2],
}

impl EditCommand for SetAttachedExtent {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        use sepika_core::model::SlabShape;

        let idx = self.id.index();
        if idx >= model.slabs.len() || model.slabs[idx].id != self.id {
            return Box::new(Noop);
        }
        let mut candidate = model.slabs[idx].clone();
        let SlabShape::Attached { extent, .. } = &mut candidate.shape else {
            return Box::new(Noop);
        };
        let old = *extent;
        *extent = self.extent;
        if let Err(error) = model.validate_attached_slab_placement(&candidate) {
            return Box::new(RejectedEdit(error.to_string()));
        }
        model.slabs[idx] = candidate;
        Box::new(SetAttachedExtent {
            id: self.id,
            extent: old,
        })
    }

    fn label(&self) -> &str {
        "取り付き張り出し量変更"
    }
}

/// 取り付く床板の取付き先（`anchor`）変更。逆操作は変更前の値への復元。
/// 対象が取り付く床板でない、存在しない `SlabId` は Noop。
/// 不正な取付き参照・幾何・支持先はモデルを変更せず、床板 ID と理由付きで拒否する。
pub struct SetAttachedAnchor {
    pub id: SlabId,
    pub anchor: sepika_core::model::RegionAnchor,
}

impl EditCommand for SetAttachedAnchor {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        use sepika_core::model::{RegionAnchor, SlabShape};

        let idx = self.id.index();
        if idx >= model.slabs.len() || model.slabs[idx].id != self.id {
            return Box::new(Noop);
        }
        let mut candidate = model.slabs[idx].clone();
        let SlabShape::Attached { anchor, .. } = &mut candidate.shape else {
            return Box::new(Noop);
        };
        let old = *anchor;
        *anchor = self.anchor;
        if let Err(error) = model.validate_attached_slab_placement(&candidate) {
            return Box::new(RejectedEdit(error.to_string()));
        }
        if !model.slabs[idx].tip_loads.is_empty()
            && !matches!(
                self.anchor,
                RegionAnchor::Line {
                    transfer: sepika_core::model::LoadTransfer::Anchor,
                    ..
                }
            )
        {
            return Box::new(Noop);
        }
        model.slabs[idx] = candidate;
        Box::new(SetAttachedAnchor {
            id: self.id,
            anchor: old,
        })
    }

    fn label(&self) -> &str {
        "取り付き先変更"
    }
}

/// 既存ケースの片持ちスラブ先端由来の荷重だけを同期する。
pub struct SyncTipLoadsToCase {
    pub id: LoadCaseId,
    pub member: Vec<sepika_core::model::MemberLoad>,
}

impl EditCommand for SyncTipLoadsToCase {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        if !self
            .member
            .iter()
            .all(|load| crate::refs::elem_exists(model, load.elem))
        {
            return Box::new(Noop);
        }
        let Some(case) = model
            .load_cases
            .get_mut(self.id.index())
            .filter(|case| case.id == self.id)
        else {
            return Box::new(Noop);
        };
        let old: Vec<_> = case
            .member
            .iter()
            .filter(|load| load.source == sepika_core::model::LoadSource::SlabTip)
            .cloned()
            .collect();
        case.replace_tip_loads(self.member.clone());
        Box::new(Self {
            id: self.id,
            member: old,
        })
    }

    fn label(&self) -> &str {
        "片持ちスラブ先端荷重の同期"
    }
}

/// 片持ちスラブの先端荷重を一括置換する（追加・編集・削除を一つの Undo 単位とする）。
pub struct SetSlabTipLoads {
    pub id: SlabId,
    pub loads: Vec<sepika_core::model::SlabTipLoad>,
}

impl EditCommand for SetSlabTipLoads {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let Some(slab) = model.slab(self.id) else {
            return Box::new(Noop);
        };
        if !self.loads.is_empty() && !slab.supports_tip_loads() {
            return Box::new(Noop);
        }
        if self.loads.iter().any(|load| {
            !load.intensity.is_finite()
                || load.intensity < 0.0
                || model.load_cases.get(load.case.index()).map(|case| case.id) != Some(load.case)
        }) {
            return Box::new(Noop);
        }
        let old = std::mem::replace(
            &mut model.slabs[self.id.index()].tip_loads,
            self.loads.clone(),
        );
        Box::new(Self {
            id: self.id,
            loads: old,
        })
    }

    fn label(&self) -> &str {
        "片持ちスラブの先端荷重変更"
    }
}

/// 取り付く壁版の取付き先が妥当か（`Line` と `FloorRegion` のみ）。
fn wall_anchor_ok(model: &Model, anchor: &sepika_core::model::RegionAnchor) -> bool {
    use sepika_core::model::RegionAnchor;

    match *anchor {
        RegionAnchor::Line { nodes, span, .. } => {
            sepika_core::model::span_is_valid(span)
                && nodes[0] != nodes[1]
                && nodes.iter().all(|&n| crate::refs::node_exists(model, n))
        }
        RegionAnchor::FloorRegion { nodes } => {
            nodes[0] != nodes[1] && nodes.iter().all(|&n| crate::refs::node_exists(model, n))
        }
        RegionAnchor::Point(_) => false,
    }
}

/// 取り付く壁版の張り出し量が取付き先と組み合わせて妥当か（`None` は自立壁だけ）。
fn wall_extent_ok(anchor: &sepika_core::model::RegionAnchor, extent: Option<[f64; 2]>) -> bool {
    use sepika_core::model::RegionAnchor;

    match extent {
        Some(e) => e[0].is_finite() && e[1].is_finite(),
        None => matches!(anchor, RegionAnchor::FloorRegion { .. }),
    }
}

/// 壁版の削除（中間の壁版も可）。逆操作は [`InsertWallPlate`]。
///
/// ID＝配列インデックスの不変条件を保つため、削除後は当該壁版より後ろの
/// ID を 1 つずつ繰り上げる。削除前に `WallRegion.wall_plate_ids` から該当 ID を
/// 除去する（カスケード削除。[`crate::DeleteSlab`] と同じ理由）。
pub struct DeleteWallPlate {
    pub id: WallPlateId,
}

impl EditCommand for DeleteWallPlate {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let idx = self.id.index();
        if idx >= model.wall_plates.len() || model.wall_plates[idx].id != self.id {
            return Box::new(Noop);
        }

        let mut region_refs: Vec<(usize, usize)> = Vec::new();
        for (ri, region) in model.wall_regions.iter_mut().enumerate() {
            let mut pos = 0;
            while pos < region.wall_plate_ids.len() {
                if region.wall_plate_ids[pos] == self.id {
                    region.wall_plate_ids.remove(pos);
                    region_refs.push((ri, pos));
                } else {
                    pos += 1;
                }
            }
        }

        let mut assignment_refs: Vec<(
            WallPlateAssignmentRegionId,
            sepika_core::model::PlateAssignment<WallPlateId>,
        )> = Vec::new();
        for region in &mut model.wall_assignment_regions.regions {
            if region.assignment == sepika_core::model::PlateAssignment::Plate(self.id) {
                assignment_refs.push((region.id, region.assignment));
                region.assignment = sepika_core::model::PlateAssignment::Unset;
            }
        }

        let removed = model.wall_plates.remove(idx);
        let target = self.id.0;
        model.visit_wall_plate_ids(|id| {
            if id.0 > target {
                id.0 -= 1;
            }
        });

        Box::new(InsertWallPlate {
            index: idx,
            plate: removed,
            region_refs,
            assignment_refs,
        })
    }

    fn label(&self) -> &str {
        "壁版削除"
    }
}

/// [`DeleteWallPlate`] の取り消し。
pub struct InsertWallPlate {
    pub index: usize,
    pub plate: sepika_core::model::WallPlate,
    /// 削除時に壁領域から除去した参照の (壁領域添字, リスト内位置)。
    pub region_refs: Vec<(usize, usize)>,
    /// 削除時に未設定へ戻した割当領域の (領域 ID, 元の状態)。
    pub assignment_refs: Vec<(
        WallPlateAssignmentRegionId,
        sepika_core::model::PlateAssignment<WallPlateId>,
    )>,
}

impl EditCommand for InsertWallPlate {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        if self.index > model.wall_plates.len() {
            return Box::new(Noop);
        }
        let id = WallPlateId(self.index as u32);
        model.visit_wall_plate_ids(|x| {
            if x.0 >= id.0 {
                x.0 += 1;
            }
        });
        let mut plate = self.plate.clone();
        plate.id = id;
        model.wall_plates.insert(self.index, plate);

        for &(ri, pos) in self.region_refs.iter().rev() {
            if let Some(region) = model.wall_regions.get_mut(ri) {
                let insert_pos = pos.min(region.wall_plate_ids.len());
                region.wall_plate_ids.insert(insert_pos, id);
            }
        }
        for (region_id, assignment) in &self.assignment_refs {
            if let Some(region) = model.wall_assignment_regions.get_mut(*region_id) {
                region.assignment = *assignment;
            }
        }

        Box::new(DeleteWallPlate { id })
    }

    fn label(&self) -> &str {
        "壁版削除の取り消し"
    }
}

/// 取り付く壁版の追加。末尾に追加する。逆操作は末尾の壁版削除。
/// `extent` が `None` は「階高いっぱい」を表す（自立壁のみ）。
pub struct AddAttachedWallPlate {
    pub anchor: sepika_core::model::RegionAnchor,
    pub extent: Option<[f64; 2]>,
    pub section: Option<SectionId>,
    pub opening_area: f64,
    pub opening_weight: f64,
}

impl EditCommand for AddAttachedWallPlate {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        use sepika_core::model::{WallPlate, WallPlateShape};

        if !wall_anchor_ok(model, &self.anchor) {
            return Box::new(Noop);
        }
        if !wall_extent_ok(&self.anchor, self.extent) {
            return Box::new(Noop);
        }
        if let Some(reason) = crate::refs::rc_plate_section_error(
            model,
            self.section,
            sepika_core::model::FrameSectionUse::Wall,
            WallPlateId(model.wall_plates.len() as u32),
        ) {
            return Box::new(RejectedEdit(reason));
        }
        if !crate::refs::plate_section_ref_ok(model, self.section) {
            return Box::new(Noop);
        }
        let id = WallPlateId(model.wall_plates.len() as u32);
        model.wall_plates.push(WallPlate {
            src_wall_detailing_confirmed: false,
            src_steel_plate: None,
            dl_support: None,
            self_weight_shares: Vec::new(),
            id,
            shape: WallPlateShape::Attached {
                anchor: self.anchor,
                extent: self.extent,
            },
            section: self.section,
            opening_area: self.opening_area,
            opening_weight: self.opening_weight,
            openings: Vec::new(),
            loads: vec![],
            slit: Default::default(),
        });
        Box::new(DeleteWallPlate { id })
    }

    fn label(&self) -> &str {
        "取り付く壁版追加"
    }
}

/// 壁版割当領域へ壁版を割り当てる。壁版を末尾に生成し、領域の状態を
/// `Plate(生成した壁版)` へ変える。領域が無い、または既に版ありのときは Noop。
pub struct AssignWallPlateToRegion {
    pub region: WallPlateAssignmentRegionId,
    pub section: Option<SectionId>,
    pub opening_area: f64,
    pub opening_weight: f64,
}

impl EditCommand for AssignWallPlateToRegion {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let Some(region) = model.wall_assignment_regions.get(self.region) else {
            return Box::new(Noop);
        };
        if region.assignment.plate().is_some() {
            return Box::new(Noop);
        }
        if let Some(reason) = crate::refs::rc_plate_section_error(
            model,
            self.section,
            sepika_core::model::FrameSectionUse::Wall,
            WallPlateId(model.wall_plates.len() as u32),
        ) {
            return Box::new(RejectedEdit(reason));
        }
        if !crate::refs::plate_section_ref_ok(model, self.section) {
            return Box::new(Noop);
        }
        if model
            .wall_assignment_region_coords(self.region)
            .is_none_or(|coords| coords.len() < 3)
        {
            return Box::new(Noop);
        }
        let new_id = WallPlateId(model.wall_plates.len() as u32);
        SetWallPlateRegionAssignment {
            region: self.region,
            assignment: sepika_core::model::PlateAssignment::Plate(new_id),
            plate: Some(sepika_core::model::WallPlate {
                src_wall_detailing_confirmed: false,
                src_steel_plate: None,
                dl_support: None,
                self_weight_shares: Vec::new(),
                id: new_id,
                shape: sepika_core::model::WallPlateShape::Enclosed,
                section: self.section,
                opening_area: self.opening_area,
                opening_weight: self.opening_weight,
                openings: Vec::new(),
                loads: vec![],
                slit: Default::default(),
            }),
            region_refs: Vec::new(),
        }
        .apply(model)
    }

    fn label(&self) -> &str {
        "壁版の割当"
    }
}

/// 壁版割当領域を「版なし」にする。版ありなら壁版の削除も同一 Undo 単位に含める。
pub struct SetWallPlateRegionNoPlate {
    pub region: WallPlateAssignmentRegionId,
}

impl EditCommand for SetWallPlateRegionNoPlate {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let Some(region) = model.wall_assignment_regions.get(self.region) else {
            return Box::new(Noop);
        };
        if region.assignment.is_no_plate() {
            return Box::new(Noop);
        }
        SetWallPlateRegionAssignment {
            region: self.region,
            assignment: sepika_core::model::PlateAssignment::NoPlate,
            plate: None,
            region_refs: Vec::new(),
        }
        .apply(model)
    }

    fn label(&self) -> &str {
        "版なしにする"
    }
}

/// 壁版割当領域の割当を未設定へ戻す。版ありなら壁版の削除も同一 Undo 単位に含める。
pub struct UnsetWallPlateRegion {
    pub region: WallPlateAssignmentRegionId,
}

impl EditCommand for UnsetWallPlateRegion {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let Some(region) = model.wall_assignment_regions.get(self.region) else {
            return Box::new(Noop);
        };
        if region.assignment.is_unset() {
            return Box::new(Noop);
        }
        SetWallPlateRegionAssignment {
            region: self.region,
            assignment: sepika_core::model::PlateAssignment::Unset,
            plate: None,
            region_refs: Vec::new(),
        }
        .apply(model)
    }

    fn label(&self) -> &str {
        "割当を未設定に戻す"
    }
}

/// 割当領域の状態と、それに伴う壁版の生成・削除をまとめて適用する内部コマンド。
/// 逆操作は適用前の状態を復元する自分自身。
///
/// `retain_wall_plates` は取り除いた壁版の `WallRegion.wall_plate_ids` の所属も落とすため、
/// その所属位置を `region_refs` に控えて逆操作で戻す（直後の状態でも `WallRegion` と
/// 割当領域が食い違わないようにする）。
struct SetWallPlateRegionAssignment {
    region: WallPlateAssignmentRegionId,
    assignment: sepika_core::model::PlateAssignment<WallPlateId>,
    plate: Option<sepika_core::model::WallPlate>,
    /// 適用時に取り除く壁版が持っていた `WallRegion.wall_plate_ids` の所属位置
    /// （壁領域添字, リスト内位置）。
    region_refs: Vec<(usize, usize)>,
}

impl EditCommand for SetWallPlateRegionAssignment {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        use sepika_core::model::PlateAssignment;
        let Some(region) = model.wall_assignment_regions.get(self.region) else {
            return Box::new(Noop);
        };
        let previous_assignment = region.assignment;
        let previous_plate = previous_assignment
            .plate()
            .and_then(|id| model.wall_plate(id).cloned());
        match (&self.assignment, &self.plate) {
            (PlateAssignment::Plate(id), Some(plate)) if plate.id == *id => {}
            (PlateAssignment::Unset | PlateAssignment::NoPlate, None) => {}
            _ => return Box::new(Noop),
        }
        let previous_refs = if let Some(previous) = &previous_plate {
            let previous_id = previous.id;
            let refs: Vec<(usize, usize)> = model
                .wall_regions
                .iter()
                .enumerate()
                .flat_map(|(ri, region)| {
                    region
                        .wall_plate_ids
                        .iter()
                        .enumerate()
                        .filter(|(_, pid)| **pid == previous_id)
                        .map(move |(pos, _)| (ri, pos))
                })
                .collect();
            model.retain_wall_plates(|plate| plate.id != previous_id);
            refs
        } else {
            Vec::new()
        };
        if let Some(plate) = &self.plate {
            let insert_at = plate.id.0 as usize;
            if insert_at > model.wall_plates.len() {
                return Box::new(Noop);
            }
            model.visit_wall_plate_ids(|id| {
                if id.0 as usize >= insert_at {
                    id.0 += 1;
                }
            });
            model.wall_plates.insert(insert_at, plate.clone());
        }
        if let Some(region) = model.wall_assignment_regions.get_mut(self.region) {
            region.assignment = self.assignment;
        }
        if let Some(id) = self.assignment.plate() {
            for &(ri, pos) in self.region_refs.iter().rev() {
                if let Some(region) = model.wall_regions.get_mut(ri) {
                    let insert_pos = pos.min(region.wall_plate_ids.len());
                    region.wall_plate_ids.insert(insert_pos, id);
                }
            }
        }
        Box::new(SetWallPlateRegionAssignment {
            region: self.region,
            assignment: previous_assignment,
            plate: previous_plate,
            region_refs: previous_refs,
        })
    }

    fn label(&self) -> &str {
        "割当領域の状態変更"
    }
}

/// 取り付く壁版の張り出し量（`extent`）変更。逆操作は変更前の値への復元。
/// 対象が取り付く壁版でない、存在しない `WallPlateId`、または非有限の
/// 張り出し量は Noop。
///
/// `extent` が `None`（＝階高いっぱい）を許すのは取付き先が床領域（自立壁）の
/// ときだけで、取付き線の壁版に対して渡すと Noop になる。
pub struct SetAttachedWallPlateExtent {
    pub id: WallPlateId,
    pub extent: Option<[f64; 2]>,
}

impl EditCommand for SetAttachedWallPlateExtent {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        use sepika_core::model::WallPlateShape;

        let idx = self.id.index();
        if idx >= model.wall_plates.len() || model.wall_plates[idx].id != self.id {
            return Box::new(Noop);
        }
        let WallPlateShape::Attached { anchor, extent } = &mut model.wall_plates[idx].shape else {
            return Box::new(Noop);
        };
        if !wall_extent_ok(anchor, self.extent) {
            return Box::new(Noop);
        }
        let old = *extent;
        *extent = self.extent;
        Box::new(SetAttachedWallPlateExtent {
            id: self.id,
            extent: old,
        })
    }

    fn label(&self) -> &str {
        "壁版取り付き張り出し量変更"
    }
}

/// 取り付く壁版の取付き先（`anchor`）変更。逆操作は変更前の値への復元。
/// 対象が取り付く壁版でない、存在しない `WallPlateId`、および `wall_anchor_ok`
/// に落ちる場合は Noop。
pub struct SetAttachedWallPlateAnchor {
    pub id: WallPlateId,
    pub anchor: sepika_core::model::RegionAnchor,
}

impl EditCommand for SetAttachedWallPlateAnchor {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        use sepika_core::model::WallPlateShape;

        let idx = self.id.index();
        if idx >= model.wall_plates.len() || model.wall_plates[idx].id != self.id {
            return Box::new(Noop);
        }
        let WallPlateShape::Attached {
            anchor: old,
            extent,
        } = model.wall_plates[idx].shape
        else {
            return Box::new(Noop);
        };
        if !wall_anchor_ok(model, &self.anchor) {
            return Box::new(Noop);
        }
        model.wall_plates[idx].shape = WallPlateShape::Attached {
            anchor: self.anchor,
            extent,
        };
        Box::new(SetAttachedWallPlateAnchor {
            id: self.id,
            anchor: old,
        })
    }

    fn label(&self) -> &str {
        "壁版取り付き先変更"
    }
}

/// 壁版の断面（`section`。板厚・材料を持つ断面）変更。逆操作は変更前の値への
/// 復元。存在しない `WallPlateId`、および実在しない断面を指す割当は Noop
/// （[`SetSlabSection`] と同じ規約）。
///
/// 断面は壁版の自重（板厚 × 材料密度）と、囲まれた壁版では解析要素の生成可否
/// （`sepika_core::wall_expand` は断面未割当の壁版から要素を作らない）を
/// 決めるため、囲まれた壁版・取り付く壁版のどちらにも意味を持つ。
pub struct SetWallPlateSection {
    pub id: WallPlateId,
    pub section: Option<SectionId>,
}

impl EditCommand for SetWallPlateSection {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let idx = self.id.index();
        if idx >= model.wall_plates.len() || model.wall_plates[idx].id != self.id {
            return Box::new(Noop);
        }
        if let Some(reason) = crate::refs::rc_plate_section_error(
            model,
            self.section,
            sepika_core::model::FrameSectionUse::Wall,
            self.id,
        ) {
            return Box::new(RejectedEdit(reason));
        }
        if !crate::refs::plate_section_ref_ok(model, self.section) {
            return Box::new(Noop);
        }
        let old = model.wall_plates[idx].section;
        model.wall_plates[idx].section = self.section;
        Box::new(SetWallPlateSection {
            id: self.id,
            section: old,
        })
    }

    fn label(&self) -> &str {
        "壁版断面変更"
    }
}

/// 壁版の属性（開口面積・個別開口・開口部重量・耐震スリット）を
/// 一括変更する。逆操作は変更前の値への復元。存在しない `WallPlateId` は Noop。
///
/// 開口の 4 つの値をひとまとめにするのは、`openings`（個別開口）が非空のとき
/// `opening_area` が無視されるという相互依存があるためである
/// （[`sepika_core::model::WallPlate::total_opening_area`]）。別々のコマンドに
/// 分けると、undo の途中に「個別開口だけ戻って面積が残る」という、利用者が
/// 一度も入力していない組み合わせが現れうる。
///
/// `slit`（耐震スリット）は囲まれた壁版（`Enclosed`）でだけ意味を持つ。辺ごとの
/// 縁切りを表す指定で、切れている辺の部材へは剛性算入せず、自重も伝えない。
/// 4 辺すべてが一体でなければ耐震壁としても成立しない
/// （`sepika_element::wall::misc_wall`）。取り付く壁版（`Attached`。腰壁・垂れ壁・
/// パラペット・自立壁）は柱・梁と接する 4 辺を持たないため効かない。
/// GUI は取り付く壁版でこの入力欄自体を出さないが、コマンドは形によらず値を
/// そのまま保存する（`WallPlate` が形によらず同じフィールドを持つ設計〔D3〕を
/// コマンド側で崩さないため）。
pub struct SetWallPlateAttrs {
    pub src_wall_detailing_confirmed: bool,
    pub src_steel_plate: Option<sepika_core::model::SrcWallSteelPlate>,
    pub dl_support: Option<sepika_core::model::WallDlSupport>,
    pub self_weight_shares: Vec<f64>,
    pub id: WallPlateId,
    pub opening_area: f64,
    pub opening_weight: f64,
    pub openings: Vec<sepika_core::model::WallOpening>,
    /// 仕上げ・増打ち等の面荷重（`WallPlate::loads`）。
    pub loads: Vec<sepika_core::model::AreaLoad>,
    pub slit: sepika_core::model::WallSlit,
}

impl EditCommand for SetWallPlateAttrs {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let idx = self.id.index();
        if idx >= model.wall_plates.len() || model.wall_plates[idx].id != self.id {
            return Box::new(Noop);
        }
        let plate = &mut model.wall_plates[idx];
        let old = SetWallPlateAttrs {
            src_wall_detailing_confirmed: plate.src_wall_detailing_confirmed,
            src_steel_plate: plate.src_steel_plate,
            dl_support: plate.dl_support,
            self_weight_shares: plate.self_weight_shares.clone(),
            id: self.id,
            opening_area: plate.opening_area,
            opening_weight: plate.opening_weight,
            openings: plate.openings.clone(),
            loads: plate.loads.clone(),
            slit: plate.slit,
        };
        plate.opening_area = self.opening_area;
        plate.src_wall_detailing_confirmed = self.src_wall_detailing_confirmed;
        plate.src_steel_plate = self.src_steel_plate;
        plate.opening_weight = self.opening_weight;
        plate.openings = self.openings.clone();
        plate.loads = self.loads.clone();
        plate.slit = self.slit;
        plate.self_weight_shares = self.self_weight_shares.clone();
        plate.dl_support = self.dl_support;
        Box::new(old)
    }

    fn label(&self) -> &str {
        "壁版属性変更"
    }
}

/// 床板の用途（`usage`。積載荷重プリセット）変更。逆操作は変更前の値への復元。
/// 存在しない `SlabId` は Noop。
pub struct SetSlabUsage {
    pub id: SlabId,
    pub usage: Option<sepika_core::model::SlabUsage>,
}

/// 床板の基準階とFLからの上面偏心 `[mm]` を変更する。未入力は保持し、不正値は拒否する。
pub struct SetSlabPlacement {
    pub id: SlabId,
    pub reference_story: Option<sepika_core::ids::StoryId>,
    pub vertical_eccentricity_mm: Option<f64>,
}

impl EditCommand for SetSlabPlacement {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        if self
            .vertical_eccentricity_mm
            .is_some_and(|v| !v.is_finite())
            || self
                .reference_story
                .is_some_and(|id| !model.stories.iter().any(|s| s.id == id))
        {
            return Box::new(RejectedEdit(format!(
                "床板 {}: 基準階または鉛直偏心が不正です",
                self.id.0
            )));
        }
        let Some(slab) = model.slabs.iter_mut().find(|s| s.id == self.id) else {
            return Box::new(Noop);
        };
        if slab.reference_story == self.reference_story
            && slab.vertical_eccentricity_mm == self.vertical_eccentricity_mm
        {
            return Box::new(Noop);
        }
        let inverse = RestoreSlabPlacement {
            id: self.id,
            reference_story: slab.reference_story,
            vertical_eccentricity_mm: slab.vertical_eccentricity_mm,
        };
        slab.reference_story = self.reference_story;
        slab.vertical_eccentricity_mm = self.vertical_eccentricity_mm;
        Box::new(inverse)
    }
    fn label(&self) -> &str {
        "床板鉛直配置変更"
    }
}

struct RestoreSlabPlacement {
    id: SlabId,
    reference_story: Option<sepika_core::ids::StoryId>,
    vertical_eccentricity_mm: Option<f64>,
}

impl EditCommand for RestoreSlabPlacement {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let Some(slab) = model.slabs.iter_mut().find(|s| s.id == self.id) else {
            return Box::new(Noop);
        };
        Box::new(Self {
            id: self.id,
            reference_story: std::mem::replace(&mut slab.reference_story, self.reference_story),
            vertical_eccentricity_mm: std::mem::replace(
                &mut slab.vertical_eccentricity_mm,
                self.vertical_eccentricity_mm,
            ),
        })
    }
    fn label(&self) -> &str {
        "床板鉛直配置の復元"
    }
}

impl EditCommand for SetSlabUsage {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let idx = self.id.index();
        if idx >= model.slabs.len() || model.slabs[idx].id != self.id {
            return Box::new(Noop);
        }
        let old = model.slabs[idx].plate.usage;
        model.slabs[idx].plate.usage = self.usage;
        Box::new(SetSlabUsage {
            id: self.id,
            usage: old,
        })
    }

    fn label(&self) -> &str {
        "床板用途変更"
    }
}

/// 床板の断面（`section`。板厚・コンクリート材料を持つ断面）変更。
/// 逆操作は変更前の値への復元。存在しない `SlabId`、および実在しない断面を
/// 指す割当は Noop（crate::refs の規約）。
pub struct SetSlabSection {
    pub id: SlabId,
    pub section: Option<SectionId>,
}

impl EditCommand for SetSlabSection {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let idx = self.id.index();
        if idx >= model.slabs.len() || model.slabs[idx].id != self.id {
            return Box::new(Noop);
        }
        if let Some(reason) = crate::refs::rc_plate_section_error(
            model,
            self.section,
            sepika_core::model::FrameSectionUse::Slab,
            self.id,
        ) {
            return Box::new(RejectedEdit(reason));
        }
        if !crate::refs::plate_section_ref_ok(model, self.section) {
            return Box::new(Noop);
        }
        let old = model.slabs[idx].plate.section;
        model.slabs[idx].plate.section = self.section;
        Box::new(SetSlabSection {
            id: self.id,
            section: old,
        })
    }

    fn label(&self) -> &str {
        "床板断面変更"
    }
}

/// 建物共通のRC壁終局せん断耐力方式を変更する。逆操作は変更前の方式へ復元する。
pub struct SetRcWallShearMethod {
    pub method: sepika_core::model::RcWallShearMethod,
}

impl EditCommand for SetRcWallShearMethod {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let old = std::mem::replace(&mut model.stress_cfg.rc_wall_shear_method, self.method);
        Box::new(Self { method: old })
    }

    fn label(&self) -> &str {
        "RC壁終局せん断耐力方式変更"
    }
}

/// 自立壁n倍法の係数・建物共通の方式・各層の代表内柱指定を一括変更する。
pub struct SetMiscWallConditions {
    pub n: Option<f64>,
    pub method: sepika_core::model::MiscWallStiffnessMethod,
    pub representatives: Vec<sepika_core::model::MiscWallRepresentativeColumn>,
}

impl EditCommand for SetMiscWallConditions {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let mut cfg = model.stress_cfg.clone();
        cfg.misc_wall_n = self.n;
        cfg.misc_wall_method = self.method;
        cfg.misc_wall_representatives = self.representatives.clone();
        if let Err(reason) = cfg.validate_misc_wall_n() {
            return Box::new(crate::RejectedEdit(reason));
        }
        if cfg == model.stress_cfg {
            return Box::new(crate::Noop);
        }
        let old = std::mem::replace(&mut model.stress_cfg, cfg);
        Box::new(Self {
            n: old.misc_wall_n,
            method: old.misc_wall_method,
            representatives: old.misc_wall_representatives,
        })
    }
    fn label(&self) -> &str {
        "自立壁のn倍法条件変更"
    }
}

/// 床板の上端実配筋を変更する。未確認と、確認済みで該当筋がない状態を区別する。
pub struct SetSlabTopReinforcement {
    pub id: SlabId,
    pub layout: Option<sepika_core::model::SlabTopReinforcement>,
}

impl EditCommand for SetSlabTopReinforcement {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let Some(slab) = model
            .slabs
            .get_mut(self.id.index())
            .filter(|slab| slab.id == self.id)
        else {
            return Box::new(Noop);
        };
        if self.layout.as_ref().is_some_and(|layout| {
            layout.monolithic_pour.trim().is_empty()
                || layout.straight_bars.iter().any(|bar| {
                    bar.grade.trim().is_empty()
                        || !bar.yield_strength_n_mm2.is_finite()
                        || bar.yield_strength_n_mm2 <= 0.0
                        || bar
                            .bond_yield_strength_n_mm2
                            .is_some_and(|v| !v.is_finite() || v <= bar.yield_strength_n_mm2)
                        || !bar.ends_mm.iter().flatten().all(|coord| coord.is_finite())
                        || bar.ends_mm[0] == bar.ends_mm[1]
                })
        }) {
            return Box::new(RejectedEdit(
                "打設区分・鉄筋の両端座標と材種・降伏点を確認してください".into(),
            ));
        }
        if slab.plate.top_reinforcement == self.layout {
            return Box::new(Noop);
        }
        Box::new(Self {
            id: self.id,
            layout: std::mem::replace(&mut slab.plate.top_reinforcement, self.layout.clone()),
        })
    }

    fn label(&self) -> &str {
        "床板上端実配筋変更"
    }
}

#[cfg(test)]
mod misc_wall_condition_tests {
    use super::*;
    use sepika_core::ids::{ElemId, StoryId};
    use sepika_core::model::{MiscWallRepresentativeColumn, MiscWallStiffnessMethod};

    #[test]
    fn n倍法の方式と指定柱は一括undo_redoできる() {
        let mut model = Model::default();
        let before = model.stress_cfg.clone();
        let command = SetMiscWallConditions {
            n: Some(2.0),
            method: MiscWallStiffnessMethod::RepresentativeColumn,
            representatives: vec![MiscWallRepresentativeColumn {
                story: StoryId(1),
                column: ElemId(3),
            }],
        };
        let undo = command.apply(&mut model);
        let chosen = model.stress_cfg.clone();
        let redo = undo.apply(&mut model);
        assert_eq!(model.stress_cfg, before);
        redo.apply(&mut model);
        assert_eq!(model.stress_cfg, chosen);
        let invalid = SetMiscWallConditions {
            n: Some(0.5),
            method: MiscWallStiffnessMethod::StoryColumns,
            representatives: vec![],
        };
        assert!(invalid.apply(&mut model).rejection().is_some());
        assert_eq!(model.stress_cfg, chosen);
    }
}
