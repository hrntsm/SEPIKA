//! 壁（雑壁・壁属性）およびその他の編集コマンド。

use super::*;
use sepika_core::ids::*;

pub struct SetElasticMembers(pub Vec<sepika_core::model::ElasticMember>);

impl EditCommand for SetElasticMembers {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        Box::new(Self(std::mem::replace(
            &mut model.elastic_members,
            self.0.clone(),
        )))
    }
    fn label(&self) -> &str {
        "材端条件・部材剛性の変更"
    }
}

pub struct SetPanelOverrides(pub Vec<(NodeId, sepika_core::model::PanelZoneMode)>);

impl EditCommand for SetPanelOverrides {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        Box::new(Self(std::mem::replace(
            &mut model.panel_overrides,
            self.0.clone(),
        )))
    }
    fn label(&self) -> &str {
        "節点別の仕口パネル設定"
    }
}

/// 梁要素の方向別剛域長と各端の出所を設定する。
pub struct SetMemberRigidZone {
    pub elem: ElemId,
    pub zone: sepika_core::model::RigidZone,
}

impl EditCommand for SetMemberRigidZone {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let Some(member) = model
            .elements
            .iter_mut()
            .find(|e| e.id == self.elem && e.kind == sepika_core::model::ElementKind::Beam)
        else {
            return Box::new(Noop);
        };
        let old = member.rigid_zone;
        member.rigid_zone = sepika_core::model::RigidZone {
            length_i: self.zone.length_i,
            length_j: self.zone.length_j,
            local_z_mm: self.zone.local_z_mm,
            local_z_source: self.zone.local_z_source,
            source_i: self.zone.source_i,
            source_j: self.zone.source_j,
            ..old
        };
        Box::new(Self {
            elem: self.elem,
            zone: old,
        })
    }
    fn label(&self) -> &str {
        "方向別剛域長の変更"
    }
}

pub struct SetSlitFactors {
    pub elem: ElemId,
    pub planes: [Option<[f64; 2]>; 2],
}

impl EditCommand for SetSlitFactors {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        if model.element(self.elem).is_none()
            || self
                .planes
                .iter()
                .flatten()
                .flatten()
                .any(|v| !v.is_finite() || *v <= 0.)
        {
            return Box::new(Noop);
        }
        let planes = model.slit_factors(self.elem);
        model.set_slit_factors(self.elem, self.planes);
        Box::new(Self {
            elem: self.elem,
            planes,
        })
    }
    fn label(&self) -> &str {
        "完全スリット付き部材の剛性倍率変更"
    }
}

pub struct SetRcFrameStiffness {
    pub settings: sepika_core::model::RcFrameStiffness,
}

impl EditCommand for SetRcFrameStiffness {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        Box::new(Self {
            settings: std::mem::replace(&mut model.stress_cfg.rc_frame_stiffness, self.settings),
        })
    }

    fn label(&self) -> &str {
        "RC柱梁の曲げ・せん断剛性の算定方式変更"
    }
}

pub struct SetRcColumnRankMethod(pub sepika_core::model::RcColumnRankMethod);

impl EditCommand for SetRcColumnRankMethod {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        Box::new(Self(std::mem::replace(
            &mut model.stress_cfg.rc_column_rank_method,
            self.0,
        )))
    }
    fn label(&self) -> &str {
        "RC柱の部材種別の形状条件変更"
    }
}

pub struct SetRcWingShearMethod(pub sepika_core::model::RcWingShearMethod);

impl EditCommand for SetRcWingShearMethod {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        Box::new(Self(std::mem::replace(
            &mut model.stress_cfg.rc_wing_shear_method,
            self.0,
        )))
    }
    fn label(&self) -> &str {
        "袖壁付き柱の平均せん断応力度の算定方式変更"
    }
}

pub struct SetRcColumnShearMethod(pub sepika_core::model::RcColumnShearMethod);

impl EditCommand for SetRcColumnShearMethod {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        Box::new(Self(std::mem::replace(
            &mut model.stress_cfg.rc_column_shear_method,
            self.0,
        )))
    }
    fn label(&self) -> &str {
        "矩形RC柱の終局せん断耐力の算定方式変更"
    }
}

pub struct SetSteelShearCombination(pub sepika_core::model::SteelShearCombination);

impl EditCommand for SetSteelShearCombination {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        Box::new(Self(std::mem::replace(
            &mut model.stress_cfg.steel_shear_combination,
            self.0,
        )))
    }

    fn label(&self) -> &str {
        "鋼部材と接合部パネルの二方向せん断の合成方法を変更"
    }
}

pub struct SetBoxShearArea(pub sepika_core::model::BoxShearArea);

impl EditCommand for SetBoxShearArea {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        Box::new(Self(std::mem::replace(
            &mut model.stress_cfg.box_shear_area,
            self.0,
        )))
    }
    fn label(&self) -> &str {
        "角形鋼管の許容せん断用断面の変更"
    }
}

pub struct SetWallShearAreaMethod {
    pub method: sepika_core::model::WallShearAreaMethod,
}

impl EditCommand for SetWallShearAreaMethod {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        Box::new(Self {
            method: std::mem::replace(&mut model.stress_cfg.wall_shear_area_method, self.method),
        })
    }

    fn label(&self) -> &str {
        "耐震壁の面内有効せん断断面積の算定方式変更"
    }
}

/// 部材の剛域と、その算定に壁を含めるかを設定する。
pub struct SetRigidZones {
    pub enabled: bool,
    pub consider_walls: bool,
    pub full_span_girder_loads: bool,
}

impl EditCommand for SetRigidZones {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let cfg = &mut model.stress_cfg;
        Box::new(Self {
            enabled: std::mem::replace(&mut cfg.consider_rigid_zones, self.enabled),
            full_span_girder_loads: std::mem::replace(
                &mut cfg.full_span_girder_loads,
                self.full_span_girder_loads,
            ),
            consider_walls: std::mem::replace(
                &mut cfg.rigid_zone_consider_walls,
                self.consider_walls,
            ),
        })
    }

    fn label(&self) -> &str {
        "剛域の設定変更"
    }
}

/// 加力方向・符号ごとの脆性部材指定と確認根拠を一緒に変更する。
pub struct SetRcBrittleSelection {
    pub slot: usize,
    pub selection: sepika_core::model::RcBrittleSelection,
}

impl EditCommand for SetRcBrittleSelection {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let Some(slot) = model.stress_cfg.rc_brittle.get_mut(self.slot) else {
            return Box::new(Noop);
        };
        Box::new(Self {
            slot: self.slot,
            selection: std::mem::replace(slot, self.selection.clone()),
        })
    }

    fn label(&self) -> &str {
        "脆性部材の指定変更"
    }
}

pub struct SetSlabLoads {
    pub id: SlabId,
    pub loads: Vec<sepika_core::model::AreaLoad>,
}

fn valid_loads(loads: &[sepika_core::model::AreaLoad]) -> bool {
    loads
        .iter()
        .all(|l| !l.kind.trim().is_empty() && l.value.is_finite() && l.value >= 0.)
        && loads.iter().map(|l| l.value).sum::<f64>().is_finite()
}

impl EditCommand for SetSlabLoads {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let Some(s) = model
            .slabs
            .get_mut(self.id.index())
            .filter(|s| s.id == self.id)
        else {
            return Box::new(RejectedEdit("床板がありません".into()));
        };
        if !valid_loads(&self.loads) {
            return Box::new(RejectedEdit(
                "内訳名と非負の有限な面荷重を指定してください".into(),
            ));
        }
        Box::new(Self {
            id: self.id,
            loads: std::mem::replace(&mut s.plate.loads, self.loads.clone()),
        })
    }
    fn label(&self) -> &str {
        "床板の固定荷重変更"
    }
}

pub struct SetFloorLoadSet {
    pub name: String,
    pub set: Option<sepika_core::model::FloorLoadSet>,
}
impl EditCommand for SetFloorLoadSet {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let set = if let Some(set) = &self.set {
            if self.name.trim().is_empty()
                || !valid_loads(&set.loads)
                || set.section.is_some_and(|id| model.section(id).is_none())
            {
                return Box::new(RejectedEdit(
                    "床荷重の符号・内訳・断面を確認してください".into(),
                ));
            }
            model.floor_load_sets.insert(self.name.clone(), set.clone())
        } else {
            model.floor_load_sets.remove(&self.name)
        };
        Box::new(Self {
            name: self.name.clone(),
            set,
        })
    }
    fn label(&self) -> &str {
        "床荷重の登録変更"
    }
}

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
        let Some(idx) = model.load_case_index(self.id) else {
            return Box::new(Noop);
        };
        if sepika_core::model::standard_seismic_case_axis(&model.load_cases[idx].name).is_some() {
            return Box::new(RejectedEdit(format!(
                "荷重ケース「{}」は Ai 地震力の自動生成専用です",
                model.load_cases[idx].name
            )));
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
/// 復元、[`RestoreLoadCaseContent`]）。見つからなければ未使用の番号で末尾に追加する。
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
                .all(|l| crate::refs::element_at_id(model, l.elem).is_some())
        {
            return Box::new(Noop);
        }
        if let Some(idx) = model.load_cases.iter().position(|lc| lc.name == self.name) {
            let old = model.load_cases[idx].clone();
            model.load_cases[idx].apply_generated_kind(self.kind);
            model.load_cases[idx].replace_auto_loads(self.nodal.clone(), self.member.clone());
            Box::new(RestoreLoadCaseContent { old })
        } else {
            let Some(new_id) = model.next_load_case_id() else {
                return Box::new(Noop);
            };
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
        let Some(idx) = model.load_case_index(self.old.id) else {
            return Box::new(Noop);
        };
        let replaced = std::mem::replace(&mut model.load_cases[idx], self.old.clone());
        Box::new(RestoreLoadCaseContent { old: replaced })
    }

    fn label(&self) -> &str {
        "荷重ケース内容の復元"
    }
}

pub struct SetWeightSettings(pub sepika_core::model::WeightSettings);
impl EditCommand for SetWeightSettings {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        if let Err(reason) = self.0.validate(model) {
            return Box::new(RejectedEdit(reason));
        }
        Box::new(Self(std::mem::replace(
            &mut model.weight_settings,
            self.0.clone(),
        )))
    }
    fn label(&self) -> &str {
        "自重条件と付加重量"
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
        let layout = model.take_wall_layout(self.id);
        let target = self.id.0;
        model.visit_wall_plate_ids(|id| {
            if id.0 > target {
                id.0 -= 1;
            }
        });

        Box::new(InsertWallPlate {
            layout,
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
    pub layout: Option<sepika_core::model::WallLayout>,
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
        if let Some(row) = &self.layout {
            model.put_wall_layout(row.clone());
        }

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

/// 壁版割当領域へ壁版を割り当てる。壁版を末尾に生成し、領域の状態を
/// `Plate(生成した壁版)` へ変える。領域が無い、または既に版ありのときは Noop。
pub struct AssignWallPlateToRegion {
    pub region: WallPlateAssignmentRegionId,
    pub section: Option<SectionId>,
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
        if model
            .wall_assignment_region_coords(self.region)
            .is_none_or(|coords| coords.len() < 3)
        {
            return Box::new(Noop);
        }
        let new_id = WallPlateId(model.wall_plates.len() as u32);
        SetWallPlateRegionAssignment {
            layout: None,
            region: self.region,
            assignment: sepika_core::model::PlateAssignment::Plate(new_id),
            plate: Some(sepika_core::model::WallPlate {
                opening_height_uses_beam_tops: false,
                dl_support: None,
                self_weight_shares: Vec::new(),
                id: new_id,
                section: self.section,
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
            layout: None,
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
            layout: None,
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
    layout: Option<sepika_core::model::WallLayout>,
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
        let layout = previous_plate
            .as_ref()
            .and_then(|p| model.take_wall_layout(p.id));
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
            if let Some(row) = &self.layout {
                model.put_wall_layout(row.clone());
            }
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
            layout,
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

/// 壁版の断面を変更する。存在しない壁版または断面を指定すると変更しない。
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

/// 壁版の属性（個別開口・開口部重量・耐震スリット等）を
/// 一括変更する。逆操作は変更前の値への復元。存在しない `WallPlateId` は Noop。
pub struct SetWallPlateAttrs {
    pub opening_height_uses_beam_tops: bool,
    pub dl_support: Option<sepika_core::model::WallDlSupport>,
    pub self_weight_shares: Vec<f64>,
    pub id: WallPlateId,
    pub opening_weight: f64,
    pub openings: Vec<sepika_core::model::WallOpening>,
    /// 仕上げ・増打ち等の面荷重（`WallPlate::loads`）。
    pub loads: Vec<sepika_core::model::AreaLoad>,
    pub slit: sepika_core::model::WallSlit,
}

pub struct SetWallInput {
    pub plate: sepika_core::model::WallPlate,
    pub layout: sepika_core::model::WallLayout,
}

impl EditCommand for SetWallInput {
    fn label(&self) -> &str {
        "壁版と開口の編集"
    }
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let id = self.plate.id;
        if self.layout.id != id || model.wall_plate(id).is_none() {
            return Box::new(RejectedEdit("編集対象の壁版がありません".into()));
        }
        let previous = std::mem::replace(&mut model.wall_plates[id.index()], self.plate.clone());
        let layout = model
            .take_wall_layout(id)
            .unwrap_or_else(|| sepika_core::model::WallLayout::new(id));
        model.put_wall_layout(self.layout.clone());
        if let Err(reason) = model.validate_wall_plate_openings() {
            model.wall_plates[id.index()] = previous;
            model.put_wall_layout(layout);
            return Box::new(RejectedEdit(reason));
        }
        Box::new(Self {
            plate: previous,
            layout,
        })
    }
}

impl EditCommand for SetWallPlateAttrs {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let idx = self.id.index();
        if idx >= model.wall_plates.len() || model.wall_plates[idx].id != self.id {
            return Box::new(Noop);
        }
        for opening in &self.openings {
            if let Err(reason) = opening.validate() {
                return Box::new(RejectedEdit(reason.into()));
            }
        }
        if model
            .wall_layout(self.id)
            .is_some_and(|row| !row.openings.is_empty())
            && self.openings != model.wall_plates[idx].openings
        {
            return Box::new(RejectedEdit(
                "開口符号・スリットの対応を確認できる新画面で変更してください".into(),
            ));
        }
        let plate = &mut model.wall_plates[idx];
        let old = SetWallPlateAttrs {
            opening_height_uses_beam_tops: plate.opening_height_uses_beam_tops,
            dl_support: plate.dl_support,
            self_weight_shares: plate.self_weight_shares.clone(),
            id: self.id,
            opening_weight: plate.opening_weight,
            openings: plate.openings.clone(),
            loads: plate.loads.clone(),
            slit: plate.slit,
        };
        plate.opening_weight = self.opening_weight;
        plate.openings = self.openings.clone();
        plate.opening_height_uses_beam_tops = self.opening_height_uses_beam_tops;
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
        self.set(model, sepika_core::model::SlabDatum::Fl)
    }
    fn label(&self) -> &str {
        "床板鉛直配置変更"
    }
}

pub struct SetSlabDatum {
    pub placement: SetSlabPlacement,
    pub datum: sepika_core::model::SlabDatum,
}
impl EditCommand for SetSlabDatum {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let inverse = self.placement.set(model, self.datum);
        if inverse.rejection().is_none()
            && !inverse.is_noop()
            && self.placement.vertical_eccentricity_mm.is_some()
        {
            if let Err(e) = model.slab_top_z_mm(self.placement.id) {
                inverse.apply(model);
                return Box::new(RejectedEdit(format!("床板 {}　{e}", self.placement.id.0)));
            }
        }
        inverse
    }
    fn label(&self) -> &str {
        "床板上面の基準変更"
    }
}
impl SetSlabPlacement {
    fn set(&self, model: &mut Model, datum: sepika_core::model::SlabDatum) -> Box<dyn EditCommand> {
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
        if slab.plate.datum == datum
            && slab.reference_story == self.reference_story
            && slab.vertical_eccentricity_mm == self.vertical_eccentricity_mm
        {
            return Box::new(Noop);
        }
        let inverse = RestoreSlabPlacement {
            datum: std::mem::replace(&mut slab.plate.datum, datum),
            id: self.id,
            reference_story: slab.reference_story,
            vertical_eccentricity_mm: slab.vertical_eccentricity_mm,
        };
        slab.reference_story = self.reference_story;
        slab.vertical_eccentricity_mm = self.vertical_eccentricity_mm;
        Box::new(inverse)
    }
}

struct RestoreSlabPlacement {
    datum: sepika_core::model::SlabDatum,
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
            datum: std::mem::replace(&mut slab.plate.datum, self.datum),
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

/// 床板の断面を変更する。存在しない床板には `Noop`、不正な断面参照には拒否理由を返す。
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

pub struct SetFixedSlabReinforcement {
    pub id: SlabId,
    pub layout: Option<sepika_core::model::FixedSlabReinforcement>,
}

impl EditCommand for SetFixedSlabReinforcement {
    fn affects_calculation(&self, _model: &Model) -> bool {
        false
    }

    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let Some(slab) = model
            .slabs
            .get_mut(self.id.index())
            .filter(|slab| slab.id == self.id)
        else {
            return Box::new(Noop);
        };
        if slab.plate.fixed_reinforcement == self.layout {
            return Box::new(Noop);
        }
        Box::new(Self {
            id: self.id,
            layout: std::mem::replace(&mut slab.plate.fixed_reinforcement, self.layout),
        })
    }

    fn label(&self) -> &str {
        "床板の周辺固定と配筋変更"
    }
}

pub struct SetIrregularity(pub sepika_core::model::IrregularitySettings);

impl EditCommand for SetIrregularity {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        Box::new(Self(std::mem::replace(
            &mut model.stress_cfg.irregularity,
            self.0.clone(),
        )))
    }
    fn label(&self) -> &str {
        "偏心率・剛性率の算定条件変更"
    }
}
