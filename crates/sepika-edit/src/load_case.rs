//! 荷重ケース・荷重組み合わせ・階・スラブの編集コマンド。

use super::*;
use sepika_core::ids::*;

pub(crate) fn retain_load_case_input_origin(
    model: &mut Model,
    index: usize,
    kind_edited: bool,
    inverse: Box<dyn EditCommand>,
) -> Box<dyn EditCommand> {
    use sepika_core::model::LoadCaseOrigin;
    let case = &mut model.load_cases[index];
    let old = case.origin;
    if kind_edited || old == LoadCaseOrigin::Generated {
        case.origin = LoadCaseOrigin::Explicit;
    }
    if case.origin == old {
        return inverse;
    }
    Box::new(CompositeCommand {
        label: inverse.label().into(),
        children: vec![
            inverse,
            Box::new(RestoreLoadCaseOrigin {
                id: case.id,
                origin: old,
            }),
        ],
    })
}

struct RestoreLoadCaseOrigin {
    id: LoadCaseId,
    origin: sepika_core::model::LoadCaseOrigin,
}

impl EditCommand for RestoreLoadCaseOrigin {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let Some(index) = model.load_case_index(self.id) else {
            return Box::new(Noop);
        };
        let case = &mut model.load_cases[index];
        let origin = std::mem::replace(&mut case.origin, self.origin);
        Box::new(Self {
            id: self.id,
            origin,
        })
    }

    fn label(&self) -> &str {
        "荷重ケース入力の復元"
    }
}

/// 未使用の番号で荷重ケースを一覧の末尾に追加する。
pub struct AddLoadCase {
    pub name: String,
}

impl EditCommand for AddLoadCase {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        if sepika_core::model::standard_seismic_case_axis(&self.name).is_some() {
            return Box::new(RejectedEdit(format!(
                "荷重ケース「{}」は Ai 地震力の自動生成専用です",
                self.name
            )));
        }
        let Some(new_id) = model.next_load_case_id() else {
            return Box::new(Noop);
        };
        model.load_cases.push(sepika_core::model::LoadCase {
            origin: Default::default(),
            kind: Default::default(),
            id: new_id,
            name: self.name.clone(),
            nodal: Vec::new(),
            member: Vec::new(),
        });
        Box::new(DeleteLoadCase { id: new_id })
    }

    fn label(&self) -> &str {
        "荷重ケース追加"
    }
}

/// 参照されていない荷重ケースを削除する。番号と一覧位置がすべて一致する場合だけ欠番を詰める。
pub struct DeleteLoadCase {
    pub id: LoadCaseId,
}

impl EditCommand for DeleteLoadCase {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let Some(index) = model.load_case_index(self.id) else {
            return Box::new(Noop);
        };
        if load_case_in_use(model, self.id) {
            return Box::new(Noop);
        }
        let compact = model
            .load_cases
            .iter()
            .enumerate()
            .all(|(index, case)| case.id.index() == index);
        let old = model.load_cases.remove(index);
        if compact {
            shift_load_case_ids(model, |id| {
                if id.0 > self.id.0 {
                    id.0 -= 1;
                }
            });
        }
        Box::new(InsertLoadCase {
            index,
            old,
            compact,
        })
    }

    fn label(&self) -> &str {
        "荷重ケース削除"
    }
}

struct InsertLoadCase {
    index: usize,
    old: sepika_core::model::LoadCase,
    compact: bool,
}

impl EditCommand for InsertLoadCase {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        if self.index > model.load_cases.len() {
            return Box::new(Noop);
        }
        let id = self.old.id;
        if self.compact {
            shift_load_case_ids(model, |case| {
                if case.0 >= id.0 {
                    case.0 += 1;
                }
            });
        } else if model.load_cases.iter().any(|case| case.id == id) {
            return Box::new(Noop);
        }
        model.load_cases.insert(self.index, self.old.clone());
        Box::new(DeleteLoadCase { id })
    }

    fn label(&self) -> &str {
        "荷重ケース削除の取り消し"
    }
}

fn load_case_in_use(model: &Model, id: LoadCaseId) -> bool {
    model.load_case_referenced_by_combination(id)
        || model
            .post_design_inputs
            .iter()
            .any(|i| i.lateral_loads.iter().any(|load| load.case == id))
}

/// モデル内の全ての `LoadCaseId` 参照（ケース自身の ID を含む）に `f` を適用する。
fn shift_load_case_ids(model: &mut Model, mut f: impl FnMut(&mut LoadCaseId)) {
    for input in &mut model.post_design_inputs {
        for load in &mut input.lateral_loads {
            f(&mut load.case);
        }
    }
    for lc in &mut model.load_cases {
        f(&mut lc.id);
    }
    for combo in &mut model.combinations {
        for (lcid, _) in &mut combo.terms {
            f(lcid);
        }
    }
}

/// 組合せIDを維持したまま名称と荷重項を更新する。
pub struct SetCombinationTerms {
    pub id: sepika_core::ids::LoadCombinationId,
    pub name: String,
    pub terms: Vec<(LoadCaseId, f64)>,
}
impl EditCommand for SetCombinationTerms {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let Some(combo) = model.combinations.iter_mut().find(|c| c.id == self.id) else {
            return Box::new(Noop);
        };
        Box::new(Self {
            id: self.id,
            name: std::mem::replace(&mut combo.name, self.name.clone()),
            terms: std::mem::replace(&mut combo.terms, self.terms.clone()),
        })
    }
    fn label(&self) -> &str {
        "荷重組合せの編集"
    }
}

/// 荷重組合せ追加。末尾に追加する。逆操作は末尾の組合せ削除。
///
/// 組合せの `LoadCaseId` 参照はダングリングチェックの対象外であり、既存の
/// [`DeleteLoadCase`] が参照側で削除を防ぐことで整合性を保っている）。
pub struct AddCombination {
    pub combo: sepika_core::model::LoadCombination,
}

impl EditCommand for AddCombination {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let mut combo = self.combo.clone();
        if model.combinations.iter().any(|c| c.id == combo.id) {
            let ids: std::collections::HashSet<_> =
                model.combinations.iter().map(|c| c.id).collect();
            combo.id = (0..=u32::MAX)
                .map(sepika_core::ids::LoadCombinationId)
                .find(|id| !ids.contains(id))
                .expect("荷重組合せIDが枯渇しました");
        }
        model.combinations.push(combo);
        let index = model.combinations.len() - 1;
        Box::new(DeleteCombination { index })
    }

    fn label(&self) -> &str {
        "荷重組合せ追加"
    }
}

pub struct SetCombinationDisplayOnly {
    pub index: usize,
    pub display_only: bool,
}

impl EditCommand for SetCombinationDisplayOnly {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let Some(combo) = model.combinations.get_mut(self.index) else {
            return Box::new(Noop);
        };
        Box::new(Self {
            index: self.index,
            display_only: std::mem::replace(&mut combo.display_only, self.display_only),
        })
    }

    fn affects_calculation(&self, _model: &sepika_core::model::Model) -> bool {
        false
    }

    fn label(&self) -> &str {
        "組合せの断面検定対象を変更"
    }
}

/// 保存組合せを削除し、選択参照を同じ組合せへ保つ。選択対象の削除時は未指定へ戻す。
pub struct DeleteCombination {
    pub index: usize,
}
impl EditCommand for DeleteCombination {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        if self.index >= model.combinations.len() {
            return Box::new(Noop);
        }
        let post_combinations = model
            .post_design_inputs
            .iter()
            .map(|i| (i.member, i.combinations.clone()))
            .collect();
        for input in &mut model.post_design_inputs {
            input.combinations.retain(|(idx, _)| *idx != self.index);
            for (idx, _) in &mut input.combinations {
                if *idx > self.index {
                    *idx -= 1;
                }
            }
        }
        let selection = model.ultimate_gravity_combination;
        let combo = model.combinations.remove(self.index);
        model.ultimate_gravity_combination = selection.and_then(|index| {
            if index == self.index {
                None
            } else {
                Some(index - usize::from(index > self.index))
            }
        });
        Box::new(InsertCombination {
            index: self.index,
            combo,
            selection,
            post_combinations,
        })
    }
    fn label(&self) -> &str {
        "荷重組合せ削除"
    }
}

/// 削除した組合せと重力参照選択を復元する。
pub struct InsertCombination {
    pub index: usize,
    pub combo: sepika_core::model::LoadCombination,
    selection: Option<usize>,
    post_combinations: Vec<(SecondaryMemberId, Vec<(usize, bool)>)>,
}
impl EditCommand for InsertCombination {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        if self.index > model.combinations.len() {
            return Box::new(Noop);
        }
        for input in &mut model.post_design_inputs {
            if let Some((_, combinations)) = self
                .post_combinations
                .iter()
                .find(|(id, _)| *id == input.member)
            {
                input.combinations = combinations.clone();
            } else {
                for (idx, _) in &mut input.combinations {
                    if *idx >= self.index {
                        *idx += 1;
                    }
                }
            }
        }
        model.combinations.insert(self.index, self.combo.clone());
        model.ultimate_gravity_combination = self.selection;
        Box::new(DeleteCombination { index: self.index })
    }
    fn label(&self) -> &str {
        "荷重組合せ削除の取り消し"
    }
}

/// 終局需要・増分初期重力の保存長期組合せを選択する。
pub struct SetUltimateGravityCombination {
    pub index: Option<usize>,
}
impl EditCommand for SetUltimateGravityCombination {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let index = std::mem::replace(&mut model.ultimate_gravity_combination, self.index);
        Box::new(Self { index })
    }
    fn label(&self) -> &str {
        "終局重力組合せの選択"
    }
}

/// 床板割当領域へ床板を割り当てる。床板を末尾に生成し、領域の状態を
/// `Plate(生成した床板)` へ変える。領域が無い、または既に版ありのときは Noop。
pub struct AssignSlabToFloorPlateRegion {
    pub region: FloorPlateAssignmentRegionId,
    pub plate: sepika_core::model::SlabPlate,
}

impl EditCommand for AssignSlabToFloorPlateRegion {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let Some(region) = model.floor_assignment_regions.get(self.region) else {
            return Box::new(Noop);
        };
        if region.assignment.plate().is_some() {
            return Box::new(Noop);
        }
        if let Some(reason) = crate::refs::rc_plate_section_error(
            model,
            self.plate.section,
            sepika_core::model::FrameSectionUse::Slab,
            SlabId(model.slabs.len() as u32),
        ) {
            return Box::new(crate::RejectedEdit(reason));
        }
        if model
            .floor_assignment_region_coords(self.region)
            .is_none_or(|coords| coords.len() < 3)
        {
            return Box::new(Noop);
        }
        let new_id = SlabId(model.slabs.len() as u32);
        SetFloorPlateRegionAssignment {
            region: self.region,
            assignment: sepika_core::model::PlateAssignment::Plate(new_id),
            slab: Some(sepika_core::model::Slab {
                id: new_id,
                plate: self.plate.clone(),
                reference_story: None,
                vertical_eccentricity_mm: None,
            }),
            region_refs: Vec::new(),
        }
        .apply(model)
    }

    fn label(&self) -> &str {
        "床板の割当"
    }
}

/// 床板割当領域を「版なし」にする。版ありなら床板の削除も同一 Undo 単位に含める。
pub struct SetFloorPlateRegionNoPlate {
    pub region: FloorPlateAssignmentRegionId,
}

impl EditCommand for SetFloorPlateRegionNoPlate {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let Some(region) = model.floor_assignment_regions.get(self.region) else {
            return Box::new(Noop);
        };
        if region.assignment.is_no_plate() {
            return Box::new(Noop);
        }
        SetFloorPlateRegionAssignment {
            region: self.region,
            assignment: sepika_core::model::PlateAssignment::NoPlate,
            slab: None,
            region_refs: Vec::new(),
        }
        .apply(model)
    }

    fn label(&self) -> &str {
        "版なしにする"
    }
}

/// 床板割当領域の割当を未設定へ戻す。版ありなら床板の削除も同一 Undo 単位に含める。
pub struct UnsetFloorPlateRegion {
    pub region: FloorPlateAssignmentRegionId,
}

impl EditCommand for UnsetFloorPlateRegion {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let Some(region) = model.floor_assignment_regions.get(self.region) else {
            return Box::new(Noop);
        };
        if region.assignment.is_unset() {
            return Box::new(Noop);
        }
        SetFloorPlateRegionAssignment {
            region: self.region,
            assignment: sepika_core::model::PlateAssignment::Unset,
            slab: None,
            region_refs: Vec::new(),
        }
        .apply(model)
    }

    fn label(&self) -> &str {
        "割当を未設定に戻す"
    }
}

/// 割当領域の状態と、それに伴う床板の生成・削除をまとめて適用する内部コマンド。
/// 逆操作は適用前の状態を復元する自分自身。
///
/// `retain_slabs` は取り除いた床板の `FloorRegion.slab_ids` の所属も落とすため、
/// その所属位置を `region_refs` に控えて逆操作で戻す（直後の状態でも `FloorRegion` と
/// 割当領域が食い違わないようにする）。
struct SetFloorPlateRegionAssignment {
    region: FloorPlateAssignmentRegionId,
    assignment: sepika_core::model::PlateAssignment<SlabId>,
    slab: Option<sepika_core::model::Slab>,
    /// 適用時に取り除く床板が持っていた `FloorRegion.slab_ids` の所属位置
    /// （床領域添字, リスト内位置）。
    region_refs: Vec<(usize, usize)>,
}

impl EditCommand for SetFloorPlateRegionAssignment {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        use sepika_core::model::PlateAssignment;
        let Some(region) = model.floor_assignment_regions.get(self.region) else {
            return Box::new(Noop);
        };
        let previous_assignment = region.assignment;
        let previous_slab = previous_assignment
            .plate()
            .and_then(|id| model.slab(id).cloned());
        match (&self.assignment, &self.slab) {
            (PlateAssignment::Plate(id), Some(slab)) if slab.id == *id => {}
            (PlateAssignment::Unset | PlateAssignment::NoPlate, None) => {}
            _ => return Box::new(Noop),
        }
        let previous_refs = if let Some(previous) = &previous_slab {
            let refs: Vec<(usize, usize)> = model
                .floor_regions
                .iter()
                .enumerate()
                .flat_map(|(ri, region)| {
                    region
                        .slab_ids
                        .iter()
                        .enumerate()
                        .filter(|(_, sid)| **sid == previous.id)
                        .map(move |(pos, _)| (ri, pos))
                })
                .collect();
            model.retain_slabs(|slab| slab.id != previous.id);
            refs
        } else {
            Vec::new()
        };
        if let Some(slab) = &self.slab {
            let insert_at = slab.id.0 as usize;
            if insert_at > model.slabs.len() {
                return Box::new(Noop);
            }
            model.visit_slab_ids(|id| {
                if id.0 as usize >= insert_at {
                    id.0 += 1;
                }
            });
            model.slabs.insert(insert_at, slab.clone());
        }
        if let Some(region) = model.floor_assignment_regions.get_mut(self.region) {
            region.assignment = self.assignment;
        }
        if let Some(id) = self.assignment.plate() {
            for &(ri, pos) in self.region_refs.iter().rev() {
                if let Some(region) = model.floor_regions.get_mut(ri) {
                    let insert_pos = pos.min(region.slab_ids.len());
                    region.slab_ids.insert(insert_pos, id);
                }
            }
        }
        Box::new(SetFloorPlateRegionAssignment {
            region: self.region,
            assignment: previous_assignment,
            slab: previous_slab,
            region_refs: previous_refs,
        })
    }

    fn label(&self) -> &str {
        "割当領域の状態変更"
    }
}

/// 床板の削除（中間の床板も可）。逆操作は [`InsertSlab`]。
///
/// ID＝配列インデックスの不変条件を保つため、削除後は当該床板より後ろの
/// ID を 1 つずつ繰り上げる。削除前に `FloorRegion.slab_ids` から該当 ID を
/// 除去する（カスケード削除。[`crate::DeleteSecondaryMember`] と同じ理由。
/// 素通しで繰り上げるだけだと、繰り上がった別の床板の ID と衝突し
/// 「複数の床領域から参照されている」不整合を生む）。
pub struct DeleteSlab {
    pub id: SlabId,
}

impl EditCommand for DeleteSlab {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let idx = self.id.index();
        if idx >= model.slabs.len() || model.slabs[idx].id != self.id {
            return Box::new(Noop);
        }

        let mut region_refs: Vec<(usize, usize)> = Vec::new();
        for (ri, region) in model.floor_regions.iter_mut().enumerate() {
            let mut pos = 0;
            while pos < region.slab_ids.len() {
                if region.slab_ids[pos] == self.id {
                    region.slab_ids.remove(pos);
                    region_refs.push((ri, pos));
                } else {
                    pos += 1;
                }
            }
        }

        let mut assignment_refs: Vec<(
            FloorPlateAssignmentRegionId,
            sepika_core::model::PlateAssignment<SlabId>,
        )> = Vec::new();
        for region in &mut model.floor_assignment_regions.regions {
            if region.assignment == sepika_core::model::PlateAssignment::Plate(self.id) {
                assignment_refs.push((region.id, region.assignment));
                region.assignment = sepika_core::model::PlateAssignment::Unset;
            }
        }

        let removed = model.slabs.remove(idx);
        let target = self.id.0;
        model.visit_slab_ids(|id| {
            if id.0 > target {
                id.0 -= 1;
            }
        });

        Box::new(InsertSlab {
            index: idx,
            slab: removed,
            region_refs,
            assignment_refs,
        })
    }

    fn label(&self) -> &str {
        "床削除"
    }
}

/// 指定インデックスへ床板を再挿入し、後続 ID と参照を繰り下げ、床領域の
/// `slab_ids` も元の位置へ復元する（[`DeleteSlab`] の逆操作専用）。
pub struct InsertSlab {
    pub index: usize,
    pub slab: sepika_core::model::Slab,
    /// 削除時に床領域から除去した参照の (床領域添字, リスト内位置)。
    pub region_refs: Vec<(usize, usize)>,
    /// 削除時に未設定へ戻した割当領域の (領域 ID, 元の状態)。
    pub assignment_refs: Vec<(
        FloorPlateAssignmentRegionId,
        sepika_core::model::PlateAssignment<SlabId>,
    )>,
}

impl EditCommand for InsertSlab {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        if self.index > model.slabs.len() {
            return Box::new(Noop);
        }
        let id = SlabId(self.index as u32);
        model.visit_slab_ids(|x| {
            if x.0 >= id.0 {
                x.0 += 1;
            }
        });
        let mut slab = self.slab.clone();
        slab.id = id;
        model.slabs.insert(self.index, slab);

        for &(ri, pos) in self.region_refs.iter().rev() {
            if let Some(region) = model.floor_regions.get_mut(ri) {
                let insert_pos = pos.min(region.slab_ids.len());
                region.slab_ids.insert(insert_pos, id);
            }
        }
        for (region_id, assignment) in &self.assignment_refs {
            if let Some(region) = model.floor_assignment_regions.get_mut(*region_id) {
                region.assignment = *assignment;
            }
        }

        Box::new(DeleteSlab { id })
    }

    fn label(&self) -> &str {
        "床削除の取り消し"
    }
}

/// 準備計算の確定済み作業コピーを、重量・質量・荷重とともに一括採用する。
pub struct ApplyPreparedModel {
    pub prepared: Model,
}

impl ApplyPreparedModel {
    pub(crate) fn adopt(
        candidate: Result<Model, String>,
        model: &mut Model,
    ) -> Box<dyn EditCommand> {
        match candidate {
            Ok(next) => Box::new(Self {
                prepared: std::mem::replace(model, next),
            }),
            Err(reason) => Box::new(RejectedEdit(reason)),
        }
    }
}

impl EditCommand for ApplyPreparedModel {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        Self::adopt(Ok(self.prepared.clone()), model)
    }

    fn label(&self) -> &str {
        "準備計算の採用"
    }
}

/// 床板の断面・仕上げ・用途・分配方法を複写する。高さと配筋は複写しない。
pub struct ApplySlabSpec {
    pub region: sepika_core::ids::FloorPlateAssignmentRegionId,
    pub plate: sepika_core::model::SlabPlate,
}
impl EditCommand for ApplySlabSpec {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        use sepika_core::model::*;
        let mut plate = self.plate.clone();
        plate.fixed_reinforcement = None;
        plate.top_reinforcement = None;
        plate.datum = sepika_core::model::SlabDatum::Fl;
        let Some(id) = model
            .floor_assignment_region(self.region)
            .and_then(|r| r.assignment.plate())
        else {
            return AssignSlabToFloorPlateRegion {
                region: self.region,
                plate,
            }
            .apply(model);
        };
        if let Some(reason) =
            crate::refs::rc_plate_section_error(model, plate.section, FrameSectionUse::Slab, id)
        {
            return Box::new(crate::RejectedEdit(reason));
        }
        let Some(s) = model.slabs.get_mut(id.index()) else {
            return Box::new(Noop);
        };
        if s.plate.fixed_reinforcement.is_some() || s.plate.top_reinforcement.is_some() {
            return Box::new(crate::RejectedEdit(format!(
                "床板 {} の配筋を解除してから仕様を変更してください",
                id.0
            )));
        }
        plate.datum = s.plate.datum;
        if s.plate == plate {
            return Box::new(Noop);
        }
        Box::new(Self {
            region: self.region,
            plate: std::mem::replace(&mut s.plate, plate),
        })
    }
    fn label(&self) -> &str {
        "床板仕様の複写"
    }
}

#[cfg(test)]
mod origin_tests {
    use super::*;
    use sepika_core::model::{LoadCase, LoadCaseKind, LoadCaseOrigin, LoadSource, NodalLoad, Node};

    #[test]
    fn 自動ケースへの手入力昇格とundo_redoは生成元を含めて復元する() {
        let mut model = Model::default();
        model.nodes.push(Node {
            id: NodeId(0),
            coord: [0.0; 3],
            restraint: Default::default(),
            mass: None,
            story: None,
            support_spring: None,
        });
        model.load_cases = vec![LoadCase {
            origin: LoadCaseOrigin::Generated,
            id: LoadCaseId(0),
            name: "DL".into(),
            kind: LoadCaseKind::Dead,
            nodal: Vec::new(),
            member: Vec::new(),
        }];
        let mut undo = UndoStack::new();
        assert!(undo.run(
            &mut model,
            Box::new(AddNodalLoad {
                lc: LoadCaseId(0),
                load: NodalLoad {
                    node: NodeId(0),
                    values: [1.0, 0.0, 0.0, 0.0, 0.0, 0.0],
                    name: "明示".into(),
                    source: LoadSource::Manual
                }
            })
        ));
        assert_eq!(model.load_cases[0].origin, LoadCaseOrigin::Explicit);
        undo.undo(&mut model);
        assert_eq!(model.load_cases[0].origin, LoadCaseOrigin::Generated);
        assert!(model.load_cases[0].nodal.is_empty());
        undo.redo(&mut model);
        assert_eq!(model.load_cases[0].origin, LoadCaseOrigin::Explicit);
        assert_eq!(model.load_cases[0].nodal.len(), 1);
        assert!(undo.run(
            &mut model,
            Box::new(DeleteNodalLoad {
                lc: LoadCaseId(0),
                index: 0
            })
        ));
        assert_eq!(model.load_cases[0].origin, LoadCaseOrigin::Explicit);
    }

    #[test]
    fn 明示kindの利用者変更をundoすると自動適用前kindも復元する() {
        let mut model = Model {
            load_cases: vec![LoadCase {
                origin: LoadCaseOrigin::ExplicitWithGeneratedKind(LoadCaseKind::Other),
                id: LoadCaseId(0),
                name: "DL".into(),
                kind: LoadCaseKind::Dead,
                nodal: Vec::new(),
                member: Vec::new(),
            }],
            ..Default::default()
        };
        let original = model.load_cases[0].clone();
        let mut undo = UndoStack::new();
        assert!(undo.run(
            &mut model,
            Box::new(SetLoadCaseKind {
                id: LoadCaseId(0),
                kind: LoadCaseKind::Live
            })
        ));
        assert_eq!(model.load_cases[0].origin, LoadCaseOrigin::Explicit);
        undo.undo(&mut model);
        assert_eq!(model.load_cases[0], original);
        undo.redo(&mut model);
        assert_eq!(model.load_cases[0].kind, LoadCaseKind::Live);
        assert_eq!(model.load_cases[0].origin, LoadCaseOrigin::Explicit);
    }
}
