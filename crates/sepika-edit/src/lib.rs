use sepika_core::ids::{MaterialId, SectionId};
use sepika_core::model::Model;

/// 編集適用前から適用後への材料・断面 ID の挿入・削除。列挙順に適用する。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum IdChange {
    MaterialRemoved(MaterialId),
    MaterialInserted(MaterialId),
    SectionRemoved(SectionId),
    SectionInserted(SectionId),
}

/// 編集コマンド。
pub trait EditCommand: Send {
    /// モデルと履歴の確定後にだけ呼ばれる通知。候補の検証中には呼ばれない。
    fn committed(&self) {}
    /// 解析・検定の計算入力を変更する編集か。
    fn affects_calculation(&self, _model: &sepika_core::model::Model) -> bool {
        true
    }
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand>;
    fn label(&self) -> &str;
    /// この逆コマンドを生成した編集の ID 変更を、適用順に返す。材料・断面の挿入・削除がなければ空。
    fn inverse_id_changes(&self) -> Vec<IdChange> {
        Vec::new()
    }
    /// 破棄可能な複合編集の途中候補へ適用する。拒否時は呼出し側が候補全体を破棄する。
    /// 座標と荷重区間の整合は複合編集の最終候補で検証する。
    fn apply_candidate(&self, model: &mut Model) -> Box<dyn EditCommand> {
        self.apply(model)
    }
    /// 確定境界が所有する破棄可能な候補へ適用する。拒否時は呼出し側が候補を破棄する。
    /// `before` は適用前の確定モデル。複合編集の中間状態には `apply_candidate` を使う。
    fn apply_in_transaction(&self, _before: &Model, candidate: &mut Model) -> Box<dyn EditCommand> {
        self.apply(candidate)
    }
    /// 何も変更しないコマンド（適用失敗時の安全なフォールバック `Noop` 等）か。
    /// [`UndoStack::run`] は逆コマンドがこれに該当する場合、undo 履歴へ積まない。
    fn is_noop(&self) -> bool {
        false
    }
    fn rejection(&self) -> Option<&str> {
        None
    }
    /// 支持境界を変更し、旧版除去の事前確認を必要とする編集か。
    fn changes_assignment_boundaries(&self) -> bool {
        false
    }
}

struct CommandWithIdChanges {
    command: Box<dyn EditCommand>,
    changes: Vec<IdChange>,
}

fn with_id_changes(command: Box<dyn EditCommand>, changes: Vec<IdChange>) -> Box<dyn EditCommand> {
    Box::new(CommandWithIdChanges { command, changes })
}

impl EditCommand for CommandWithIdChanges {
    fn committed(&self) {
        self.command.committed();
    }
    fn affects_calculation(&self, _model: &sepika_core::model::Model) -> bool {
        self.command.affects_calculation(_model)
    }
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        self.command.apply(model)
    }

    fn apply_candidate(&self, model: &mut Model) -> Box<dyn EditCommand> {
        self.command.apply_candidate(model)
    }

    fn apply_in_transaction(&self, before: &Model, model: &mut Model) -> Box<dyn EditCommand> {
        self.command.apply_in_transaction(before, model)
    }

    fn label(&self) -> &str {
        self.command.label()
    }

    fn inverse_id_changes(&self) -> Vec<IdChange> {
        self.changes.clone()
    }
}

impl<T: EditCommand + 'static> From<T> for Box<dyn EditCommand> {
    fn from(cmd: T) -> Self {
        Box::new(cmd)
    }
}

pub(crate) struct RejectedEdit(pub String);
impl EditCommand for RejectedEdit {
    fn apply(&self, _model: &mut Model) -> Box<dyn EditCommand> {
        Box::new(Noop)
    }
    fn label(&self) -> &str {
        "編集拒否"
    }
    fn is_noop(&self) -> bool {
        true
    }
    fn rejection(&self) -> Option<&str> {
        Some(&self.0)
    }
}

fn rebuild_plate_assignments(model: &mut Model) -> Result<(), String> {
    let report = model.rebuild_assignment_regions_dropping_orphan_plates();
    match report.floor.rejection.or(report.wall.rejection) {
        Some(reason) => Err(reason),
        None => Ok(()),
    }
}

/// 編集を確定せず、失う版 ID・入力荷重を診断する。履歴は変更しない。
pub fn preview_plate_assignment_loss(
    model: &Model,
    command: &dyn EditCommand,
) -> Result<sepika_core::model::PlateAssignmentLoss, String> {
    if !command.changes_assignment_boundaries() {
        return Ok(Default::default());
    }
    model
        .validate_assignment_region_identity()
        .map_err(|reason| format!("モデル・履歴は未更新: {reason}"))?;
    let mut candidate = model.clone();
    let inverse = command.apply_in_transaction(model, &mut candidate);
    if let Some(reason) = inverse.rejection() {
        return Err(reason.to_owned());
    }
    candidate
        .validate_assignment_region_identity()
        .map_err(|reason| format!("モデル・履歴は未更新: {reason}"))?;
    Ok(model.assignment_plate_loss(&candidate))
}

/// 版の割当を保持する編集の確定候補。履歴も確定通知も変更しない。
pub fn preview_preserving_plate_assignments(
    model: &Model,
    command: &dyn EditCommand,
) -> Result<Model, String> {
    UndoStack::prepare_edit(model, command, EditRequest::New, true)?
        .map(|(candidate, _)| candidate)
        .ok_or_else(|| "変更はありません。配置位置・支持先を確認してください".to_owned())
}

pub struct UndoStack {
    done: Vec<Box<dyn EditCommand>>,
    undone: Vec<Box<dyn EditCommand>>,
    max_undo: usize,
    revision: u64,
    last_error: Option<String>,
    id_changes: Vec<IdChange>,
    affects_calculation: bool,
    combinations_changed: bool,
}

enum EditRequest {
    New,
    Redo,
}

struct AppliedEdit {
    inverse: Box<dyn EditCommand>,
    affects_calculation: bool,
    combinations_changed: bool,
}

impl UndoStack {
    pub fn new() -> Self {
        Self {
            done: Vec::new(),
            undone: Vec::new(),
            max_undo: 100,
            revision: 0,
            last_error: None,
            id_changes: Vec::new(),
            affects_calculation: true,
            combinations_changed: false,
        }
    }

    /// モデルを変更するたびに 1 つ増える通し番号。
    ///
    /// モデルを複製して試算する事前表示など、変更のたびに作り直したい派生データが
    /// 毎フレーム計算し直さずに済むよう、キャッシュのキーとして使う。
    /// undo・redo でも増えるため、このスタックを通した変更であれば、値が同じことが
    /// モデルが同じことを意味する。
    pub fn revision(&self) -> u64 {
        self.revision
    }

    /// モデルを変更した場合にtrueを返す。適用に失敗した場合はundo・redoの履歴を保つ。
    pub fn run(&mut self, model: &mut Model, cmd: Box<dyn EditCommand>) -> bool {
        self.run_edit(model, cmd, false)
    }

    fn run_edit(&mut self, model: &mut Model, cmd: Box<dyn EditCommand>, preserve: bool) -> bool {
        self.last_error = None;
        self.id_changes.clear();
        let (candidate, edit) =
            match Self::prepare_edit(model, cmd.as_ref(), EditRequest::New, preserve) {
                Ok(Some(edit)) => edit,
                Ok(None) => return false,
                Err(reason) => {
                    self.last_error = Some(reason);
                    return false;
                }
            };

        *model = candidate;
        self.affects_calculation = edit.affects_calculation;
        self.combinations_changed = edit.combinations_changed;
        self.id_changes = edit.inverse.inverse_id_changes();
        self.done.push(edit.inverse);
        if self.done.len() > self.max_undo {
            self.done.remove(0);
        }
        self.undone.clear();
        self.revision += 1;
        cmd.committed();
        true
    }

    fn prepare_edit(
        model: &Model,
        command: &dyn EditCommand,
        request: EditRequest,
        preserve: bool,
    ) -> Result<Option<(Model, AppliedEdit)>, String> {
        let (identity_prefix, rejection_prefix) = match request {
            EditRequest::New => ("モデルは未更新: ", ""),
            EditRequest::Redo => ("モデル・履歴は未更新: ", "モデル・履歴は未更新: "),
        };
        model
            .validate_assignment_region_identity()
            .map_err(|reason| format!("{identity_prefix}{reason}"))?;

        let mut candidate = model.clone();
        let affects_calculation = command.affects_calculation(model);
        let inverse = command.apply_in_transaction(model, &mut candidate);
        if let Some(reason) = inverse.rejection() {
            return Err(format!("{rejection_prefix}{reason}"));
        }
        if inverse.is_noop() {
            return Ok(None);
        }
        let inverse = node_member::prune_unused_attachments(model, &mut candidate, inverse)
            .map_err(|reason| format!("{rejection_prefix}{reason}"))?;
        let inverse = if matches!(request, EditRequest::New) {
            story_copy::follow_story_links(model, &mut candidate, inverse)?
        } else {
            inverse
        };
        candidate
            .validate_assignment_region_identity()
            .map_err(|reason| format!("{identity_prefix}{reason}"))?;
        if preserve && command.changes_assignment_boundaries() {
            let loss = model.assignment_plate_loss(&candidate);
            if !loss.is_empty() {
                return Err(format!("モデル・履歴は未更新。{}\n旧版の除去には確認が必要です。この入口では確認できないため編集を拒否します。確認可能な入口で適用した場合は、1 Undo で全 ID・割当・版・入力荷重を復元できます。",loss.description()));
            }
        }
        candidate
            .validate_story_plans()
            .map_err(|reason| format!("{rejection_prefix}{reason}"))?;
        candidate
            .validate_column_bases()
            .map_err(|reason| format!("{rejection_prefix}{reason}"))?;
        candidate
            .validate_member_settings()
            .map_err(|reason| format!("{rejection_prefix}{reason}"))?;
        candidate
            .foundations
            .validate(&candidate)
            .map_err(|reason| format!("{rejection_prefix}{reason}"))?;
        candidate
            .weight_settings
            .validate(&candidate)
            .map_err(|reason| format!("{rejection_prefix}{reason}"))?;
        candidate
            .refresh_load_positions()
            .map_err(|reason| format!("{rejection_prefix}{reason}"))?;
        candidate
            .validate_frame_connections()
            .map_err(|reason| format!("{rejection_prefix}{reason}"))?;
        candidate
            .validate_wall_primary_materials()
            .map_err(|reason| format!("{rejection_prefix}{reason}"))?;
        candidate
            .validate_section_uses()
            .map_err(|reason| format!("{rejection_prefix}{reason}"))?;

        for slab in &candidate.slabs {
            if matches!(slab.plate.datum, sepika_core::model::SlabDatum::Beam(_))
                && slab.reference_story.is_some()
                && slab.vertical_eccentricity_mm.is_some()
            {
                candidate
                    .slab_top_z_mm(slab.id)
                    .map_err(|e| format!("{rejection_prefix}床板 {} の基準梁　{e}", slab.id.0))?;
            }
        }
        let combinations_changed = model.combinations != candidate.combinations;
        Ok(Some((
            candidate,
            AppliedEdit {
                combinations_changed,
                inverse,
                affects_calculation,
            },
        )))
    }

    /// 確認を行えない入口では、版・入力荷重が失われる編集を確定せず拒否する。
    pub fn run_preserving_plate_assignments(
        &mut self,
        model: &mut Model,
        cmd: Box<dyn EditCommand>,
    ) -> bool {
        self.run_edit(model, cmd, true)
    }

    /// 直前の編集が拒否された理由。成功または通常の Noop では `None`。
    pub fn last_error(&self) -> Option<&str> {
        self.last_error.as_deref()
    }

    /// 直前の run・undo・redo で確定した ID 変更。失敗または履歴なしでは空。
    pub fn id_changes(&self) -> &[IdChange] {
        &self.id_changes
    }

    pub fn undo(&mut self, model: &mut Model) {
        self.last_error = None;
        self.id_changes.clear();
        if let Some(cmd) = self.done.last() {
            let mut candidate = model.clone();
            let redo_cmd = cmd.apply(&mut candidate);
            if let Some(reason) = redo_cmd.rejection() {
                self.last_error = Some(format!("モデル・履歴は未更新: {reason}"));
                return;
            }
            if let Err(reason) = candidate
                .refresh_load_positions()
                .and_then(|_| candidate.validate_member_settings())
            {
                self.last_error = Some(reason);
                return;
            }
            self.affects_calculation = cmd.affects_calculation(model);
            self.combinations_changed = model.combinations != candidate.combinations;
            *model = candidate;
            let cmd = self.done.pop().expect("Undo対象");
            self.id_changes = redo_cmd.inverse_id_changes();
            self.undone.push(redo_cmd);
            self.revision += 1;
            cmd.committed();
        }
    }

    pub fn redo(&mut self, model: &mut Model) {
        self.last_error = None;
        self.id_changes.clear();
        let Some(cmd) = self.undone.last() else {
            return;
        };
        let (candidate, edit) =
            match Self::prepare_edit(model, cmd.as_ref(), EditRequest::Redo, false) {
                Ok(Some(edit)) => edit,
                Ok(None) => return,
                Err(reason) => {
                    self.last_error = Some(reason);
                    return;
                }
            };

        *model = candidate;
        self.affects_calculation = edit.affects_calculation;
        self.combinations_changed = edit.combinations_changed;
        let command = self.undone.pop().expect("Redo対象");
        self.id_changes = edit.inverse.inverse_id_changes();
        self.done.push(edit.inverse);
        self.revision += 1;
        command.committed();
    }

    /// 直前に確定した編集が解析・検定の計算入力を変更したか。
    pub fn combinations_changed(&self) -> bool {
        self.combinations_changed
    }

    pub fn affects_calculation(&self) -> bool {
        self.affects_calculation
    }

    pub fn can_undo(&self) -> bool {
        !self.done.is_empty()
    }

    pub fn can_redo(&self) -> bool {
        !self.undone.is_empty()
    }

    pub fn undo_label(&self) -> Option<&str> {
        self.done.last().map(|c| c.label())
    }

    pub fn redo_label(&self) -> Option<&str> {
        self.undone.last().map(|c| c.label())
    }
}

impl Default for UndoStack {
    fn default() -> Self {
        Self::new()
    }
}

/// IDが配列添字と一致する要素の削除・再挿入コマンドを生成する。
/// `guard` が真のときやIDが一致しないときは削除せず `Noop` を返す。
/// `shift` は対象のIDを参照するすべての箇所に添字の変更を反映すること。
macro_rules! id_indexed_delete_insert {
    (
        $(#[$del_meta:meta])*
        $delete:ident,
        $(#[$ins_meta:meta])*
        $insert:ident,
        id = $id_ty:ident,
        entity = $ent_ty:ty,
        vec = $vecf:ident,
        shift = $shift:expr,
        guard = $guard:expr,
        $(validate_insert = $validate_insert:expr,)?
        $(remap = ($removed:ident, $inserted:ident),)?
        del_label = $dl:literal,
        ins_label = $il:literal $(,)?
    ) => {
        $(#[$del_meta])*
        pub struct $delete {
            pub id: $id_ty,
        }

        impl EditCommand for $delete {
            fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
                let idx = self.id.index();
                if idx >= model.$vecf.len() || model.$vecf[idx].id != self.id {
                    return Box::new(Noop);
                }
                #[allow(clippy::redundant_closure_call)]
                if ($guard)(model, self.id) {
                    return Box::new(Noop);
                }
                let removed = model.$vecf.remove(idx);
                let target = self.id.0;
                $shift(model, |id: &mut $id_ty| {
                    if id.0 > target {
                        id.0 -= 1;
                    }
                });
                Box::new($insert {
                    index: idx,
                    old: removed,
                })
            }

            fn label(&self) -> &str {
                $dl
            }
            $(fn inverse_id_changes(&self) -> Vec<IdChange> {
                vec![IdChange::$inserted(self.id)]
            })?
        }

        $(#[$ins_meta])*
        pub struct $insert {
            pub index: usize,
            pub old: $ent_ty,
        }

        impl EditCommand for $insert {
            fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
                if self.index > model.$vecf.len() {
                    return Box::new(Noop);
                }
                $(if let Err(reason) = ($validate_insert)(model, &self.old) {
                    return Box::new(RejectedEdit(reason));
                })?
                let id = $id_ty(self.index as u32);
                $shift(model, |x: &mut $id_ty| {
                    if x.0 >= id.0 {
                        x.0 += 1;
                    }
                });
                let mut entity = self.old.clone();
                entity.id = id;
                model.$vecf.insert(self.index, entity);
                Box::new($delete { id })
            }

            fn label(&self) -> &str {
                $il
            }
            $(fn inverse_id_changes(&self) -> Vec<IdChange> {
                vec![IdChange::$removed($id_ty(self.index as u32))]
            })?
        }
    };
}

mod axis;
mod beam_layout;
mod beam_placement;
mod edge_profile;
pub use edge_profile::SetEdgeSlabs;
pub mod grid_member;
mod load_case;
mod node_member;
mod refs;
mod secondary;
pub use beam_layout::*;
pub use beam_placement::*;
mod column_base;
pub use column_base::*;
mod foundation;
mod frame_edit;
mod layout;
pub use frame_edit::{EditFrameMembers, PlacementDirection};
pub use layout::{AxisFollowers, LayoutEdit};
mod levels;
mod section_material;
mod steel_design;
pub use levels::*;
mod story;
mod story_copy;
pub use foundation::*;
mod wall_misc;

pub use axis::*;
mod composite;
pub use composite::*;
pub use load_case::*;
pub use node_member::*;
pub use secondary::*;
pub use section_material::*;
pub use steel_design::*;
pub use story::*;
pub use story_copy::*;
pub use wall_misc::*;

#[cfg(test)]
mod tests;

/// 層骨格の手動区間の全置換。逆操作は変更前の区間に戻す。
pub struct SetLumpedSkeletonIntervals {
    pub intervals: Vec<sepika_core::model::LumpedSkeletonInterval>,
}
impl EditCommand for SetLumpedSkeletonIntervals {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let intervals =
            std::mem::replace(&mut model.lumped_skeleton_intervals, self.intervals.clone());
        Box::new(Self { intervals })
    }
    fn label(&self) -> &str {
        "層骨格の同定区間変更"
    }
    fn affects_calculation(&self, _model: &sepika_core::model::Model) -> bool {
        // 静的・増分成果を失効させると、同じ元曲線の区間だけを変更できなくなる。
        false
    }
}
