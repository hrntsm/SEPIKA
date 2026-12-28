//! 荷重（荷重ケース名・節点荷重・部材荷重）の編集コマンド。

use super::*;
use sepika_core::ids::*;
use sepika_core::model::{
    standard_seismic_case_axis, ElementKind, MemberLoad, MemberLoadKind, NodalLoad,
};

fn manual_case_edit_rejection(name: &str) -> Option<Box<dyn EditCommand>> {
    standard_seismic_case_axis(name).map(|_| {
        Box::new(RejectedEdit(format!(
            "荷重ケース「{name}」は Ai 地震力の自動生成専用です"
        ))) as Box<dyn EditCommand>
    })
}

/// 手入力荷重の編集対象。既存荷重は編集開始時の添字と内容で照合する。
#[derive(Clone, Debug, PartialEq)]
pub enum LoadEditTarget {
    New,
    ExistingNodal { index: usize, snapshot: NodalLoad },
    ExistingMember { index: usize, snapshot: MemberLoad },
}

/// 保存済み全体方向の保持、または現在の部材に対する方向の指定。
pub enum MemberLoadDirection {
    Saved,
    AlongAxis,
    Global([f64; 3]),
}

/// 固定位置の荷重または、現在の材長に追従する全長等分布荷重。
pub enum MemberLoading {
    Fixed(MemberLoadKind),
    Following {
        start: sepika_core::model::LoadPosition,
        end: Option<sepika_core::model::LoadPosition>,
        kind: MemberLoadKind,
    },
    FullLengthUniform {
        w_n_per_mm: f64,
    },
}

pub enum ManualLoadInput {
    Nodal {
        node: NodeId,
        values: [f64; 6],
    },
    Member {
        elem: ElemId,
        direction: MemberLoadDirection,
        loading: MemberLoading,
    },
}

/// 節点または部材への手入力荷重。既存の荷重が変更・削除されていれば拒否する。
pub struct EditManualLoad {
    pub lc: LoadCaseId,
    pub target: LoadEditTarget,
    pub name: String,
    pub input: ManualLoadInput,
}

impl EditCommand for EditManualLoad {
    fn label(&self) -> &str {
        match (&self.input, &self.target) {
            (ManualLoadInput::Nodal { .. }, LoadEditTarget::New) => "節点荷重追加",
            (ManualLoadInput::Nodal { .. }, _) => "節点荷重変更",
            (ManualLoadInput::Member { .. }, LoadEditTarget::New) => "部材荷重追加",
            (ManualLoadInput::Member { .. }, _) => "部材荷重変更",
        }
    }

    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let lc = self.lc;
        let Some(case) = model.load_case(lc) else {
            return Box::new(RejectedEdit("荷重ケースが見つかりません".into()));
        };
        if let Some(rejected) = manual_case_edit_rejection(&case.name) {
            return rejected;
        }
        let stale = match &self.target {
            LoadEditTarget::New => false,
            LoadEditTarget::ExistingNodal { index, snapshot } => {
                case.nodal.get(*index) != Some(snapshot)
            }
            LoadEditTarget::ExistingMember { index, snapshot } => {
                case.member.get(*index) != Some(snapshot)
            }
        };
        if stale {
            return Box::new(RejectedEdit(
                "編集中に対象の荷重が変更・削除されました。選び直してください".into(),
            ));
        }

        let name = self.name.trim().to_owned();
        match &self.input {
            ManualLoadInput::Nodal { node, values } => {
                if !crate::refs::node_exists(model, *node) {
                    return Box::new(RejectedEdit(format!("節点 N{} は存在しません", node.0)));
                }
                if !values.iter().all(|x| x.is_finite()) {
                    return Box::new(RejectedEdit("節点荷重には有限な数値が必要です".into()));
                }
                let mut load = NodalLoad::manual(*node, *values);
                load.name = name;
                match self.target {
                    LoadEditTarget::New => AddNodalLoad { lc, load }.apply(model),
                    LoadEditTarget::ExistingNodal { index, .. } => {
                        SetNodalLoad { lc, index, load }.apply(model)
                    }
                    _ => Box::new(RejectedEdit("編集対象の種類が一致しません".into())),
                }
            }
            ManualLoadInput::Member {
                elem,
                direction,
                loading,
            } => {
                let Some(element) = crate::refs::element_at_id(model, *elem) else {
                    return Box::new(RejectedEdit(format!("部材 #{} は存在しません", elem.0)));
                };
                let downward = [0., 0., -1.];
                let dir = match (direction, &self.target) {
                    (
                        MemberLoadDirection::Saved,
                        LoadEditTarget::ExistingMember { snapshot, .. },
                    ) => snapshot.dir,
                    _ if matches!(element.kind, ElementKind::Brace) => {
                        model.member_load_axis(element).unwrap_or(downward)
                    }
                    (MemberLoadDirection::Global(dir), _) => *dir,
                    _ => downward,
                };
                let mut load = match loading {
                    MemberLoading::FullLengthUniform { w_n_per_mm } => {
                        MemberLoad::full_length_uniform(
                            *elem,
                            dir,
                            model.member_length(element),
                            *w_n_per_mm,
                        )
                    }
                    MemberLoading::Following { start, end, kind } => {
                        let extent = sepika_core::model::MemberLoadExtent::Following {
                            start: start.clone(),
                            end: end.clone(),
                        };
                        match model.resolved_load_kind(*elem, &extent, kind) {
                            Ok(kind) => MemberLoad {
                                extent,
                                ..MemberLoad::manual(*elem, dir, kind)
                            },
                            Err(msg) => return Box::new(RejectedEdit(msg)),
                        }
                    }
                    MemberLoading::Fixed(kind) => {
                        let finite = match kind {
                            MemberLoadKind::Point { p, .. } => p.is_finite(),
                            MemberLoadKind::Distributed { w1, w2, .. } => {
                                w1.is_finite() && w2.is_finite()
                            }
                        };
                        if !finite {
                            return Box::new(RejectedEdit(
                                "部材荷重には有限な強度が必要です".into(),
                            ));
                        }
                        MemberLoad::manual(*elem, dir, kind.clone())
                    }
                };
                load.name = name;
                match self.target {
                    LoadEditTarget::New => AddMemberLoad { lc, load }.apply(model),
                    LoadEditTarget::ExistingMember { index, .. } => {
                        SetMemberLoad { lc, index, load }.apply(model)
                    }
                    _ => Box::new(RejectedEdit("編集対象の種類が一致しません".into())),
                }
            }
        }
    }
}

/// 荷重ケース名変更。
pub struct SetLoadCaseName {
    pub id: LoadCaseId,
    pub name: String,
}

impl EditCommand for SetLoadCaseName {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let Some(idx) = model.load_case_index(self.id) else {
            return Box::new(Noop);
        };
        if model.load_cases[idx].name == self.name {
            return Box::new(Noop);
        }
        if let Some(rejected) = manual_case_edit_rejection(&model.load_cases[idx].name)
            .or_else(|| manual_case_edit_rejection(&self.name))
        {
            return rejected;
        }
        let old = std::mem::replace(&mut model.load_cases[idx].name, self.name.clone());
        crate::load_case::retain_load_case_input_origin(
            model,
            idx,
            false,
            Box::new(SetLoadCaseName {
                id: self.id,
                name: old,
            }),
        )
    }

    fn label(&self) -> &str {
        "荷重ケース名変更"
    }
}

/// 節点荷重を荷重ケースへ追加。逆操作は末尾要素の削除。
/// 1 つの節点に何件でも追加できる（解析では全件が加算される）。
///
/// 準備計算が生成する荷重（`LoadSource::Auto`）は追加できない（Noop）。
/// 自動生成分は [`sepika_core::model::LoadCase::replace_auto_loads`] が一括で
/// 入れ替えるものであり、個別のコマンドが触る対象ではない。ここで受け付けると
/// 逆操作の [`DeleteNodalLoad`] が自動生成分を拒む側の規則と食い違い、
/// undo が無言で効かなくなる。
pub struct AddNodalLoad {
    pub lc: LoadCaseId,
    pub load: sepika_core::model::NodalLoad,
}

impl EditCommand for AddNodalLoad {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let Some(idx) = model.load_case_index(self.lc) else {
            return Box::new(Noop);
        };
        if let Some(rejected) = manual_case_edit_rejection(&model.load_cases[idx].name) {
            return rejected;
        }
        if self.load.source.is_auto() || !crate::refs::node_exists(model, self.load.node) {
            return Box::new(Noop);
        }
        model.load_cases[idx].nodal.push(self.load.clone());
        crate::load_case::retain_load_case_input_origin(
            model,
            idx,
            false,
            Box::new(DeleteNodalLoad {
                lc: self.lc,
                index: model.load_cases[idx].nodal.len() - 1,
            }),
        )
    }

    fn label(&self) -> &str {
        "節点荷重追加"
    }
}

/// 節点荷重を index 指定で丸ごと差し替える（対象節点・成分値・名称）。
/// 準備計算が生成した荷重（`LoadSource::Auto`）は同期のたびに作り直されるため
/// 変更できない（Noop）。
pub struct SetNodalLoad {
    pub lc: LoadCaseId,
    pub index: usize,
    pub load: sepika_core::model::NodalLoad,
}

impl EditCommand for SetNodalLoad {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let Some(idx) = model.load_case_index(self.lc) else {
            return Box::new(Noop);
        };
        if let Some(rejected) = manual_case_edit_rejection(&model.load_cases[idx].name) {
            return rejected;
        }
        if !crate::refs::node_exists(model, self.load.node) {
            return Box::new(Noop);
        }
        let nodal = &mut model.load_cases[idx].nodal;
        if self.index >= nodal.len() || nodal[self.index].source.is_auto() {
            return Box::new(Noop);
        }
        let old = std::mem::replace(&mut nodal[self.index], self.load.clone());
        crate::load_case::retain_load_case_input_origin(
            model,
            idx,
            false,
            Box::new(SetNodalLoad {
                lc: self.lc,
                index: self.index,
                load: old,
            }),
        )
    }

    fn label(&self) -> &str {
        "節点荷重変更"
    }
}

/// 節点荷重を index 指定で削除。逆操作は同位置への挿入。
/// 自動生成分は削除できない（[`SetNodalLoad`] と同じ理由）。
pub struct DeleteNodalLoad {
    pub lc: LoadCaseId,
    pub index: usize,
}

impl EditCommand for DeleteNodalLoad {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let Some(idx) = model.load_case_index(self.lc) else {
            return Box::new(Noop);
        };
        let nodal = &mut model.load_cases[idx].nodal;
        if self.index >= nodal.len() || nodal[self.index].source.is_auto() {
            return Box::new(Noop);
        }
        let removed = nodal.remove(self.index);
        crate::load_case::retain_load_case_input_origin(
            model,
            idx,
            false,
            Box::new(InsertNodalLoad {
                lc: self.lc,
                index: self.index,
                load: removed,
            }),
        )
    }

    fn label(&self) -> &str {
        "節点荷重削除"
    }
}

/// 節点荷重を index 位置へ挿入（[`DeleteNodalLoad`] の逆操作）。
pub struct InsertNodalLoad {
    pub lc: LoadCaseId,
    pub index: usize,
    pub load: sepika_core::model::NodalLoad,
}

impl EditCommand for InsertNodalLoad {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let Some(idx) = model.load_case_index(self.lc) else {
            return Box::new(Noop);
        };
        let nodal = &mut model.load_cases[idx].nodal;
        if self.index > nodal.len() {
            return Box::new(Noop);
        }
        nodal.insert(self.index, self.load.clone());
        crate::load_case::retain_load_case_input_origin(
            model,
            idx,
            false,
            Box::new(DeleteNodalLoad {
                lc: self.lc,
                index: self.index,
            }),
        )
    }

    fn label(&self) -> &str {
        "節点荷重挿入"
    }
}

fn validate_member_load(
    model: &Model,
    case: LoadCaseId,
    index: usize,
    load: &MemberLoad,
) -> Result<(), Box<dyn EditCommand>> {
    let Some(element) = crate::refs::element_at_id(model, load.elem) else {
        return Err(Box::new(Noop));
    };
    if let Err(reason) = load.validate_extent(model.member_length(element)) {
        return Err(Box::new(RejectedEdit(format!(
            "荷重ケース {} member[{index}] 部材 {}: {reason}",
            case.0, load.elem.0
        ))));
    }
    Ok(())
}

/// 部材（梁）荷重を荷重ケースへ追加。逆操作は末尾要素の削除。
/// 自動生成分は追加できない（[`AddNodalLoad`] と同じ理由）。
pub struct AddMemberLoad {
    pub lc: LoadCaseId,
    pub load: MemberLoad,
}

impl EditCommand for AddMemberLoad {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let Some(idx) = model.load_case_index(self.lc) else {
            return Box::new(Noop);
        };
        if let Some(rejected) = manual_case_edit_rejection(&model.load_cases[idx].name) {
            return rejected;
        }
        if self.load.source.is_auto() {
            return Box::new(Noop);
        }
        let index = model.load_cases[idx].member.len();
        if let Err(rejected) = validate_member_load(model, self.lc, index, &self.load) {
            return rejected;
        }
        model.load_cases[idx].member.push(self.load.clone());
        crate::load_case::retain_load_case_input_origin(
            model,
            idx,
            false,
            Box::new(DeleteMemberLoad { lc: self.lc, index }),
        )
    }

    fn label(&self) -> &str {
        "部材荷重追加"
    }
}

/// 部材荷重を index 指定で丸ごと差し替える（対象部材・方向・種別・名称）。
/// 自動生成分は変更できない（[`SetNodalLoad`] と同じ理由）。
pub struct SetMemberLoad {
    pub lc: LoadCaseId,
    pub index: usize,
    pub load: MemberLoad,
}

impl EditCommand for SetMemberLoad {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let Some(idx) = model.load_case_index(self.lc) else {
            return Box::new(Noop);
        };
        if let Some(rejected) = manual_case_edit_rejection(&model.load_cases[idx].name) {
            return rejected;
        }
        if let Err(rejected) = validate_member_load(model, self.lc, self.index, &self.load) {
            return rejected;
        }
        let member = &mut model.load_cases[idx].member;
        if self.index >= member.len() || member[self.index].source.is_auto() {
            return Box::new(Noop);
        }
        let old = std::mem::replace(&mut member[self.index], self.load.clone());
        crate::load_case::retain_load_case_input_origin(
            model,
            idx,
            false,
            Box::new(SetMemberLoad {
                lc: self.lc,
                index: self.index,
                load: old,
            }),
        )
    }

    fn label(&self) -> &str {
        "部材荷重変更"
    }
}

/// 部材荷重を index 指定で削除。逆操作は同位置への挿入。
pub struct DeleteMemberLoad {
    pub lc: LoadCaseId,
    pub index: usize,
}

impl EditCommand for DeleteMemberLoad {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let Some(idx) = model.load_case_index(self.lc) else {
            return Box::new(Noop);
        };
        let member = &mut model.load_cases[idx].member;
        if self.index >= member.len() || member[self.index].source.is_auto() {
            return Box::new(Noop);
        }
        let removed = member.remove(self.index);
        crate::load_case::retain_load_case_input_origin(
            model,
            idx,
            false,
            Box::new(InsertMemberLoad {
                lc: self.lc,
                index: self.index,
                load: removed,
            }),
        )
    }

    fn label(&self) -> &str {
        "部材荷重削除"
    }
}

/// 部材荷重を index 位置へ挿入（DeleteMemberLoad の逆操作）。
pub struct InsertMemberLoad {
    pub lc: LoadCaseId,
    pub index: usize,
    pub load: MemberLoad,
}

impl EditCommand for InsertMemberLoad {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let Some(idx) = model.load_case_index(self.lc) else {
            return Box::new(Noop);
        };
        let member = &mut model.load_cases[idx].member;
        if self.index > member.len() {
            return Box::new(Noop);
        }
        member.insert(self.index, self.load.clone());
        crate::load_case::retain_load_case_input_origin(
            model,
            idx,
            false,
            Box::new(DeleteMemberLoad {
                lc: self.lc,
                index: self.index,
            }),
        )
    }

    fn label(&self) -> &str {
        "部材荷重挿入"
    }
}
