//! 通り芯の編集コマンド。
//!
//! - [`ReplaceAxes`] — 通り芯の全置換（自動生成の適用・グループ単位の操作）
//! - [`RenameAxis`] — 通り名の変更（変更した通りは [`AxisSource::Manual`] へ移る）
//!
//! 荷重の位置を通りで指定した場合は通りの再配置で解析結果を更新する。

use sepika_core::model::{AxisGroup, AxisSource, Model};

use crate::EditCommand;

/// 通り芯（[`Model::axes`]）の全置換。逆操作は置換前の内容による同じコマンド。
///
/// 自動生成（`sepika_core::axis_gen::generate_axes`）の適用に用いる。通り芯は
/// 節点・要素と違って ID の繰り上げを伴わないため、全置換で undo が閉じる。
///
/// 通りが実在しない節点を指す場合は何もしない（`Noop`。crate::refs の規約）。
pub struct ReplaceAxes {
    pub axes: Vec<AxisGroup>,
}

impl EditCommand for ReplaceAxes {
    fn affects_calculation(&self, model: &Model) -> bool {
        model
            .load_cases
            .iter()
            .flat_map(|case| &case.member)
            .flat_map(|l| l.extent.positions())
            .any(|p| matches!(p, sepika_core::model::LoadPosition::Axis(_)))
    }

    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let all_nodes_exist = self.axes.iter().all(|g| {
            g.axes
                .iter()
                .all(|a| a.nodes.iter().all(|&n| crate::refs::node_exists(model, n)))
        });
        if !all_nodes_exist {
            return Box::new(crate::Noop);
        }
        let axes = std::mem::replace(&mut model.axes, self.axes.clone());
        Box::new(ReplaceAxes { axes })
    }

    fn label(&self) -> &str {
        "通り芯の更新"
    }
}

fn rename_references(model: &mut Model, old: &str, new: &str) {
    use sepika_core::model::{AttachmentPosition, FrameConnection, GirderEnd, LayoutRule};
    let rename = |name: &mut String| {
        if name == old {
            *name = new.to_owned()
        }
    };
    for rule in &mut model.layout_rules {
        if let LayoutRule::Axes { offsets_mm, .. } = rule {
            for (name, _) in offsets_mm {
                rename(name);
            }
        }
    }
    for connection in &mut model.frame_connections {
        if let FrameConnection::Attachment {
            position: AttachmentPosition::Axis(name),
            ..
        } = connection
        {
            rename(name);
        }
    }
    for profile in &mut model.girder_profiles {
        if let GirderEnd::Axis(name) = &mut profile.end {
            rename(name);
        }
    }
    for pos in model
        .load_cases
        .iter_mut()
        .flat_map(|c| &mut c.member)
        .flat_map(|l| l.extent.positions_mut())
    {
        if let sepika_core::model::LoadPosition::Axis(key) = pos {
            if key == old {
                *key = new.to_owned();
            }
        }
    }
}

/// 通り名の変更。逆操作は変更前の名前・出所へ戻す [`RestoreAxisName`]。
///
/// 利用者が名前を編集した通りは [`AxisSource::Manual`] へ移り、以後の自動生成で
/// 作り直されなくなる（利用者の入力を自動生成が上書きしないため）。
pub struct RenameAxis {
    /// [`Model::axes`] 内のグループ添字。
    pub group: usize,
    /// グループ内の通りの添字。
    pub axis: usize,
    pub name: String,
}

impl EditCommand for RenameAxis {
    fn affects_calculation(&self, _model: &sepika_core::model::Model) -> bool {
        false
    }

    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let Some(axis) = model
            .axes
            .get_mut(self.group)
            .and_then(|g| g.axes.get_mut(self.axis))
        else {
            return Box::new(crate::Noop);
        };
        let name = std::mem::replace(&mut axis.name, self.name.clone());
        let source = std::mem::replace(&mut axis.source, AxisSource::Manual);
        rename_references(model, &name, &self.name);
        Box::new(RestoreAxisName {
            group: self.group,
            axis: self.axis,
            name,
            source,
        })
    }

    fn label(&self) -> &str {
        "通り名の変更"
    }
}

/// 通り名と出所を元へ戻す（[`RenameAxis`] の逆操作専用）。
pub struct RestoreAxisName {
    pub group: usize,
    pub axis: usize,
    pub name: String,
    pub source: AxisSource,
}

impl EditCommand for RestoreAxisName {
    fn affects_calculation(&self, _model: &sepika_core::model::Model) -> bool {
        false
    }

    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        let Some(axis) = model
            .axes
            .get_mut(self.group)
            .and_then(|g| g.axes.get_mut(self.axis))
        else {
            return Box::new(crate::Noop);
        };
        let name = std::mem::replace(&mut axis.name, self.name.clone());
        let source = std::mem::replace(&mut axis.source, self.source);
        rename_references(model, &name, &self.name);
        Box::new(RestoreAxisName {
            group: self.group,
            axis: self.axis,
            name,
            source,
        })
    }

    fn label(&self) -> &str {
        "通り名の変更の取り消し"
    }
}
