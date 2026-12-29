//! S 造部材の断面検定用属性（`SteelDesignAttr`: 横座屈長さ・座屈長さの直接入力）の編集コマンド。

use super::*;
use sepika_core::ids::*;

/// S 造部材の断面検定用属性（`SteelDesignAttr`）を追加/更新する。`attr.elem` に
/// 一致する既存エントリがあれば置換し、なければ末尾に追加する。逆操作は変更前の
/// 状態への復元（既存エントリの置換なら変更前の `SteelDesignAttr` で
/// [`SetSteelDesignAttr`] を再実行、新規追加なら [`RemoveSteelDesignAttr`] で
/// 取り消す）。
pub struct SetSteelDesignAttr {
    pub attr: sepika_core::model::SteelDesignAttr,
}

impl EditCommand for SetSteelDesignAttr {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        if model.girder_run(self.attr.elem).is_some() {
            let current = model
                .steel_design_attrs
                .iter()
                .find(|a| a.elem == self.attr.elem);
            if current.and_then(|v| v.lk_y_direct) != self.attr.lk_y_direct
                || current.and_then(|v| v.lk_z_direct) != self.attr.lk_z_direct
            {
                return Box::new(RejectedEdit(
                    "分割材の座屈長さは一本材を分離してから変更してください".into(),
                ));
            }
        }
        if crate::refs::element_at_id(model, self.attr.elem).is_none() {
            return Box::new(Noop);
        }
        if let Some(pos) = model
            .steel_design_attrs
            .iter()
            .position(|a| a.elem == self.attr.elem)
        {
            let old = model.steel_design_attrs[pos].clone();
            model.steel_design_attrs[pos] = self.attr.clone();
            Box::new(SetSteelDesignAttr { attr: old })
        } else {
            model.steel_design_attrs.push(self.attr.clone());
            Box::new(RemoveSteelDesignAttr {
                elem: self.attr.elem,
            })
        }
    }

    fn label(&self) -> &str {
        "S造検定属性変更"
    }
}

/// S 造部材の断面検定用属性エントリを削除する（`elem` に一致するものを削除）。
/// 一致するエントリがなければ Noop。逆操作は削除前の値を復元する
/// [`SetSteelDesignAttr`]（このエントリの `elem` は削除時点で存在しないため、
/// `SetSteelDesignAttr` は「既存エントリなし→末尾追加」の枝を通り、元の位置
/// には戻らないが、`steel_design_attrs` は `ElemId` をキーとする集合的な
/// データであり配列順に意味はないため問題ない）。
pub struct RemoveSteelDesignAttr {
    pub elem: ElemId,
}

impl EditCommand for RemoveSteelDesignAttr {
    fn apply(&self, model: &mut Model) -> Box<dyn EditCommand> {
        if let Some(pos) = model
            .steel_design_attrs
            .iter()
            .position(|a| a.elem == self.elem)
        {
            let attr = &model.steel_design_attrs[pos];
            if model.girder_run(self.elem).is_some()
                && (attr.lk_y_direct.is_some() || attr.lk_z_direct.is_some())
            {
                return Box::new(RejectedEdit(
                    "分割材の座屈長さは一本材を分離してから変更してください".into(),
                ));
            }
            let old = model.steel_design_attrs.remove(pos);
            Box::new(SetSteelDesignAttr { attr: old })
        } else {
            Box::new(Noop)
        }
    }

    fn label(&self) -> &str {
        "S造検定属性削除"
    }
}
