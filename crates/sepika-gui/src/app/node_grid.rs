//! 節点テーブル（座標 3 列）用のグリッドアダプタ（グリッド操作）。
//!
//! ペースト・クリア・行削除はそれぞれ一度の Undo で戻せる単位にまとめる。

use std::collections::BTreeMap;

use crate::grid::GridAdapter;
use sepika_core::dof::Dof6Mask;
use sepika_core::ids::NodeId;
use sepika_edit::{AddNode, CompositeCommand, DeleteNode, EditCommand, SetNodeCoord};

pub struct NodeGridAdapter<'a> {
    pub session: &'a mut sepika_app::app::App,
    pub edited: bool,
}

impl NodeGridAdapter<'_> {
    fn run(&mut self, cmd: Box<dyn EditCommand>) {
        self.edited |= self.session.apply_edit_preserving_assignments(cmd);
    }

    /// 0 個 = 何もしない、1 個 = 単独コマンド（固有の undo ラベルを保つ）、
    /// 複数 = CompositeCommand 1 個（undo 1 回で丸ごと戻す）として実行する
    fn run_all(&mut self, mut children: Vec<Box<dyn EditCommand>>, label: &str) {
        match children.len() {
            0 => {}
            1 => {
                let cmd = children.pop().expect("len==1 を確認済み");
                self.run(cmd);
            }
            _ => self.run(Box::new(CompositeCommand {
                label: label.to_string(),
                children,
            })),
        }
    }

    /// 既存行のセル変更を「1 行 1 SetNodeCoord」へまとめる
    /// （現座標に変更列を重ねた座標で置き換える）
    fn coord_updates(&self, cells: &[(usize, usize, f64)]) -> BTreeMap<usize, [f64; 3]> {
        let mut updates: BTreeMap<usize, [f64; 3]> = BTreeMap::new();
        for (r, c, v) in cells {
            if let Some(node) = self.session.core.model.nodes.get(*r) {
                updates.entry(*r).or_insert(node.coord)[*c] = *v;
            }
        }
        updates
    }
}

impl GridAdapter for NodeGridAdapter<'_> {
    fn rows(&self) -> usize {
        self.session.core.model.nodes.len()
    }

    fn cols(&self) -> usize {
        3
    }

    fn row_label(&self, row: usize) -> String {
        row.to_string()
    }

    fn cell_text(&self, row: usize, col: usize) -> String {
        self.session
            .core
            .model
            .nodes
            .get(row)
            .map(|n| format!("{}", n.coord[col]))
            .unwrap_or_default()
    }

    fn validate_cell(&self, row: usize, col: usize, text: &str) -> Result<(), String> {
        self.validate_target(row, col)?;
        match text.parse::<f64>() {
            Ok(value) if value.is_finite() => Ok(()),
            _ => Err(format!("節点ID {row}: 有限の数値を入力してください")),
        }
    }

    fn apply_block(
        &mut self,
        cells: &[(usize, usize, String)],
        append_rows: usize,
    ) -> Result<bool, String> {
        let n0 = self.session.core.model.nodes.len();
        let end = n0.checked_add(append_rows).ok_or("追加行数の上限超過")?;
        let required = cells
            .iter()
            .map(|(r, _, _)| r.saturating_add(1))
            .max()
            .unwrap_or(0)
            .saturating_sub(n0);
        if cells.len() > crate::grid::MAX_PASTE_CELLS
            || append_rows > crate::grid::MAX_PASTE_CELLS
            || append_rows != required
            || end > u32::MAX as usize
        {
            return Err("追加行条件またはセル数上限に違反しています".into());
        }
        if cells.is_empty() {
            return Ok(false);
        }
        let parsed: Vec<(usize, usize, f64)> = cells
            .iter()
            .map(|(r, c, t)| {
                self.validate_cell(*r, *c, t)?;
                if *r >= end {
                    return Err(format!("節点ID {r}: 追加行の範囲外"));
                }
                let value = t.parse::<f64>().map_err(|_| "数値として解釈できません")?;
                Ok((*r, *c, value))
            })
            .collect::<Result<_, String>>()?;
        let revision = self.session.core.scoped.undo.revision();
        let updates = self.coord_updates(&parsed);
        let mut added = vec![[0.0f64; 3]; append_rows];
        for (r, c, v) in parsed.iter().filter(|(r, _, _)| *r >= n0) {
            if let Some(coord) = added.get_mut(r - n0) {
                coord[*c] = *v;
            }
        }
        let mut children: Vec<Box<dyn EditCommand>> = Vec::new();
        for (row, coord) in &updates {
            children.push(Box::new(SetNodeCoord {
                node: NodeId(*row as u32),
                coord: *coord,
            }));
        }
        for coord in added {
            children.push(Box::new(AddNode {
                coord,
                restraint: Dof6Mask::FREE,
            }));
        }
        self.run_all(children, "節点座標の貼り付け");
        if let Some(reason) = self.session.core.scoped.undo.last_error() {
            return Err(reason.to_owned());
        }
        Ok(self.session.core.scoped.undo.revision() != revision)
    }

    fn clear_cells(&mut self, cells: &[(usize, usize)]) -> usize {
        let zeros: Vec<(usize, usize, f64)> = cells
            .iter()
            .filter(|(r, _)| *r < self.session.core.model.nodes.len())
            .map(|(r, c)| (*r, *c, 0.0))
            .collect();
        let updates = self.coord_updates(&zeros);
        let children: Vec<Box<dyn EditCommand>> = updates
            .iter()
            .map(|(row, coord)| {
                Box::new(SetNodeCoord {
                    node: NodeId(*row as u32),
                    coord: *coord,
                }) as Box<dyn EditCommand>
            })
            .collect();
        self.run_all(children, "節点座標のクリア");
        zeros.len()
    }

    fn can_append_rows(&self) -> bool {
        true
    }

    fn can_delete_rows(&self) -> bool {
        true
    }

    fn validate_row_deletion(&self, row: usize) -> Result<(), String> {
        let id = NodeId(row as u32);
        if self.session.core.model.node_in_use(id) {
            Err(
                "部材・荷重などから参照されているため削除できません（先に参照を解消してください）"
                    .to_string(),
            )
        } else {
            Ok(())
        }
    }

    fn delete_rows(&mut self, rows: &[usize]) {
        let mut sorted: Vec<usize> = rows
            .iter()
            .copied()
            .filter(|r| *r < self.session.core.model.nodes.len())
            .collect();
        sorted.sort_unstable_by(|a, b| b.cmp(a));
        sorted.dedup();
        let label = format!("節点 {} 行の削除", sorted.len());
        let children: Vec<Box<dyn EditCommand>> = sorted
            .iter()
            .map(|r| {
                Box::new(DeleteNode {
                    id: NodeId(*r as u32),
                }) as Box<dyn EditCommand>
            })
            .collect();
        self.run_all(children, &label);
    }
}
