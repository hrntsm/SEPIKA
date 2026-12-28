//! 建物の接続条件を変更する操作の組み立てと事前確認。
use super::{App, EditPreview};
use sepika_core::{
    geom::vec3::dist,
    model::{AttachmentPosition, EndCandidate, FrameConnection},
};
use sepika_edit::{EditCommand, SetFrameConnections, SetNodeCoord};
use std::collections::{BTreeMap, BTreeSet};

impl App {
    /// 取付位置を指定し直す。未指定なら節点を残して取付けを解除する。
    pub fn preview_attachment(
        &self,
        index: usize,
        position: Option<AttachmentPosition>,
    ) -> Result<EditPreview, String> {
        let model = &self.core.model;
        let mut links = model.frame_connections.clone();
        let Some(FrameConnection::Attachment {
            host,
            node,
            generated,
            ..
        }) = links.get(index).cloned()
        else {
            return Err("取付位置を選択してください".into());
        };
        let old_mm = model.node(node).ok_or("取付節点がありません")?.coord;
        links.remove(index);
        let mut ops: Vec<Box<dyn EditCommand>> = vec![Box::new(SetFrameConnections(links.clone()))];
        if let Some(position) = position {
            let new_mm = model.attachment_point(host, &position, old_mm)?;
            if model
                .nodes
                .iter()
                .any(|n| n.id != node && dist(n.coord, new_mm) <= 1.)
            {
                return Err("移動先に別の節点があります".into());
            }
            if dist(new_mm, old_mm) > 1e-6 {
                ops.push(Box::new(SetNodeCoord {
                    node,
                    coord: new_mm,
                }));
            }
            links.insert(
                index,
                FrameConnection::Attachment {
                    host,
                    node,
                    position,
                    generated,
                },
            );
            ops.push(Box::new(SetFrameConnections(links)));
        }
        self.preview_edits_preserving_assignments(ops)
    }

    /// 現在の探索結果と一致する未接続端だけを、版や入力荷重を保ってまとめて接続する候補にする。
    pub fn preview_end_repairs(
        &self,
        chosen: &[EndCandidate],
        search_mm: f64,
    ) -> Result<EditPreview, String> {
        if chosen.is_empty() {
            return Err("修正する行を選択してください".into());
        }
        let model = &self.core.model;
        let scope = chosen.iter().map(|end| end.source).collect();
        let available = model
            .review_connections(&model.frame_topology()?, Some(&scope), search_mm)?
            .ends
            .into_iter()
            .filter(|end| end.exclusion.is_none())
            .map(|end| ((end.source, end.node, end.host), end))
            .collect::<BTreeMap<_, _>>();
        let mut ops: Vec<Box<dyn EditCommand>> = Vec::new();
        let mut links = model.frame_connections.clone();
        let mut nodes = BTreeSet::new();
        for row in chosen {
            if available.get(&(row.source, row.node, row.host)) != Some(row) {
                return Err("未接続端の候補が変わりました。再検索してください".into());
            }
            if !nodes.insert(row.node)
                || chosen.iter().any(|other| {
                    other.source == row.host
                        || (other.node != row.node && dist(other.new_mm, row.new_mm) <= 1.)
                })
            {
                return Err("移動先が競合しています。別の操作に分けてください".into());
            }
            if dist(row.old_mm, row.new_mm) > 1e-6 {
                ops.push(Box::new(SetNodeCoord {
                    node: row.node,
                    coord: row.new_mm,
                }));
            }
            links.push(FrameConnection::Attachment {
                host: row.host,
                node: row.node,
                position: AttachmentPosition::Ratio(row.ratio),
                generated: false,
            });
        }
        ops.push(Box::new(SetFrameConnections(links)));
        self.preview_edits_preserving_assignments(ops)
    }
}
