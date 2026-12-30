//! 文書内の参照・逆引き。計算の依存関係と分けて管理する。
use super::{document::Chapter, BTreeMap, Serialize};

#[derive(Serialize)]
pub(super) struct Index<'a> {
    pub report_id: &'a str,
    #[serde(skip)]
    #[cfg(not(target_arch = "wasm32"))]
    pub figure_ids: BTreeMap<&'a str, &'a str>,
    pub locations: BTreeMap<&'a str, Location<'a>>,
}

#[derive(Serialize)]
pub(super) struct Location<'a> {
    pub label: &'a str,
    pub html: &'static str,
    pub markdown: &'static str,
    pub data: &'static str,
    pub pointer: &'a str,
    pub related: &'a [String],
    pub backlinks: Vec<&'a str>,
    pub figures: Vec<&'a str>,
}

impl<'a> Index<'a> {
    pub fn build(report_id: &'a str, chapters: &'a [Chapter]) -> Result<Self, String> {
        let mut locations = BTreeMap::new();
        for c in chapters {
            for row in c.rows() {
                if let Some(t) = &row.target {
                    if t.id.is_empty()
                        || !t
                            .id
                            .bytes()
                            .all(|b| b.is_ascii_alphanumeric() || b"-_.:".contains(&b))
                    {
                        return Err("文書内の参照IDが不正です".into());
                    }
                    let location = Location {
                        label: &t.label,
                        html: c.html,
                        markdown: c.markdown,
                        data: c.data,
                        pointer: &t.pointer,
                        related: &row.links,
                        backlinks: Vec::new(),
                        figures: Vec::new(),
                    };
                    if locations.insert(t.id.as_str(), location).is_some() {
                        return Err(format!("文書内の参照IDが重複しています　{}", t.id));
                    }
                }
            }
        }
        for row in chapters.iter().flat_map(Chapter::rows) {
            for (_, id) in &row.jumps {
                if !locations.contains_key(id.as_str()) {
                    return Err(format!("掲載先のないセル参照です　{id}"));
                }
            }
            for id in &row.links {
                let dest = locations
                    .get_mut(id.as_str())
                    .ok_or_else(|| format!("掲載先のない参照です　{id}"))?;
                if let Some(t) = &row.target {
                    dest.backlinks.push(&t.id);
                }
            }
        }
        let mut figure_ids = BTreeMap::new();
        let mut ids = std::collections::HashSet::new();
        for f in chapters.iter().flat_map(Chapter::figures) {
            if figure_ids.insert(f.file.as_str(), f.id.as_str()).is_some() || !ids.insert(&f.id) {
                return Err(format!("図面の重複　{}", f.file));
            }
            for id in f.items.iter().filter_map(|item| item.target.as_deref()) {
                let loc = locations
                    .get_mut(id)
                    .ok_or_else(|| format!("図面 {} の参照先がありません　{id}", f.id))?;
                if loc.figures.last().copied() != Some(f.file.as_str()) {
                    loc.figures.push(&f.file);
                }
            }
        }
        for row in chapters.iter().flat_map(Chapter::rows) {
            if let Some(path) = &row.figure {
                if !figure_ids.contains_key(path.as_str()) {
                    return Err(format!("記載事項の掲載図がありません　{path}"));
                }
                let target = row
                    .target
                    .as_ref()
                    .ok_or_else(|| format!("掲載図の参照元がありません　{path}"))?;
                locations
                    .get_mut(target.id.as_str())
                    .unwrap()
                    .figures
                    .push(path);
            }
        }
        Ok(Self {
            report_id,
            #[cfg(not(target_arch = "wasm32"))]
            figure_ids,
            locations,
        })
    }
}
