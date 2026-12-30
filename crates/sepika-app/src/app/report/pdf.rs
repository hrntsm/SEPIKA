//! 選択・検証済みの章から印刷に使う文字列と図だけを渡す。
#[cfg(not(target_arch = "wasm32"))]
use super::{document, links, svg, PrintOptions, ReportInfo, ReportOptions};
#[cfg(not(target_arch = "wasm32"))]
use sepika_pdf::{Block, Chapter, Item, PrintDocument, Reference, Row};
use serde::Serialize;
use std::collections::BTreeMap;

#[cfg(test)]
impl super::Report<'_> {
    pub(super) fn print_document<'a>(
        &'a self,
        chapters: &'a [document::Chapter],
    ) -> Result<PrintDocument<'a>, String> {
        let index = links::Index::build(&self.id, chapters)?;
        Ok(print_document(
            chapters,
            &index,
            self.input.generation,
            self.options,
            self.info,
            PrintOptions::default(),
        ))
    }
}

#[cfg(not(target_arch = "wasm32"))]
pub(super) fn print_document<'a>(
    chapters: &'a [document::Chapter],
    index: &links::Index<'a>,
    generation: u64,
    o: ReportOptions,
    info: &'a ReportInfo,
    print: PrintOptions,
) -> PrintDocument<'a> {
    let reference = |id: &'a str| Reference {
        id,
        label: index.locations[id].label,
    };
    let row = |r: &'a document::Row| {
        let target = r.target.as_ref().map(|t| t.id.as_str());
        let location = target.map(|id| &index.locations[id]);
        let mut backlinks: Vec<_> = location
            .into_iter()
            .flat_map(|l| &l.backlinks)
            .map(|id| reference(id))
            .collect();
        if let Some(h) = location.and_then(|l| l.earlier_hinges.as_ref()) {
            backlinks.splice(
                h.backlink_start..h.backlink_start,
                h.rows.iter().map(|r| Reference {
                    id: &r.id,
                    label: &r.label,
                }),
            );
        }
        Row {
            cells: &r.cells,
            list_column: r.list_column,
            attention: r.attention,
            target,
            jumps: &r.jumps,
            related: r.links.iter().map(|id| reference(id)).collect(),
            backlinks,
            figures: location
                .into_iter()
                .flat_map(|l| &l.figures)
                .map(|path| index.figure_ids[path])
                .collect(),
        }
    };

    let omitted = [
        (o.analysis, "06"),
        (o.checks, "07・08"),
        (o.drift, "10"),
        (o.metrics, "11"),
        (o.holding, "12"),
    ]
    .into_iter()
    .filter_map(|(include, title)| (!include).then_some(title))
    .collect();
    let chapters = chapters
        .iter()
        .map(|chapter| Chapter {
            title: chapter.title,
            blocks: chapter
                .blocks
                .iter()
                .map(|block| match block {
                    document::Block::List(items) => Block::List { items },
                    document::Block::Note(text) => Block::Note { text },
                    document::Block::Table(t) => Block::Table {
                        title: &t.title,
                        columns: t.columns,
                        rows: t.rows.iter().map(row).collect(),
                    },
                    document::Block::HingeHistory(h) => Block::Table {
                        title: &h.title,
                        columns: document::HINGE_COLUMNS,
                        rows: h
                            .rows
                            .iter()
                            .map(|r| Row {
                                cells: &r.cells,
                                target: Some(&r.id),
                                related: h.parents.iter().map(|id| reference(id)).collect(),
                                ..Default::default()
                            })
                            .collect(),
                    },
                    document::Block::Figure(f) => {
                        let (svg, unplaced) = svg::print_graphic(f);
                        Block::Figure {
                            id: &f.id,
                            title: &f.title,
                            snapshot: &f.snapshot,
                            legend: f.legend,
                            svg,
                            unplaced,
                            items: f
                                .drawing_items()
                                .map(|i| Item {
                                    label: &i.label,
                                    detail: &i.detail,
                                    target: i.target.as_deref(),
                                })
                                .collect(),
                            gaps: &f.gaps,
                        }
                    }
                })
                .collect(),
        })
        .collect();

    PrintDocument {
        report_id: index.report_id,
        revision: info.revision,
        cover: info
            .cover()
            .into_iter()
            .filter(|(_, v)| !v.trim().is_empty())
            .collect(),
        pages_per_volume: print.pages_per_volume,
        a3: print.a3,
        binding_margin: print.binding_margin,
        version: env!("CARGO_PKG_VERSION"),
        generation,
        route_x: o.route_x.label(),
        route_y: o.route_y.label(),
        omitted,
        chapters,
    }
}

#[derive(Serialize)]
pub(super) struct Pages<'a> {
    report_id: &'a str,
    pub documents: Vec<Volume>,
    pub locations: BTreeMap<&'a str, [Location; 1]>,
    pub figures: BTreeMap<&'a str, Location>,
}

#[derive(Serialize)]
pub(super) struct Volume {
    id: String,
    pub file: String,
    first_page: usize,
    page_count: usize,
}

#[derive(Serialize)]
pub(super) struct Location {
    document: String,
    #[serde(skip)]
    pub volume: usize,
    pub page: usize,
    pub printed_page: String,
}

#[cfg(not(target_arch = "wasm32"))]
impl<'a> Pages<'a> {
    pub(super) fn build(
        layout: &sepika_pdf::Layout,
        index: &links::Index<'a>,
    ) -> Result<Self, String> {
        let documents: Vec<_> = layout
            .volumes()
            .enumerate()
            .map(|(i, range)| {
                let n = i + 1;
                let first_page = *range.start();
                let page_count = range.count();
                let file = if page_count == layout.page_count() {
                    "構造計算書.pdf".to_owned()
                } else {
                    format!("構造計算書-{n:02}.pdf")
                };
                Volume {
                    id: format!("volume-{n:02}"),
                    file,
                    first_page,
                    page_count,
                }
            })
            .collect();
        let locate = |p: usize| {
            let volume = documents.partition_point(|v| v.first_page <= p);
            let v = &documents[volume - 1];
            Location {
                document: v.id.clone(),
                volume,
                page: p - v.first_page + 1,
                printed_page: p.to_string(),
            }
        };
        let mut locations = BTreeMap::new();
        let mut histories = std::collections::HashSet::new();
        for (&id, loc) in &index.locations {
            locations.insert(id, [locate(layout.row_page(id)?)]);
            if let Some(h) = loc
                .earlier_hinges
                .as_ref()
                .filter(|h| histories.insert(h.prefix))
            {
                for row in h.rows {
                    locations.insert(&row.id, [locate(layout.row_page(&row.id)?)]);
                }
            }
        }
        let mut figures = BTreeMap::new();
        for &id in index.figure_ids.values() {
            figures.insert(id, locate(layout.figure_page(id)?));
        }
        Ok(Self {
            report_id: index.report_id,
            documents,
            locations,
            figures,
        })
    }
}
