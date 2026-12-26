//! 選択・検証済みの章から印刷に使う文字列と図だけを渡す。
use super::{document, links, svg, Report, REVISION};
use sepika_pdf::{Block, Chapter, Item, PrintDocument, Reference, Row};

impl Report<'_> {
    pub(super) fn pdf(&self) -> Result<Vec<u8>, String> {
        let (chapters, _) = self.chapters()?;
        let print = self.print_document(&chapters)?;
        sepika_pdf::render(&print)
    }

    pub(super) fn print_document<'a>(
        &'a self,
        chapters: &'a [document::Chapter],
    ) -> Result<PrintDocument<'a>, String> {
        let index = links::Index::build(&self.id, chapters)?;
        let reference = |id: &'a str| Reference {
            id,
            label: index.locations[id].label,
        };
        let row = |r: &'a document::Row| {
            let target = r.target.as_ref().map(|t| t.id.as_str());
            let location = target.map(|id| &index.locations[id]);
            Row {
                cells: &r.cells,
                attention: r.attention,
                target,
                jumps: &r.jumps,
                related: r.links.iter().map(|id| reference(id)).collect(),
                backlinks: location
                    .into_iter()
                    .flat_map(|l| &l.backlinks)
                    .map(|id| reference(id))
                    .collect(),
                figures: location
                    .into_iter()
                    .flat_map(|l| &l.figures)
                    .map(|path| index.figure_ids[path])
                    .collect(),
            }
        };
        let o = self.options;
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
                        document::Block::Note(text) => Block::Note { text },
                        document::Block::Table(t) => Block::Table {
                            title: &t.title,
                            columns: t.columns,
                            rows: t.rows.iter().map(row).collect(),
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
                                    .items
                                    .iter()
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
        Ok(PrintDocument {
            report_id: &self.id,
            revision: REVISION,
            version: env!("CARGO_PKG_VERSION"),
            generation: self.input.generation,
            route_x: o.route_x.label(),
            route_y: o.route_y.label(),
            omitted,
            chapters,
        })
    }
}
