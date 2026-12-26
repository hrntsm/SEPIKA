//! 選択・検証済みの章から印刷に使う文字列と図だけを渡す。
use super::{document, links, svg, Report, REVISION};
use sepika_pdf::{Block, Chapter, PrintDocument, Row};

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
        links::Index::build(&self.id, chapters)?;
        let figure_ids = chapters
            .iter()
            .flat_map(document::Chapter::figures)
            .map(|f| (f.file.as_str(), f.id.as_str()))
            .collect::<std::collections::BTreeMap<_, _>>();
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
                            rows: t
                                .rows
                                .iter()
                                .map(|r| Row {
                                    cells: &r.cells,
                                    attention: r.attention,
                                    figure: r.figure.as_deref().map(|path| figure_ids[path]),
                                })
                                .collect(),
                        },
                        document::Block::Figure(f) => Block::Figure {
                            id: &f.id,
                            title: &f.title,
                            snapshot: &f.snapshot,
                            legend: f.legend,
                            svg: svg::print_graphic(f),
                            items: f
                                .items
                                .iter()
                                .map(|i| (i.label.as_str(), i.detail.as_str()))
                                .collect(),
                            gaps: &f.gaps,
                        },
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
