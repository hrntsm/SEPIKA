//! 印刷用の文字列と図を組版する。テンプレートとフォントは同梱分だけを使用する。
use serde::Serialize;
use typst::{
    diag::{FileError, FileResult, SourceDiagnostic},
    foundations::{Bytes, Datetime, Duration},
    syntax::{FileId, Source},
    text::{Font, FontBook},
    utils::LazyHash,
    Library, LibraryExt, World,
};

/// 同梱する BIZ UDPゴシックの著作権表示と使用許諾。
pub const FONT_LICENSE: &str = include_str!("../fonts/OFL.txt");

#[derive(Serialize)]
pub struct PrintDocument<'a> {
    pub report_id: &'a str,
    pub revision: u32,
    pub version: &'a str,
    pub generation: u64,
    pub route_x: &'a str,
    pub route_y: &'a str,
    pub omitted: Vec<&'a str>,
    pub chapters: Vec<Chapter<'a>>,
}

#[derive(Serialize)]
pub struct Chapter<'a> {
    pub title: &'a str,
    pub blocks: Vec<Block<'a>>,
}

#[derive(Serialize)]
#[serde(tag = "kind")]
pub enum Block<'a> {
    Note {
        text: &'a str,
    },
    Table {
        title: &'a str,
        columns: &'a [&'a str],
        rows: Vec<Row<'a>>,
    },
    Figure {
        id: &'a str,
        title: &'a str,
        snapshot: &'a str,
        legend: &'a str,
        svg: String,
        unplaced: usize,
        items: Vec<Item<'a>>,
        gaps: &'a [String],
    },
}

#[derive(Serialize)]
pub struct Item<'a> {
    pub label: &'a str,
    pub detail: &'a str,
    pub target: Option<&'a str>,
}

#[derive(Serialize)]
pub struct Reference<'a> {
    pub id: &'a str,
    pub label: &'a str,
}

#[derive(Default, Serialize)]
pub struct Row<'a> {
    pub cells: &'a [String],
    pub attention: bool,
    pub target: Option<&'a str>,
    pub jumps: &'a [(usize, String)],
    pub related: Vec<Reference<'a>>,
    pub backlinks: Vec<Reference<'a>>,
    pub figures: Vec<&'a str>,
}

struct ReportWorld {
    library: LazyHash<Library>,
    source: Source,
    book: LazyHash<FontBook>,
    fonts: Vec<Font>,
    data: Bytes,
}

impl World for ReportWorld {
    fn library(&self) -> &LazyHash<Library> {
        &self.library
    }
    fn book(&self) -> &LazyHash<FontBook> {
        &self.book
    }
    fn main(&self) -> FileId {
        self.source.id()
    }
    fn source(&self, id: FileId) -> FileResult<Source> {
        if id == self.main() {
            Ok(self.source.clone())
        } else {
            Err(FileError::AccessDenied)
        }
    }
    fn file(&self, id: FileId) -> FileResult<Bytes> {
        if id.root() == self.main().root() && id.vpath().get_with_slash() == "/report.json" {
            Ok(self.data.clone())
        } else {
            Err(FileError::AccessDenied)
        }
    }
    fn font(&self, index: usize) -> Option<Font> {
        self.fonts.get(index).cloned()
    }
    fn today(&self, _: Option<Duration>) -> Option<Datetime> {
        None
    }
}

fn diagnostic(errors: &[SourceDiagnostic]) -> String {
    errors
        .iter()
        .take(4)
        .map(|e| e.message.to_string())
        .collect::<Vec<_>>()
        .join("、")
}

/// 日本語フォントを埋め込んだ PDF を返す。欠字や組版の失敗時は保存用のデータを返さない。
pub fn render(document: &PrintDocument<'_>) -> Result<Vec<u8>, String> {
    let result = typeset(document);
    comemo::evict(0);
    result
}

fn world(document: &PrintDocument<'_>) -> Result<ReportWorld, String> {
    let fonts = [
        &include_bytes!("../fonts/BIZUDPGothic-Regular.ttf")[..],
        &include_bytes!("../fonts/BIZUDPGothic-Bold.ttf")[..],
    ]
    .into_iter()
    .map(|bytes| Font::new(Bytes::new(bytes), 0).ok_or("同梱フォントの読込に失敗しました"))
    .collect::<Result<Vec<_>, _>>()?;
    let json = serde_json::to_string(document).map_err(|e| e.to_string())?;
    if let Some(c) = json
        .chars()
        .find(|&c| !fonts[0].info().coverage.contains(c as u32))
    {
        return Err(format!(
            "PDF の同梱フォントに文字「{c}」(U+{:04X}) がありません",
            c as u32
        ));
    }
    Ok(ReportWorld {
        library: LazyHash::new(Library::default()),
        book: LazyHash::new(FontBook::from_fonts(&fonts)),
        fonts,
        source: Source::detached(include_str!("report.typ")),
        data: Bytes::new(json.into_bytes()),
    })
}

fn typeset(document: &PrintDocument<'_>) -> Result<Vec<u8>, String> {
    let result = typst::compile(&world(document)?);
    let pages = result
        .output
        .map_err(|e| format!("PDF 組版に失敗しました　{}", diagnostic(&e)))?;
    if !result.warnings.is_empty() {
        return Err(format!("PDF 組版の警告　{}", diagnostic(&result.warnings)));
    }
    typst_pdf::pdf(&pages, &Default::default())
        .map_err(|e| format!("PDF 生成に失敗しました　{}", diagnostic(&e)))
}

#[cfg(test)]
mod tests;
