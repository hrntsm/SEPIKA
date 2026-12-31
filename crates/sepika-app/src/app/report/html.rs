use super::{
    document::{Block, Chapter, Row, Table, TableKind, HINGE_COLUMNS},
    links::Index,
    markup::escape,
    SCHEMA_VERSION,
};
use std::fmt::Write;
mod overview;
pub(super) use overview::cover;

pub(super) struct Header<'a> {
    pub revision: u32,
    pub pages: Option<&'a super::pdf::Pages<'a>>,
    pub generation: u64,
    pub route_x: &'static str,
    pub route_y: &'static str,
}

pub(super) fn page(
    header: &Header<'_>,
    chapters: &[Chapter],
    active: Option<&Chapter>,
    index: &Index<'_>,
    cover: &str,
) -> String {
    let base = if active.is_some() { "../" } else { "" };
    let title = active.map_or("電子計算書", |c| c.title);
    let mut out = format!(
        r##"<!doctype html>
<html lang="ja">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<meta http-equiv="Content-Security-Policy" content="default-src 'none'; style-src 'self' file:; script-src 'self' file:; object-src 'self' file:; frame-src 'self' file:; base-uri 'none'; form-action 'none'">
<title>{title} ｜ SEPIKA</title>
<link rel="stylesheet" href="{base}assets/report.css">
<script defer src="{base}assets/report.js"></script>
</head>
<body>
<a class="skip" href="#main">本文へ移動</a>
<aside><a class="brand" href="{base}index.html">SEPIKA<span>電子計算書</span></a>
<nav aria-label="目次"><a href="{base}index.html">目次と収録範囲</a>"##
    );
    for c in chapters {
        let current = if c.html == active.map_or("", |a| a.html) {
            " aria-current=\"page\""
        } else {
            ""
        };
        writeln!(out, "<a{current} href=\"{base}{}\">{}</a>", c.html, c.title).unwrap();
    }
    write!(
        out,
        r#"</nav><footer>SEPIKA {}<br>形式版 {SCHEMA_VERSION} ・ 改訂 {}</footer></aside>
<main id="main"><header><div class="eyebrow">構造計算書　／　抜粋</div>
<h1>{title}</h1><div class="meta">計算書ID　{}　・　編集世代 {}</div>"#,
        env!("CARGO_PKG_VERSION"),
        header.revision,
        escape(index.report_id),
        header.generation
    )
    .unwrap();
    if let Some(pages) = header.pages {
        write!(
            out,
            r#"<div class="actions"><a href="{base}data/pages.json">掲載ページ索引</a>"#
        )
        .unwrap();
        for doc in &pages.documents {
            write!(out, r#"<a href="{base}{0}">{0}</a>"#, doc.file).unwrap();
        }
        out.push_str("</div>");
    }
    if let Some(c) = active {
        write!(out,r#"<div class="actions"><a href="../{}">Markdown</a><a href="../{}">JSON</a><a href="../data/references.json">根拠索引</a></div></header>
<div class="tools" hidden><label>章内検索 <input type="search" placeholder="部材・荷重・根拠IDなど"></label><label><input type="checkbox"> 要確認の行のみ</label><span role="status"></span></div>"#,c.markdown,c.data).unwrap();
        for block in &c.blocks {
            match block {
                Block::Figure(f) => {
                    if let Some(pages) = header.pages {
                        pdf_link(&mut out, pages, &pages.figures[f.id.as_str()]);
                    }
                    let open = if f.expanded { " open" } else { "" };
                    writeln!(
                        out,
                        r#"<details class="figure" id="{id}"{open}><summary>{id}　{title}</summary><a href="../{file}">SVGを開く</a>　<a href="../data/figures.json">図面索引</a><div class="scroll"><object type="image/svg+xml" data="../{file}" aria-label="{title}"></object></div></details>"#,
                        id = f.id,
                        title = escape(&f.title),
                        file = f.file,
                    )
                    .unwrap();
                }
                Block::List(items) => list(&mut out, items.iter().map(String::as_str)),
                Block::Note(s) => writeln!(out, "<p>{}</p>", escape(s)).unwrap(),
                Block::Table(t) => table(&mut out, t, c.html, index, header.pages),
                Block::HingeHistory(h) => {
                    writeln!(out, r##"<section class="block" id="{}"><h2>{}</h2><div class="scroll history" tabindex="0"><table><thead><tr>"##, h.prefix, escape(&h.title)).unwrap();
                    for column in HINGE_COLUMNS {
                        write!(out, r#"<th scope="col">{column}</th>"#).unwrap();
                    }
                    out.push_str(r#"<th scope="col">評価点へ"#);
                    for id in &h.parents {
                        write!(
                            out,
                            r##"<a href="#{id}">{}</a>"##,
                            escape(index.locations[id.as_str()].label)
                        )
                        .unwrap();
                    }
                    out.push_str("</th></tr></thead><tbody>\n");
                    for row in &h.rows {
                        write!(out, r#"<tr id="{}">"#, row.id).unwrap();
                        for cell in &row.cells {
                            write!(out, "<td>{}</td>", escape(cell)).unwrap();
                        }
                        write!(out, r##"<td><a href="#{}">この行</a>"##, row.id).unwrap();
                        if let Some(pages) = header.pages {
                            pdf_link(&mut out, pages, &pages.locations[row.id.as_str()][0]);
                        }
                        out.push_str("</td></tr>\n");
                    }
                    out.push_str("</tbody></table></div></section>\n");
                }
            }
        }
    } else {
        write!(out,r#"<div class="actions"><a href="manifest.json">版情報</a><a href="data/references.json">根拠索引</a><a href="README.md">Markdown 目次</a></div></header>
{cover}<section class="notice"><h2>確認を始める</h2>
<p>照合用ルート　X {}　／　Y {}</p>
<p>記録の有無と検定の判定は別々に確認してください。ルートの成立・提出図書の充足・設計者の確認は未確認です。</p>
<div class="actions"><a href="{}">記録の不足・既知の超過</a><a href="html/記載事項一覧.html">記載事項一覧</a><a href="html/13_計算診断.html">計算診断</a></div></section>
<h2>収録した章</h2><div class="cards">"#,escape(header.route_x),escape(header.route_y),chapters[0].html).unwrap();
        for c in chapters {
            write!(out,r#"<a class="card" href="{}"><strong>{}</strong><span aria-hidden="true">↗</span></a>"#,c.html,c.title).unwrap();
        }
        out.push_str("</div><h2>計算根拠のたどり方</h2><p>各表の「参照」から、関連する材料・断面・検定成分・実行記録へ移動できます。「参照元」で逆方向にたどれます。部材・断面・材料は各章で共通です。</p><p>記号 — は未記録・未算定または適用なしです。略図は記録のある範囲を表示します。添付資料は収録していません。</p>");
    }
    writeln!(out, r##"<footer><a href="#main">先頭に戻る ↑</a>　<a href="{base}index.html">目次</a></footer></main></body></html>"##).unwrap();
    out
}

fn pdf_link(out: &mut String, pages: &super::pdf::Pages<'_>, loc: &super::pdf::Location) {
    let file = &pages.documents[loc.volume - 1].file;
    write!(
        out,
        r#"<a href="../{file}#page={}">PDF 第{}巻 p.{}</a>"#,
        loc.page, loc.volume, loc.printed_page
    )
    .unwrap();
}

fn list<'a>(out: &mut String, items: impl Iterator<Item = &'a str>) {
    out.push_str("<ul>");
    for item in items {
        write!(out, "<li>{}</li>", escape(item)).unwrap();
    }
    out.push_str("</ul>");
}

fn href(chapter: &str, dest: &str, id: &str) -> String {
    if chapter == dest {
        format!("#{id}")
    } else {
        format!("../{dest}#{id}")
    }
}

fn table(
    out: &mut String,
    t: &Table,
    chapter: &str,
    index: &Index<'_>,
    pages: Option<&super::pdf::Pages<'_>>,
) {
    writeln!(
        out,
        "<section class=\"block\"><h2>{}</h2>",
        escape(&t.title)
    )
    .unwrap();
    if t.rows.is_empty() {
        out.push_str("<p>記録なし</p></section>\n");
        return;
    }
    out.push_str("<div class=\"scroll\" tabindex=\"0\">");
    out.push_str(match t.kind {
        TableKind::Standard => "<table>",
        TableKind::Findings => "<table class=\"findings\">",
        TableKind::Diagnostics => "<table class=\"diagnostics\">",
    });
    out.push_str("<thead><tr>");
    for col in t.columns {
        write!(out, "<th scope=\"col\">{}</th>", escape(col)).unwrap();
    }
    out.push_str("<th scope=\"col\">参照</th></tr></thead><tbody>\n");
    for row in &t.rows {
        out.push_str("<tr");
        if let Some(target) = &row.target {
            write!(out, " id=\"{}\"", target.id).unwrap();
        }
        if row.attention {
            out.push_str(" class=\"attention\"");
        }
        out.push('>');
        for (i, cell) in row.cells.iter().enumerate() {
            if let Some((_, id)) = row.jumps.iter().find(|(column, _)| *column == i) {
                let dest = &index.locations[id.as_str()];
                write!(
                    out,
                    r#"<td><a href="{}" title="{}">{}</a></td>"#,
                    href(chapter, dest.html, id),
                    escape(dest.label),
                    escape(cell)
                )
                .unwrap();
            } else if row.list_column == Some(i) {
                out.push_str("<td>");
                list(out, cell.lines());
                out.push_str("</td>");
            } else if t.kind == TableKind::Findings && i == 1 {
                out.push_str("<td>");
                for part in cell
                    .split_inclusive(['。', '\n'])
                    .map(str::trim)
                    .filter(|p| !p.is_empty())
                {
                    write!(out, "<span>{}</span>", escape(part)).unwrap();
                }
                out.push_str("</td>");
            } else if !cell.is_empty()
                && cell
                    .bytes()
                    .all(|b| b.is_ascii_digit() || b"+-.eE".contains(&b))
            {
                write!(out, r#"<td class="number">{}</td>"#, escape(cell)).unwrap();
            } else {
                write!(out, "<td>{}</td>", escape(cell)).unwrap();
            }
        }
        out.push_str("<td class=\"refs\">");
        if let (Some(pages), Some(target)) = (pages, &row.target) {
            pdf_link(out, pages, &pages.locations[target.id.as_str()][0]);
        }
        if let (TableKind::Findings, [id]) = (&t.kind, row.links.as_slice()) {
            let dest = &index.locations[id.as_str()];
            write!(
                out,
                r#"<a href="{}" aria-label="{}の詳細を見る">詳細を見る</a>"#,
                href(chapter, dest.html, id),
                escape(dest.label)
            )
            .unwrap();
        } else if row.target.is_some() {
            out.push_str("<details><summary>根拠・逆引き</summary>");
            row_links(out, row, chapter, index);
            out.push_str("</details>");
        } else {
            row_links(out, row, chapter, index);
        }
        out.push_str("</td></tr>\n");
    }
    out.push_str("</tbody></table></div></section>\n");
}

fn row_links(out: &mut String, row: &Row, chapter: &str, index: &Index<'_>) {
    let link = |out: &mut String, id: &str| {
        let dest = &index.locations[id];
        write!(
            out,
            r#"<a href="{}">{}</a>"#,
            href(chapter, dest.html, id),
            escape(dest.label)
        )
        .unwrap();
    };
    if let Some(file) = row.data {
        write!(out, r#"<a href="../data/{file}.json">記録データ</a>"#).unwrap();
    }
    let fold = row.links.len() > 2;
    if fold {
        write!(
            out,
            "<details><summary>関連 {} 件</summary>",
            row.links.len()
        )
        .unwrap();
    }
    for id in &row.links {
        link(out, id);
    }
    if fold {
        out.push_str("</details>");
    }
    if let Some(t) = &row.target {
        let here = &index.locations[t.id.as_str()];
        if let Some(h) = &here.earlier_hinges {
            write!(
                out,
                r##"<a href="#{}">評価ステップより前のヒンジ事象 {} 件</a>"##,
                h.prefix, h.count
            )
            .unwrap();
        }
        for path in &here.figures {
            let name = path.rsplit('/').next().unwrap_or(path);
            write!(out, r#"<a href="../{path}">図 {name}</a>"#).unwrap();
        }
        if !here.backlinks.is_empty() {
            write!(
                out,
                "<details><summary>参照元 {} 件</summary>",
                here.backlinks.len()
            )
            .unwrap();
            for id in &here.backlinks {
                link(out, id);
            }
            out.push_str("</details>");
        }
        write!(out, r##"<a class="permalink" href="#{}">この行</a>"##, t.id).unwrap();
    }
}
