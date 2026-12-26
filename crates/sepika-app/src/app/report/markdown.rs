use super::{
    document::{Block, Chapter},
    links::Index,
};
use std::fmt::Write;

fn text(value: &str) -> String {
    let mut out = String::new();
    for c in value.chars() {
        match c {
            '\n' | '\r' | '\t' => out.push(' '),
            '<' => out.push_str("&lt;"),
            '>' => out.push_str("&gt;"),
            '&' => out.push_str("&amp;"),
            '|' => out.push_str("&#124;"),
            '\\' | '[' | ']' | '*' | '_' | '~' | '!' | '`' => {
                out.push('\\');
                out.push(c);
            }
            c if !c.is_control() => out.push(c),
            _ => {}
        }
    }
    out
}

pub(super) fn render(c: &Chapter, index: &Index<'_>) -> String {
    let mut md=format!("# {}\n\n[目次](../README.md) ・ [HTML](../{}) ・ [JSON](../{}) ・ [実行記録](../data/sources.json) ・ [方法と単位](../data/methods.json)\n\n",c.title,c.html,c.data);
    for block in &c.blocks {
        match block {
            Block::Note(s) => writeln!(md, "{}\n", text(s)).unwrap(),
            Block::Table(t) => {
                writeln!(md, "## {}\n", text(&t.title)).unwrap();
                if t.rows.is_empty() {
                    md.push_str("記録なし\n\n");
                    continue;
                }
                writeln!(
                    md,
                    "|{}|参照|\n|{}",
                    t.columns.join("|"),
                    "---|".repeat(t.columns.len() + 1)
                )
                .unwrap();
                for row in &t.rows {
                    for cell in &row.cells {
                        write!(md, "|{}", text(cell)).unwrap();
                    }
                    md.push('|');
                    if let Some(file) = row.data {
                        write!(md, "[記録データ](../data/{file}.json) ").unwrap();
                    }
                    if let Some(target) = &row.target {
                        write!(md, "[根拠・逆引き](../{}#{})", c.html, target.id).unwrap();
                    } else {
                        for link in &row.links {
                            let dest = &index.locations[link.as_str()];
                            write!(md, "[{}](../{}#{link}) ", text(dest.label), dest.html).unwrap();
                        }
                    }
                    md.push_str("|\n");
                }
                md.push('\n');
            }
        }
    }
    md
}
