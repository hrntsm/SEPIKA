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
            Block::Figure(f) => {
                writeln!(md, "- [{}　{}](../{})\n", f.id, text(&f.title), f.file).unwrap();
                for gap in &f.gaps {
                    writeln!(md, "  - {}", text(gap)).unwrap();
                }
            }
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
                    if let Some(file) = &row.figure {
                        write!(md, "[掲載図](../{file}) ").unwrap();
                    }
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

pub(super) fn readme(chapters: &[Chapter]) -> String {
    let mut readme="# SEPIKA　電子計算書（抜粋）\n\n[ブラウザーで開く](index.html) ・ [版情報と収録範囲](manifest.json) ・ [図面索引](data/figures.json) ・ [根拠索引](data/references.json) ・ [算出方法と単位](data/methods.json)\n\n".to_owned();
    for c in chapters {
        writeln!(
            readme,
            "- [{}]({}) ・ [HTML]({}) ・ [JSON]({})",
            c.title, c.markdown, c.html, c.data
        )
        .unwrap();
    }
    readme.push_str("\n申請図書の充足・計算ルートの成立・設計者確認は未確認です。添付資料と抜粋対象外の章は収録していません。\n\n入力は生成時と計算時を分けています。根拠IDから同じ章のJSONへ進み、source_id → sources.id → snapshot_id → model.calculation_inputs の順で参照します。検定は検定時の断面・配筋を使用し、荷重別の応力源は load → loads.key → source_id で参照します。部材・断面・材料のIDは各入力内で照合します。記号 — は記録なし、未算定または適用なしです。\n");
    readme
}
