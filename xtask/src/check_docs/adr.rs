use std::collections::{BTreeMap, BTreeSet};
use std::fs;
use std::path::Path;

use anyhow::Context;

use super::{collect_files, content_lines, local_links, rel_display, resolve_link, Report};

fn status(text: &str) -> Option<&str> {
    let mut lines = text.lines().map(str::trim);
    while let Some(line) = lines.next() {
        if matches!(line, "## Status" | "## 状態") {
            return lines.find(|line| !line.is_empty());
        }
        if let Some(value) = line.trim_start_matches("- ").strip_prefix("Status:") {
            return Some(value.trim());
        }
    }
    None
}

pub(super) fn check(dir: &Path, report: &mut Report) -> anyhow::Result<()> {
    let mut files = BTreeMap::new();
    for entry in fs::read_dir(dir)? {
        let name = entry?.file_name().to_string_lossy().into_owned();
        let Some((id, _)) = name.split_once('-') else {
            continue;
        };
        if !name.ends_with(".md") || id.len() != 4 || !id.bytes().all(|b| b.is_ascii_digit()) {
            continue;
        }
        if let Some(prev) = files.insert(id.to_string(), name.clone()) {
            report
                .errors
                .push(format!("ADR 番号が重複: {prev} と {name}"));
        }
    }

    let readme = fs::read_to_string(dir.join("README.md"))?;
    let listed: BTreeSet<_> = local_links(&readme)
        .iter()
        .map(|p| resolve_link(dir, p))
        .collect();
    let mut indexes = Vec::new();
    collect_files(&dir.join("index"), "md", &mut indexes)?;
    indexes.sort();
    let mut rows = BTreeMap::new();
    for path in indexes {
        let index = rel_display(dir, &path);
        if !listed.contains(&path) {
            report
                .errors
                .push(format!("ADR 索引 {index} を README.md に掲載してください"));
        }
        let text = fs::read_to_string(&path).with_context(|| index.clone())?;
        for line in content_lines(&text) {
            let Some(row) = line.trim().strip_prefix('|') else {
                continue;
            };
            let mut cells = row.trim_end_matches('|').split('|').map(str::trim);
            let link = cells.next().unwrap();
            if !link.starts_with('[') {
                continue;
            }
            let next = cells.nth(1).unwrap_or_default();
            report.doc_links += 1 + next.matches("](").count();
            if rows.insert(link.to_string(), next.to_string()).is_some() {
                report
                    .errors
                    .push(format!("{index}: ADR が索引に重複しています: {link}"));
            }
        }
    }
    for (id, name) in &files {
        let body = fs::read_to_string(dir.join(name)).with_context(|| name.clone())?;
        for target in local_links(&body) {
            let dest = resolve_link(dir, &target);
            if dest.starts_with(dir) {
                report.doc_links += 1;
                if !dest.exists() {
                    report
                        .errors
                        .push(format!("{name}: ADR 参照先がありません: {target}"));
                }
            }
        }
        let value = status(&body).unwrap_or("");
        let link = format!("[{id}](../{name})");
        let row = rows.remove(&link);
        if row.is_none() {
            report
                .errors
                .push(format!("ADR 索引に追加してください: {link}"));
        }
        let mut expected = Vec::new();
        if value == "accepted" {
            expected.push("—".to_string());
        } else if value.starts_with("partially superseded by ") {
            for part in value.split("ADR").skip(1) {
                let target = part
                    .trim_start_matches([' ', '-'])
                    .split(|c: char| !c.is_ascii_digit())
                    .next()
                    .unwrap();
                if let Some(file) = files.get(target) {
                    expected.push(format!("[{target}](../{file})"));
                } else {
                    report
                        .errors
                        .push(format!("{name}: Status の後続 ADR {target} がありません"));
                }
            }
        }
        if expected.is_empty() {
            report
                .errors
                .push(format!("{name}: 有効な判断の Status が必要です: {value}"));
        } else if let Some(row) = row {
            let mut actual: Vec<_> = row.split('、').map(str::trim).collect();
            expected.sort();
            actual.sort_unstable();
            if actual != expected {
                report.errors.push(format!(
                    "{name}: 索引の後続欄を {} にしてください",
                    expected.join("、")
                ));
            }
        }
    }
    for link in rows.keys() {
        report.errors.push(format!(
            "ADR 索引の番号・パスに一致する本文がありません: {link}"
        ));
    }
    Ok(())
}
