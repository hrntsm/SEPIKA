use std::collections::{BTreeSet, HashMap};
use std::path::{Path, PathBuf};

use anyhow::Context;
use percent_encoding::percent_decode_str;
use scraper::{Html, Selector};

mod adr;

const GLOSSARY_CONTEXT_LINES: usize = 3;

/// check-docs の検査結果。
///
/// `summary_links`・`doc_links`・`impl_refs` は検査した件数、`errors` は 1 件 1 行の
/// エラーメッセージ（リポジトリルートからの `/` 区切り相対パス表記）を保持する。
#[derive(Default)]
pub struct Report {
    pub summary_links: usize,
    pub doc_links: usize,
    pub impl_refs: usize,
    pub errors: Vec<String>,
}

#[derive(Default)]
struct HtmlPage {
    anchors: BTreeSet<String>,
    links: Vec<String>,
    base: Option<String>,
    redirect: Option<String>,
}

/// 生成 HTML のページ内・ページ間アンカーとローカルなリダイレクト先を確認する。
pub fn check_html_anchors(root: &Path, files: &[PathBuf]) -> anyhow::Result<usize> {
    let mut pages = HashMap::new();
    for file in files {
        let html = std::fs::read_to_string(file)
            .with_context(|| format!("HTML を読み取れません: {}", file.display()))?;
        pages.insert(file.clone(), html_page(&html));
    }

    let mut checked = 0;
    let mut errors = Vec::new();
    for (source, page) in &pages {
        for href in &page.links {
            let Some((target, Some(fragment))) =
                local_html_target(root, source, page.base.as_deref(), href)
            else {
                continue;
            };
            if fragment.is_empty() {
                continue;
            }
            checked += 1;
            if let Err(error) = check_html_anchor(root, &pages, source, href, target, fragment) {
                errors.push(error);
            }
        }
    }
    anyhow::ensure!(errors.is_empty(), "{}", errors.join("\n"));
    Ok(checked)
}

fn html_page(html: &str) -> HtmlPage {
    let document = Html::parse_document(html);
    let mut page = HtmlPage::default();
    for element in document.select(&Selector::parse("[id], a[name]").unwrap()) {
        if let Some(id) = element.value().attr("id") {
            page.anchors.insert(id.to_owned());
        }
        if let Some(name) = element.value().attr("name") {
            page.anchors.insert(name.to_owned());
        }
    }
    for link in document.select(&Selector::parse("a[href]").unwrap()) {
        if let Some(href) = link.value().attr("href") {
            page.links.push(href.to_owned());
        }
    }
    for base in document.select(&Selector::parse("base[href]").unwrap()) {
        page.base = base.value().attr("href").map(str::to_owned);
    }
    for meta in document.select(&Selector::parse("meta[http-equiv]").unwrap()) {
        let attributes = meta.value();
        if attributes
            .attr("http-equiv")
            .is_some_and(|value| value.eq_ignore_ascii_case("refresh"))
        {
            page.redirect = attributes.attr("content").and_then(meta_refresh_target);
        }
    }
    page
}

fn meta_refresh_target(content: &str) -> Option<String> {
    content.split(';').find_map(|part| {
        let (name, value) = part.split_once('=')?;
        name.trim()
            .eq_ignore_ascii_case("url")
            .then(|| value.trim().trim_matches(['\'', '"']).to_owned())
    })
}

fn local_html_target(
    root: &Path,
    source: &Path,
    base: Option<&str>,
    target: &str,
) -> Option<(PathBuf, Option<String>)> {
    let target = target.trim();
    if target.is_empty() || is_external_html_target(target) {
        return None;
    }
    let base_target = match base {
        Some(base) => html_base_target(root, source, base)?,
        None => source.to_path_buf(),
    };
    let (path, fragment) = target
        .split_once('#')
        .map_or((target, None), |(path, fragment)| (path, Some(fragment)));
    let path = path.split('?').next().unwrap_or(path);
    let decoded_path = percent_decode_str(path).decode_utf8_lossy();
    let mut destination = if decoded_path.is_empty() {
        base_target
    } else if let Some(path) = decoded_path.strip_prefix('/') {
        root.join(path)
    } else {
        resolve_link(base_target.parent().unwrap_or(root), &decoded_path)
    };
    if decoded_path.ends_with('/') || destination.is_dir() {
        destination.push("index.html");
    }
    let fragment = fragment.map(|value| percent_decode_str(value).decode_utf8_lossy().into_owned());
    Some((destination, fragment))
}

fn is_external_html_target(target: &str) -> bool {
    target.starts_with("//")
        || target.contains("://")
        || ["mailto:", "data:", "javascript:"]
            .iter()
            .any(|scheme| target.starts_with(scheme))
}

fn html_base_target(root: &Path, source: &Path, base: &str) -> Option<PathBuf> {
    let base = base.trim();
    if base.is_empty() {
        return Some(source.to_path_buf());
    }
    if is_external_html_target(base) {
        return None;
    }
    let decoded = percent_decode_str(base).decode_utf8_lossy();
    let mut target = if let Some(path) = decoded.strip_prefix('/') {
        root.join(path)
    } else {
        resolve_link(source.parent().unwrap_or(root), &decoded)
    };
    if decoded.ends_with('/') || target.is_dir() {
        target.push("index.html");
    }
    Some(target)
}

fn check_html_anchor(
    root: &Path,
    pages: &HashMap<PathBuf, HtmlPage>,
    source: &Path,
    href: &str,
    mut target: PathBuf,
    mut fragment: String,
) -> Result<(), String> {
    let source = rel_display(root, source);
    for _ in 0..8 {
        let Some(page) = pages.get(&target) else {
            return Err(format!("BROKEN HTML LINK: {source} -> {href}"));
        };
        if let Some(redirect) = &page.redirect {
            let Some((next, next_fragment)) =
                local_html_target(root, &target, page.base.as_deref(), redirect)
            else {
                return Ok(());
            };
            target = next;
            if let Some(next_fragment) = next_fragment {
                fragment = next_fragment;
            }
            continue;
        }
        if !page.anchors.contains(&fragment) {
            return Err(format!("BROKEN HTML ANCHOR: {source} -> {href}"));
        }
        return Ok(());
    }
    Err(format!("BROKEN HTML REDIRECT: {source} -> {href}"))
}

/// 製品・開発文書のリンクと実装参照の向きを確認する。検査対象を読めない場合は失敗する。
pub fn check_at(root: &Path) -> anyhow::Result<Report> {
    let mut report = check_product_docs(root)?;
    check_guides(root, &mut report)?;
    adr::check(&root.join("dev_docs/adr"), &mut report)?;
    check_code_comments(root, &mut report)?;
    Ok(report)
}

fn check_guides(root: &Path, report: &mut Report) -> anyhow::Result<()> {
    let glossary_dir = root.join("dev_docs/glossary");
    let mut glossary = Vec::new();
    collect_files(&glossary_dir, "md", &mut glossary)?;
    glossary.sort();
    let mut missing: BTreeSet<_> = glossary.iter().collect();
    let mut terms = HashMap::new();
    let evidence_dir = root.join("dev_docs/v_and_v");
    let mut evidence = Vec::new();
    collect_files(&evidence_dir, "md", &mut evidence)?;
    evidence.sort();
    let mut sources: HashMap<PathBuf, BTreeSet<&str>> = HashMap::new();
    let guides = [
        "AGENTS.md",
        "GLOSSARY.md",
        "CONTRIBUTING.md",
        "dev_docs/README.md",
        "dev_docs/adr/README.md",
        "dev_docs/docs_authoring.md",
        ".agents/skills/sepika-dig-with-docs/SKILL.md",
    ]
    .map(|rel| root.join(rel));
    for file in guides.iter().chain(&glossary).chain(&evidence) {
        let text = std::fs::read_to_string(file).with_context(|| rel_display(root, file))?;
        let rel = rel_display(root, file);
        if rel == "GLOSSARY.md" && !text.lines().any(is_glossary_search) {
            report.errors.push(format!(
                "GLOSSARY.md に rg -A {GLOSSARY_CONTEXT_LINES} で GLOSSARY.md と dev_docs/glossary を検索する例を追加してください"
            ));
        }
        if file.starts_with(&glossary_dir) {
            check_terms(&text, &rel, &mut terms, report);
        }
        for target in local_links(&text) {
            let dest = resolve_link(file.parent().unwrap(), &target);
            report.doc_links += 1;
            let valid = if target.ends_with('/') {
                dest.is_dir()
            } else {
                dest.is_file()
            };
            if !valid {
                report
                    .errors
                    .push(format!("BROKEN DOC LINK: {rel} -> {target}"));
            }
            if rel == "GLOSSARY.md" {
                missing.remove(&dest);
            }
            if file.parent() == Some(&evidence_dir) && file != &dest {
                if let Some(name) = file.file_name().and_then(|s| s.to_str()) {
                    sources.entry(dest).or_default().insert(name);
                }
            }
        }
    }
    for file in missing {
        report.errors.push(format!(
            "GLOSSARY.md の索引に追加してください: {}",
            rel_display(root, file)
        ));
    }
    for file in evidence
        .iter()
        .filter(|p| p.parent() == Some(&evidence_dir))
    {
        let from = sources.remove(file).unwrap_or_default();
        check_evidence_links(&rel_display(root, file), &from, report);
    }
    Ok(())
}

fn check_evidence_links(rel: &str, from: &BTreeSet<&str>, report: &mut Report) {
    let name = rel.rsplit('/').next().unwrap();
    if name
        .split("Issue")
        .skip(1)
        .any(|s| s.starts_with(|c: char| c.is_ascii_digit()))
        && !from.iter().any(|s| {
            matches!(*s, "レポート目録.md" | "テスト索引.md")
                || s.starts_with("検証記録_")
                || s.starts_with("レポート目録_")
                || s.starts_with("テスト索引_")
        })
    {
        report.errors.push(format!(
            "検証記録・レポート目録・テスト索引のいずれかにリンクを追加してください: {rel}"
        ));
    }
    if from.contains("README.md") {
        return;
    }
    if matches!(name, "テスト索引.md" | "レポート目録.md" | "未検証一覧.md") {
        report.errors.push(format!(
            "V&V の README.md にリンクを追加してください: {rel}"
        ));
        return;
    }
    let Some((parent, _)) = name.split_once('_') else {
        return;
    };
    if matches!(
        parent,
        "検証記録" | "レポート目録" | "テスト索引" | "未検証一覧"
    ) && !from.contains(format!("{parent}.md").as_str())
    {
        report.errors.push(format!(
            "V&V の README.md または {parent}.md にリンクを追加してください: {rel}"
        ));
    }
}

fn is_glossary_search(line: &str) -> bool {
    let Some(command) = line.split('`').find_map(|s| s.strip_prefix("rg ")) else {
        return false;
    };
    let args: Vec<_> = command.split_whitespace().collect();
    args.contains(&"GLOSSARY.md")
        && args.contains(&"dev_docs/glossary")
        && args.windows(2).any(|pair| {
            matches!(pair[0], "-A" | "-C")
                && pair[1]
                    .parse::<usize>()
                    .is_ok_and(|n| n >= GLOSSARY_CONTEXT_LINES)
        })
}

fn check_terms(text: &str, rel: &str, terms: &mut HashMap<String, String>, report: &mut Report) {
    let mut heading = None;
    for (index, line) in content_lines(text).into_iter().enumerate() {
        if let Some(term) = glossary_term(line) {
            heading = Some(index);
            if let Some(previous) = terms.insert(term.to_string(), rel.to_string()) {
                report
                    .errors
                    .push(format!("用語「{term}」の定義が重複: {previous} と {rel}"));
            }
        } else if line.trim_start().starts_with("_Avoid_")
            && heading.is_none_or(|start| index - start > GLOSSARY_CONTEXT_LINES)
        {
            report.errors.push(format!(
                "{rel}:{}: _Avoid_ は正式名の見出しから{GLOSSARY_CONTEXT_LINES}行以内に置いてください",
                index + 1
            ));
        }
    }
}

fn glossary_term(line: &str) -> Option<&str> {
    let (term, rest) = line.strip_prefix("**")?.split_once("**")?;
    rest.starts_with([':', '：']).then_some(term)
}

fn check_code_comments(root: &Path, report: &mut Report) -> anyhow::Result<()> {
    let mut sources = Vec::new();
    collect_files(&root.join("crates"), "rs", &mut sources)?;
    sources.sort();
    for file in sources {
        let text = std::fs::read_to_string(&file).with_context(|| file.display().to_string())?;
        for (index, line) in text.lines().enumerate() {
            if line.trim_start().starts_with("//") && line.split_whitespace().any(is_doc_ref) {
                report.errors.push(format!(
                    "{}:{}: コードから文書への参照を削除し、文書側に実装参照を記載してください",
                    rel_display(root, &file),
                    index + 1
                ));
            }
        }
    }
    Ok(())
}

fn is_doc_ref(word: &str) -> bool {
    if word.contains("://") || !word.contains(".md") {
        return false;
    }
    word.split(['/', '\\', '`', '(', '<'])
        .any(|s| matches!(s, "docs" | "dev_docs"))
}

fn check_product_docs(root: &Path) -> anyhow::Result<Report> {
    let metadata = std::fs::metadata(root)
        .with_context(|| format!("文書検査ルートを確認できません: {}", root.display()))?;
    anyhow::ensure!(
        metadata.is_dir(),
        "文書検査ルートがディレクトリではありません: {}",
        root.display()
    );
    let docs_dir = root.join("docs");
    let mut report = Report::default();

    let mut files = Vec::new();
    collect_files(&docs_dir, "md", &mut files)?;
    files.sort();

    for file in &files {
        let is_summary = file.file_name().is_some_and(|name| name == "SUMMARY.md");
        let text = std::fs::read_to_string(file)?;
        let rel = rel_display(root, file);
        let base = file.parent().unwrap_or(docs_dir.as_path());
        let (links, label) = if is_summary {
            (&mut report.summary_links, "SUMMARY")
        } else {
            (&mut report.doc_links, "DOC")
        };
        for target in local_links(&text)
            .into_iter()
            .filter(|p| p.ends_with(".md"))
        {
            *links += 1;
            if !resolve_link(base, &target).is_file() {
                report
                    .errors
                    .push(format!("BROKEN {label} LINK: {rel} -> {target}"));
            }
        }

        for token in impl_refs(&text) {
            report.impl_refs += 1;
            if !root.join(&token).is_file() {
                report
                    .errors
                    .push(format!("BROKEN IMPL REF: {rel} -> {token}"));
            }
        }
    }

    Ok(report)
}

pub(super) fn collect_files(
    dir: &Path,
    extension: &str,
    out: &mut Vec<PathBuf>,
) -> anyhow::Result<()> {
    let entries = std::fs::read_dir(dir)
        .with_context(|| format!("文書ディレクトリを読み取れません: {}", dir.display()))?;
    for entry in entries {
        let path = entry?.path();
        if path.is_dir() {
            collect_files(&path, extension, out)?;
        } else if path.extension().and_then(|e| e.to_str()) == Some(extension) {
            out.push(path);
        }
    }
    Ok(())
}

pub(super) fn rel_display(root: &Path, path: &Path) -> String {
    path.strip_prefix(root)
        .unwrap_or(path)
        .to_string_lossy()
        .replace('\\', "/")
}

/// リンク元ファイルの親ディレクトリを基準に、`/` 区切りの相対リンク先を解決する。
fn resolve_link(base_dir: &Path, target: &str) -> PathBuf {
    let mut path = base_dir.to_path_buf();
    for component in target.split('/') {
        match component {
            "" | "." => {}
            ".." => {
                path.pop();
            }
            other => path.push(other),
        }
    }
    path
}

/// 相対リンク先のアンカーを除いたパス部分を返す。
fn local_path(target: &str) -> Option<&str> {
    let target = target.trim().trim_matches(['<', '>']);
    if target.is_empty() || target.starts_with('#') || target.starts_with('/') {
        return None;
    }
    if target.starts_with("http://")
        || target.starts_with("https://")
        || target.starts_with("mailto:")
        || target.contains("://")
    {
        return None;
    }
    Some(match target.split_once('#') {
        Some((path, _)) => path,
        None => target,
    })
}

/// コードフェンス内を除いた行の相対リンク先を返す。
fn local_links(text: &str) -> Vec<String> {
    let mut out = Vec::new();
    for line in content_lines(text) {
        for target in extract_link_targets(line) {
            if let Some(path) = local_path(&target) {
                out.push(path.to_string());
            }
        }
    }
    out
}

/// 1 行から `](...)` 形式のリンク先を抽出する。画像リンク（`![...](...)`）は除く。
fn extract_link_targets(line: &str) -> Vec<String> {
    let bytes = line.as_bytes();
    let mut out = Vec::new();
    let mut i = 0;
    while i + 1 < bytes.len() {
        if bytes[i] == b']' && bytes[i + 1] == b'(' {
            if let Some(end) = line[i + 2..].find(')') {
                if !is_image_link(line, i) {
                    out.push(line[i + 2..i + 2 + end].to_string());
                }
                i = i + 2 + end + 1;
                continue;
            }
        }
        i += 1;
    }
    out
}

fn is_image_link(line: &str, close_bracket: usize) -> bool {
    let prefix = &line[..close_bracket];
    match prefix.rfind('[') {
        Some(open) => prefix[..open].ends_with('!'),
        None => false,
    }
}

/// コードフェンス内を除いた行のインラインコードから実装参照パスを返す。
fn impl_refs(text: &str) -> Vec<String> {
    let mut out = Vec::new();
    for line in content_lines(text) {
        for code in line.split('`').skip(1).step_by(2) {
            for token in code.split_whitespace() {
                if is_impl_ref(token) {
                    out.push(token.to_string());
                }
            }
        }
    }
    out
}

fn is_impl_ref(token: &str) -> bool {
    (token.starts_with("crates/") || token.starts_with("xtask/")) && token.ends_with(".rs")
}

/// 行頭のフェンスの文字・連続長・フェンス文字と空白のみかを返す。3 連未満はフェンスとみなさない。
fn fence_run(trimmed: &str) -> Option<(char, usize, bool)> {
    let first = trimmed.chars().next()?;
    if first != '`' && first != '~' {
        return None;
    }
    let count = trimmed.chars().take_while(|&c| c == first).count();
    if count < 3 {
        return None;
    }
    let bare = trimmed[count..].chars().all(|c| c == ' ' || c == '\t');
    Some((first, count, bare))
}

/// 行頭の blockquote マーカー（連続する `>` とそれに続く空白）を除去する。
fn strip_blockquote_prefix(line: &str) -> &str {
    let mut rest = line.trim_start();
    while let Some(after) = rest.strip_prefix('>') {
        rest = after.trim_start();
    }
    rest
}

/// 開きフェンス（` または ~ の 3 連以上）から、同じ文字で開き以上の連続長を持つ
/// フェンス文字と空白のみの閉じ行までの区間を、行番号を保って空行に置き換える。
///
/// フェンス開閉の判定時のみ行頭の blockquote マーカーを無視する。フェンス外の行は
/// 元の行のまま返すため、抽出側は `>` 付きのリンクも従来どおり扱える。
fn content_lines(text: &str) -> Vec<&str> {
    let mut out: Vec<_> = text.lines().collect();
    let mut fence: Option<(char, usize)> = None;
    for line in &mut out {
        let fence_probe = strip_blockquote_prefix(line);
        match fence {
            None => match fence_run(fence_probe) {
                Some((ch, len, _)) => fence = Some((ch, len)),
                None => continue,
            },
            Some((open_ch, open_len)) => {
                if let Some((ch, len, bare)) = fence_run(fence_probe) {
                    if ch == open_ch && len >= open_len && bare {
                        fence = None;
                    }
                }
            }
        }
        *line = "";
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn adr_topic_indexes_cover_active_decisions_and_direct_successors() {
        let dir = temp_root("adr");
        std::fs::create_dir_all(dir.join("index")).unwrap();
        for (name, text) in [
            ("README.md", "[入力](index/input.md)\n[計算](index/calc.md)"),
            ("0001-a.md", "## 状態\n\npartially superseded by ADR-0002"),
            (
                "0002-b.md",
                "- Status: partially superseded by [ADR 0003](0003-c.md) and ADR-0004",
            ),
            ("0003-c.md", "## Status\n\naccepted"),
            ("0004-d.md", "Status: accepted"),
            ("index/input.md", "| [0001](../0001-a.md) | 一部 | [0002](../0002-b.md) |\n| [0003](../0003-c.md) | 全体 | — |"),
            ("index/calc.md", "| [0002](../0002-b.md) | 一部 | [0004](../0004-d.md)、[0003](../0003-c.md) |\n| [0004](../0004-d.md) | 全体 | — |"),
        ] {
            std::fs::write(dir.join(name), text).unwrap();
        }
        let mut report = Report::default();
        adr::check(&dir, &mut report).unwrap();
        assert!(report.errors.is_empty(), "{:?}", report.errors);

        std::fs::write(
            dir.join("0001-a.md"),
            "Status: superseded by ADR-0002\n[旧決定](0005-retired.md)",
        )
        .unwrap();
        std::fs::write(
            dir.join("index/calc.md"),
            "| [0002](../0002-b.md) | 一部 | [0003](../0003-c.md) |\n| [0004](../0003-c.md) | 全体 | — |",
        ).unwrap();
        std::fs::write(
            dir.join("index/other.md"),
            "| [0003](../0003-c.md) | 全体 | — |",
        )
        .unwrap();
        adr::check(&dir, &mut report).unwrap();
        for expected in [
            "index/other.md を README.md に掲載",
            "重複しています: [0003]",
            "0001-a.md: 有効な判断の Status",
            "0001-a.md: ADR 参照先がありません: 0005-retired.md",
            "0002-b.md: 索引の後続欄",
            "追加してください: [0004](../0004-d.md)",
            "一致する本文がありません: [0004](../0003-c.md)",
        ] {
            assert!(
                report.errors.iter().any(|e| e.contains(expected)),
                "{:?}",
                report.errors
            );
        }
        std::fs::remove_dir_all(dir).unwrap();
    }

    #[test]
    fn glossary_warnings_must_fit_in_search_context() {
        assert!(is_glossary_search(
            "`rg -A 3 -n 語 GLOSSARY.md dev_docs/glossary`"
        ));
        assert!(!is_glossary_search("rg -C 3 語 GLOSSARY.md"));
        let mut report = Report::default();
        check_terms(
            "**床板**:\n定義\n補足\n_Avoid_: 注意\n**床**：\n```\n**別名**:\n```\n_Avoid_: 注意",
            "floor.md",
            &mut HashMap::new(),
            &mut report,
        );
        assert_eq!(report.errors.len(), 1, "{:?}", report.errors);
        assert!(report.errors[0].starts_with("floor.md:9: _Avoid_"));
    }

    #[test]
    fn checks_guidance_links_and_rejects_backlinks_from_rust_comments() {
        let root = temp_root("guidance");
        for dir in [
            "docs",
            "dev_docs/glossary",
            "dev_docs/adr/index",
            "dev_docs/v_and_v/data",
            ".agents/skills/sepika-dig-with-docs",
            "crates/a/src",
        ] {
            std::fs::create_dir_all(root.join(dir)).unwrap();
        }
        for (file, text) in [
            ("AGENTS.md", "[語彙](GLOSSARY.md#禁止語)"),
            (
                "GLOSSARY.md",
                "rg -n -C 1 語 GLOSSARY.md dev_docs/glossary\n[床](./dev_docs/glossary/floor.md#床板)",
            ),
            (
                "dev_docs/glossary/floor.md",
                "[仕様](../../docs/missing.md)\n**床板**: 版\n**床板**は版\n```\n**床板**:\n```",
            ),
            (
                "dev_docs/glossary/new.md",
                "**床板**：\n**荷重**: 力\n**荷重**: 重さ",
            ),
            ("CONTRIBUTING.md", "[テンプレート](missing/)"),
            ("dev_docs/README.md", "[製品](../docs/)"),
            ("dev_docs/adr/README.md", "[現行](index/)"),
            (
                "dev_docs/v_and_v/README.md",
                "[記録](old.md) [個別](柱_Issue1.md) [旧](検証記録_対応終了.md) [目録](./レポート目録.md#結果)",
            ),
            ("dev_docs/v_and_v/レポート目録.md", "[床](レポート目録_床.md)"),
            ("dev_docs/v_and_v/レポート目録_床.md", ""),
            ("dev_docs/v_and_v/柱_Issue1.md", ""),
            ("dev_docs/v_and_v/テスト索引メモ.md", "[柱](柱_Issue1.md)"),
            ("dev_docs/v_and_v/梁_Issue2_検証.md", ""),
            ("dev_docs/v_and_v/data/Issue3.md", ""),
            (
                "dev_docs/v_and_v/テスト索引.md",
                "[床](テスト索引_床.md) [柱](未検証一覧_柱.md)",
            ),
            ("dev_docs/v_and_v/テスト索引_床.md", "[戻る](テスト索引.md)"),
            ("dev_docs/v_and_v/未検証一覧_柱.md", ""),
            (
                "dev_docs/v_and_v/検証記録_対応終了.md",
                "[梁](./梁_Issue2_検証.md#結果) [柱](https://example.org/柱_Issue1.md)",
            ),
            (
                "dev_docs/v_and_v/record.md",
                "[旧判断](<../adr/0005-retired.md>)、[試験](../../crates/a/old.rs)",
            ),
            ("dev_docs/docs_authoring.md", "[設定](missing.toml)"),
            (
                ".agents/skills/sepika-dig-with-docs/SKILL.md",
                "[旧名](../../../old.md)",
            ),
            (
                "crates/a/src/lib.rs",
                r#"//! `dev_docs/a.md`
  // [床](docs/floor.md)
const EXAMPLE: &str = "docs/floor.md";
/// https://example.org/docs/index.md
// mydocs/local.md"#,
            ),
        ] {
            std::fs::write(root.join(file), text).unwrap();
        }

        let errors = check_at(&root).unwrap().errors;
        assert_eq!(errors.len(), 16, "{errors:?}");
        for expected in [
            "GLOSSARY.md に rg -A 3",
            "V&V の README.md にリンクを追加してください: dev_docs/v_and_v/テスト索引.md",
            "未検証一覧.md にリンクを追加してください: dev_docs/v_and_v/未検証一覧_柱.md",
            "リンクを追加してください: dev_docs/v_and_v/柱_Issue1.md",
            "dev_docs/v_and_v/README.md -> old.md",
            "dev_docs/v_and_v/record.md -> ../adr/0005-retired.md",
            "dev_docs/v_and_v/record.md -> ../../crates/a/old.rs",
            "GLOSSARY.md の索引に追加してください: dev_docs/glossary/new.md",
            "用語「床板」の定義が重複",
            "用語「荷重」の定義が重複",
            "dev_docs/glossary/floor.md -> ../../docs/missing.md",
            "dev_docs/docs_authoring.md -> missing.toml",
            "CONTRIBUTING.md -> missing/",
            "SKILL.md -> ../../../old.md",
            "crates/a/src/lib.rs:1:",
            "crates/a/src/lib.rs:2:",
        ] {
            assert!(errors.iter().any(|e| e.contains(expected)), "{errors:?}");
        }
        std::fs::remove_dir_all(root).unwrap();
    }

    #[test]
    fn rejects_missing_root_or_docs_with_target_path_and_reason() {
        for missing_root in [true, false] {
            let root = temp_root(if missing_root {
                "missing_root"
            } else {
                "missing_docs"
            });
            let target = if missing_root {
                root.clone()
            } else {
                std::fs::create_dir_all(&root).unwrap();
                root.join("docs")
            };

            let error = check_at(&root).err().expect("不存在は検査失敗になる");
            assert!(error.to_string().contains(&target.display().to_string()));
            assert_eq!(
                error.downcast_ref::<std::io::Error>().unwrap().kind(),
                std::io::ErrorKind::NotFound
            );

            let _ = std::fs::remove_dir_all(&root);
        }
    }

    #[test]
    fn rejects_file_as_root_or_docs_with_target_path_and_reason() {
        for file_root in [true, false] {
            let root = temp_root(if file_root { "file_root" } else { "file_docs" });
            let target = if file_root {
                root.clone()
            } else {
                std::fs::create_dir_all(&root).unwrap();
                root.join("docs")
            };
            std::fs::write(&target, "").unwrap();

            let error = check_at(&root).err().expect("ファイルは検査対象にできない");
            assert!(error.to_string().contains(&target.display().to_string()));
            if file_root {
                assert!(error.to_string().contains("ディレクトリではありません"));
                std::fs::remove_file(&root).unwrap();
            } else {
                assert_eq!(
                    error.downcast_ref::<std::io::Error>().unwrap().kind(),
                    std::io::ErrorKind::NotADirectory
                );
                std::fs::remove_dir_all(&root).unwrap();
            }
        }
    }

    #[test]
    fn parses_links_and_impl_refs_outside_fences() {
        let cases: [(&str, &[&str], &[&str]); 11] = [
            (
                "参照: [a](./b.md) と [c](../d.md)",
                &["./b.md", "../d.md"],
                &[],
            ),
            ("[a](./b.md#見出し)", &["./b.md"], &[]),
            ("[a](https://example.com/x.md)", &[], &[]),
            ("[a](#見出し)", &[], &[]),
            ("![a](./b.md)", &[], &[]),
            (
                "```\n[a](./b.md)\n`crates/x.rs`\n```\n[c](./d.md)\n",
                &["./d.md"],
                &[],
            ),
            ("~~~\n[a](./b.md)\n`crates/x.rs`\n~~~\n", &[], &[]),
            (
                "```rust\n[a](./b.md)\n~~~\n`crates/x.rs`\n```\n[c](./d.md)\n",
                &["./d.md"],
                &[],
            ),
            ("````\n[a](./b.md)\n```\n`crates/x.rs`\n````\n", &[], &[]),
            (
                "> ```rust\n> [a](./b.md)\n> `crates/x.rs`\n> ```\n[c](./d.md)\n> [e](./f.md)\n",
                &["./d.md", "./f.md"],
                &[],
            ),
            (
                "実装 `crates/a/b.rs` と `xtask/src/c.rs`",
                &[],
                &["crates/a/b.rs", "xtask/src/c.rs"],
            ),
        ];
        for (text, links, refs) in cases {
            assert_eq!(local_links(text), links, "{text}");
            assert_eq!(impl_refs(text), refs, "{text}");
        }
    }

    #[test]
    fn resolves_existing_relative_links_and_impl_refs() {
        let root = temp_root("resolve_ok");
        let docs = root.join("docs");
        let sub = docs.join("sub");
        let impl_dir = root.join("crates").join("example").join("src");
        std::fs::create_dir_all(&sub).unwrap();
        std::fs::create_dir_all(&impl_dir).unwrap();

        std::fs::write(
            docs.join("a.md"),
            "[b](b.md)\n[c](sub/c.md)\n実装 `crates/example/src/lib.rs`\n",
        )
        .unwrap();
        std::fs::write(sub.join("a.md"), "[b](../b.md)\n").unwrap();
        std::fs::write(docs.join("b.md"), "# b\n").unwrap();
        std::fs::write(sub.join("c.md"), "# c\n").unwrap();
        std::fs::write(impl_dir.join("lib.rs"), "\n").unwrap();

        let report = check_product_docs(&root).unwrap();
        assert_eq!(report.doc_links, 3);
        assert_eq!(report.impl_refs, 1);
        assert!(
            report.errors.is_empty(),
            "unexpected errors: {:?}",
            report.errors
        );

        let _ = std::fs::remove_dir_all(&root);
    }

    #[test]
    fn rejects_markdown_links_to_missing_paths_and_directories() {
        let root = temp_root("invalid_md_targets");
        let docs = root.join("docs");
        std::fs::create_dir_all(docs.join("sub.md")).unwrap();
        std::fs::write(docs.join("a.md"), "[b](./missing.md)\n[c](./sub.md)\n").unwrap();

        let report = check_product_docs(&root).unwrap();
        assert_eq!(report.doc_links, 2);
        for target in ["./missing.md", "./sub.md"] {
            let expected = format!("BROKEN DOC LINK: docs/a.md -> {target}");
            assert!(report.errors.contains(&expected), "{:?}", report.errors);
        }

        let _ = std::fs::remove_dir_all(&root);
    }

    #[test]
    fn detects_missing_impl_ref_in_pages_and_summary() {
        for file in ["a.md", "SUMMARY.md"] {
            let root = temp_root("missing_impl");
            let docs = root.join("docs");
            std::fs::create_dir_all(&docs).unwrap();
            std::fs::write(docs.join(file), "実装 `crates/a/b.rs`\n").unwrap();

            let report = check_product_docs(&root).unwrap();
            assert_eq!(report.impl_refs, 1);
            assert!(report
                .errors
                .iter()
                .any(|e| e == &format!("BROKEN IMPL REF: docs/{file} -> crates/a/b.rs")));

            let _ = std::fs::remove_dir_all(&root);
        }
    }

    #[test]
    fn checks_links_and_impl_refs_in_each_books_summary() {
        let root = temp_root("summary_existing_impl");
        let impl_dir = root.join("crates").join("a");
        std::fs::create_dir_all(&impl_dir).unwrap();
        std::fs::write(impl_dir.join("b.rs"), "\n").unwrap();

        for book in ["guide", "theory", "design"] {
            let dir = root.join("docs").join(book);
            std::fs::create_dir_all(&dir).unwrap();
            std::fs::write(dir.join("index.md"), "# Overview\n").unwrap();
            std::fs::write(
                dir.join("SUMMARY.md"),
                "[Overview](index.md)\n実装 `crates/a/b.rs`\n",
            )
            .unwrap();
        }

        let report = check_product_docs(&root).unwrap();
        assert_eq!(report.summary_links, 3);
        assert_eq!(report.impl_refs, 3);
        assert!(
            report.errors.is_empty(),
            "unexpected errors: {:?}",
            report.errors
        );

        let _ = std::fs::remove_dir_all(&root);
    }

    #[test]
    fn html_anchors_accept_japanese_explicit_ids_and_local_redirects() {
        let root = temp_root("html_anchors");
        std::fs::create_dir_all(&root).unwrap();
        let index = root.join("index.html");
        let other = root.join("other.html");
        let redirect = root.join("redirect.html");
        std::fs::write(
            &index,
            r##"<h2 id="梁の検定">梁</h2><a id="旧形式"></a>
               <a href="#梁の検定">同じ頁</a>
               <a href="other.html#%E6%A2%81%E3%81%AE%E6%A4%9C%E5%AE%9A">別頁</a>
               <a href="other.html#%E6%97%A7%E5%BD%A2%E5%BC%8F">明示アンカー</a>
               <a href="redirect.html#梁の検定">転送</a>
               <a href="https://example.org/#missing">外部</a>"##,
        )
        .unwrap();
        std::fs::write(&other, r#"<h2 id="梁の検定"></h2><a name="旧形式"></a>"#).unwrap();
        std::fs::write(
            &redirect,
            r#"<meta http-equiv="refresh" content="0; url=other.html">"#,
        )
        .unwrap();

        let checked = check_html_anchors(&root, &[index, other, redirect]).unwrap();
        assert_eq!(checked, 4);

        std::fs::remove_dir_all(&root).unwrap();
    }

    #[test]
    fn html_anchors_report_the_source_and_missing_target() {
        let root = temp_root("html_missing_anchor");
        std::fs::create_dir_all(&root).unwrap();
        let index = root.join("index.html");
        let other = root.join("other.html");
        std::fs::write(
            &index,
            r##"<a href="other.html#存在しない">壊れた参照</a>"##,
        )
        .unwrap();
        std::fs::write(&other, r#"<h2 id="別の見出し"></h2>"#).unwrap();

        let error = check_html_anchors(&root, &[index, other]).unwrap_err();
        assert!(
            error
                .to_string()
                .contains("BROKEN HTML ANCHOR: index.html -> other.html#存在しない"),
            "{error}"
        );

        std::fs::remove_dir_all(&root).unwrap();
    }

    #[test]
    fn html_anchors_resolve_against_the_document_base() {
        let root = temp_root("html_document_base");
        std::fs::create_dir_all(root.join("guide")).unwrap();
        let index = root.join("index.html");
        let error_page = root.join("guide/404.html");
        std::fs::write(&index, r#"<h2 id="ルート"></h2>"#).unwrap();
        std::fs::write(
            &error_page,
            r##"<base href="/"><a href="#ルート">有効</a><a href="#存在しない">無効</a>"##,
        )
        .unwrap();

        let error = check_html_anchors(&root, &[index, error_page]).unwrap_err();
        assert!(
            error
                .to_string()
                .contains("BROKEN HTML ANCHOR: guide/404.html -> #存在しない"),
            "{error}"
        );
        assert!(!error.to_string().contains("#ルート"), "{error}");

        std::fs::remove_dir_all(&root).unwrap();
    }

    fn temp_root(name: &str) -> PathBuf {
        let mut path = std::env::temp_dir();
        path.push(format!(
            "sepika_xtask_check_docs_{}_{}",
            name,
            std::process::id()
        ));
        let _ = std::fs::remove_dir_all(&path);
        path
    }
}
