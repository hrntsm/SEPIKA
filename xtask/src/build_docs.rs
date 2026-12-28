use std::fs;
use std::path::PathBuf;
use std::process::Command;

use anyhow::Context;
use image::{imageops, Rgba, RgbaImage};
use percent_encoding::{utf8_percent_encode, AsciiSet, NON_ALPHANUMERIC};

use crate::check_docs::{collect_files, rel_display};

const SITE: &str = "https://hrntsm.github.io/SEPIKA/";
const PREVIEW: &str = "social-preview.png";
const FAVICON: &str = "favicon.png";
const ICON_PX: u32 = 48;
const WIDTH_PX: u32 = 1280;
const HEIGHT_PX: u32 = 640;
const PATH_ENCODE_SET: &AsciiSet = &NON_ALPHANUMERIC
    .remove(b'/')
    .remove(b'.')
    .remove(b'-')
    .remove(b'_')
    .remove(b'~');

pub fn run(output: Option<PathBuf>, with_api: bool) -> anyhow::Result<()> {
    let root = crate::workspace_root()?;
    let source = root.join("docs");
    let output = match output {
        Some(path) => root.join(path),
        None => root.join("book"),
    };

    let mut pages = vec![output.join("index.html")];
    for book in ["guide", "theory", "design"] {
        let status = Command::new("mdbook")
            .arg("build")
            .arg(source.join(book))
            .arg("--dest-dir")
            .arg(output.join(book))
            .status()
            .with_context(|| format!("mdBook を起動できません ({book})"))?;
        anyhow::ensure!(status.success(), "mdBook のビルドに失敗しました ({book})");
        collect_files(&output.join(book), "html", &mut pages)?;
    }

    for asset in ["index.html", "landing.css"] {
        let destination = output.join(asset);
        fs::copy(source.join(asset), &destination)
            .with_context(|| format!("{} を配置できません", destination.display()))?;
    }
    let mut product_pages = pages.clone();
    if with_api {
        collect_files(&output.join("api"), "html", &mut pages)?;
    }
    let logo = image::open(root.join("crates/sepika-gui/assets/squid.png"))?.into_rgba8();
    social_preview(&logo).save(output.join(PREVIEW))?;
    imageops::resize(&logo, ICON_PX, ICON_PX, imageops::FilterType::Lanczos3)
        .save(output.join(FAVICON))?;
    for page in pages {
        let path = rel_display(&output, &page);
        if path.ends_with("/toc.html") {
            continue;
        }
        let html = fs::read_to_string(&page)?;
        let result = with_metadata(&html, &path)
            .with_context(|| format!("ページのメタデータを設定できません: {path}"))?;
        fs::write(page, result)?;
    }
    let example = output.join("guide/examples/office");
    let status = Command::new(env!("CARGO"))
        .current_dir(&root)
        .args([
            "run",
            "--locked",
            "-p",
            "sepika-app",
            "--example",
            "report_office",
            "--",
        ])
        .arg(&example)
        .status()
        .context("計算書の例題を起動できません")?;
    anyhow::ensure!(status.success(), "計算書の例題を生成できません");
    prepare_web_report(&example)?;
    collect_files(&example, "html", &mut product_pages)?;
    let anchors = crate::check_docs::check_html_anchors(&output, &product_pages)?;
    println!("HTML のアンカー {anchors} 件を確認しました");
    Ok(())
}

// Pages の容量上限に収めるため、根拠索引と Markdown は ZIP 内だけに置く。
fn prepare_web_report(example: &std::path::Path) -> anyhow::Result<()> {
    anyhow::ensure!(
        example.join("office.zip").is_file(),
        "計算書一式がありません"
    );
    let report = example.join("report");
    for (i, direction) in [
        "X方向 正加力",
        "X方向 負加力",
        "Y方向 正加力",
        "Y方向 負加力",
    ]
    .iter()
    .enumerate()
    {
        let figure = report.join(format!("figures/holding/holding-{:03}.svg", i + 1));
        anyhow::ensure!(
            fs::read_to_string(figure)?
                .contains(&format!("<title>各階の荷重変形関係　{direction}")),
            "例題の荷重変形図を確認してください（{direction}）"
        );
    }
    let mut pages = vec![report.join("index.html")];
    collect_files(&report.join("html"), "html", &mut pages)?;
    for page in pages {
        let mut html = fs::read_to_string(&page)?;
        let header = html
            .split_once("</header>")
            .context("計算書のヘッダーがありません")?
            .0;
        let actions = header
            .rfind(r#"<div class="actions">"#)
            .context("計算書のリンクがありません")?;
        let links = web_report_links(&header[actions..])
            .with_context(|| format!("{} のリンクを確認してください", page.display()))?;
        html.replace_range(actions..header.len(), &links);
        fs::write(page, html)?;
    }
    for name in [
        "data/references.json",
        "README.md",
        "manifest.json",
        "report.schema.json",
    ] {
        fs::remove_file(report.join(name))?;
    }
    let mut markdown = Vec::new();
    collect_files(&report.join("markdown"), "md", &mut markdown)?;
    for page in markdown {
        fs::remove_file(page)?;
    }
    Ok(())
}

fn web_report_links(actions: &str) -> Option<String> {
    let (prefix, data) = if actions.contains(r#"href="manifest.json""#) {
        ("..", "")
    } else {
        let (_, links) = actions.split_once(">Markdown</a>")?;
        let (json, _) = links.split_once(r#"<a href="../data/references.json">"#)?;
        ("../..", json)
    };
    Some(format!(
        r#"<div class="actions">{data}<a href="{prefix}/office.zip" download>計算書一式（根拠索引・Markdown・版情報を含む ZIP）</a></div>"#
    ))
}

fn social_preview(logo: &RgbaImage) -> RgbaImage {
    let mut canvas = RgbaImage::from_pixel(WIDTH_PX, HEIGHT_PX, Rgba([133, 188, 232, 255]));
    let x = (i64::from(canvas.width()) - i64::from(logo.width())) / 2;
    let y = (i64::from(canvas.height()) - i64::from(logo.height())) / 2;
    imageops::overlay(&mut canvas, logo, x, y);
    canvas
}

fn with_metadata(html: &str, path: &str) -> Option<String> {
    let (head, body) = html.split_once("</head>")?;
    let mut head = head.to_owned();
    let error_page = path == "404.html" || path.ends_with("/404.html");
    if error_page {
        // mdBook の 404 ページでは base がページ内アンカーもルートへ変えるため、生成後は除去する。
        head = head.replace("<base href=\"/\">", "");
    }
    for rel in ["icon", "shortcut icon", "alternate icon"] {
        let prefix = format!(r#"<link rel="{rel}""#);
        while let Some(start) = head.find(&prefix) {
            let end = start + head[start..].find('>')?;
            head.replace_range(start..=end, "");
        }
    }
    let root = if error_page {
        SITE.to_owned()
    } else {
        "../".repeat(path.matches('/').count())
    };
    if !head.contains(r#"property="og:image""#) {
        head.push_str(&social_metadata(&head, path)?);
    }
    Some(format!(
        r#"{head}<link rel="icon" type="image/png" sizes="{ICON_PX}x{ICON_PX}" href="{root}{FAVICON}"></head>{body}"#
    ))
}

fn social_metadata(head: &str, path: &str) -> Option<String> {
    let title = head
        .split_once("<title>")?
        .1
        .split_once("</title>")?
        .0
        .replace('"', "&quot;");
    let path = path
        .strip_suffix("index.html")
        .filter(|p| p.is_empty() || p.ends_with('/'))
        .unwrap_or(path);
    let url_path = utf8_percent_encode(path, PATH_ENCODE_SET);
    Some(format!(
        r#"<meta property="og:title" content="{title}">
<meta property="og:type" content="website">
<meta property="og:url" content="{SITE}{url_path}">
<meta property="og:image" content="{SITE}{PREVIEW}">
<meta property="og:image:width" content="{WIDTH_PX}">
<meta property="og:image:height" content="{HEIGHT_PX}">
<meta property="og:image:alt" content="SEPIKA ロゴ">
<meta name="twitter:card" content="summary_large_image">
"#
    ))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn web_report_keeps_chapter_data_and_links_to_the_complete_archive() {
        let index = super::web_report_links(
            r#"<div class="actions"><a href="manifest.json">版情報</a></div>"#,
        )
        .unwrap();
        assert!(index.contains(r#"href="../office.zip""#));
        let chapter = super::web_report_links(r#"<div class="actions"><a href="../markdown/12.md">Markdown</a><a href="../data/holding.json">JSON</a><a href="../data/references.json">根拠索引</a></div>"#).unwrap();
        assert!(chapter.contains(r#"href="../../office.zip""#));
        assert!(chapter.contains(r#"href="../data/holding.json""#));
        assert!(!chapter.contains("12.md") && !chapter.contains("references.json"));
    }

    #[test]
    fn preview_centers_readme_logo_on_its_background() {
        let logo =
            image::load_from_memory(include_bytes!("../../crates/sepika-gui/assets/squid.png"))
                .unwrap()
                .into_rgba8();
        let preview = social_preview(&logo);
        assert_eq!(preview.dimensions(), (1280, 640));
        assert_eq!(preview[(0, 0)], logo[(100, 100)]);
        assert_eq!(preview[(384, 64)], logo[(100, 100)]);
        for (x, y, pixel) in logo.enumerate_pixels() {
            if pixel[3] == 255 {
                assert_eq!(preview[(384 + x, 64 + y)], *pixel);
            }
        }
    }

    #[test]
    fn page_metadata_preserves_escaped_title_and_encodes_path() {
        let html = r#"<head><title>"梁" &amp; 柱</title></head><body>本文</body>"#;
        let page = with_metadata(html, "design/梁.html").unwrap();
        assert!(page.contains(r#"property="og:title" content="&quot;梁&quot; &amp; 柱""#));
        assert!(page.contains(
            r#"property="og:url" content="https://hrntsm.github.io/SEPIKA/design/%E6%A2%81.html""#
        ));
        assert!(page.contains(
            r#"property="og:image" content="https://hrntsm.github.io/SEPIKA/social-preview.png""#
        ));
        assert!(page.ends_with("</head><body>本文</body>"));
    }

    #[test]
    fn favicon_replaces_book_and_api_defaults_without_changing_other_links() {
        let html = r#"<head><title>SEPIKA</title><link rel="icon" href="old.svg"><link rel="shortcut icon" href="old.png"><link rel="alternate icon" type="image/png" href="old.png"><link rel="stylesheet" href="style.css"></head><body>本文</body>"#;
        for (path, href) in [
            ("index.html", "favicon.png"),
            ("guide/intro.html", "../favicon.png"),
            ("api/sepika_core/index.html", "../../favicon.png"),
        ] {
            let page = with_metadata(html, path).unwrap();
            assert!(page.contains(&format!(
                r#"<link rel="icon" type="image/png" sizes="48x48" href="{href}">"#
            )));
            assert!(!page.contains("old."));
            assert!(page.contains(r#"<link rel="stylesheet" href="style.css">"#));
            assert_eq!(with_metadata(&page, path).unwrap(), page);
        }
    }

    #[test]
    fn favicon_ignores_book_error_page_base_url() {
        let html = r#"<head><title>404</title><base href="/"></head>"#;
        let page = with_metadata(html, "guide/404.html").unwrap();
        assert!(page.contains(r#"href="https://hrntsm.github.io/SEPIKA/favicon.png""#));
        assert!(!page.contains("<base "));
    }

    #[test]
    fn index_urls_point_to_their_own_directories() {
        let html = "<head><title>SEPIKA</title></head>";
        for (file, url) in [
            ("index.html", "https://hrntsm.github.io/SEPIKA/"),
            (
                "api/sepika_core/index.html",
                "https://hrntsm.github.io/SEPIKA/api/sepika_core/",
            ),
        ] {
            assert!(with_metadata(html, file)
                .unwrap()
                .contains(&format!(r#"property="og:url" content="{url}""#)));
        }
    }
}
