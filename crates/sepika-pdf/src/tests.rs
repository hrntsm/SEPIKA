use super::*;
use typst::{
    introspection::Introspector,
    layout::{Frame, FrameItem},
    model::Destination,
};

fn sample(chapters: Vec<Chapter<'_>>) -> PrintDocument<'_> {
    PrintDocument {
        report_id: "sample",
        version: "1",
        revision: 1,
        cover: vec![],
        a3: false,
        binding_margin: false,
        pages_per_volume: None,
        generation: 7,
        route_x: "未指定",
        route_y: "ルート２",
        omitted: vec!["12"],
        chapters,
    }
}

fn diagram(count: usize) -> Block<'static> {
    let svg = r#"<svg xmlns="http://www.w3.org/2000/svg" width="200" height="80"><path d="M0 0L100 40" stroke="black"/></svg>"#;
    Block::Figure {
        unplaced: 1,
        id: "F01",
        title: "支点反力図",
        snapshot: "7",
        legend: "凡例と単位",
        svg: svg.into(),
        items: (0..count)
            .map(|_| Item {
                label: "支点",
                detail: "反力明細",
                target: Some("reaction"),
            })
            .collect(),
        gaps: &[],
    }
}

fn render_note(note: &str) -> Result<Vec<u8>, String> {
    let cells = ["支点反力".into(), "記録なし".into()];
    layout(&sample(vec![Chapter {
        title: "06　応力解析",
        blocks: vec![
            Block::Note { text: note },
            Block::Table {
                title: "記録",
                columns: &["項目", "内容"],
                rows: vec![Row {
                    cells: &cells,
                    attention: true,
                    target: Some("reaction"),
                    figures: vec!["F01"],
                    ..Row::default()
                }],
            },
            diagram(1),
        ],
    }]))?
    .pdf(1)
}

#[test]
fn 日本語と図表を組版し入力を命令として実行しない() {
    let pdf = render_note(r#"#panic("失敗") #read("秘密") [日本語] <> &"#).unwrap();
    assert!(pdf.starts_with(b"%PDF-"));
    assert!(pdf.windows(5).any(|s| s == b"%%EOF"));
}

#[test]
fn 同梱フォントにない文字はコード位置を示して中止する() {
    assert!(render_note("\u{10ffff}").unwrap_err().contains("U+10FFFF"));
}

#[derive(Default)]
struct Paper {
    text: String,
    links: Vec<usize>,
    images: usize,
}

impl Paper {
    fn read(&mut self, frame: &Frame, index: &dyn Introspector) {
        for (_, item) in frame.items() {
            match item {
                FrameItem::Text(run) => self.text.push_str(&run.text),
                FrameItem::Group(group) => self.read(&group.frame, index),
                FrameItem::Image(..) => self.images += 1,
                FrameItem::Link(dest, _) => self.links.push(match dest {
                    Destination::Location(loc) => index.page(*loc).unwrap().get(),
                    Destination::Position(p) => p.page.get(),
                    Destination::Url(_) => panic!("外部リンクが含まれています"),
                }),
                _ => {}
            }
        }
    }
}

fn printed_pages(doc: &PrintDocument<'_>) -> Vec<Paper> {
    let result = typst::compile(&world(doc).unwrap());
    let layout = result.output.unwrap();
    typst_pdf::pdf(&layout, &Default::default()).unwrap();
    assert!(result.warnings.is_empty(), "{:?}", result.warnings);
    layout
        .pages()
        .iter()
        .map(|page| {
            let mut paper = Paper::default();
            paper.read(&page.frame, layout.introspector().as_ref());
            paper.text.retain(|c| !c.is_whitespace());
            paper
        })
        .collect()
}

#[test]
fn 複数頁の表と図で見出しを繰り返し目次と明細から掲載頁に戻れる() {
    let cells = ["節点".into(), "記録値".into()];
    let mut rows: Vec<_> = (0..90)
        .map(|_| Row {
            cells: &cells,
            ..Row::default()
        })
        .collect();
    rows[0].target = Some("reaction");
    rows[0].figures.push("F01");
    let doc = sample(vec![
        Chapter {
            title: "応力解析",
            blocks: vec![Block::Table {
                title: "反力一覧",
                columns: &["対象", "結果"],
                rows,
            }],
        },
        Chapter {
            title: "図面",
            blocks: vec![diagram(70)],
        },
    ]);
    let pages = printed_pages(&doc);
    let figure = pages.iter().position(|p| p.images == 1).unwrap();
    assert!(figure >= 4 && figure + 1 < pages.len());
    assert!(pages[1].text.contains("除外した章12"));
    assert!(pages[1].links.contains(&3) && pages[1].links.contains(&(figure + 1)));
    assert!(pages[2].links.contains(&(figure + 1)));
    assert!(pages[figure].text.contains("凡例と単位"));
    assert!(pages[figure].text.contains("配置できない記号が1件"));
    for page in &pages[3..figure] {
        assert!(
            page.text.contains("反力一覧（続き）")
                && page.text.contains("対象結果")
                && page.text.contains("記録値"),
            "{}",
            page.text
        );
    }
    for page in &pages[figure + 1..] {
        assert!(
            page.text.contains("支点反力図（続き）") && page.text.contains("記号明細"),
            "{}",
            page.text
        );
        assert!(page.links.contains(&3) && page.links.contains(&(figure + 1)));
    }
    assert!(pages[2..].iter().all(|p| p.links.contains(&2)));
    for (name, n) in [("記録値", 90), ("反力明細", 70)] {
        assert_eq!(
            pages
                .iter()
                .map(|p| p.text.matches(name).count())
                .sum::<usize>(),
            n
        );
    }
}

#[test]
fn 参照の多い行と一頁より長い行でも掲載先と末尾を保持する() {
    let cells = ["支点".to_owned(), "記録あり".to_owned()];
    let long = [
        "備考".to_owned(),
        format!("冒頭{}末尾", "甲乙丙丁".repeat(1200)),
    ];
    let ids = ["a", "b", "c", "d", "e", "f", "g"];
    let mut rows = vec![Row {
        cells: &cells,
        target: Some("main"),
        related: ids
            .iter()
            .map(|id| Reference {
                id,
                label: "同名の根拠",
            })
            .collect(),
        ..Row::default()
    }];
    rows.push(Row {
        cells: &long,
        ..Row::default()
    });
    rows.extend(ids.into_iter().map(|id| Row {
        cells: &cells,
        target: Some(id),
        ..Row::default()
    }));
    let doc = sample(vec![Chapter {
        title: "詳細",
        blocks: vec![Block::Table {
            title: "長表",
            columns: &["部位", "状態"],
            rows,
        }],
    }]);
    let pages = printed_pages(&doc);
    let body = pages[2..]
        .iter()
        .map(|p| p.text.as_str())
        .collect::<String>();
    assert!(body.contains("冒頭") && body.contains("末尾"));
    assert!(body
        .chars()
        .filter(|c| "甲乙丙丁".contains(*c))
        .eq("甲乙丙丁".repeat(1200).chars()));
    assert_eq!(body.matches("同名の根拠").count(), 7);
    let last = pages.len();
    assert!(pages[2].links.contains(&last));
    assert!(pages[2].text.contains(&format!("表1行9p.{last}")));
    assert!(pages.last().unwrap().text.contains("長表（続き）"));
}

#[test]
fn 先頭の表紙と目次を含む通し頁から巻ごとの掲載先を得る() {
    let cells = ["反力".to_owned()];
    let mut doc = sample(vec![Chapter {
        title: "06　解析",
        blocks: vec![
            Block::Table {
                title: "支点",
                columns: &["記録"],
                rows: vec![Row {
                    cells: &cells,
                    target: Some("reaction"),
                    ..Default::default()
                }],
            },
            diagram(1),
        ],
    }]);
    doc.pages_per_volume = std::num::NonZeroUsize::new(2);
    doc.a3 = true;
    doc.binding_margin = true;
    let layout = layout(&doc).unwrap();
    assert_eq!(layout.volumes().collect::<Vec<_>>(), [1..=2, 3..=3]);
    assert_eq!(layout.row_page("reaction").unwrap(), 3);
    assert_eq!(layout.figure_page("F01").unwrap(), 3);
    assert!(layout.row_page("F01").is_err());
    assert!(layout.pdf(0).is_err());
    assert!(layout.pdf(3).is_err());
    assert!(layout.pdf(2).unwrap().starts_with(b"%PDF-"));
}
