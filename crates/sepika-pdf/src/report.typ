#let doc = json("report.json")
#let ink = rgb("#17364d")
#let accent = rgb("#006961")
#let pale = rgb("#e4f1ef")
#let warning = rgb("#843c0b")
#let rule = 0.5pt + rgb("#bdcdd2")
#set document(title: "構造計算書（抜粋）", author: "SEPIKA", date: none)
#set text(lang: "ja", font: "BIZ UDPGothic", size: 10pt, fill: ink)
#set par(leading: 0.68em)
#set page(
  paper: "a4", margin: (x: 17mm, top: 22mm, bottom: 20mm),
  header: context if here().page() > 1 {
    set text(size: 8pt)
    [#text(accent, weight: "bold")[SEPIKA]　 構造計算書（抜粋）#h(1fr)入力版 #doc.generation　／　改訂 #doc.revision]
    line(length: 100%, stroke: rule)
  },
  footer: context {
    set text(size: 8pt)
    line(length: 100%, stroke: rule)
    [計算書 #doc.report_id #h(1fr)#counter(page).get().first()　/　#counter(page).final().first()]
  },
)
#show heading.where(level: 1): it => block(width: 100%, inset: (left: 10pt, y: 4pt),
  stroke: (left: 4pt + accent), below: 16pt, text(size: 17pt, it.body))

#text(accent, weight: "bold", size: 17pt)[SEPIKA]
#v(36mm)
#line(length: 22mm, stroke: 3pt + accent)
#v(4mm)
#text(size: 30pt, weight: "bold")[構造計算書]
#v(3mm)
#text(accent, size: 14pt, weight: "bold")[抜粋　／　確認用]
#v(18mm)
#table(
  columns: (36mm, 1fr), stroke: (bottom: rule), inset: 9pt,
  fill: (x, y) => if x == 0 { pale },
  [計算書 ID], doc.report_id,
  [改訂], str(doc.revision),
  [入力版], str(doc.generation),
  [計算ルート], [X 方向　#doc.route_x　　Y 方向　#doc.route_y],
  [選択除外], if doc.omitted.len() == 0 { "なし" } else { doc.omitted.join("、") },
  [プログラム], [SEPIKA　#doc.version],
)
#v(1fr)
#block(width: 100%, inset: 12pt, fill: pale)[
  記録済みの入力と結果を収録しています。法令適合性の照合と設計者による確認は済んでいません。
  記載事項一覧と各章の不足理由を確認してください。
]

#let wrap(s) = s.replace(regex("[!-~]{9,}"), m => m.text.clusters().join("\u{200b}"))
#let subtitle(s) = block(above: 12pt, below: 6pt, sticky: true, text(accent, size: 11pt, weight: "bold", wrap(s)))
#let gridtable(cols, cells, widths) = {
  set text(size: 8.5pt)
  table(
    columns: widths, inset: 5pt, stroke: rule,
    fill: (x, y) => if y == 0 { pale } else if calc.even(y) { rgb("#f5f8fa") },
    table.header(..cols.map(s => text(weight: "bold", s))),
    ..cells,
  )
}
#let record(row, cols) = {
  let cells = row.cells.map(wrap)
  if row.figure != none { cells.last() += "　図 " + wrap(row.figure) }
  if cols.len() > 5 {
    cells = (cols.zip(cells).map(pair => [#text(weight: "bold", pair.first())　#pair.last()]).join([　／　]),)
  }
  if row.attention { cells.at(0) = [【要確認】#cells.first()] }
  cells.map(c => if row.attention { table.cell(fill: rgb("#fff4e6"), text(warning, c)) } else { c })
}
#for chapter in doc.chapters {
  pagebreak()
  heading(level: 1, bookmarked: true, chapter.title)
  for b in chapter.blocks {
    if b.kind == "Note" {
      block(width: 100%, wrap(b.text))
    } else if b.kind == "Table" {
      subtitle(b.title)
      let cols = if b.columns.len() > 5 { ("記録内容",) } else { b.columns }
      let widths = if cols == ("方法ID", "掲載節", "記録内容") { (34mm, 22mm, 1fr) } else { (1fr,) * cols.len() }
      gridtable(cols, b.rows.map(r => record(r, b.columns)).flatten(), widths)
      if b.rows.len() == 0 { [掲載行なし] }
    } else if b.kind == "Figure" {
      subtitle(b.title)
      block(width: 100%, breakable: false, {
        text(size: 8pt)[図 #wrap(b.id)　／　入力版 #wrap(b.snapshot)]
        if b.svg != "" {
          image(bytes(b.svg), format: "svg", width: 100%, alt: b.title)
        }
        block(width: 100%, fill: pale, inset: 6pt, text(size: 9pt)[略図・縮尺任意　／　#b.legend])
      })
      if b.items.len() > 0 {
        gridtable(("記号", "明細"), b.items.flatten().map(wrap), (30mm, 1fr))
      }
      for gap in b.gaps {
        block(text(warning, wrap(gap)))
      }
    }
  }
}
