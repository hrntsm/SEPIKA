#let doc = json("report.json")
#let ink = rgb("#17364d")
#let accent = rgb("#006961")
#let pale = rgb("#e4f1ef")
#let warning = rgb("#843c0b")
#let rule = 0.5pt + rgb("#bdcdd2")
#set document(title: "構造計算書（抜粋）", author: "SEPIKA", date: none)
#set text(lang: "ja", font: "BIZ UDPGothic", size: 10pt, fill: ink)
#set par(leading: 0.68em)
#let volume(n) = if doc.pages_per_volume != none { "第" + str(calc.quo(n - 1,doc.pages_per_volume)+1) + "巻 " } else { "" }
#set page(
  paper: if doc.a3 { "a3" } else { "a4" }, margin: (left: if doc.binding_margin { 25mm } else { 17mm }, right: 17mm, top: 22mm, bottom: 20mm),
  header: context if here().page() > 1 {
    set text(size: 8pt)
    [#link(<contents>, text(accent, weight: "bold")[SEPIKA　#volume(counter(page).at(<contents>).first())目次])　 構造計算書（抜粋）#h(1fr)入力版 #doc.generation　／　改訂 #doc.revision]
    line(length: 100%, stroke: rule)
  },
  footer: context {
    set text(size: 8pt)
    line(length: 100%, stroke: rule)
    [計算書 #doc.report_id #h(1fr)#volume(here().page())#counter(page).get().first()　/　#counter(page).final().first()]
  },
)
#show heading.where(level: 1): it => block(width: 100%, inset: (left: 10pt, y: 4pt),
  stroke: (left: 4pt + accent), below: 16pt, text(size: 17pt, it.body))

#let wrap(s) = s.replace(regex("[!-~]{9,}"), m => m.text.clusters().join("\u{200b}"))
#text(accent, weight: "bold", size: 17pt)[SEPIKA]
#v(12mm)
#line(length: 22mm, stroke: 3pt + accent)
#v(4mm)
#text(size: 30pt, weight: "bold")[構造計算書]
#v(3mm)
#text(accent, size: 14pt, weight: "bold")[抜粋　／　確認用]
#v(10mm)
#table(
  columns: (36mm, 1fr), stroke: (bottom: rule), inset: 6pt,
  fill: (x, y) => if x == 0 { pale },
  ..doc.cover.map(field => (field.first(), wrap(field.last()))).flatten(),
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


#pagebreak()
#heading(level: 1, outlined: false, bookmarked: true)[目次] <contents>
#block(below: 12pt)[
  #set par(leading: 1.25em)
  #outline(title: none, depth: 1)
]
#block(fill: pale, inset: 10pt, width: 100%)[
  #text(weight: "bold")[収録範囲]　計算書の抜粋です。章番号は原文書のままです。\
  #if doc.omitted.len() > 0 {
    [出力条件で除外した章　#doc.omitted.join("、")]
  } else {
    [出力条件で除外した章はありません。]
  }
]
#text(size: 9pt)[
  #if doc.pages_per_volume == none [
    章名を選ぶと本文に移動します。各ページ上部の「目次」でここに戻れます。\
    青字は参照先へのリンクです。
  ] else [
    1巻あたり最大 #doc.pages_per_volume 頁です。同じ巻の章名と青字から掲載先へ移動できます。\
    巻をまたぐ参照は巻番号と通し頁で照合してください。
  ]
  紙面では表番号・行番号・図番号と通し頁（p.）を使ってください。
]

#show heading.where(level: 2): it => block(sticky: true, above: 12pt, below: 6pt,
  text(accent, size: 11pt, weight: "bold", it.body))
#let subtitle(tag, title) = [
  #heading(level: 2, outlined: false, bookmarked: true, wrap(title))#label(tag)
]
#let jump(tag, body) = link(label(tag), text(rgb("#145987"), body))
// 参照未解決の初回も同じ行高を確保し、参照先の改頁で本文が移動するのを防ぐ。
#let cite(tag, body) = jump(tag, [#body #box(height: 10pt, baseline: 2pt, width: if doc.pages_per_volume == none { 28pt } else { 68pt }, context {
  text(size: 8pt, "p." + str(query(label(tag)).first().location().page()))
})])
#let cite-row(id, body) = {
  let tag = "row-" + id
  let width = if doc.pages_per_volume == none { 86pt } else { 104pt }
  jump(tag, [#body #box(height: 10pt, baseline: 2pt, width: width, context {
    let dest = query(label(tag)).first()
    let page = dest.location().page()
    let address = dest.value + " " + volume(page) + "p." + str(page)
    let natural = measure(text(size: 8pt, address)).width
    text(size: 8pt * calc.min(1, (width - 1pt) / natural), address)
  })])
}
#let ref-count(row) = row.related.len() + row.backlinks.len() + row.figures.len()
#let ref-groups(row) = {
  let result = ()
  let grouped = ref-count(row) > 4
  for (name, targets) in (("関連", row.related), ("参照元", row.backlinks), ("図", row.figures)) {
    for group in targets.chunks(6) {
      let entries = group.map(t => if name == "図" {
        cite("fig-" + t, t)
      } else {
        cite-row(t.id, wrap(t.label))
      })
      let heading = text(weight: "bold", name)
      result.push(if grouped {
        grid(columns: (35pt, 1fr), heading,
          grid(columns: (1fr,) * 3, gutter: 4pt, ..entries))
      } else {
        text(size: 8pt)[#heading　#entries.join([　])]
      })
    }
  }
  result
}
#let record(row, index, number, wide, cols, with-refs) = {
  let cells = row.cells.map(wrap)
  for (col, id) in row.jumps {
    cells.at(col) = jump("row-" + id, cells.at(col))
  }
  let groups = ref-groups(row)
  let separate = ref-count(row) > 4
  let key = "行 " + str(index + 1)
  if wide {
    let fields = cols.zip(cells).map(pair => [#text(weight: "bold", pair.first())　#pair.last()])
    cells = ([#text(accent, weight: "bold", key)　#fields.join([　／　])],)
    if not separate and groups.len() > 0 {
      cells.at(0) = [#cells.first() #linebreak() #groups.join([　])]
    }
  } else if with-refs {
    cells.push(groups.join([　]))
  }
  if row.attention { cells.at(0) = [【要確認】#cells.first()] }
  if row.target != none {
    let address = "表" + str(number) + " 行" + str(index + 1)
    let mark = if not wide { text(accent, size: 8pt, key + "　") }
    cells.at(0) = [#metadata(address)#label("row-" + row.target)#mark#cells.first()]
  }
  let long = (row.cells.any(c => c.len() > 240 or c.contains("\n")) or row.cells.join().len() > 900
    or row.related.any(t => t.label.len() > 180) or row.backlinks.any(t => t.label.len() > 180))
  let entries = cells.map(c => table.cell(breakable: long,
    ..(if row.attention { (fill: rgb("#fff4e6")) } else { (:) }),
    if row.attention { text(warning, c) } else { c }))
  if separate {
    let owner = if row.target == none { key } else { cite("row-" + row.target, key) }
    for group in groups {
      entries.push(table.cell(inset: (x: 6pt, y: 5pt), breakable: long,
        text(size: 8pt, grid(columns: (62pt, 1fr), owner, group))))
    }
  }
  entries
}
#let gridtable(tag, title, cols, widths, cells) = {
  set text(size: 8.5pt)
  set par(leading: 0.5em)
  table(
    columns: widths, inset: 5pt, stroke: rule,
    fill: (x, y) => if y == 1 { pale } else if calc.odd(y) { rgb("#f5f8fa") },
    table.header(
      table.cell(colspan: cols.len(), inset: 0pt, stroke: none, context {
        // ページを参照する前後で行高を変えると、先頭行が次頁との間を往復する。
        let continuation = block(width: 100%, inset: (y: 5pt), jump(tag, [#wrap(title)　（続き）]))
        if here().page() > counter(page).at(label(tag)).first() {
          continuation
        } else {
          hide(continuation)
        }
      }),
      ..cols.map(s => text(weight: "bold", s)),
    ),
    ..cells,
  )
}
#let tabular(b, number) = {
  let tag = "table-" + str(number)
  let title = "表 " + str(number) + "　" + b.title
  subtitle(tag, title)
  if b.rows.len() == 0 {
    [記録なし]
    return
  }
  let wide = b.columns.len() > 5 or b.rows.any(r => ref-count(r) > 4)
  let with-refs = b.rows.any(r => ref-count(r) > 0)
  let cols = if wide { ("記録内容",) } else { b.columns }
  let widths = if cols == ("方法ID", "掲載節", "記録内容") { (34mm, 22mm, 1fr) } else { (1fr,) * cols.len() }
  if with-refs and not wide {
    cols.push("参照")
    widths.push(42mm)
  }
  gridtable(tag, title, cols, widths, b.rows.enumerate().map(((i, r)) => record(r, i, number, wide, b.columns, with-refs)).flatten())
}
#let diagram(b) = {
  let tag = "fig-" + b.id
  let title = "図 " + b.id + "　" + b.title
  subtitle(tag, title)
  block(width: 100%, breakable: false, {
    if b.snapshot != "current" {
      text(size: 8pt)[条件ID #wrap(b.snapshot)]
    }
    if b.svg != "" {
      align(center, image(bytes(b.svg), format: "svg", width: 100%, alt: b.title))
    }
    block(width: 100%, fill: pale, inset: 6pt, text(size: 9pt)[略図・縮尺任意　／　#b.legend])
    if b.unplaced > 0 {
      text(warning, size: 9pt)[図中に配置できない記号が #b.unplaced 件あります。全項目を明細に掲載しています。]
    }
  })
  if b.items.len() > 0 {
    let rows = b.items.map(i => {
      let long = i.detail.len() > 900 or i.label.len() > 180
      let name = wrap(i.label)
      (table.cell(breakable: long, if i.target == none { name } else { cite-row(i.target, name) }),
       table.cell(breakable: long, wrap(i.detail)))
    })
    gridtable(tag, title, ("記号", "明細"), (41mm, 1fr), rows.flatten())
  }
  for gap in b.gaps { block(text(warning, wrap(gap))) }
}
#let equation(terms) = {
  let part(s) = {
    if s.len() > 1 and ("F", "Q", "D", "u").contains(s.first()) {
      [#s.first()#sub(s.slice(1))]
    } else { s }
  }
  let row = terms.map(s => {
    let parts = s.split("/")
    if parts.len() == 2 {
      let num = parts.first().split(" ").map(part).join([ ])
      box(baseline: 0.7em, align(center, stack(dir: ttb, spacing: 3pt,
        block(stroke: (bottom: 0.6pt + ink), inset: (x: 2pt, bottom: 5pt), num), part(parts.last()))))
    } else { part(s) }
  })
  align(center, text(size: 12pt, row.join([ ])))
}
#let number = 0
#for chapter in doc.chapters {
  pagebreak()
  heading(level: 1, bookmarked: true, chapter.title)
  for b in chapter.blocks {
    if b.kind == "Note" {
      block(width: 100%, wrap(b.text))
    } else if b.kind == "Equation" {
      equation(b.terms)
    } else if b.kind == "Table" {
      number += 1
      tabular(b, number)
    } else if b.kind == "Figure" {
      diagram(b)
    }
  }
}
