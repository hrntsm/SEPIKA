"""テストで保存した計算書一式を、生成側と独立した PDF 読取器で照合する。"""

import html
import io
import json
import re
import sys
from decimal import Decimal
from functools import cache
from zipfile import ZipFile

import pypdfium2 as pdfium
from pypdf import PdfReader


def compact(text):
    return "".join(text.split()).replace("\u200b", "")


def plain(markup):
    return html.unescape(re.sub("<[^>]+>", "", markup))


def unescape_md(text):
    return html.unescape(re.sub(r"\\(.)", r"\1", text))


def pdf_pages(archive, documents, chapters):
    total = sum(d["page_count"] for d in documents)
    texts = []
    links = set()
    bookmarks = []
    children = []
    for volume, doc in enumerate(documents, 1):
        start = doc["first_page"]
        assert start == len(texts) + 1, doc
        data = archive.read(doc["file"])
        pdf = PdfReader(io.BytesIO(data))
        ids = {p.indirect_reference.idnum: i for i, p in enumerate(pdf.pages, start)}
        names = pdf.named_destinations
        with pdfium.PdfDocument(data) as rendered:
            assert len(rendered) == len(pdf.pages) == doc["page_count"], doc
            for n, page in enumerate(pdf.pages, start):
                body = rendered[n - start].get_textpage().get_text_bounded()
                texts.append(compact(body))
                if n == 2:
                    toc = "\n".join(map(compact, body.splitlines()))
                prefix = f"第{volume}巻" if len(documents) > 1 else ""
                assert texts[-1].endswith(f"{prefix}{n}/{total}"), n
                for raw in page.get("/Annots", []):
                    a = raw.get_object()
                    if a.get("/Subtype") != "/Link":
                        continue
                    dest = a["/Dest"] if "/Dest" in a else a["/A"]["/D"]
                    if isinstance(dest, str):
                        target = start + pdf.get_destination_page_number(names[dest])
                    else:
                        target = ids[dest[0].idnum]
                    assert start <= target < start + len(rendered), (n, target)
                    links.add((n, target))
        for ref in pdf.pages[0]["/Resources"]["/Font"].values():
            font = ref.get_object()
            descriptor = font["/DescendantFonts"][0].get_object()["/FontDescriptor"]
            assert "/ToUnicode" in font and any(k.startswith("/FontFile") for k in descriptor)
        for item in pdf.outline:
            if isinstance(item, list):
                for child in item:
                    children.append((compact(child.title), start + pdf.get_destination_page_number(child)))
            else:
                bookmarks.append((compact(item.title), start + pdf.get_destination_page_number(item)))

    assert "目次" in texts[1] and links
    contents = []
    for title in chapters:
        entry = re.search(re.escape(title) + r"\.{2,}(\d+)", toc)
        assert entry, title
        n = int(entry[1])
        assert title in texts[n - 1], (title, n)
        contents.append((title, n))
        if n <= documents[0]["page_count"]:
            assert (2, n) in links and (n, 2) in links, (title, n)
    if len(documents) == 1:
        assert bookmarks == [("目次", 2), *contents] and children
        for title, n in children:
            assert title in texts[n - 1], (title, n)
    return texts


def number(value):
    if value is None:
        return "—"
    return format(Decimal(str(value)), "f").removesuffix(".0")


def recorded(data, ref, key, cells):
    value = data[ref["data"]]
    for token in ref["pointer"].split("/")[1:]:
        index = int(token) if isinstance(value, list) else token.replace("~1", "/").replace("~0", "~")
        value = value[index]
    if re.fullmatch(r"/positions/\d+", ref["pointer"]):
        assert value["evidence_id"] == key
        verdict = {True: "許容値以下", False: "超過", None: "判定なし"}[value["ok"]]
        assert cells[2:4] == [number(value["ratio"]), verdict], key
    elif ref["data"] == "data/analysis.json" and re.fullmatch(r"/\d+", ref["pointer"]):
        assert value["evidence_id"] == key
        if value["reactions"]:
            assert cells[3] == " / ".join(map(number, value["reactions"]["total_n"])), key
    elif "/displacements/" in ref["pointer"]:
        assert cells[1:] == list(map(number, value)), key
    elif "/reactions/nodes/" in ref["pointer"]:
        assert cells == [str(value[0]), *map(number, value[1])], key
    elif ref["data"] == "data/analysis.json" and "/members/" in ref["pointer"]:
        forces = value[1] if "/at/" in ref["pointer"] else value[1]["at"][0][1]
        assert cells[2:] == list(map(number, forces)), key
    elif ref["data"] == "data/coverage.json":
        if "/details/" in ref["pointer"]:
            reason = value["reason"]
            if value["verdict"] is not None:
                reason = "判定 " + ("OK" if value["verdict"] else "NG") + "　" + reason
            assert cells[2:] == [value["target"], value["element"], value["status"], reason], key
        else:
            for axis, cell in zip(("x", "y"), cells[4:], strict=True):
                assert value[axis]["status"] in cell, (key, axis)
                assert all(gap in cell for gap in value[axis]["gaps"]), (key, axis)


def verify(archive):
    data = {k: json.loads(archive.read(k)) for k in archive.namelist() if k.endswith(".json")}
    files = {
        k: archive.read(k).decode()
        for k in archive.namelist()
        if k.endswith((".md", ".html", ".svg"))
    }
    manifest = data["manifest.json"]
    assert sorted(manifest["files"]) == sorted(archive.namelist())
    refs = data[manifest["references"]]
    pages = data[manifest["pages"]]
    assert pages["report_id"] == manifest["report_id"] == refs["report_id"]
    assert pages["locations"].keys() == refs["locations"].keys()
    figures = data[manifest["figures"]]["figures"]
    assert sorted(pages["figures"]) == sorted(f["id"] for f in figures)
    docs = {d["id"]: d for d in pages["documents"]}
    chapters = [
        compact(body.splitlines()[0].removeprefix("# "))
        for name, body in files.items()
        if name.startswith("markdown/")
    ]
    texts = pdf_pages(archive, pages["documents"], chapters)

    def location(loc):
        doc = docs[loc["document"]]
        assert 1 <= loc["page"] <= doc["page_count"], loc
        n = doc["first_page"] + loc["page"] - 1
        assert str(n) == loc["printed_page"], loc
        return n, f'../{doc["file"]}#page={loc["page"]}'

    @cache
    def table_body(n):
        body = texts[n - 1]
        for page in texts[n:]:
            if "（続き）記録内容" not in page:
                break
            body = body.rsplit("計算書" + pages["report_id"], 1)[0]
            body += page.split("（続き）記録内容", 1)[1]
        return body

    rows = {}
    for name, content in files.items():
        if name.endswith((".html", ".svg")):
            assert not re.search(r'(?:href|src)="(?:[a-z]+:|//)', content, re.I), name
        if name.endswith(".md"):
            for line in content.splitlines():
                if "[根拠・逆引き](../" in line:
                    target = line.rsplit("](../", 1)[1].removesuffix(")|")
                    assert (name, target) not in rows
                    rows[name, target] = [unescape_md(s) for s in line.split("|")[1:-2]]
    for key, ref in refs["locations"].items():
        (loc,) = pages["locations"][key]
        n, link = location(loc)
        row = files[ref["html"]].split(f' id="{key}"', 1)[1].split("</tr>", 1)[0]
        assert f'href="{link}"' in row, key
        body = row.split('<td class="refs">')[0]
        cells = [plain(c) for c in re.findall(r"<td[^>]*>(.*?)</td>", body, re.S)]
        assert cells and cells == rows.pop((ref["markdown"], ref["html"] + "#" + key)), key
        recorded(data, ref, key, cells)
        body = table_body(n)
        if re.fullmatch(r"/positions/\d+", ref["pointer"]):
            assert f"検定比{cells[2]}／判定{cells[3]}" in body, (key, n)
        assert 0 <= body.find(compact(cells[0])) < len(texts[n - 1]), (key, n)
        for cell in cells:
            assert compact(cell) in body, (key, n, cell[:60])
    assert not rows, rows.keys()

    paper = "".join(texts)
    captions = {}
    for fig in figures:
        key = fig["id"]
        caption = "図" + key + compact(fig["title"])
        n, _ = location(pages["figures"][key])
        assert caption in texts[n - 1], (key, n)
        captions[key] = paper.index(caption)
    ordered = sorted(figures, key=lambda f: captions[f["id"]])
    for index, fig in enumerate(ordered):
        key = fig["id"]
        n, link = location(pages["figures"][key])
        chapter = fig["chapter"]
        before, after = files[chapter].split(f'<details class="figure" id="{key}">', 1)
        assert f'href="{link}"' in before.rsplit("<a ", 1)[1], key
        inline = after.split("</details>", 1)[0]
        source = files[fig["file"]]
        svg = compact(plain(source))
        md = files[chapter.replace("html/", "markdown/").replace(".html", ".md")]
        block = md.split(f'](../{fig["file"]})', 1)[1].split("\n- [", 1)[0]
        end = captions[ordered[index + 1]["id"]] if index + 1 < len(ordered) else len(paper)
        area = paper[captions[key]:end]
        for gap in fig["gaps"]:
            assert gap in unescape_md(block), (key, gap)
        values = list(fig["gaps"])
        for item in fig["items"]:
            if item.get("target"):
                target = item["target"]
                ref = refs["locations"][target]
                anchor = ref["html"] + "#" + target
                assert f'href="../../{anchor}"' in source and f'href="../{anchor}"' in inline, key
            values.extend((item["label"], item["detail"]))
        embedded = compact(plain(inline))
        for value in map(compact, values):
            assert value in svg and value in embedded and value in area, (key, n, value[:60])
    print(f"{len(docs)} 巻　{len(texts)} 頁　根拠 {len(pages['locations'])} 件　図 {len(figures)} 件")


if __name__ == "__main__":
    if not __debug__ or len(sys.argv) < 2:
        sys.exit("python verify_report.py 計算書一式.zip … （-O は使用不可）")
    for path in sys.argv[1:]:
        with ZipFile(path) as archive:
            verify(archive)
