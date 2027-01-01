"""電子計算書を JSON と対照し、一式は独立した PDF 読取器でも照合する。"""

import html
import io
import json
import re
import sys
from functools import cache
from zipfile import ZipFile



def compact(text):
    return "".join(text.split()).replace("\u200b", "")


def plain(markup):
    return html.unescape(re.sub("<[^>]+>", "", markup.replace("</li><li>", " ")))


def unescape_md(text):
    return plain(re.sub(r"\\(.)", r"\1", text))


def pdf_pages(archive, documents, chapters):
    import pypdfium2 as pdfium
    from pypdf import PdfReader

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


def same_values(cells, values):
    # Rust と Python は同じ二進浮動小数点数の末尾を別の十進表記で出すことがある。
    return all(cell == "—" if value is None else float(cell).hex() == float(value).hex()
               for cell, value in zip(cells, values, strict=True))


def shown(value, places=2):
    text = f"{value:.{places}f}"
    return text.lstrip("-") if float(text) == 0 else text


def ratio(value):
    if value is None:
        return "—"
    text = shown(value, 4).rstrip("0").rstrip(".")
    if text == "1" and value != 1:
        return "1超" if value > 1 else "1未満"
    return text


def force(n):
    return "—" if n is None else shown(n / 1000)


def display_forces(values):
    return [force(n) for n in values[:3]] + [shown(m / 1e6) for m in values[3:]]


def recorded(data, ref, key, cells):
    value = data[ref["data"]]
    for token in ref["pointer"].split("/")[1:]:
        index = int(token) if isinstance(value, list) else token.replace("~1", "/").replace("~0", "~")
        value = value[index]
    if re.fullmatch(r"/positions/\d+", ref["pointer"]):
        assert value["evidence_id"] == key
        verdict = {True: "許容値以下", False: "超過", None: "判定なし"}[value["ok"]]
        assert cells[2] == ratio(value["ratio"]) and cells[3] == verdict, key
    elif re.fullmatch(r"/positions/\d+/components/\d+", ref["pointer"]):
        assert key == value["evidence_id"] == cells[5], key
        assert cells[1] == ratio(value["ratio"]), key
        assert value["detail"].replace("\n", " ") == cells[6], key
    elif re.fullmatch(r"/\d+/record/details/evaluation/member_ranks/\d+", ref["pointer"]):
        assert cells[:2] == [str(value[0]), value[1]], key
    elif "/earlier_hinges/" in ref["pointer"]:
        assert cells[:2] == [str(value["step"]), str(value["elem"])], key
        assert cells[3] == value["level"], key
        assert same_values([cells[2], cells[4]], [value["pos"], value["ductility"]]), key
    elif re.fullmatch(r"/secondary_members/\d+/2/transfer/reactions_n/[01]", ref["pointer"]):
        assert cells[2] == force(value), key
    elif re.fullmatch(r"/loads/\d+/route_two_stories/\d+", ref["pointer"]):
        assert cells[1:3] == [force(value[k]) for k in ("total_n", "brace_n")], key
        assert same_values(cells[3:], [value["factor"]]), key
    elif re.fullmatch(r"/\d+/record/details/evaluation/groups/\d+", ref["pointer"]):
        assert cells[1:3] == [value[k] or "—" for k in ("frame", "wall_or_brace")], key
        if "Ok" in value["candidate"]:
            rank, ds = value["candidate"]["Ok"]
            assert cells[4].split()[0] == rank and float(cells[4].split()[1]) == ds, key
    elif ref["pointer"].startswith("/load_bases/"):
        assert cells[1:5] == [value[k].replace("\n", " ") for k in ("origin", "category", "condition", "source")], key
    elif ref["data"] == "data/analysis.json" and re.fullmatch(r"/\d+", ref["pointer"]):
        assert value["evidence_id"] == key
        if value["reactions"]:
            assert cells[3].split(" / ") == [force(n) for n in value["reactions"]["total_n"]], key
    elif "/displacements/" in ref["pointer"]:
        assert cells[1:] == [shown(v if i < 3 else v * 1000, 3) for i, v in enumerate(value)], key
    elif "/reactions/nodes/" in ref["pointer"]:
        assert cells[0] == str(value[0]) and cells[1:] == display_forces(value[1]), key
    elif "/wall_shares/" in ref["pointer"] and "/members/" in ref["pointer"]:
        assert cells[1] == str(value["element"]), key
        assert cells[2] == ("耐力壁側" if value["wall_group"] else "その他"), key
        assert cells[3] == force(value["shear_n"]) and cells[5] == shown(value["ratio"], 4), key
    elif re.fullmatch(r"/preparation/stories/\d+", ref["pointer"]):
        assert same_values(cells[1:3], [value["elevation"], value["height"]]), key
        assert cells[3:] == [force(value[k]) for k in ("calculated_weight", "weight", "cumulative_weight")], key
    elif ref["data"] == "data/analysis.json" and "/members/" in ref["pointer"]:
        forces = value[1] if "/at/" in ref["pointer"] else value[1]["at"][0][1]
        assert cells[2:] == display_forces(forces), key
    elif ref["data"] == "data/coverage.json":
        if "/details/" in ref["pointer"]:
            reason = value["reason"].replace("\n", " ")
            if value["verdict"] is not None:
                reason = "判定 " + ("OK" if value["verdict"] else "NG") + "　" + reason
            if value["adoption"]:
                reason = "採否 " + value["adoption"] + "　" + reason
            if value["calculation"]:
                reason = value["calculation"] + "　" + reason
            assert cells[2:] == [value["target"], value["element"], value["status"], reason], key
        else:
            for axis, cell in zip(("x", "y"), cells[4:], strict=True):
                assert value[axis]["status"] in cell, (key, axis)
                assert value[axis]["applicability"] in cell, (key, axis)
                assert all(gap in cell for gap in value[axis]["gaps"]), (key, axis)


def check_coverage(rows, locations, figures, options):
    expected = {f"{p}{i:02}" for p, count in (("C", 40), ("D", 5), ("R", 7), ("U", 13))
                for i in range(1, count + 1)}
    excluded = {f"C{i:02}" for i in (*range(8, 14), *range(35, 41))}
    assert len(rows) == 65 and {r["id"] for r in rows} == expected
    assert {r["id"] for r in rows if not r["in_scope"]} == excluded
    drawings = {f["file"] for f in figures}
    for item in rows:
        key = item["id"]
        assert "requirement-" + key in locations
        for axis in ("x", "y"):
            side = item[axis]
            route = options["route_" + axis]
            groups = {"Route1": "C", "Route2": "CDR", "Route3": "CDU"}
            assert side["in_route"] == (None if route == "Unspecified" else key[0] in groups[route])
            if key in excluded or side["in_route"] is False or side["status"] == "抜粋対象外":
                assert not any(side[k] for k in ("details", "gaps", "evidence_ids", "applicability")), key
            details = side["details"]
            assert set(side["evidence_ids"]) <= locations.keys(), key
            for d in details:
                if d["figure"]:
                    assert d["figure"] in drawings, key
                if d["evidence_id"]:
                    assert d["evidence_id"] in locations, key
            summary = side["summary"]
            assert summary["recorded"] == sum(d["status"] == "記録あり" for d in details), key
            assert summary["reference"] == sum(d["status"] in ("参考・対象外", "抜粋対象外", "不使用", "別量で比較") for d in details), key
            assert summary["failed"] == sum(d["verdict"] is False for d in details), key
            assert sum(summary[k] for k in ("recorded", "missing", "reference")) == len(details), key


def expand_histories(locations, data, files):
    tables = {}
    for parent, ref in list(locations.items()):
        if not re.fullmatch(r"/\d+/record/details/evaluation/(ds|capacity)", ref["pointer"]):
            continue
        _, i, _, _, _, field = ref["pointer"].split("/")
        point = data[ref["data"]][int(i)]["record"]["details"]["evaluation"][field]
        events = point["earlier_hinges"]
        history = ref.get("earlier_hinges")
        if not events:
            assert history is None, parent
            continue
        assert history and history["count"] == len(events), parent
        prefix = history["prefix"]
        chapter = files[ref["html"]]
        assert f'href="#{prefix}"' in chapter, parent
        start = chapter.index(f'<section class="block" id="{prefix}">')
        assert f'href="#{parent}"' in chapter[start:chapter.index("<tbody>", start)], parent
        ids = [prefix + str(j) for j in range(len(events))]
        identity = (ref["chapter"], i, point["run_id"], point["step"], json.dumps(events))
        if prefix in tables:
            other, stored = tables[prefix]
            assert other != field and point["run_id"] and stored == identity, parent
        else:
            tables[prefix] = field, identity
            for j, key in enumerate(ids):
                assert key not in locations, key
                locations[key] = {
                    "html": ref["html"], "markdown": ref["markdown"], "data": ref["data"],
                    "pointer": f'{ref["pointer"]}/earlier_hinges/{j}',
                }
        pos = history["backlink_start"]
        assert 0 <= pos <= len(ref["backlinks"]), parent
        ref["backlinks"][pos:pos] = ids


def verify(archive):
    data = {k: json.loads(archive.read(k)) for k in archive.namelist() if k.endswith(".json")}
    files = {
        k: archive.read(k).decode()
        for k in archive.namelist()
        if k.endswith((".md", ".html", ".svg"))
    }
    manifest = data["manifest.json"]
    schema = data[manifest["schema"]]
    assert manifest["schema_version"] == schema["properties"]["schema_version"]["const"]
    assert sorted(manifest["files"]) == sorted(archive.namelist())
    refs = data[manifest["references"]]
    for ref in refs["locations"].values():
        assert 0 <= ref["chapter"] < len(manifest["chapters"])
        ref.update(manifest["chapters"][ref["chapter"]])
        for name in ("figures", "related", "backlinks"):
            ref.setdefault(name, [])
    expand_histories(refs["locations"], data, files)
    assert manifest["report_id"] == refs["report_id"] == data[manifest["figures"]]["report_id"]
    pages = data.get(manifest.get("pages"))
    figures = data[manifest["figures"]]["figures"]
    file_pattern = schema["$defs"]["figures"]["properties"]["figures"]["items"]["properties"]["file"]["pattern"]
    for fig in figures:
        assert re.fullmatch(file_pattern, fig["file"]), fig["file"]
    assert sorted(f["file"] for f in figures) == sorted(k for k in files if k.endswith(".svg"))
    assert bool(pages) == any(k.endswith(".pdf") for k in archive.namelist())
    docs = {}
    if pages:
        assert pages["report_id"] == manifest["report_id"]
        assert pages["locations"].keys() == refs["locations"].keys()
        assert sorted(pages["figures"]) == sorted(f["id"] for f in figures)
        docs = {d["id"]: d for d in pages["documents"]}
    check_coverage(data["data/coverage.json"], refs["locations"], figures, manifest["options"])
    chapters = [
        compact(body.splitlines()[0].removeprefix("# "))
        for name, body in files.items()
        if name.startswith("markdown/")
    ]
    texts = pdf_pages(archive, pages["documents"], chapters) if pages else []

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
            assert not re.search(r'(?:href|src|data)="(?:[a-z]+:|//)', content, re.I), name
        if name.endswith(".md"):
            for line in content.splitlines():
                if "[根拠・逆引き](../" in line:
                    target = line.rsplit("](../", 1)[1].removesuffix(")|")
                    assert (name, target) not in rows
                    rows[name, target] = [unescape_md(s) for s in line.split("|")[1:-2]]
    # 増分解析の各ステップを取り出すたびに章全体を複製しない。
    starts = {
        name: {m[1]: m.end() for m in re.finditer(r' id="([^"]+)"', body)}
        for name, body in files.items() if name.endswith(".html")
    }
    for key, ref in refs["locations"].items():
        chapter = files[ref["html"]]
        start = starts[ref["html"]][key]
        row = chapter[start:chapter.index("</tr>", start)]
        if pages:
            (loc,) = pages["locations"][key]
            n, link = location(loc)
            assert f'href="{link}"' in row, key
        if "/earlier_hinges/" in ref["pointer"]:
            assert f'href="#{key}"' in row, key
        html_cells = re.findall(r"<td[^>]*>(.*?)</td>", row, re.S)[:-1]
        cells = [plain(c) for c in html_cells]
        assert cells and cells == rows.pop((ref["markdown"], ref["html"] + "#" + key)), key
        recorded(data, ref, key, cells)
        if not pages:
            continue
        body = table_body(n)
        if re.fullmatch(r"/positions/\d+", ref["pointer"]):
            assert f"検定比{cells[2]}／判定{cells[3]}" in body, (key, n)
        assert 0 <= body.find(compact(cells[0])) < len(texts[n - 1]), (key, n)
        for raw in html_cells:
            cell = plain(raw.replace("<li>", "•"))
            assert compact(cell) in body, (key, n, cell[:60])
    assert not rows, rows.keys()

    paper = "".join(texts)
    captions = {}
    for fig in figures if pages else []:
        key = fig["id"]
        caption = "図" + key + compact(fig["title"])
        n, _ = location(pages["figures"][key])
        assert caption in texts[n - 1], (key, n)
        captions[key] = paper.index(caption)
    ordered = sorted(figures, key=lambda f: captions[f["id"]]) if pages else figures
    for index, fig in enumerate(ordered):
        key = fig["id"]
        chapter = fig["chapter"]
        tag = f'<details class="figure" id="{key}"'
        body = files[chapter]
        start = body.index(tag)
        end = body.index(">", start)
        attrs = body[start + len(tag):end]
        assert attrs in ("", " open"), key
        if pages:
            n, link = location(pages["figures"][key])
            assert f'href="{link}"' in body[body.rindex("<a ", 0, start):start], key
        inline = body[end + 1:body.index("</details>", end)]
        assert f'href="../{fig["file"]}"' in inline, key
        assert f'<object type="image/svg+xml" data="../{fig["file"]}"' in inline, key
        assert "<svg " not in inline, key
        source = files[fig["file"]]
        classes = set(re.findall(r'\.c(\d+)\{', source))
        assert set(re.findall(r'class="c(\d+)"', source)) == classes, key
        svg = compact(plain(re.sub(r"<style>.*?</style>", "", source, flags=re.S)))
        md = files[chapter.replace("html/", "markdown/").replace(".html", ".md")]
        block = md.split(f'](../{fig["file"]})', 1)[1].split("\n- [", 1)[0]
        if pages:
            end = captions[ordered[index + 1]["id"]] if index + 1 < len(ordered) else len(paper)
            area = paper[captions[key]:end]
        for gap in fig["gaps"]:
            assert gap in unescape_md(block), (key, gap)
            value = compact(gap)
            assert value in svg and (not pages or value in area), (key, value[:60])

        # 荷重変形曲線の全点は SVG で照合し、印刷の記号明細は Ds・Qu の評価点を照合する。
        plot = fig.get("plot") or {}
        curves = plot.get("curves", [])
        marked = set()
        if curves:
            for curve in curves:
                for point in (curve["ds_index"], curve["qu_index"]):
                    if point is not None:
                        assert 0 <= point < curve["count"], key
                        marked.add(curve["start"] + point)
            samples = plot["samples"]
            assert len(samples) == len(fig["items"]), key
            assert marked == {i for i, sample in enumerate(samples) if sample["marked"]}, key
        for i, item in enumerate(fig["items"]):
            if item.get("target"):
                target = item["target"]
                ref = refs["locations"][target]
                anchor = ref["html"] + "#" + target
                assert f'href="../../{anchor}" target="_parent"' in source, key
            for value in map(compact, (item["label"], item["detail"])):
                assert value in svg, (key, value[:60])
                if pages and (not curves or i in marked):
                    assert value in area, (key, value[:60])
    print(f"{len(docs)} 巻　{len(texts)} 頁　根拠 {len(refs['locations'])} 件　図 {len(figures)} 件")


def compare_pair(electronic, combined):
    """同じ入力・実行・出力条件から連続生成した電子版と一式を比較する。"""
    def normalized(archive):
        manifest = json.loads(archive.read("manifest.json"))
        names = {k for k in archive.namelist() if k.startswith(("data/", "markdown/", "figures/"))}
        names.discard("data/pages.json")
        contents = {}
        for name in names:
            raw = archive.read(name).decode()
            if name.endswith(".json"):
                value = json.loads(raw)
                if isinstance(value, dict):
                    value.pop("report_id", None)
                contents[name] = value
            else:
                contents[name] = raw.replace(manifest["report_id"], "<ID>").replace(
                    str(manifest["generated_unix_ms"]), "<ms>")
        return contents

    assert "pages" not in json.loads(electronic.read("manifest.json"))
    assert "pages" in json.loads(combined.read("manifest.json"))
    left, right = normalized(electronic), normalized(combined)
    assert left.keys() == right.keys()
    for name, content in left.items():
        assert content == right[name], name


if __name__ == "__main__":
    if not __debug__ or len(sys.argv) < 2:
        sys.exit("python verify_report.py 電子計算書.zip 計算書一式.zip … （-O は使用不可）")
    if sys.argv[1] == "--pair":
        if len(sys.argv) != 4:
            sys.exit("python verify_report.py --pair 電子計算書.zip 計算書一式.zip")
        with ZipFile(sys.argv[2]) as electronic, ZipFile(sys.argv[3]) as combined:
            compare_pair(electronic, combined)
            verify(electronic)
            verify(combined)
    else:
        for path in sys.argv[1:]:
            with ZipFile(path) as archive:
                verify(archive)
