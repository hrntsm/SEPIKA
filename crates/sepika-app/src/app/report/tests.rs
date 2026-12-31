use super::*;
use crate::app::rc_beam_asymmetric_tests::input;
use serde_json::Value;
use std::io::Read;

fn beam() -> App {
    let mut app = App::default();
    assert!(app.load_model(input::model(true)));
    app.run_preparation();
    app.run_linear_static(LoadCaseId(0));
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    app
}

fn portal() -> App {
    let mut app = App::default();
    assert!(app.load_model(crate::sample::portal_frame()));
    app.generate_stories_action();
    app.run_seismic(SeismicDir::X);
    app
}

#[test]
fn 使用材料は部位ごとにまとめ材端断面を含めて未使用断面を除く() {
    use sepika_core::ids::{MaterialId, SectionId};
    let mut app = App::default();
    assert!(app.load_model(crate::sample::portal_frame()));
    let model = &mut app.core.model;
    for name in ["SN490", "未使用の鋼材"] {
        let mut material = model.materials[0].clone();
        material.id = MaterialId(model.materials.len() as u32);
        material.name = name.into();
        let mut section = model.sections[0].clone();
        section.id = SectionId(model.sections.len() as u32);
        section.name = format!("柱 {name}");
        section.material = Some(material.id);
        model.materials.push(material);
        model.sections.push(section);
    }
    model.set_member_end_sections(model.elements[0].id, [Some(SectionId(2)), None]);
    let files = Report::collect(&app).unwrap().files().unwrap();
    let md = &files["markdown/02_使用構造材料.md"];
    assert_eq!(md.matches("|鉄骨柱|").count(), 1);
    assert!(md.contains("|鉄骨柱|SN400B、SN490|"));
    assert!(md.contains("|鉄骨大梁|SN400B|"));
    let refs: Value = serde_json::from_str(&files["data/references.json"]).unwrap();
    let related = refs["locations"]["use-current-0"]["related"]
        .as_array()
        .unwrap();
    for id in [
        "section-current-0",
        "section-current-2",
        "material-current-0",
        "material-current-1",
    ] {
        assert!(related.iter().any(|v| v == id), "{id}");
    }
}

#[test]
fn 認定主筋の指定値を降伏強度と区別して記載する() {
    use sepika_core::{ids::MaterialId, model::MaterialCategory};
    let mut app = App::default();
    assert!(app.load_model(crate::sample::portal_frame()));
    let model = &mut app.core.model;
    let mut m = model.materials[0].clone();
    m.id = MaterialId(1);
    m.name = "USD685A".into();
    m.category = MaterialCategory::Rebar;
    m.fy = Some(685.0);
    m.approved_rebar.long_term_n_mm2 = Some(345.0);
    model.materials.push(m);
    let files = Report::collect(&app).unwrap().files().unwrap();
    let data: Value = serde_json::from_str(&files["data/model.json"]).unwrap();
    let input = &data["current"]["materials"][1];
    assert_eq!(input["fy"], 685.0);
    assert_eq!(input["approved_rebar"]["long_term_n_mm2"], 345.0);
    assert!(input["approved_rebar"]["short_term_n_mm2"].is_null());
    let md = &files["markdown/02_使用構造材料.md"];
    assert!(md.contains("長期用F") && md.contains("短期用F"));
    assert!(md
        .lines()
        .any(|row| row.contains("USD685A") && row.contains("345") && !row.contains("685.0")));
}

#[test]
fn 増分時の強度倍率は材種と用途で区別し入力欄を上書きしない() {
    use sepika_core::{ids::MaterialId, model::MaterialCategory};
    let mut app = App::default();
    assert!(app.load_model(crate::sample::portal_frame()));
    let model = &mut app.core.model;
    for (name, category, factor) in [
        ("SA440", MaterialCategory::Steel, None),
        ("任意鋼材", MaterialCategory::Steel, None),
        ("SD345", MaterialCategory::Rebar, Some(1.075)),
        ("SD490", MaterialCategory::Rebar, None),
        ("任意鉄筋", MaterialCategory::Rebar, None),
    ] {
        let mut m = model.materials[0].clone();
        m.id = MaterialId(model.materials.len() as u32);
        m.name = name.into();
        m.category = category;
        m.strength_factor = factor;
        model.materials.push(m);
    }
    let files = Report::collect(&app).unwrap().files().unwrap();
    let data: Value = serde_json::from_str(&files["data/model.json"]).unwrap();
    let materials = &data["current"]["materials"];
    let factors = |i: usize| &materials[i]["incremental_strength_factors"];
    assert_eq!(factors(0)["factor"], 1.1);
    assert_eq!(factors(1)["factor"], 1.05);
    assert_eq!(factors(2)["nominal_fy"], true);
    assert_eq!(factors(2)["factor"], 1.0);
    assert_eq!(factors(3)["main"], 1.075);
    assert_eq!(factors(3)["wall_vertical"], 1.075);
    assert_eq!(factors(3)["shear"], 1.0);
    assert_eq!(factors(4)["main"], 1.0);
    assert_eq!(factors(5)["main"], 1.0);
    assert_eq!(factors(5)["wall_vertical"], 1.1);
    assert_eq!(materials[3]["strength_factor"], 1.075);
    assert!(materials[5]["strength_factor"].is_null());
    let md = &files["markdown/02_使用構造材料.md"];
    assert!(md.contains("F ×1.05") && md.contains("公称fy ×1.0"));
    assert!(md.contains("主筋・壁縦筋 ×1.075、補強筋・壁横筋 ×1.0"));
}

#[test]
fn 断面性能は保存値をセンチメートル系で表示し未算定を補わない() {
    let mut app = App::default();
    assert!(app.load_model(crate::sample::portal_frame()));
    let s = &mut app.core.model.sections[0];
    s.area = 12345.6;
    s.iy = 123456789.;
    s.iz = 3456789.;
    s.property_basis.j = sepika_core::model::PropertyBasis::PendingShape;
    let files = Report::collect(&app).unwrap().files().unwrap();
    let md = &files["markdown/04_構造計算モデル.md"];
    assert!(md.contains("A (cm²)") && md.contains("Iy (cm⁴)"));
    let row = md
        .lines()
        .find(|l| l.contains("#properties-current-0"))
        .unwrap();
    assert!(
        row.contains("|123.46|") && row.contains("|12346|345.68|—|"),
        "{row}"
    );
    let model: Value = serde_json::from_str(&files["data/model.json"]).unwrap();
    assert_eq!(model["current"]["sections"][0]["area"], 12345.6);
    assert_eq!(model["current"]["sections"][0]["iy"], 123456789.);
}

#[test]
fn 同名組合せを区別して詳細選択を無視し編集後の検定を混ぜない() {
    let mut model = input::model(true);
    for id in [1, 2] {
        let mut combo = model.combinations[0].clone();
        combo.id = sepika_core::ids::LoadCombinationId(id);
        combo.display_only = id == 2;
        model.combinations.push(combo);
    }
    let mut app = App::default();
    assert!(app.load_model(model));
    app.run_static_all();
    let before = Report::collect(&app).unwrap();
    let loads = &before.checks.loads;
    assert_eq!(loads.len(), 3, "{:?}", before.gaps);
    assert_eq!(loads[0].name, loads[1].name);
    assert_ne!(loads[0].source_id, loads[1].source_id);
    assert_eq!(loads[2].status, "excluded");
    assert!(loads[2].source_id.is_none());
    let (_, rows) = before.chapters().unwrap();
    let c32 = rows.iter().find(|r| r.id == "C32").unwrap();
    assert!(c32
        .x
        .details
        .iter()
        .any(|d| d.target.contains("組合せ #2") && d.status == "参考・対象外"));
    for load in &loads[..2] {
        assert!(before.checks.positions.iter().any(|p| p.load == load.key));
        let source = before.sources.iter().find(|s| s.kind == load.key).unwrap();
        assert_eq!(source.terms.len(), 2);
        assert_eq!(source.terms[0].factor, 1.);
        assert!(source
            .terms
            .iter()
            .all(|t| before.sources.iter().any(|s| s.id == t.source_id)));
    }
    let frozen = serde_json::to_string(&before.checks).unwrap();
    assert!(app.select_check_detail(1));
    let selected = Report::collect(&app).unwrap();
    assert_eq!(serde_json::to_string(&selected.checks).unwrap(), frozen);
    app.core.model.combinations[0].terms[0].1 = -1.;
    assert!(Report::collect(&app).unwrap().checks.positions.is_empty());
}

#[test]
fn 計算概要では記録を文ごとに分けて部材の識別子は詳細リンクにだけ使う() {
    let app = beam();
    let mut report = Report::collect(&app).unwrap();
    let p = &mut report.checks.positions[0];
    p.ok = None;
    p.reason = Some("曲げの記録がありません。参考値 0.0091。別途照査 <確認>");
    let id = p.evidence_id.clone();
    let files = report.files().unwrap();
    let html = &files["html/00_計算概要.html"];
    let findings = html
        .split_once(r#"<table class="findings">"#)
        .unwrap()
        .1
        .split_once("</table>")
        .unwrap()
        .0;
    assert!(findings.contains("<span>判定なし</span><span>曲げの記録がありません。</span><span>参考値 0.0091。</span><span>別途照査 &lt;確認&gt;</span>"));
    assert!(findings.contains(&format!(r#"href="../html/07_断面検定.html#{id}""#)));
    assert!(findings.contains(">詳細を見る</a>"));
    assert_eq!(findings.matches(&id).count(), 1);
}

#[test]
fn 計算診断の専用表は内容と発生状況を同じ検索行に残す() {
    let app = App::default();
    let mut report = Report::collect(&app).unwrap();
    let mut section = DiagnosticSection::new(Scope::Design, Status::Current);
    section.add(
        sepika_core::diagnostic::Diagnostic::warning("D07043", "横補剛の強度・剛性を別途確認")
            .member(sepika_core::ids::ElemId(78))
            .at("i端"),
    );
    let group = &mut section.rows[0];
    group.occurrences = 3;
    group.steps = vec![0, 1, 770];
    group.peak_ratio = Some(0.75);
    report.diagnostics = vec![section];
    let files = report.files().unwrap();
    let html = &files["html/13_計算診断.html"];
    let (_, table) = html.split_once(r#"<table class="diagnostics">"#).unwrap();
    let (_, body) = table.split_once("<tbody>").unwrap();
    let (row, _) = body.split_once("</tr>").unwrap();
    assert!(row.contains("<td>WARN</td><td>D07043</td><td>部材 #78</td><td>i端</td><td>横補剛の強度・剛性を別途確認</td>"));
    assert!(
        row.contains(r#"<td class="number">3</td><td>0～1、770</td><td class="number">0.75</td>"#)
    );
}

#[test]
fn 計算書第13章は再読込後も非崩壊階の仮定を正負各方向に一度ずつ記載する() {
    use sepika_solver::nonlinear::pushover::PushoverSign::{Negative, Positive};
    use SeismicDir::{X, Y};

    let mut app = beam();
    for (dir, sign) in [
        (Y, Negative),
        (Y, Positive),
        (X, Positive),
        (X, Negative),
        (X, Negative),
    ] {
        app.invalidate_pushover_reviews(dir, sign);
        let mut section = DiagnosticSection::new(Scope::Holding(dir, sign), Status::Current);
        section.add(sepika_core::diagnostic::Diagnostic::warning(
            "D08018",
            format!("{dir:?}{} 第2層 柱脚の応力伝達を仮定", sign.label()),
        ));
        app.record_review(section);
    }
    let path = crate::app::tests::test_tmp().join("holding-sign.ovika");
    app.save_project_to(path.clone());
    let mut loaded = App::default();
    loaded.open_project_from(path);
    let files = Report::collect(&loaded).unwrap().files().unwrap();
    for key in ["html/13_計算診断.html", "data/diagnostics.json"] {
        let text = &files[key];
        assert_eq!(text.matches("D08018").count(), 4, "{key}");
        for case in ["X正加力", "X負加力", "Y正加力", "Y負加力"] {
            assert_eq!(
                text.matches(&format!("{case} 第2層 柱脚の応力伝達を仮定"))
                    .count(),
                1,
                "{key} {case}"
            );
        }
    }
}

#[test]
fn 未実行でも一式が閉じて診断の文字列を表やリンクとして解釈しない() {
    let mut app = App::default();
    app.calculation_error(Scope::Design, "a|b\n<script>[x](file)".to_owned());
    let path = std::env::temp_dir().join(format!("{}.zip", uuid::Uuid::new_v4()));
    let before = app.input_reference();
    app.save_calculation_report(&path).unwrap();
    assert_eq!(app.input_reference(), before);
    assert!(app.core.scoped.results.is_none());
    let bytes = std::fs::read(&path).unwrap();
    std::fs::remove_file(path).unwrap();
    let mut zip = zip::ZipArchive::new(std::io::Cursor::new(bytes)).unwrap();
    let mut files = BTreeMap::new();
    for i in 0..zip.len() {
        let mut file = zip.by_index(i).unwrap();
        let mut s = String::new();
        file.read_to_string(&mut s).unwrap();
        assert!(s.ends_with('\n') && !s.contains('\r'));
        let name = file.name().unwrap().into_owned();
        if name.ends_with(".json") {
            serde_json::from_str::<Value>(&s).unwrap();
        }
        assert!(files.insert(name, s).is_none());
    }
    let manifest: Value = serde_json::from_str(&files["manifest.json"]).unwrap();
    assert_eq!(manifest["scope"], "excerpt");
    let paths = manifest["files"].as_array().unwrap();
    assert_eq!(paths.len(), files.len());
    assert!(paths
        .iter()
        .all(|p| files.contains_key(p.as_str().unwrap())));
    assert_eq!(files["data/sources.json"], "[]\n");
    let md = &files["markdown/13_計算診断.md"];
    assert!(md.contains("今回失敗") && md.contains("未実行"));
    assert!(md.contains(r"a&#124;b &lt;script&gt;\[x\](file)"), "{md}");
    assert!(files["data/diagnostics.json"].contains("a|b\\n<script>"));
}

fn three_story_frame() -> App {
    three_story_frame_with(|_| {})
}

fn three_story_frame_with(configure: impl FnOnce(&mut sepika_core::model::Model)) -> App {
    use crate::geometry::{frame_model, BaseSupport, FrameSpec};
    let mut app = App::default();
    let mut model = frame_model(&FrameSpec {
        story_names: ["1F", "2F", "3F", "RF"].map(String::from).into(),
        x_spans: vec![6000.],
        base_support: BaseSupport::Fixed,
        ..Default::default()
    })
    .unwrap();
    let mut portal = crate::sample::portal_frame();
    crate::app::tests::use_standard_two_axis_panel_columns(&mut portal, &[]);
    let mut steel = portal.materials.remove(0);
    steel.id = sepika_core::ids::MaterialId(model.materials.len() as u32);
    for mut section in portal.sections {
        section.material = Some(steel.id);
        section.id = sepika_core::ids::SectionId(model.sections.len() as u32);
        model.sections.push(section);
    }
    model.materials.push(steel);
    for e in &mut model.elements {
        let [a, b] = [e.nodes[0], e.nodes[1]].map(|id| model.nodes[id.index()].coord[2]);
        e.section = Some(model.sections[1 + usize::from(a == b)].id);
    }
    configure(&mut model);
    assert!(app.load_model(model));
    app.run_preparation();
    app.sync_seismic_load_cases_action();
    for dir in [SeismicDir::X, SeismicDir::Y] {
        app.run_seismic(dir);
        assert_eq!(app.core.scoped.last_error, None);
    }
    app
}

#[test]
fn 三階建ては両方向とも屋上までの三層を順に描く() {
    let app = three_story_frame();
    let files = Report::collect(&app).unwrap().files().unwrap();
    for n in [1, 2] {
        let svg = &files[&format!("figures/drift/drift-{n:03}.svg")];
        let labels = ["1F-2F", "2F-3F", "3F-RF"];
        for name in labels {
            assert!(svg.contains(&format!(">{name}</text>")));
        }
        let points: Vec<_> = svg
            .split("<circle ")
            .skip(1)
            .filter_map(|s| s.split_once("<title>")?.1.split_whitespace().next())
            .collect();
        assert_eq!(points, labels);
    }
}

#[test]
fn 層別分布は一定の目盛りで限度上と範囲外を区別する() {
    let app = portal();
    let mut report = Report::collect(&app).unwrap();
    report.drift[0].angle = Some(0.005);
    let files = report.files().unwrap();
    let svg = &files["figures/drift/drift-001.svg"];
    for tick in ["0", "1/1000", "1/500", "3/1000", "1/250", "1/200"] {
        assert!(svg.contains(&format!(">{tick}</text>")));
    }
    let stories = &app.core.model.stories;
    assert!(svg.contains(&format!("{}-{}", stories[0].name, stories[1].name)));
    assert!(!svg.contains("上端階 FL"));
    assert!(!svg.contains("範囲外 0.005 rad"));
    report.drift[0].angle = Some(0.006);
    report.drift[0].ok = Some(false);
    let files = report.files().unwrap();
    let svg = &files["figures/drift/drift-001.svg"];
    assert!(svg.contains("範囲外 0.006 rad"));
    assert!(svg.contains("× 基準外") && svg.contains(">1/200</text>"));
}

#[test]
fn 算出方法は条項と採用条件を箇条書きで示し規準の式を載せない() {
    let mut app = portal();
    let mut info = ReportInfo::default();
    info.outline
        .insert("assumptions".into(), "支点はピン支持。\nA<B".into());
    info.outline.insert("standards".into(), "例示規準".into());
    app.set_calculation_report_info(info).unwrap();
    let files = Report::collect(&app).unwrap().files().unwrap();
    let conditions = "<ul><li>支点はピン支持。</li><li>A&lt;B</li></ul>";
    for page in [
        "index.html",
        "html/01_建築物概要.html",
        "markdown/01_建築物概要.md",
    ] {
        assert!(files[page].contains(conditions), "{page}");
    }
    assert!(files["html/01_建築物概要.html"].contains("<ul><li>例示規準</li></ul>"));
    for (chapter, clause, choice) in [
        (
            "10_層間変形角",
            "施行令第82条の2",
            "水平変位差の絶対値が最大",
        ),
        ("11_剛性率・偏心率等", "告示第1792号第7", "「柱平均」"),
        (
            "12_保有水平耐力",
            "施行令第82条の3第2号",
            "代表節点の加力方向変位の差",
        ),
    ] {
        for name in [chapter, "算出方法"] {
            let html = &files[&format!("html/{name}.html")];
            let md = &files[&format!("markdown/{name}.md")];
            for phrase in [clause, choice] {
                assert!(
                    html.split("<li>").skip(1).any(|s| s
                        .split_once("</li>")
                        .is_some_and(|(item, _)| item.contains(phrase))),
                    "{name} {phrase}"
                );
                assert!(
                    md.lines()
                        .any(|s| s.starts_with("- ") && s.contains(phrase)),
                    "{name} {phrase}"
                );
            }
            assert!(!html.contains("<math") && !md.contains("$$"));
        }
    }
    let data = &files["data/methods.json"];
    assert!(!data.contains("expression") && !data.contains("θ ="));
}

#[test]
fn 変位を再集計せず方向ごとに記録と不足を出す() {
    let mut app = portal();
    app.core.analysis_cfg.seismic_dir = SeismicDir::Y;
    let first = Report::collect(&app).unwrap();
    assert_eq!(first.drift.len(), 2);
    let x = &first.drift[0];
    assert_eq!(x.height_mm, Some(3500.));
    assert_eq!(x.limit, Some(0.005));
    let recorded = x.angle.unwrap();
    assert!(recorded > 0.0);
    assert_eq!(first.drift[1].angle, None);
    assert!(first.drift[1].reason.as_ref().unwrap().contains("Y方向"));
    let b = app.core.scoped.results.as_mut().unwrap();
    b.statics_mut()[0].1.disp.fill([0.; 6]);
    let report = Report::collect(&app).unwrap();
    assert_eq!(report.drift[0].angle, Some(recorded));
    let files = report.files().unwrap();
    let md = &files["markdown/10_層間変形角.md"];
    assert!(md.contains(" rad|1/200 rad|") && md.contains("Y方向"));
    assert!(md.contains("柱と耐震壁の両端") && md.contains("柱として一度だけ"));
    assert!(md.contains("最大位置") && md.contains("FL間高さ"));
    assert!(files["html/10_層間変形角.html"].contains("柱・耐震壁端の最大値"));
    let data: Value = serde_json::from_str(&files["data/drift.json"]).unwrap();
    assert_eq!(data[0]["angle"], recorded);
    app.core
        .scoped
        .results
        .as_mut()
        .unwrap()
        .calculation_records
        .drift
        .clear();
    let old = Report::collect(&app).unwrap();
    assert_eq!(old.drift[0].angle, None);
    assert!(old.drift[0].reason.as_ref().unwrap().contains("未記録"));
}

#[test]
fn 地震の両方向を保持し解析入力変更で現在値から除外する() {
    let mut app = portal();
    app.run_seismic(SeismicDir::Y);
    let report = Report::collect(&app).unwrap();
    assert!(report.drift.iter().all(|d| d.source_id.is_some()));
    for dir in [SeismicDir::X, SeismicDir::Y] {
        assert!(report.analysis.iter().any(|a| a.key
            == ResultInputKey::Static(StaticCaseKey::Seismic(dir))
            && a.reactions.is_some()));
    }
    assert_ne!(report.drift[0].source_id, report.drift[1].source_id);
    app.core.model.nodes[2].coord[0] += 10.;
    let stale = Report::collect(&app).unwrap();
    assert!(stale
        .drift
        .iter()
        .all(|d| d.angle.is_none() && d.reason.is_some()));
    assert!(stale.diagnostics.iter().any(|d| d.status == Status::Stale));
    assert!(stale.analysis.is_empty());
}

#[test]
fn 大梁の数値根拠から検定時配筋と応力源へ辿れ保存読込後も同じ判定になる() {
    let mut app = beam();
    let report = Report::collect(&app).unwrap();
    let checks = &report.checks;
    for xi in [0., 0.5, 1.] {
        let p = checks.positions.iter().find(|p| p.xi == xi).unwrap();
        assert_eq!(p.ok, Some(false));
        let c = p
            .components
            .iter()
            .find(|c| c.kind == CheckKind::Bending)
            .unwrap();
        assert_eq!(c.ok, Some(false));
        assert!((c.ratio.unwrap() - 1.13551).abs() < 0.0001);
        assert!((c.section_check.unwrap().forces[5].unwrap() - 45e6).abs() < 1e-5);
    }
    assert!(checks
        .positions
        .iter()
        .flat_map(|p| &p.components)
        .any(|c| c.governing));
    let design = report
        .sources
        .iter()
        .find(|s| Some(&s.id) == checks.source_id.as_ref())
        .unwrap();
    assert_eq!(
        design.upstream[0],
        *checks.loads[0].source_id.as_ref().unwrap()
    );
    let files = report.files().unwrap();
    let model: Value = serde_json::from_str(&files["data/model.json"]).unwrap();
    let inputs = &model["calculation_inputs"];
    let settings = &inputs[&design.snapshot_id]["settings"];
    assert!(settings["heavy_snow_zone"].is_boolean());
    assert!(settings["rc_damage_control"].is_boolean());
    assert!(settings.get("analysis").is_none());
    let upstream = report
        .sources
        .iter()
        .find(|s| s.id == design.upstream[0])
        .unwrap();
    let analysis = &inputs[&upstream.snapshot_id]["settings"];
    assert!(analysis["analysis"].is_object());
    assert!(analysis.get("period_s").is_some());
    assert!(analysis.get("rc_beam_checks").is_none());
    assert!(inputs
        .as_object()
        .unwrap()
        .values()
        .all(|v| v.get("model").is_none()));
    let m = &model["current"];
    assert_eq!(m["sections"][0]["name"], "G1");
    assert!(m["sections"][0]["shape"].to_string().contains("stirrup"));
    assert_eq!(m["materials"][0]["name"], "FC24");
    let path = std::env::temp_dir().join(format!("{}.ovika", uuid::Uuid::new_v4()));
    app.save_project_to(path.clone());
    let mut loaded = App::default();
    loaded.open_project_from(path.clone());
    std::fs::remove_file(path).unwrap();
    let restored = Report::collect(&loaded).unwrap();
    let after = restored.files().unwrap();
    assert_eq!(
        files["data/checks.json"], after["data/checks.json"],
        "{:?}",
        restored.gaps
    );
    assert_eq!(files["data/sources.json"], after["data/sources.json"]);
}

#[test]
fn 記録した判定を再検定せず実行の差し替えと契約不一致を除外する() {
    let mut app = beam();
    let b = app.core.scoped.results.as_mut().unwrap();
    let p = &mut b.calculation_records.design.as_mut().unwrap().positions[0];
    p.ratio = Some(1.0004);
    p.ok = Some(false);
    p.reason = Some("既知の超過・未検定あり".into());
    let report = Report::collect(&app).unwrap();
    assert_eq!(report.checks.positions[0].ratio, Some(1.0004));
    assert_eq!(report.checks.positions[0].ok, Some(false));
    let files = report.files().unwrap();
    for path in [
        "html/07_断面検定.html",
        "markdown/07_断面検定.md",
        "data/checks.json",
    ] {
        assert!(files[path].contains("1.0004"));
        assert!(files[path].contains("既知の超過・未検定あり"));
    }
    let b = app.core.scoped.results.as_mut().unwrap();
    b.reference_runs
        .iter_mut()
        .find(|(key, _)| matches!(key, ResultInputKey::Static(_)))
        .unwrap()
        .1 = "another".into();
    assert!(Report::collect(&app).unwrap().checks.positions.is_empty());
    let mut other = beam();
    other
        .core
        .scoped
        .results
        .as_mut()
        .unwrap()
        .design_contract_version = None;
    assert!(Report::collect(&other).unwrap().checks.positions.is_empty());
}

#[test]
fn 方向別のルート照合で全65項目を保持し未指定を推定しない() {
    let app = App::default();
    let report = Report::collect(&app).unwrap();
    let (_, rows) = report.chapters().unwrap();
    assert_eq!(rows.len(), 65);
    assert!(rows
        .iter()
        .all(|r| r.x.in_route.is_none() && r.y.in_route.is_none()));
    let ids: std::collections::HashSet<_> = rows.iter().map(|r| r.id).collect();
    for (prefix, n) in [('C', 40), ('D', 5), ('R', 7), ('U', 13)] {
        for i in 1..=n {
            assert!(ids.contains(format!("{prefix}{i:02}").as_str()));
        }
    }
    for (route_x, count) in [
        (ReportRoute::Route1, 40),
        (ReportRoute::Route2, 52),
        (ReportRoute::Route3, 58),
    ] {
        let report = Report::collect_with(
            &app,
            ReportOptions {
                route_x,
                route_y: ReportRoute::Route2,
                ..Default::default()
            },
        )
        .unwrap();
        let (_, rows) = report.chapters().unwrap();
        assert_eq!(
            rows.iter().filter(|r| r.x.in_route == Some(true)).count(),
            count
        );
        assert_eq!(
            rows.iter().filter(|r| r.y.in_route == Some(true)).count(),
            52
        );
        assert_eq!(
            rows.iter().find(|r| r.id == "R07").unwrap().y.status,
            "設計者確認待ち"
        );
    }
}

#[test]
fn 片方向の不足と抜粋対象外を区別し全形式から同じ章を除外する() {
    let app = portal();
    let options = ReportOptions {
        route_x: ReportRoute::Route3,
        route_y: ReportRoute::Route2,
        analysis: false,
        checks: false,
        metrics: false,
        holding: false,
        drift: true,
    };
    let report = Report::collect_with(&app, options).unwrap();
    let files = report.files().unwrap();
    let (chapters, _) = report.chapters().unwrap();
    let print = report.print_document(&chapters).unwrap();
    assert_eq!(print.omitted, ["06", "07・08", "11", "12"]);
    assert_eq!((print.route_x, print.route_y), ("ルート3", "ルート2"));
    assert_eq!(
        print.chapters.iter().map(|c| c.title).collect::<Vec<_>>(),
        [
            "00　計算概要",
            "計算書情報・設計者記述",
            "01　建築物概要・計算方針",
            "02　使用構造材料",
            "04　構造計算モデル",
            "05　荷重・外力",
            "10　層間変形角",
            "13　計算診断",
            "記載事項一覧",
            "算出方法と単位"
        ]
    );
    assert!(!files.keys().any(|path| path.starts_with("figures/checks/")));
    assert!(files["index.html"].contains("X ルート3　／　Y ルート2"));
    for path in [
        "html/06_応力解析.html",
        "markdown/06_応力解析.md",
        "data/analysis.json",
        "html/07_断面検定.html",
        "html/08_床板・二次部材.html",
        "html/11_剛性率・偏心率等.html",
        "html/12_保有水平耐力.html",
        "data/checks.json",
        "data/metrics.json",
        "data/holding.json",
        "markdown/07_断面検定.md",
        "markdown/08_床板・二次部材.md",
        "markdown/11_剛性率・偏心率等.md",
        "markdown/12_保有水平耐力.md",
    ] {
        assert!(!files.contains_key(path));
        assert!(!files["README.md"].contains(path));
        assert!(!files["index.html"].contains(path));
    }
    let coverage: Value = serde_json::from_str(&files["data/coverage.json"]).unwrap();
    let row = |id: &str| {
        coverage
            .as_array()
            .unwrap()
            .iter()
            .find(|r| r["id"] == id)
            .unwrap()
    };
    assert_eq!(row("C27")["x"]["status"], "抜粋対象外");
    assert!(files.keys().any(|k| k.starts_with("figures/drift/")));
    assert!(!files
        .keys()
        .any(|k| k.starts_with("figures/metrics/") || k.starts_with("figures/holding/")));
    assert!(!files.keys().any(|k| [
        "figures/forces/",
        "figures/reactions/",
        "figures/deformations/"
    ]
    .iter()
    .any(|prefix| k.starts_with(prefix))));
    assert_eq!(row("R06")["y"]["status"], "抜粋対象外");
    assert_eq!(row("R06")["x"]["status"], "指定ルート外");
    assert_eq!(row("D04")["x"]["status"], "数値記録あり");
    assert_eq!(row("D04")["y"]["status"], "未収録");
    let id = row("D04")["x"]["evidence_ids"][0].as_str().unwrap();
    assert!(files["markdown/10_層間変形角.md"].contains(id));
    assert!(files["data/drift.json"].contains(id));
    let manifest: Value = serde_json::from_str(&files["manifest.json"]).unwrap();
    for ch in manifest["chapters"].as_array().unwrap() {
        for key in ["markdown", "data"] {
            assert!(files.contains_key(ch[key].as_str().unwrap()));
        }
    }
}

#[test]
fn 剛性率と偏心率は静的解析時の記録を出力し再算定しない() {
    let mut app = portal();
    app.run_seismic(SeismicDir::Y);
    let b = app.core.scoped.results.as_mut().unwrap();
    let saved = b.calculation_records.metrics.as_mut().unwrap();
    assert_eq!(saved.rows[0].metric.rs, Ok(1.0));
    assert_eq!(saved.rows[0].metric.re, Ok(0.0));
    saved.rows[0].metric.factors = Some([1.13, 1.21]);
    saved.rows[0].metric.rs = Ok(0.5123);
    saved.rows[0].metric.rs_ok = Some(false);
    b.statics_mut()[0].1.disp.fill([0.; 6]);
    let report = Report::collect(&app).unwrap();
    assert_eq!(report.metrics.rows.len(), 2, "{:?}", report.gaps);
    assert_eq!(report.metrics.sources.len(), 2);
    let files = report.files().unwrap();
    let md = &files["markdown/11_剛性率・偏心率等.md"];
    assert!(md.contains("0.5123|基準外"));
    assert!(md.contains("1.13 / 1.21 / 1"));
    let idx: Value = serde_json::from_str(&files["data/figures.json"]).unwrap();
    let plots = idx["figures"].as_array().unwrap();
    let rs = plots
        .iter()
        .find(|f| f["plot"]["x"] == "剛性率 Rs")
        .unwrap();
    assert_eq!(
        rs["plot"]["samples"][0]["xy"],
        serde_json::json!([0.5123, 3500.0])
    );
    assert_eq!(rs["items"][0]["ink"], "Fail");
    assert!(plots.iter().any(
        |f| f["title"].as_str().unwrap().contains("重心・剛心位置図")
            && f["items"][0]["point_mm"] == serde_json::json!([3000., 0.])
    ));
    let data: Value = serde_json::from_str(&files["data/metrics.json"]).unwrap();
    assert_eq!(data["rows"][0]["metric"]["rs"]["Ok"], 0.5123);
    assert!(md.contains(data["rows"][0]["evidence_id"].as_str().unwrap()));
    app.core.model.nodes[2].coord[0] += 1.;
    assert!(Report::collect(&app).unwrap().metrics.rows.is_empty());
}

#[test]
fn 根拠の重複と失われた実行と未定義の方法を保存前に拒む() {
    let app = beam();
    let mut report = Report::collect(&app).unwrap();
    report.chapters().unwrap();
    report.checks.positions[1].evidence_id = report.checks.positions[0].evidence_id.clone();
    assert!(report.chapters().is_err());
    let mut report = Report::collect(&app).unwrap();
    report.sources[0].upstream.push("unknown".into());
    assert!(report.chapters().is_err());
    let mut report = Report::collect(&app).unwrap();
    report.checks.positions[0].components[0].method_id = "unknown";
    assert!(report.chapters().is_err());
}

#[test]
fn 層指標は未算定階をまたがず地階と参考値を分ける() {
    let mut app = portal();
    app.run_seismic(SeismicDir::Y);
    let mut report = Report::collect(&app).unwrap();
    let mut rows = Vec::new();
    let template = report.metrics.rows[0];
    let snapshot = report
        .sources
        .iter()
        .find(|s| s.kind == ResultInputKey::Static(StaticCaseKey::Seismic(SeismicDir::X)))
        .unwrap()
        .snapshot_id
        .clone();
    let stories = &mut report.inputs.get_mut(&snapshot).unwrap().model.stories;
    for i in 0..5u32 {
        if i > 0 {
            let mut floor = stories[1].clone();
            floor.id = StoryId(i + 1);
            floor.elevation = Some(3500. * f64::from(i + 1));
            stories.push(floor);
        }
        let mut row = template.clone();
        row.evidence_id = format!("metric-test-{i}");
        row.bottom = StoryId(i);
        row.top = StoryId(i + 1);
        row.metric.above_ground = i > 0;
        row.metric.re = if i == 2 {
            Err("測定記録なし".into())
        } else {
            Ok(0.125)
        };
        row.metric.re_ok = if i == 0 || i == 2 { None } else { Some(true) };
        row.metric.re_reference = Some(0.551);
        rows.push(row);
    }
    report.metrics.rows = rows.iter().collect();
    let files = report.files().unwrap();
    let index: Value = serde_json::from_str(&files["data/figures.json"]).unwrap();
    let fig = index["figures"]
        .as_array()
        .unwrap()
        .iter()
        .find(|f| f["plot"]["x"] == "偏心率 Re")
        .unwrap();
    let pts = &fig["plot"]["samples"];
    assert_eq!(pts[1]["xy"], serde_json::json!([0.125, 7000.0]));
    assert!(pts[2]["xy"].is_null());
    assert_eq!(pts[1]["join"], false);
    assert_eq!(pts[3]["join"], false);
    assert_eq!(pts[4]["join"], true);
    let svg = &files[fig["file"].as_str().unwrap()];
    assert!(
        svg.contains("地下・参考") && svg.contains("参考Re 0.551") && svg.contains("測定記録なし")
    );
    let (chapters, _) = report.chapters().unwrap();
    let print = report.print_document(&chapters).unwrap();
    let figure_id = fig["id"].as_str().unwrap();
    let items = print
        .chapters
        .iter()
        .flat_map(|c| &c.blocks)
        .find_map(|block| match block {
            sepika_pdf::Block::Figure { id, items, .. } if *id == figure_id => Some(items),
            _ => None,
        })
        .unwrap();
    assert!(items.iter().any(|i| i.detail.contains("参考Re 0.551")));
    if let Some(dir) = std::env::var_os("SEPIKA_REPORT_FIXTURES") {
        let layout = sepika_pdf::layout(&print).unwrap();
        let page = layout.figure_page(figure_id).unwrap();
        let path =
            std::path::PathBuf::from(dir).join(format!("metrics-{}.pdf", uuid::Uuid::new_v4()));
        std::fs::write(&path, layout.pdf(1).unwrap()).unwrap();
        eprintln!("偏心率図　{}　{page} 頁", path.display());
    }
}

fn assert_holding_drawings(app: &App, record: &calculation_records::HoldingRecord) {
    use sepika_solver::nonlinear::pushover::{HingeEvent, HingeLevel};
    let mut saved = record.clone();
    let e = saved.details.evaluation.as_mut().unwrap();
    let history = e.history.as_mut().unwrap();
    assert_eq!(history.series.len(), 1);
    let run = &mut history.series[0];
    assert_eq!(run.steps.len(), 7);
    assert!(run.missing_steps.is_empty());
    assert_eq!(run.steps[0].stories[0].angle_rad, Some(0.));
    e.ds.step = 1;
    e.ds.earlier_hinges = Some(vec![HingeEvent {
        step: 0,
        elem: ElemId(0),
        pos: 0.,
        level: HingeLevel::Crack,
        ductility: 2.4375,
    }]);
    e.capacity.earlier_hinges.clone_from(&e.ds.earlier_hinges);
    e.ds.hinges = vec![HingeEvent {
        step: 1,
        elem: ElemId(0),
        pos: 1.,
        level: HingeLevel::Yield,
        ductility: 3.125,
    }];
    e.capacity.hinges.clear();
    e.capacity.members[0].axial = -1234.25;
    let mut sections = [[0.; 6]; 3];
    sections[2][5] = -23456.125;
    e.capacity.members[0].member_section_forces = Some(sections);
    e.capacity
        .forces
        .iter_mut()
        .flatten()
        .next()
        .unwrap()
        .external_n = -4321.25;
    e.capacity.run_id = "別の増分解析".into();
    let mut another = run.clone();
    another.run_id.clone_from(&e.capacity.run_id);
    another.steps[2].stories[0].angle_rad = None;
    another.steps[3].stories[0].angle_rad = Some(-0.015625);
    another.steps[3].stories[0].shear_n = Some(-12345.);
    history.series.push(another);
    let floor_count = history.layers.len();
    let mut report = Report::collect(app).unwrap();
    report.holding[0].record = Some(&saved);
    let files = report.files().unwrap();
    let index: Value = serde_json::from_str(&files["data/figures.json"]).unwrap();
    let figures = index["figures"].as_array().unwrap();
    let find = |name: &str| {
        figures
            .iter()
            .find(|f| f["title"].as_str().unwrap().starts_with(name))
            .unwrap()
    };
    let refs: Value = serde_json::from_str(&files["data/references.json"]).unwrap();
    let holding: Value = serde_json::from_str(&files["data/holding.json"]).unwrap();
    let html = &files["html/12_保有水平耐力.html"];
    let (chapters, _) = report.chapters().unwrap();
    let print = report.print_document(&chapters).unwrap();
    let printed = |id: &str| {
        print
            .chapters
            .iter()
            .flat_map(|c| &c.blocks)
            .find_map(|b| match b {
                sepika_pdf::Block::Table { rows, .. } => rows.iter().find(|r| r.target == Some(id)),
                _ => None,
            })
            .unwrap()
    };
    for field in ["ds", "capacity"] {
        let parent = format!("{field}-{}", saved.evidence_id);
        let loc = &refs["locations"][&parent];
        let pointer = format!("/0/record/details/evaluation/{field}");
        assert_eq!(loc["pointer"], pointer);
        let history = &loc["earlier_hinges"];
        assert_eq!(history["count"], 1);
        let prefix = history["prefix"].as_str().unwrap();
        let id = format!("{prefix}0");
        assert!(refs["locations"].get(&id).is_none());
        assert_eq!(
            holding.pointer(&pointer).unwrap()["earlier_hinges"][0]["ductility"],
            2.4375
        );
        let start = history["backlink_start"].as_u64().unwrap() as usize;
        assert_eq!(printed(&parent).backlinks[start].id, id);
        assert_eq!(printed(&id).related[0].id, parent);
        assert_eq!(printed(&id).cells, ["0", "0", "0", "Crack", "2.4375"]);
        assert!(html.contains(&format!(r##"href="#{parent}""##)));
        assert!(html.contains(&format!(r##"href="#{prefix}""##)));
        assert!(html.contains(&format!(r#"<tr id="{id}">"#)));
        assert!(html.contains(&format!(r##"href="#{id}""##)));
        assert!(files["markdown/12_保有水平耐力.md"].contains(&format!(
            "2.4375|[根拠・逆引き](../html/12_保有水平耐力.html#{id})"
        )));
    }
    assert!(files["markdown/12_保有水平耐力.md"].contains("-0.02"));
    assert!(files["data/references.json"].contains("/capacity/members/0/member_section_forces/2"));
    let distribution = find("外力分布図　保有耐力比較用");
    assert_eq!(distribution["plot"]["samples"][0]["xy"][0], -4.32125);
    assert_eq!(distribution["evaluations"][0]["run_id"], "別の増分解析");
    assert!(files[distribution["file"].as_str().unwrap()].contains("-4.32"));
    assert!(files["markdown/12_保有水平耐力.md"].contains("-4.32"));
    assert!(files["html/12_保有水平耐力.html"].contains("-4.32"));
    let coverage: Value = serde_json::from_str(&files["data/coverage.json"]).unwrap();
    let details = |id: &str| {
        coverage
            .as_array()
            .unwrap()
            .iter()
            .find(|r| r["id"] == id)
            .unwrap()["x"]["details"]
            .as_array()
            .unwrap()
    };
    assert!(details("U07")
        .iter()
        .any(|d| d["figure"] == distribution["file"]));
    assert!(details("U13")
        .iter()
        .any(|d| d["status"] == "一部不足" && d["reason"].as_str().unwrap().contains("欠測")));
    let ds = find("ヒンジ図　Ds判定用");
    let qu = find("ヒンジ図　保有耐力比較用");
    for (id, expected, wrong) in [("U10", ds, qu), ("U12", qu, ds)] {
        assert!(details(id).iter().any(|d| d["figure"] == expected["file"]));
        assert!(!details(id).iter().any(|d| d["figure"] == wrong["file"]));
    }
    assert_eq!(ds["evaluations"][0]["step"], 1);
    assert_eq!(ds["items"][0]["label"], "降伏");
    assert_eq!(qu["items"][0]["label"], "事象なし");
    assert!(files[ds["file"].as_str().unwrap()].contains("塑性率 3.125"));
    assert!(files[find("部材応力図 N (kN)　保有耐力比較用")["file"]
        .as_str()
        .unwrap()]
    .contains("-1.23"));
    let all = find("各階の荷重変形関係");
    let curves = all["plot"]["curves"].as_array().unwrap();
    assert_eq!(curves.len(), floor_count * 2);
    for curve in curves {
        let start = curve["start"].as_u64().unwrap() as usize;
        assert_eq!(all["plot"]["samples"][start]["join"], false);
    }
    let offset = curves[floor_count]["start"].as_u64().unwrap() as usize;
    assert_eq!(all["plot"]["samples"][offset + 3]["join"], false);
    assert_eq!(all["plot"]["samples"][offset + 3]["xy"][1], -12.345);
    assert_eq!(curves[0]["ds_index"], 1);
    assert_eq!(curves[floor_count]["qu_index"], 6);
    let chart = &files[all["file"].as_str().unwrap()];
    assert!(chart.contains("層間変位 (mm)") && chart.contains("9 6"));
    let trace = figures
        .iter()
        .find(|f| {
            f["plot"]["y"] == "層せん断力 (kN)" && f["evaluations"][0]["run_id"] == "別の増分解析"
        })
        .unwrap();
    let samples = &trace["plot"]["samples"];
    assert_eq!(samples[3]["xy"], serde_json::json!([-0.015625, -12.345]));
    assert!(files["markdown/12_保有水平耐力.md"].contains("-1/64 ／ -12.35"));
    assert!(files["markdown/12_保有水平耐力.md"].contains("代表節点の加力方向変位の差"));
    let drift_svg = &files[trace["file"].as_str().unwrap()];
    assert!(drift_svg.contains("1/64") && !drift_svg.contains("-1/64"));
    assert!(!chart.contains("-12.35 kN"));
    let qun = all["plot"]["absolute_response"]["qun"].as_array().unwrap();
    let recorded = saved
        .details
        .evaluation
        .as_ref()
        .unwrap()
        .layers
        .iter()
        .filter(|l| l.comparison.is_ok())
        .count();
    assert_eq!(qun.len(), recorded);
    assert_eq!(chart.matches("必要保有水平耐力 Qun ").count(), recorded);
    assert_eq!(samples[3]["join"], false);
    assert_eq!(samples[1]["marked"], false);
    assert_eq!(samples[6]["marked"], true);
    let mut shared = saved.clone();
    let e = shared.details.evaluation.as_mut().unwrap();
    e.capacity.run_id.clone_from(&e.ds.run_id);
    e.capacity.step = e.ds.step;
    e.history.as_mut().unwrap().series.truncate(1);
    report.holding[0].record = Some(&shared);
    let files = report.files().unwrap();
    let refs: Value = serde_json::from_str(&files["data/references.json"]).unwrap();
    let html = &files["html/12_保有水平耐力.html"];
    assert_eq!(html.matches(r#"<tr id="h0-both-0">"#).count(), 1);
    assert_eq!(html.matches(r##"href="#h0-both-""##).count(), 2);
    assert_eq!(
        files["markdown/12_保有水平耐力.md"]
            .matches("#h0-both-0)")
            .count(),
        1
    );
    let (chapters, _) = report.chapters().unwrap();
    let print = report.print_document(&chapters).unwrap();
    let shared_row = print
        .chapters
        .iter()
        .flat_map(|c| &c.blocks)
        .find_map(|b| match b {
            sepika_pdf::Block::Table { rows, .. } => {
                rows.iter().find(|r| r.target == Some("h0-both-0"))
            }
            _ => None,
        })
        .unwrap();
    assert_eq!(shared_row.related.len(), 2);
    for field in ["ds", "capacity"] {
        let parent = format!("{field}-{}", shared.evidence_id);
        let loc = &refs["locations"][&parent];
        assert_eq!(loc["earlier_hinges"]["prefix"], "h0-both-");
        assert_eq!(
            loc["pointer"],
            format!("/0/record/details/evaluation/{field}")
        );
        assert!(shared_row.related.iter().any(|r| r.id == parent));
    }
    let mut changed = shared.clone();
    changed
        .details
        .evaluation
        .as_mut()
        .unwrap()
        .capacity
        .earlier_hinges
        .as_mut()
        .unwrap()[0]
        .ductility = 2.4375_f64.next_up();
    report.holding[0].record = Some(&changed);
    let files = report.files().unwrap();
    let html = &files["html/12_保有水平耐力.html"];
    assert!(html.contains("h0-ds-0") && html.contains("h0-capacity-0"));
    assert!(!html.contains("h0-both-"));
    let mut old = record.clone();
    old.details.evaluation.as_mut().unwrap().history = None;
    report.holding[0].record = Some(&old);
    let files = report.files().unwrap();
    assert!(files["markdown/12_保有水平耐力.md"].contains("部材座標が未記録"));
    assert!(!files["data/figures.json"].contains("ヒンジ図"));
    assert!(files["markdown/記載事項一覧.md"].contains("履歴・評価時の部材座標が未記録"));
    assert!(files["data/figures.json"].contains("必要保有水平耐力 Qun"));
    let mut bad = record.clone();
    bad.details
        .evaluation
        .as_mut()
        .unwrap()
        .history
        .as_mut()
        .unwrap()
        .series[0]
        .run_id = "不一致".into();
    report.holding[0].record = Some(&bad);
    assert!(report.validate().is_err());
}

pub(in crate::app) fn assert_negative_history(app: &App, run: &str, step: u32) {
    let report = Report::collect(app).unwrap();
    let files = report.files().unwrap();
    let index: Value = serde_json::from_str(&files["data/figures.json"]).unwrap();
    let f = index["figures"]
        .as_array()
        .unwrap()
        .iter()
        .find(|f| {
            f["plot"]["y"] == "ベースシア (kN)"
                && f["title"].as_str().unwrap().contains("X方向 負加力")
        })
        .unwrap_or_else(|| panic!("{:?}", report.gaps));
    let svg = &files[f["file"].as_str().unwrap()];
    assert!(svg.contains("両軸は絶対値"));
    assert!(svg.contains("M145 135V490M145 490H935"));
    assert_eq!(f["evaluations"][0]["run_id"], run);
    assert_eq!(f["evaluations"][1]["step"], step);
    assert!(f["plot"]["samples"]
        .as_array()
        .unwrap()
        .iter()
        .any(|p| p["marked"] == true && p["xy"][1].as_f64().is_some_and(|v| v < 0.)));
}

pub(in crate::app) fn assert_held_bond_failure(app: &mut App) {
    let report = Report::collect(app).unwrap();
    let evidence = report.holding[0]
        .record
        .unwrap()
        .details
        .evaluation
        .as_ref()
        .unwrap();
    assert_eq!(evidence.verdict(), Some(false));
    let review = evidence.capacity_review.as_ref().unwrap();
    assert!(review
        .failures
        .iter()
        .any(|s| s.contains("RC部材 ID 8") && s.contains("付着NG")));
    assert!(review.holds.iter().any(|s| s.contains("抵抗喪失時点")));
    let files = report.files().unwrap();
    let md = &files["markdown/12_保有水平耐力.md"];
    assert!(md.contains("保有水平耐力・RC付着の総合判定　NG"));
    assert!(md.contains("保留理由") && md.contains("手動指定") && md.contains("RC部材 ID 8"));

    let bundle = app.core.scoped.results.as_mut().unwrap();
    bundle.calculation_records.holding[0].contract -= 1;
    let stale = Report::collect(app).unwrap();
    assert!(stale.holding[0].record.is_none());
    assert!(stale.holding[0]
        .missing
        .as_deref()
        .unwrap()
        .contains("契約版"));
    assert!(!stale.files().unwrap()["markdown/12_保有水平耐力.md"]
        .contains("保有水平耐力・RC付着の総合判定　NG"));
}

pub(in crate::app) fn assert_held_shortfall(app: &App) {
    use sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose;
    let report = Report::collect(app).unwrap();
    assert_eq!(report.holding.len(), 4);
    let record = report.holding[0]
        .record
        .unwrap_or_else(|| panic!("{:?}", report.gaps));
    assert!(record.reason.as_ref().unwrap().contains("付着未確認"));
    if app.core.design_rank_auto && std::env::var_os("SEPIKA_REPORT_FIXTURES").is_some() {
        let snapshot = app
            .report_snapshot(
                ReportOptions::default(),
                ReportFormat::Combined,
                PrintOptions::default(),
            )
            .unwrap();
        save_fixture(&snapshot.generate().unwrap(), "holding");
    }
    assert_holding_drawings(app, record);

    let e = record.details.evaluation.as_ref().unwrap();
    assert_eq!(e.ds.purpose, EvaluationPurpose::Ds);
    assert_eq!(e.capacity.purpose, EvaluationPurpose::HoldingCapacity);
    assert!(e.layers[0].comparison.is_err());
    assert!(!e.layers[1].comparison.as_ref().unwrap().1.ok);
    assert!(report.holding[1..].iter().all(|r| r.record.is_none()));
    let files = report.files().unwrap();
    let md = &files["markdown/12_保有水平耐力.md"];
    assert!(md.contains("設計採用保留　確認事項") && md.contains("耐力不足"));
    assert!(
        md.lines()
            .any(|line| line.starts_with("- ") && line.contains("付着未確認")),
        "保留理由を計算書に箇条書きで表示"
    );
    for p in [&e.ds, &e.capacity] {
        assert!(md.contains(&format!("step {}", p.step)));
        assert!(p.hinges.iter().all(|h| h.step == p.step));
    }
    assert!(files["markdown/00_計算概要.md"].contains("層2"));
    let data: Value = serde_json::from_str(&files["data/holding.json"]).unwrap();
    assert_eq!(
        data[0]["record"]["details"]["evaluation"]["layers"][1]["comparison"]["Ok"][1]["ok"],
        false
    );
}

#[test]
fn 接合部の推奨と二軸の別途照査は集約し同じ節点の算定不能を残す() {
    use sepika_core::ids::NodeId;
    use sepika_design_jp::joint_wiring::{JointCheck, RcJointRole, RC_JOINT_BIAXIAL_NOTE};
    use sepika_design_jp::CheckOutcome;
    let mut app = beam();
    let b = app.core.scoped.results.as_mut().unwrap();
    let note = "接合部帯筋 D10、間隔 150 mm 以下";
    let other = "柱の材料が不明です";
    let mut add = |n, kind, reason: &str| {
        b.unassigned.joint_checks.push(JointCheck::new(
            NodeId(n),
            kind,
            "接合部(RC)",
            CheckOutcome::Skipped {
                reason: reason.into(),
            },
        ))
    };
    for node in [0, 1] {
        add(node, JointKind::RcHoopRecommendation, note);
        add(node, JointKind::RcBiaxial, RC_JOINT_BIAXIAL_NOTE);
    }
    add(
        1,
        JointKind::RcShear {
            axis: 0,
            positive_side: None,
            role: RcJointRole::SeparateReview,
        },
        &format!("{RC_JOINT_BIAXIAL_NOTE}。壁の応力伝達を確認"),
    );
    add(1, JointKind::RcInput, other);
    app.record_design_assessments();
    app.core.scoped.saved_diagnostics = app.recorded_diagnostics();
    let files = Report::collect(&app).unwrap().files().unwrap();
    let summary = &files["html/00_計算概要.html"];
    assert_eq!(summary.matches(note).count(), 1);
    assert_eq!(summary.matches(RC_JOINT_BIAXIAL_NOTE).count(), 2);
    assert_eq!(summary.matches("壁の応力伝達を確認").count(), 1);
    for key in ["html/13_計算診断.html", "markdown/07_断面検定.md"] {
        assert!(!files[key].contains(RC_JOINT_BIAXIAL_NOTE));
        assert!(files[key].contains(other));
    }
    assert_eq!(
        files["data/checks.json"]
            .matches(RC_JOINT_BIAXIAL_NOTE)
            .count(),
        3
    );
}

#[test]
fn 静的検定の接合部終局の共通案内だけを一度示し同じ種別の個別未検定は残す() {
    use sepika_core::ids::NodeId;
    use sepika_design_jp::{joint_wiring::JointCheck, CheckOutcome};

    let mut app = beam();
    let b = app.core.scoped.results.as_mut().unwrap();
    let individual = "接合部の定着長さが未指定です";
    for (node, reason) in [
        (0, RC_JOINT_ULTIMATE_STATIC_NOTICE),
        (1, RC_JOINT_ULTIMATE_STATIC_NOTICE),
        (0, individual),
    ] {
        b.unassigned.joint_checks.push(JointCheck::new(
            NodeId(node),
            JointKind::RcUltimate,
            "接合部終局(RC)",
            CheckOutcome::Skipped {
                reason: reason.into(),
            },
        ));
    }
    app.record_design_assessments();
    app.core.scoped.saved_diagnostics = app.recorded_diagnostics();
    let mut report = Report::collect(&app).unwrap();
    let files = report.files().unwrap();
    let summary = &files["html/00_計算概要.html"];
    assert_eq!(summary.matches("増分解析が未実行のため未算定").count(), 1);
    for key in [
        "html/00_計算概要.html",
        "markdown/07_断面検定.md",
        "html/13_計算診断.html",
        "data/figures.json",
        "data/coverage.json",
    ] {
        assert!(
            !files[key].contains(RC_JOINT_ULTIMATE_STATIC_NOTICE),
            "{key}"
        );
        assert!(files[key].contains(individual), "{key}");
    }
    assert_eq!(
        files["data/checks.json"]
            .matches(RC_JOINT_ULTIMATE_STATIC_NOTICE)
            .count(),
        2
    );
    assert_eq!(
        files["data/diagnostics.json"]
            .matches(RC_JOINT_ULTIMATE_STATIC_NOTICE)
            .count(),
        4
    );
    let refs: Value = serde_json::from_str(&files["data/references.json"]).unwrap();
    let last = report.checks.additional.last().unwrap();
    assert_eq!(
        refs["locations"][&last.record.evidence_id]["pointer"],
        "/additional/2"
    );

    report
        .diagnostics
        .iter_mut()
        .find(|s| s.stage == diagnostics::Stage::Pushover)
        .unwrap()
        .status = Status::Current;
    let files = report.files().unwrap();
    assert!(!files["html/00_計算概要.html"].contains("増分解析が未実行"));
    assert!(files["html/00_計算概要.html"].contains("終局検定は静的検定の対象外"));
}

#[test]
fn ルート3の壁の共通案内だけを集約し個別の未検定は残す() {
    use sepika_design_jp::wall_check::{WallCheck, WallCheckKind, WALL_ROUTE3_NOTICE};
    let mut app = portal();
    let b = app.core.scoped.results.as_mut().unwrap();
    for (id, reason) in [WALL_ROUTE3_NOTICE, WALL_ROUTE3_NOTICE, "壁筋が未指定です"]
        .into_iter()
        .enumerate()
    {
        b.unassigned.wall_checks.push(WallCheck {
            plate: None,
            elem: Some(ElemId(id as u32)),
            node: None,
            case: "短期".into(),
            kind: WallCheckKind::SafetyShear,
            shear_method: None,
            seismic_target: true,
            seismic_scope: None,
            skip_kind: None,
            reference_skeleton: None,
            outcome: sepika_design_jp::CheckOutcome::Skipped {
                reason: format!("耐震壁 ID {id}: {reason}"),
            },
        });
    }
    app.record_design_assessments();
    let files = Report::collect(&app).unwrap().files().unwrap();
    let overview = &files["markdown/00_計算概要.md"];
    assert_eq!(overview.matches(WALL_ROUTE3_NOTICE).count(), 1);
    assert!(overview.contains("RC壁の短期安全性照査（2件・未検定）"));
    assert!(overview.contains("壁筋が未指定です"));
    assert!(!files["markdown/07_断面検定.md"].contains(WALL_ROUTE3_NOTICE));
    assert_eq!(
        files["data/checks.json"]
            .matches(WALL_ROUTE3_NOTICE)
            .count(),
        2
    );
}

#[test]
fn 柱の検定比の下限と許容値超過を再読込後も検定表と計算書に残す() {
    use sepika_core::section_shape::{RebarSize, SectionShape};
    let mut model = crate::app::rc_column_boundary_tests::input::column_model(false, 0.);
    let Some(SectionShape::RcColumnRect { rebar, .. }) = &mut model.sections[0].shape else {
        unreachable!()
    };
    rebar.main_dia = RebarSize::DiameterMm(0.01);
    model.materials[0].fc = Some(1e-5);
    let mut app = App::default();
    assert!(app.load_model(model));
    app.run_preparation();
    app.run_linear_static(LoadCaseId(0));
    let bundle = app.core.scoped.results.as_mut().unwrap();
    for (_, forces) in &mut bundle.statics_mut()[0].1.member_forces[0].1.at {
        *forces = [f64::MAX, f64::MAX, 0., 0., 0., 0.];
    }
    app.run_design_check();
    let path = std::env::temp_dir().join(format!("{}.ovika", uuid::Uuid::new_v4()));
    app.save_project_to(path.clone());
    let mut restored = App::default();
    restored.open_project_from(path.clone());
    std::fs::remove_file(path).unwrap();

    let checks = &restored.current_design_results().unwrap().member_checks;
    let (rows, counts) = crate::check_view::member_rows(checks);
    assert_eq!(counts.ng, 3);
    let report = Report::collect(&restored).unwrap();
    for kind in [
        sepika_design_jp::CheckKind::AxialBending,
        sepika_design_jp::CheckKind::Shear,
    ] {
        assert!(rows.iter().any(|r| r.assessment.verdict() == Some(false)
            && r.components.iter().any(|c| c.kind == kind
                && c.ratio == f64::MAX
                && c.detail.contains("検定比の下限"))));
        assert!(report
            .checks
            .positions
            .iter()
            .flat_map(|p| &p.components)
            .any(|c| c.kind == kind && c.ok == Some(false) && c.ratio == Some(f64::MAX)));
    }
    let files = report.files().unwrap();
    for file in ["data/checks.json", "markdown/07_断面検定.md"] {
        assert!(files[file].contains("検定比の下限"));
    }
}

#[test]
fn 柱の数値根拠と接合部の未検定と耐力壁の対象外を区別する() {
    use sepika_design_jp::{
        joint_wiring::{JointCheck, JointKind},
        wall_check::{WallCheck, WallCheckKind},
        CheckOutcome,
    };
    let mut app = App::default();
    use crate::app::rc_column_boundary_tests::{input as column, reference};
    let mut model = column::column_model(false, 1.01 * reference::axial_limit_n(false));
    model.load_cases[0].nodal[0].values[0] = 1_000_000.;
    assert!(app.load_model(model));
    app.run_preparation();
    app.run_linear_static(LoadCaseId(0));
    let b = app.core.scoped.results.as_mut().unwrap();
    let skipped = CheckOutcome::Skipped {
        reason: "詳細未確認".to_string(),
    };
    b.unassigned.joint_checks.push(JointCheck::new(
        sepika_core::ids::NodeId(0),
        JointKind::RcInput,
        "柱梁接合部",
        skipped.clone(),
    ));
    b.unassigned.wall_checks.push(WallCheck {
        plate: None,
        elem: Some(ElemId(0)),
        node: None,
        case: "長期".into(),
        kind: WallCheckKind::AllowableShear,
        shear_method: None,
        seismic_target: false,
        seismic_scope: None,
        skip_kind: None,
        outcome: skipped,
        reference_skeleton: None,
    });
    app.record_design_assessments();
    let report = Report::collect(&app).unwrap();
    assert!(
        report
            .checks
            .positions
            .iter()
            .flat_map(|p| &p.components)
            .any(|c| c.method_id == "rc-column" && c.ok == Some(false)),
        "{:?}",
        report.gaps
    );
    let extra = &report.checks.additional;
    assert!(extra.iter().any(|a| a.method_id == "joint"
        && a.record.assessment == Some(sepika_design_jp::CheckAssessment::Unchecked)));
    assert!(extra
        .iter()
        .any(|a| a.method_id == "wall" && a.record.assessment.is_none()));
    let files = report.files().unwrap();
    let md = &files["markdown/07_断面検定.md"];
    for a in extra {
        assert!(md.contains(&a.record.evidence_id));
        assert!(files["data/figures.json"].contains(&a.record.evidence_id));
    }
    assert!(md.contains("詳細未確認") && md.contains("対象外"));
    assert!(files["data/figures.json"].contains("対象外"));
    assert!(files["data/figures.json"].contains("未検定"));
}

#[test]
fn 鉄骨門形架構の柱梁と層指標がプロジェクト再読込後も同じ根拠を指す() {
    let mut app = portal();
    app.run_seismic(SeismicDir::Y);
    app.run_linear_static(LoadCaseId(0));
    let before = Report::collect(&app).unwrap();
    for id in [0, 1, 2] {
        assert!(
            before
                .checks
                .positions
                .iter()
                .any(|p| p.member == ElemId(id)),
            "{:?}",
            before.gaps
        );
    }
    let c = before
        .checks
        .positions
        .iter()
        .flat_map(|p| &p.components)
        .find(|c| c.method_id == "steel")
        .unwrap();
    let files = before.files().unwrap();
    assert!(files["markdown/07_断面検定.md"].contains(&c.evidence_id));
    let path = std::env::temp_dir().join(format!("{}.ovika", uuid::Uuid::new_v4()));
    app.save_project_to(path.clone());
    let mut restored = App::default();
    restored.open_project_from(path.clone());
    std::fs::remove_file(path).unwrap();
    let after = Report::collect(&restored).unwrap();
    let saved = after.files().unwrap();
    for key in [
        "data/metrics.json",
        "data/checks.json",
        "markdown/07_断面検定.md",
        "markdown/11_剛性率・偏心率等.md",
    ] {
        assert_eq!(files[key], saved[key], "{key} {:?}", after.gaps);
    }
}

#[test]
fn 表紙は門形架構とエスケープした建物名を示す() {
    let mut app = App::default();
    assert!(app.load_model(crate::sample::portal_frame()));
    let info = ReportInfo {
        building: "A<棟>".into(),
        ..Default::default()
    };
    app.set_calculation_report_info(info.clone()).unwrap();
    let files = Report::collect(&app).unwrap().files().unwrap();
    assert!(files["index.html"].contains("A&lt;棟&gt;"));
    assert_eq!(files["index.html"].matches("<polyline ").count(), 3);
    assert!(files["index.html"].contains("線図で見る"));
    assert!(files["index.html"].contains(r#"class="profile""#));
    assert!(!files["html/04_構造計算モデル.html"].contains("架構パース"));
    assert!(html::cover(&Model::default(), &info).is_empty());
}

#[test]
fn 計算書は解析と検定があっても建物モデルを一度だけ掲載する() {
    let app = beam();
    let report = Report::collect(&app).unwrap();
    assert!(!report.checks.bars.is_empty());
    assert!(report.inputs.len() >= 2);
    let (chapters, _) = report.chapters().unwrap();
    let model = chapters
        .iter()
        .find(|c| c.title == "04　構造計算モデル")
        .unwrap();
    let sections: Vec<_> = model
        .figures()
        .filter(|f| f.file.starts_with("figures/sections/"))
        .collect();
    assert_eq!(sections.len(), app.core.model.sections.len());
    assert!(sections.iter().all(|f| !f
        .gaps
        .iter()
        .any(|gap| gap.contains("主筋中心の検定時記録なし"))));
    let files = report.files().unwrap();
    for (chapter, tables) in [
        ("02_使用構造材料", &["材料一覧", "材料の使用部位"][..]),
        (
            "04_構造計算モデル",
            &["拘束・支点ばね", "部材", "断面・配筋", "断面性能"][..],
        ),
    ] {
        let md = &files[&format!("markdown/{chapter}.md")];
        let html = &files[&format!("html/{chapter}.html")];
        for title in tables {
            assert_eq!(md.matches(&format!("## {title}\n")).count(), 1, "{title}");
            assert_eq!(
                html.matches(&format!("<h2>{title}</h2>")).count(),
                1,
                "{title}"
            );
        }
        assert!(!md.contains("生成時") && !md.contains("検定時入力"));
    }
}

#[test]
fn 全章と図面が同じ版の計算記録を参照し根拠を逆引きできる() {
    let app = beam();
    let report = Report::collect(&app).unwrap();
    let files = report.files().unwrap();
    let manifest: Value = serde_json::from_str(&files["manifest.json"]).unwrap();
    assert_eq!(manifest["report_id"], report.id);
    assert_eq!(manifest["schema_version"], 14);
    assert!(files["index.html"].contains("形式版 14"));
    assert!(files["index.html"].contains(&report.id));
    assert_eq!(
        files["data/checks.json"],
        serde_json::to_string(&report.checks).unwrap() + "\n"
    );
    assert_eq!(
        files["data/sources.json"],
        serde_json::to_string(&report.sources).unwrap() + "\n"
    );
    assert_eq!(
        files["data/drift.json"],
        serde_json::to_string(&report.drift).unwrap() + "\n"
    );
    for title in [
        "00_計算概要",
        "01_建築物概要",
        "02_使用構造材料",
        "04_構造計算モデル",
        "05_荷重・外力",
        "06_応力解析",
        "07_断面検定",
        "08_床板・二次部材",
        "10_層間変形角",
        "11_剛性率・偏心率等",
        "12_保有水平耐力",
        "13_計算診断",
        "記載事項一覧",
    ] {
        let html = format!("html/{title}.html");
        let md = format!("markdown/{title}.md");
        assert!(files["index.html"].contains(&html));
        assert!(files[html.as_str()].contains(&report.id));
        assert!(files["README.md"].contains(&md));
        assert!(manifest["chapters"]
            .as_array()
            .unwrap()
            .iter()
            .any(|ch| ch["html"] == html && ch["markdown"] == md));
    }

    let doc: Value = serde_json::from_str(&files["data/figures.json"]).unwrap();
    let idx: Value = serde_json::from_str(&files["data/references.json"]).unwrap();
    assert_eq!(doc["report_id"], report.id);
    let mut checked = false;
    for f in doc["figures"].as_array().unwrap() {
        let path = f["file"].as_str().unwrap();
        let svg = &files[path];
        assert!(svg.starts_with("<svg ") && svg.ends_with("</svg>\n"));
        assert!(svg.contains(&report.id));
        let chapter = &files[f["chapter"].as_str().unwrap()];
        assert!(chapter.contains(&format!(r#"<object type="image/svg+xml" data="../{path}""#)));
        assert!(!chapter.contains("<svg "));
        assert!(!svg.contains("NaN") && !svg.contains("<script"));
        if path.starts_with("figures/checks/") {
            checked = true;
            assert_ne!(f["snapshot"], "current");
        }
        for item in f["items"].as_array().unwrap() {
            if let Some(id) = item["target"].as_str() {
                let loc = &idx["locations"][id];
                assert!(loc["figures"].as_array().unwrap().iter().any(|p| p == path));
                assert!(svg.contains(&format!(
                    r#"href="../../{}#{id}" target="_parent""#,
                    manifest["chapters"][loc["chapter"].as_u64().unwrap() as usize]["html"]
                        .as_str()
                        .unwrap()
                )));
            }
        }
    }
    assert!(checked);
}

#[test]
fn 検定成分から算出方法と共通の材料をたどり材料から逆引きできる() {
    let app = beam();
    let report = Report::collect(&app).unwrap();
    let files = report.files().unwrap();
    let index: Value = serde_json::from_str(&files["data/references.json"]).unwrap();
    assert_eq!(index["report_id"], report.id);
    let manifest: Value = serde_json::from_str(&files["manifest.json"]).unwrap();
    let loc = &index["locations"];
    let p = &report.checks.positions[0];
    let c = p
        .components
        .iter()
        .find(|c| c.method_id == "rc-bending")
        .unwrap();
    let section = format!("section-current-{}", p.section.unwrap().0);
    let material = "material-current-0";
    let linked = |from: &str, to: &str| {
        assert!(
            loc[from]["related"]
                .as_array()
                .unwrap()
                .iter()
                .any(|v| v == to),
            "{from} → {to}"
        );
        assert!(
            loc[to]["backlinks"]
                .as_array()
                .unwrap()
                .iter()
                .any(|v| v == from),
            "{to} → {from}"
        );
    };
    linked(&section, material);
    linked(&p.evidence_id, &section);
    linked(&c.evidence_id, &p.evidence_id);
    linked(&c.evidence_id, "method-rc-bending");
    linked(
        &c.evidence_id,
        &format!("run-{}", report.checks.loads[0].source_id.as_ref().unwrap()),
    );
    linked(&format!("forces-{}", c.evidence_id), &c.evidence_id);
    linked("requirement-C31", &c.evidence_id);
    assert_eq!(loc[material]["pointer"], "/current/materials/0");
    let current = &loc["material-current-0"]["backlinks"];
    assert!(current.as_array().unwrap().iter().all(|id| {
        let id = id.as_str().unwrap();
        id.starts_with("section-current-")
            || id.starts_with("use-current-")
            || id == "requirement-C03"
            || (id.starts_with("detail-C02-")
                && manifest["chapters"][loc[id]["chapter"].as_u64().unwrap() as usize]["data"]
                    == "data/coverage.json")
    }));
    assert!(current
        .as_array()
        .unwrap()
        .iter()
        .any(|id| id.as_str().unwrap().starts_with("use-current-")));
    let page = &files["html/07_断面検定.html"];
    assert!(page.contains("1.1355"));
    assert!(page.contains(&format!(r##"<td><a href="#forces-{}""##, c.evidence_id)));
    assert!(page.contains(&format!(
        r#"<td><a href="../html/04_構造計算モデル.html#{section}""#
    )));
    assert!(files["html/02_使用構造材料.html"]
        .contains(&format!("html/04_構造計算モデル.html#{section}")));
}

#[test]
fn 全章と抜粋でリンクと根拠索引の掲載先が同梱ファイル内で解決する() {
    let app = portal();
    for options in [
        ReportOptions::default(),
        ReportOptions {
            checks: false,
            metrics: false,
            drift: false,
            holding: false,
            ..Default::default()
        },
    ] {
        let report = Report::collect_with(&app, options).unwrap();
        let files = report.files().unwrap();
        let data: BTreeMap<_, Value> = files
            .iter()
            .filter(|(k, _)| k.ends_with(".json"))
            .map(|(k, v)| (k.as_str(), serde_json::from_str(v).unwrap()))
            .collect();
        for (id, dest) in data["data/references.json"]["locations"]
            .as_object()
            .unwrap()
        {
            let chapter =
                &data["manifest.json"]["chapters"][dest["chapter"].as_u64().unwrap() as usize];
            let page = &files[chapter["html"].as_str().unwrap()];
            assert_eq!(page.matches(&format!(" id=\"{id}\"")).count(), 1);
            assert!(files.contains_key(chapter["markdown"].as_str().unwrap()));
            let target = &data[chapter["data"].as_str().unwrap()];
            let ptr = dest["pointer"].as_str().unwrap();
            assert!(target.pointer(ptr).is_some(), "{id} {ptr}");
        }
        for (path, body) in &files {
            let path = path.as_str();
            if !path.ends_with(".html") {
                continue;
            }
            for attribute in ["href=\"", "src=\""] {
                for part in body.split(attribute).skip(1) {
                    let url = part.split('"').next().unwrap();
                    let (relative, fragment) = url.split_once('#').unwrap_or((url, ""));
                    let target = if relative.is_empty() {
                        path
                    } else if path == "index.html" {
                        relative
                    } else {
                        relative.strip_prefix("../").unwrap()
                    };
                    assert!(files.contains_key(target), "{path} → {url}");
                    if !fragment.is_empty() {
                        assert!(
                            files[target].contains(&format!(" id=\"{fragment}\"")),
                            "{path} → {url}"
                        );
                    }
                }
            }
        }
        assert_eq!(files.contains_key("html/07_断面検定.html"), options.checks);
        assert_eq!(
            files.contains_key("html/11_剛性率・偏心率等.html"),
            options.metrics
        );
    }
}

#[test]
fn 本文と参照ラベルは入力文字列を命令として解釈しない() {
    let mut app = App::default();
    let mut model = input::model(true);
    model.materials[0].name = "材料</td><script>alert('x')</script>&\"".into();
    assert!(app.load_model(model));
    let report = Report::collect(&app).unwrap();
    let files = report.files().unwrap();
    for path in ["html/02_使用構造材料.html", "html/04_構造計算モデル.html"] {
        assert!(files[path].contains("&lt;script&gt;alert(&#39;x&#39;)&lt;/script&gt;&amp;&quot;"));
        assert!(!files[path].contains("<script>alert"));
    }
    assert!(!files["assets/report.js"].contains("fetch("));
    assert!(files["html/04_構造計算モデル.html"].contains("G1"));
}

#[test]
fn 重複した掲載先と抜粋で失われた参照を拒む() {
    let app = beam();
    let report = Report::collect(&app).unwrap();
    let mut chapters = report.chapters().unwrap().0;
    let duplicate = report.chapters().unwrap().0.pop().unwrap();
    chapters.push(duplicate);
    assert!(links::Index::build(&report.id, &chapters).is_err());
    chapters.pop();
    chapters.retain(|c| c.data != "data/methods.json");
    assert!(links::Index::build(&report.id, &chapters).is_err());
}

#[test]
fn 略図は階と通りへの所属を守り特殊文字をそのまま描画命令にしない() {
    use sepika_core::ids::NodeId;
    use sepika_core::model::{Axis, AxisGroup, AxisGroupKind, AxisSource};
    let mut m = crate::sample::portal_frame();
    for n in &mut m.nodes {
        n.story = Some(StoryId(if n.id.0 < 2 { 0 } else { 1 }));
    }
    m.axes = vec![AxisGroup {
        name: "A".into(),
        kind: AxisGroupKind::Parallel {
            origin: [0., 0.],
            angle_deg: 0.,
        },
        axes: vec![Axis {
            name: "Y1</text><script>".into(),
            distance: Some(0.),
            source: AxisSource::Manual,
            nodes: vec![NodeId(0), NodeId(2)],
        }],
    }];
    let mut app = App::default();
    assert!(app.load_model(m));
    let files = Report::collect(&app).unwrap().files().unwrap();
    let elev = files
        .iter()
        .find(|(p, _)| p.starts_with("figures/elevations/"))
        .unwrap()
        .1;
    assert!(!elev.contains("<script>"));
    assert!(elev.contains("Y1&lt;/text&gt;&lt;script&gt;"));
    assert!(elev.contains("section-current-0"));
    assert!(!elev.contains("section-current-1"));
    assert!(elev.contains("3500"));
    assert!(files["data/figures.json"].contains("部材 #2　全節点が所属する投影可能な通りなし"));
    assert!(files["html/04_構造計算モデル.html"].contains("2F　略伏図"));
}

#[test]
fn 表と図は検定時に記録した期間別最大の支配未確定を保つ() {
    let mut app = beam();
    let design = app
        .core
        .scoped
        .results
        .as_mut()
        .unwrap()
        .calculation_records
        .design
        .as_mut()
        .unwrap();
    let peak = design
        .positions
        .iter_mut()
        .find_map(|p| p.duration_peak.as_mut())
        .unwrap();
    peak.incomplete = true;

    let files = Report::collect(&app).unwrap().files().unwrap();
    let label = "期間別算定済み最大・支配未確定";
    assert!(files["markdown/07_断面検定.md"].contains(label));
    assert!(files
        .iter()
        .any(|(path, svg)| path.starts_with("figures/checks/") && svg.contains(label)));
}

fn beam_with_recorded_verdicts() -> App {
    let mut app = beam();
    let design = app
        .core
        .scoped
        .results
        .as_mut()
        .unwrap()
        .calculation_records
        .design
        .as_mut()
        .unwrap();
    assert!(design.bars.iter().any(|s| !s.centers_mm.is_empty()));
    assert!(design.positions.iter().any(|p| p.duration_peak.is_some()));
    design.bars.clear();
    for p in &mut design.positions {
        p.duration_peak = None;
    }
    design.positions[0].ratio = Some(1.0004);
    design.positions[0].ok = Some(false);
    design.positions[1].ratio = Some(0.5);
    design.positions[1].ok = None;
    app
}

#[test]
fn 部材の包絡が未確定でも照合件数と記載状況は位置ごとの判定を使う() {
    let mut app = beam_with_recorded_verdicts();
    let positions = &mut app
        .core
        .scoped
        .results
        .as_mut()
        .unwrap()
        .calculation_records
        .design
        .as_mut()
        .unwrap()
        .positions;
    for p in positions.iter_mut() {
        p.incomplete = true;
        p.ok = Some(true);
        p.reason = None;
    }
    positions[0].ok = Some(false);
    positions[0].reason = Some("一部の検定項目が未検定".into());
    positions[1].ok = None;
    let ids: Vec<_> = positions
        .iter()
        .take(3)
        .map(|p| format!("member-{}", p.id))
        .collect();
    let summary = app.report_summary(Default::default()).unwrap();
    assert!(
        summary.iter().any(|s| s.contains("未検定を含む 2）")),
        "{summary:?}"
    );
    let requirements = app.preview_calculation_report(Default::default()).unwrap();
    let details = &requirements
        .iter()
        .find(|r| r.id == "C28")
        .unwrap()
        .x
        .details;
    for (i, expected) in ["一部未検定", "判定なし", "検定済み"]
        .into_iter()
        .enumerate()
    {
        let row = details
            .iter()
            .find(|r| r.evidence_id.as_deref() == Some(ids[i].as_str()))
            .unwrap();
        assert_eq!(row.calculation, Some(expected));
    }
}

#[test]
fn 検定比図は丸め前の判定と期間別最大の記録を使い未記録の配筋位置を補わない() {
    let app = beam_with_recorded_verdicts();
    let files = Report::collect(&app).unwrap().files().unwrap();
    let index = &files["data/figures.json"];
    assert!(index.contains("× 1.000"));
    assert!(index.contains("1.0004　超過"));
    assert!(index.contains("0.5　未検定"));
    let preview = app
        .preview_calculation_report(ReportOptions::default())
        .unwrap();
    let c32 = preview.iter().find(|r| r.id == "C32").unwrap();
    assert!(c32.needs_review());
    assert!(c32
        .x
        .details
        .iter()
        .any(|d| d.status == "未検定" && d.figure.is_some()));
    assert!(!index.contains("期間別最大"));
    assert!(index.contains("主筋中心の検定時記録なし"));
}

#[test]
fn 上階の支点反力と反力モーメントを全支点合計と区別して出力する() {
    use sepika_core::{dof::Dof, ids::NodeId, model::NodalLoad};
    let mut model = crate::sample::portal_frame();
    model.nodes[2].restraint.set_fixed(Dof::Uz);
    model.nodes[2].restraint.set_fixed(Dof::Ry);
    model.load_cases[0].member.clear();
    model.load_cases[0].nodal = vec![NodalLoad::manual(
        NodeId(2),
        [0., 0., -12346., 0., -3200000., 0.],
    )];
    let mut app = App::default();
    assert!(app.load_model(model));
    app.generate_stories_action();
    app.run_linear_static(LoadCaseId(0));
    let report = Report::collect(&app).unwrap();
    assert_eq!(report.analysis.len(), 1, "{:?}", report.gaps);
    let a = &report.analysis[0];
    let reactions = a.reactions.as_ref().unwrap();
    assert_eq!(
        reactions
            .nodes
            .iter()
            .find(|(node, _)| *node == NodeId(2))
            .unwrap()
            .1,
        [0., 0., 12346., 0., 3200000., 0.]
    );
    assert_eq!(reactions.total_n, [0., 0., 12346.]);
    assert_eq!(reactions.nodes.len(), 3);
    let files = report.files().unwrap();
    let svg = files
        .iter()
        .find(|(path, body)| path.starts_with("figures/reactions/") && body.contains("2F　略伏図"))
        .unwrap()
        .1;
    assert!(
        svg.contains("支点反力図")
            && svg.contains("支点 #2")
            && svg.contains("Fz 12.35")
            && svg.contains("My 3.20")
            && svg.contains("kNm")
    );
    assert!(svg.contains(&format!("06_応力解析.html#{}", a.reaction_id(2))));
    assert!(!svg.contains("支点 #0"));
}

#[test]
fn 記録値を再集計せず欠落した反力を補完しない() {
    let mut app = portal_with_axes();
    let result = &mut app.core.scoped.results.as_mut().unwrap().statics_mut()[0].1;
    result.support_reactions.as_mut().unwrap().total_n[2] = 123456.75;
    result.member_forces[0].1.at[0].1 = [17654., -23000., 31000., -4030000., 5640000., -6750000.];
    result.disp[2] = [0.125, -0.0000001, 0., 0.00123456, 0., 0.];
    app.core.model.axes[0].axes[0].name = "編集後".into();
    let report = Report::collect(&app).unwrap();
    let files = report.files().unwrap();
    let md = &files["markdown/06_応力解析.md"];
    let (chapters, _) = report.chapters().unwrap();
    let print = report.print_document(&chapters).unwrap();
    let analysis = print
        .chapters
        .iter()
        .find(|c| c.title == "06　応力解析")
        .unwrap();
    assert!(analysis.blocks.iter().any(|b|matches!(b,sepika_pdf::Block::Table{rows,..} if rows.iter().any(|r|r.cells.iter().any(|c|c.contains("123.46"))))));
    assert!(analysis.blocks.iter().any(|b|matches!(b,sepika_pdf::Block::Figure{svg,items,..} if !svg.is_empty() && !svg.contains("href=") && items.iter().any(|i|i.detail.contains("X 0.125")))));
    assert!(md.contains("123.46"));
    assert!(md.contains("|17.65|-23.00|31.00|-4.03|5.64|-6.75|"));
    assert!(md.contains("|0.125|0.000|0.000|1.235|0.000|0.000|"));
    assert!(files["html/06_応力解析.html"].contains("Rx (mrad)"));
    let raw: Value = serde_json::from_str(&files["data/analysis.json"]).unwrap();
    assert_eq!(raw[0]["reactions"]["total_n"][2], 123456.75);
    assert_eq!(raw[0]["members"][0][1]["at"][0][1][3], -4030000.);
    assert_eq!(raw[0]["displacements"][2][3], 0.00123456);
    assert!(md.contains("編集後通り"));
    for (name, expected) in [
        ("N", "17.65"),
        ("Qy", "-23.00"),
        ("Qz", "31.00"),
        ("Mx", "-4.03"),
        ("My", "5.64"),
        ("Mz", "-6.75"),
    ] {
        assert!(
            files
                .iter()
                .any(|(path, svg)| path.starts_with("figures/forces/")
                    && svg.contains("編集後通り")
                    && svg.contains(&format!("{name} {expected} "))),
            "{name}"
        );
    }
    assert!(files
        .iter()
        .any(|(path, svg)| path.starts_with("figures/deformations/") && svg.contains("X 0.125")));
    let b = app.core.scoped.results.as_mut().unwrap();
    b.statics_mut()[0].1.support_reactions = None;
    b.calculation_records.layouts.clear();
    let report = Report::collect(&app).unwrap();
    let files = report.files().unwrap();
    let (chapters, _) = report.chapters().unwrap();
    let print = serde_json::to_string(&report.print_document(&chapters).unwrap()).unwrap();
    assert!(print.contains("支点反力の記録なし"));
    assert!(!print.contains("123.46"));
    assert!(files["markdown/06_応力解析.md"].contains("支点反力の記録なし"));
    assert!(!files.keys().any(|p| p.starts_with("figures/reactions/")));
    let raw: Value = serde_json::from_str(&files["data/analysis.json"]).unwrap();
    assert_eq!(raw.pointer("/0/reactions"), Some(&Value::Null));
}

#[test]
fn 組合せは読込時に復元し未合成のままなら出力時に合成しない() {
    let mut app = App::default();
    assert!(app.load_model(input::model(true)));
    app.run_static_all();
    let before = Report::collect(&app).unwrap();
    assert!(
        before
            .analysis
            .iter()
            .any(|a| matches!(a.key, ResultInputKey::Combo(_)) && a.reactions.is_some()),
        "{:?}",
        before.gaps
    );
    let data = serde_json::to_value(&before.analysis).unwrap();
    assert!(app.select_displayed_result(StaticKey::Case(
        app.core.scoped.results.as_ref().unwrap().statics[0].0
    )));
    assert_eq!(
        serde_json::to_value(&Report::collect(&app).unwrap().analysis).unwrap(),
        data
    );
    let path = std::env::temp_dir().join(format!("{}.ovika", uuid::Uuid::new_v4()));
    app.save_project_to(path.clone());
    let mut loaded = App::default();
    loaded.open_project_from(path.clone());
    std::fs::remove_file(path).unwrap();
    let restored = Report::collect(&loaded).unwrap();
    assert_eq!(serde_json::to_value(&restored.analysis).unwrap(), data);
    let b = loaded.core.scoped.results.as_mut().unwrap();
    let id = b.combos[0].1.id;
    let key = ResultInputKey::Combo(id);
    let saved = b
        .calculation_records
        .layouts
        .iter_mut()
        .find(|r| r.key == key)
        .unwrap();
    let run = std::mem::replace(&mut saved.terms[0].2, "別実行".into());
    let mismatch = Report::collect(&loaded).unwrap();
    assert!(!mismatch.analysis.iter().any(|a| a.key == key));
    assert!(mismatch
        .gaps
        .iter()
        .any(|g| g.contains("構成ケース・実効係数・実行IDが一致しません")));
    let b = loaded.core.scoped.results.as_mut().unwrap();
    b.calculation_records
        .layouts
        .iter_mut()
        .find(|r| r.key == key)
        .unwrap()
        .terms[0]
        .2 = run;
    b.combos[0].1.clear();
    let report = Report::collect(&loaded).unwrap();
    assert!(!report
        .analysis
        .iter()
        .any(|a| a.key == ResultInputKey::Combo(id)));
    assert!(report
        .gaps
        .iter()
        .any(|g| g.contains("組合せ応答の記録なし")));
    let (chapters, _) = report.chapters().unwrap();
    let print = report.print_document(&chapters).unwrap();
    assert!(serde_json::to_string(&print)
        .unwrap()
        .contains("組合せ応答の記録なし"));
    let rows = loaded
        .preview_calculation_report(ReportOptions::default())
        .unwrap();
    let c27 = rows.iter().find(|r| r.id == "C27").unwrap();
    assert!(c27
        .x
        .details
        .iter()
        .any(|d| d.target.contains(&format!("組合せ #{}", id.0))
            && d.status == "図面未作成"
            && d.figure.is_none()));
    report.files().unwrap();
    assert!(loaded.core.scoped.results.as_ref().unwrap().combos[0]
        .1
        .cached_response()
        .is_none());
}

fn portal_with_axes() -> App {
    use sepika_core::ids::NodeId;
    use sepika_core::model::{Axis, AxisGroup, AxisGroupKind, AxisSource};
    let mut m = crate::sample::portal_frame();
    m.axes = vec![
        AxisGroup {
            name: "Y".into(),
            kind: AxisGroupKind::Parallel {
                origin: [0., 0.],
                angle_deg: 0.,
            },
            axes: vec![Axis {
                name: "Y1".into(),
                distance: Some(0.),
                source: AxisSource::Manual,
                nodes: vec![NodeId(0), NodeId(1), NodeId(2), NodeId(3)],
            }],
        },
        AxisGroup {
            name: "X".into(),
            kind: AxisGroupKind::Parallel {
                origin: [0., 0.],
                angle_deg: -90.,
            },
            axes: vec![
                Axis {
                    name: "X1".into(),
                    distance: Some(0.),
                    source: AxisSource::Manual,
                    nodes: vec![NodeId(0), NodeId(2)],
                },
                Axis {
                    name: "X2".into(),
                    distance: Some(6000.),
                    source: AxisSource::Manual,
                    nodes: vec![NodeId(1), NodeId(3)],
                },
            ],
        },
    ];
    let mut app = App::default();
    assert!(app.load_model(m));
    app.generate_stories_action();
    app.run_linear_static(LoadCaseId(0));
    app
}

#[test]
fn 全体パースに続く応力図から材端と支点の記録を辿れる() {
    let app = portal_with_axes();
    let report = Report::collect(&app).unwrap();
    let files = report.files().unwrap();
    let html = &files["html/06_応力解析.html"];
    assert!(html.find("応力図 Mz　全体パース").unwrap() < html.find("応力図　Y　Y1通り").unwrap());
    let svg = &files["figures/moment-view/moment-view-001.svg"];
    assert!(svg.contains("#1764b4") || svg.contains("#c04c34"));
    let a = &report.analysis[0];
    let summary = files
        .iter()
        .find(|(path, svg)| path.starts_with("figures/forces-summary/") && svg.contains("Y1通り"))
        .unwrap()
        .1;
    assert!(summary.contains(&format!("#{}", a.member_id(a.members[0].0))));
    let labels = summary
        .split("</g>")
        .find(|g| g.contains(">#0 i</text>"))
        .unwrap();
    assert!(labels.contains(">Mz ") && labels.contains(">Qy "));
    assert!(!summary.contains("括弧はせん断力"));
    assert!(
        summary.contains("Fx ")
            && summary.contains("Fz ")
            && summary.contains("Qy ")
            && summary.contains("Mz ")
    );
    let page = &files["html/07_断面検定.html"];
    assert!(page.contains("全体パース"));
    assert!(files.iter().any(|(path, svg)| {
        path.starts_with("figures/checks/")
            && page.contains(&format!(r#"data="../{path}""#))
            && svg.contains("NM 軸＋曲げ")
            && svg.contains("Q ")
            && svg.contains("ξ=")
    }));
}

#[test]
fn 架構図と検定比図は同じ通り名を使い通りが未記録の検定は配置しない() {
    let mut app = portal_with_axes();
    app.core.model.axes[0].axes[0].name = "更新後".into();
    let files = Report::collect(&app).unwrap().files().unwrap();
    let elevation = &files["figures/elevations/elevations-003.svg"];
    assert_eq!(elevation.matches("<polyline ").count(), 3);
    assert!(elevation.contains("接合節点 #2"));
    assert!(files["html/04_構造計算モデル.html"].contains("更新後通り"));
    let page = &files["html/07_断面検定.html"];
    assert!(!page.contains("Y1通り"));
    assert!(page.contains("更新後通り　略軸組図"));
    assert!(files
        .iter()
        .any(|(path, svg)| path.starts_with("figures/checks/")
            && svg.contains("更新後通り")
            && svg.contains("部材 #0")
            && svg.contains("部材 #2")));
    app.core
        .scoped
        .results
        .as_mut()
        .unwrap()
        .calculation_records
        .design
        .as_mut()
        .unwrap()
        .axes
        .clear();
    let files = Report::collect(&app).unwrap().files().unwrap();
    let page = &files["html/07_断面検定.html"];
    assert!(!page.contains("略軸組図"));
    assert!(page.contains("配置外・記録状況"));
}

#[test]
fn 大梁中点を結ぶ小梁を表紙と所属階の略伏図に描き断面へリンクする() {
    let mut app = crate::app::result_contract_tests::direct_secondary_beam_app();
    let model = &mut app.core.model;
    for n in &mut model.nodes[..4] {
        n.story = Some(model.stories[0].id);
    }
    let cover = html::cover(model, &ReportInfo::default());
    assert_eq!(cover.matches("<polyline ").count(), 5);
    let report = Report::collect(&app).unwrap();
    let chapters = report.chapters().unwrap().0;
    let beams: Vec<_> = chapters
        .iter()
        .flat_map(document::Chapter::figures)
        .flat_map(|f| &f.items)
        .filter(|i| i.detail.starts_with("小梁 #0　"))
        .collect();
    assert_eq!(beams.len(), 1);
    assert_eq!(beams[0].point_mm, Some([2000., 2000.]));
    assert_eq!(beams[0].target.as_deref(), Some("section-current-0"));
}

#[test]
fn 壁開口は上下階の略伏図で同じ位置に投影する() {
    use figures::{Ink, Shape};
    let app = portal_with_opening();
    let report = Report::collect(&app).unwrap();
    let chapters = report.chapters().unwrap().0;
    let mut model_plans = 0;
    for f in chapters.iter().flat_map(document::Chapter::figures) {
        let mut count = 0;
        for shape in &f.shapes {
            if let Shape::Path(pts, Ink::OpeningPlan, _) = shape {
                assert_eq!(pts.as_slice(), &[[500., 0.], [1500., 0.]]);
                count += 1;
            }
        }
        if f.id.starts_with("plans-") {
            model_plans += 1;
            assert_eq!(count, 1);
        } else if f.id.starts_with("loads-") && f.title.contains("略伏図") {
            assert_eq!(count, 1);
        }
    }
    assert_eq!(model_plans, 2);
}

fn portal_with_opening() -> App {
    use sepika_core::{
        ids::{ElemId, NodeId},
        model::{ElementKind, WallAttr, WallOpening},
    };
    let mut app = portal_with_axes();
    let m = &mut app.core.model;
    let mut wall = m.elements[0].clone();
    let id = ElemId(m.elements.len() as u32);
    wall.id = id;
    wall.kind = ElementKind::Wall;
    wall.nodes = [NodeId(0), NodeId(1), NodeId(3), NodeId(2)]
        .into_iter()
        .collect();
    wall.section = None;
    m.elements.push(wall);
    m.wall_attrs.push(WallAttr {
        elem: id,
        opening_area: 0.,
        opening_weight: 0.,
        slit: Default::default(),
        openings: vec![WallOpening {
            reinforcement: None,
            width: 1000.,
            height: 2000.,
            offset: Some([500., 200.]),
        }],
        finish_intensity: 0.,
    });
    app
}

#[test]
fn 記載状況は確認と保存で一致し通り別に欠落と掲載図を区別する() {
    let mut app = portal_with_axes();
    let mut empty = app.core.model.axes[1].axes[1].clone();
    empty.name = "X3".into();
    empty.nodes.clear();
    app.core.model.axes[1].axes.push(empty);
    let options = ReportOptions {
        route_x: ReportRoute::Route3,
        route_y: ReportRoute::Route2,
        ..Default::default()
    };
    let preview = app.preview_calculation_report(options).unwrap();
    let files = Report::collect_with(&app, options)
        .unwrap()
        .files()
        .unwrap();
    let data: Value = serde_json::from_str(&files["data/coverage.json"]).unwrap();
    assert_eq!(serde_json::to_value(&preview).unwrap(), data);
    let item = |id: &str| preview.iter().find(|r| r.id == id).unwrap();
    assert_eq!(item("C14").x.details.len(), 2);
    let elevations = &item("C15").x.details;
    assert_eq!(elevations.len(), 4);
    assert!(elevations
        .iter()
        .any(|d| d.target.contains("X3通り") && d.status == "図面未作成" && d.figure.is_none()));
    assert!(item("C16")
        .x
        .details
        .iter()
        .any(|d| d.target.contains("部材 #")));
    let rows = &item("C27").x.details;
    let listings = [
        &files["html/記載事項一覧.html"],
        &files["markdown/記載事項一覧.md"],
    ];
    for listing in listings {
        assert!(listing.contains("X3通り"));
    }
    for axis in ["X1通り", "X2通り"] {
        let f = rows
            .iter()
            .find(|d| d.element == "応力図" && d.target.contains(axis))
            .unwrap();
        assert_eq!(f.status, "記録あり");
        let path = f.figure.as_ref().unwrap();
        assert!(files[path].contains(axis));
        for listing in listings {
            assert!(listing.contains(path));
        }
    }
    assert!(rows
        .iter()
        .any(|d| d.target.contains("X3通り") && d.status == "図面未作成" && d.figure.is_none()));
    assert!(rows
        .iter()
        .any(|d| d.element == "支点反力図" && d.figure.is_some()));
    assert!(item("U10").y.details.is_empty());
    assert!(item("R03").x.details.is_empty());
    assert!(item("C32")
        .x
        .details
        .iter()
        .any(|d| d.target.contains("短期")));
}

#[test]
fn 記載事項と支点反力図を往復でき欠落した掲載図は拒む() {
    use sepika_pdf::Block;
    let app = portal_with_axes();
    let report = Report::collect(&app).unwrap();
    let (mut chapters, _) = report.chapters().unwrap();
    let print = report.print_document(&chapters).unwrap();
    let blocks = print.chapters.iter().flat_map(|c| &c.blocks);
    let rows = blocks
        .clone()
        .filter_map(|b| match b {
            Block::Table { rows, .. } => Some(rows),
            _ => None,
        })
        .flatten();
    let requirement = rows
        .clone()
        .find(|r| r.target == Some("requirement-C27"))
        .unwrap();
    let detail = rows
        .clone()
        .find(|r| {
            r.figures.iter().any(|id| id.starts_with("reactions-"))
                && r.related.iter().any(|link| link.id == "requirement-C27")
        })
        .unwrap();
    assert!(requirement
        .backlinks
        .iter()
        .any(|link| Some(link.id) == detail.target));
    let (figure, id) = blocks
        .clone()
        .find_map(|b| match b {
            Block::Figure { id, items, .. }
                if detail.figures.contains(id) && id.starts_with("reactions-") =>
            {
                Some((*id, items[0].target.unwrap()))
            }
            _ => None,
        })
        .unwrap();
    assert!(rows
        .clone()
        .any(|r| r.target == Some(id) && r.figures.contains(&figure)));
    assert!(rows.clone().any(|r| r
        .jumps
        .iter()
        .any(|(_, id)| rows.clone().any(|dest| dest.target == Some(id.as_str())))));

    for chapter in &mut chapters {
        chapter
            .blocks
            .retain(|block| !matches!(block,document::Block::Figure(f) if f.id=="plans-001"));
    }
    assert!(links::Index::build(&report.id, &chapters).is_err_and(|s| s.contains("掲載図")));
}

#[test]
fn 印刷枠に収まらない記号は値を切らず全明細に残し図番号の重複を拒む() {
    let app = portal_with_axes();
    let report = Report::collect(&app).unwrap();
    let (mut chapters, _) = report.chapters().unwrap();
    let mut figures = chapters
        .iter_mut()
        .flat_map(|c| &mut c.blocks)
        .filter_map(|b| match b {
            document::Block::Figure(f) => Some(f),
            _ => None,
        });
    let f = figures
        .find(|f| f.items.iter().any(|i| i.point_mm.is_some()))
        .unwrap();
    let name = "長い記号を省略しないことを確認する";
    f.items
        .iter_mut()
        .find(|i| i.point_mm.is_some())
        .unwrap()
        .label = name.into();
    let id = f.id.clone();
    let print = report.print_document(&chapters).unwrap();
    assert!(print.chapters.iter().flat_map(|c|&c.blocks).any(|b|matches!(b,
        sepika_pdf::Block::Figure{id:current,svg,items,unplaced,..} if *current==id && *unplaced>0
            && !svg.contains(name) && items.iter().any(|i|i.label==name)
    )));
    let second = chapters
        .iter_mut()
        .flat_map(|c| &mut c.blocks)
        .find_map(|b| match b {
            document::Block::Figure(f) if f.id != id => Some(f),
            _ => None,
        })
        .unwrap();
    second.id = id;
    assert!(report
        .print_document(&chapters)
        .is_err_and(|e| e.contains("図面の重複")));
}

#[test]
fn 全章の計算書抜粋を図付きで単独のファイルに保存する() {
    let app = portal_with_axes();
    let path = std::env::temp_dir().join(format!("{}.pdf", uuid::Uuid::new_v4()));
    app.save_calculation_pdf(&path).unwrap();
    let bytes = std::fs::read(&path).unwrap();
    std::fs::remove_file(path).unwrap();
    assert!(bytes.starts_with(b"%PDF-"));
}

#[test]
fn 印刷できない文字があれば保存先と未実行の状態を保持する() {
    let mut app = App::default();
    app.calculation_error(Scope::Design, "記録\u{10ffff}".to_owned());
    let path = std::env::temp_dir().join(format!("{}.pdf", uuid::Uuid::new_v4()));
    std::fs::write(&path, b"previous").unwrap();
    let error = app.save_calculation_pdf(&path).unwrap_err();
    let before = std::fs::read(&path).unwrap();
    std::fs::remove_file(path).unwrap();
    assert!(error.contains("U+10FFFF"), "{error}");
    assert_eq!(before, b"previous");
    assert!(app.core.scoped.results.is_none());
}

#[test]
#[ignore = "全ケースの PDF 出力時間と紙面を手元で確認する"]
fn 門形架構の全ケースを計算した後に単独の出力時間を計測する() {
    let mut app = portal_with_axes();
    app.run_static_all();
    let path = std::env::temp_dir().join(format!("sepika-{}.pdf", uuid::Uuid::new_v4()));
    let started = std::time::Instant::now();
    app.save_calculation_pdf(&path).unwrap();
    let elapsed = started.elapsed();
    let size = std::fs::metadata(&path).unwrap().len();
    eprintln!("保存 {elapsed:?}　{size} バイト　{}", path.display());
}

fn example_info() -> ReportInfo {
    ReportInfo {
        project: "門形架構の検証工事".into(),
        building: "試験棟".into(),
        site: "試験敷地".into(),
        designer: "設計担当".into(),
        office: "検証設計事務所".into(),
        date: "2026年12月26日".into(),
        revision: 3,
        scope: "上部構造の抜粋".into(),
        load_bases: BTreeMap::new(),
        outline: BTreeMap::from([("usage".into(), "試験施設".into())]),
        notes: BTreeMap::from([("C07".into(), "検証用の記述です。\n<script>|[例]".into())]),
        reviews: BTreeMap::from([(
            "C07".into(),
            [
                RequirementReview {
                    reviewer: "確認者".into(),
                    date: "2026-12-26".into(),
                    reason: "適用範囲の照合".into(),
                    outside: false,
                    revision: Some(3),
                },
                RequirementReview::default(),
            ],
        )]),
        materials: vec![ReportMaterial {
            requirement: "C07".into(),
            title: "別紙の検討".into(),
            edition: "2".into(),
            author: "担当者".into(),
            location: "別冊 第5頁".into(),
            target: "上部構造".into(),
            reviewer: "確認者".into(),
            reviewed_on: "2026-12-26".into(),
            reviewed: true,
        }],
    }
}

#[test]
fn 表紙と記述を変更し再読込しても計算時の入力と検定の記録を維持する() {
    let mut app = beam();
    let input = app.input_reference();
    let report = Report::collect(&app).unwrap();
    let sources = serde_json::to_value(&report.sources).unwrap();
    let checks = serde_json::to_value(&report.checks).unwrap();
    assert!(!report.checks.positions.is_empty());
    app.core.scoped.staleness.unsaved_changes = false;
    app.set_calculation_report_info(example_info()).unwrap();
    assert_eq!(app.input_reference(), input);
    assert!(app.core.scoped.staleness.unsaved_changes);
    let mut invalid = example_info();
    invalid.notes.insert("C99".into(), "項目なし".into());
    assert!(app.set_calculation_report_info(invalid).is_err());
    assert_eq!(app.calculation_report_info(), &example_info());
    let path = std::env::temp_dir().join(format!("{}.ovika", uuid::Uuid::new_v4()));
    app.save_project_to(path.clone());
    app.set_calculation_report_info(example_info()).unwrap();
    assert!(!app.core.scoped.staleness.unsaved_changes);
    let mut restored = App::default();
    restored.open_project_from(path.clone());
    std::fs::remove_file(path).unwrap();
    assert_eq!(restored.calculation_report_info(), &example_info());
    for session in [&app, &restored] {
        let report = Report::collect(session).unwrap();
        assert_eq!(serde_json::to_value(&report.checks).unwrap(), checks);
        assert_eq!(serde_json::to_value(&report.sources).unwrap(), sources);
    }
    restored.load_model(crate::sample::portal_frame());
    assert_eq!(restored.calculation_report_info(), &ReportInfo::default());
}

#[test]
fn 出力開始時の記述と記載事項の掲載頁を分冊と一式で共有する() {
    let mut app = App::default();
    app.set_calculation_report_info(example_info()).unwrap();
    let snapshot = app
        .report_snapshot(
            ReportOptions::default(),
            ReportFormat::Combined,
            PrintOptions {
                pages_per_volume: std::num::NonZeroUsize::new(4),
                ..Default::default()
            },
        )
        .unwrap();
    app.set_calculation_report_info(ReportInfo::default())
        .unwrap();
    let output = snapshot.generate().unwrap();
    assert!(output.page_count() > 4);
    assert!(output.preview_svg(0).is_none());
    assert!(output.preview_svg(1).unwrap().contains("<svg"));
    assert!(output.preview_svg(output.page_count() + 1).is_none());
    let path = std::env::temp_dir().join(format!("{}.zip", uuid::Uuid::new_v4()));
    output.save(&path).unwrap();
    let bytes = std::fs::read(&path).unwrap();
    std::fs::remove_file(path).unwrap();
    let mut archive = zip::ZipArchive::new(std::io::Cursor::new(bytes)).unwrap();
    let mut read = |file: &str| {
        let mut body = String::new();
        archive
            .by_name(file)
            .unwrap()
            .read_to_string(&mut body)
            .unwrap();
        body
    };
    let manifest: Value = serde_json::from_str(&read("manifest.json")).unwrap();
    let pages: Value = serde_json::from_str(&read("data/pages.json")).unwrap();
    let refs: Value = serde_json::from_str(&read("data/references.json")).unwrap();
    let info: Value = serde_json::from_str(&read("data/report_info.json")).unwrap();
    let coverage: Value = serde_json::from_str(&read("data/coverage.json")).unwrap();
    assert_eq!(coverage[6]["id"], "C07");
    assert_eq!(coverage[6]["x"]["status"], "設計者確認待ち");
    assert_eq!(manifest["designer_review"], "unreviewed");
    assert_eq!(manifest["revision"], 3);
    assert_eq!(manifest["report_id"], pages["report_id"]);
    assert_eq!(refs["report_id"], pages["report_id"]);
    assert_eq!(info, serde_json::to_value(example_info()).unwrap());
    assert_eq!(
        refs["locations"]["outline-usage"]["pointer"],
        "/outline/usage"
    );
    assert_eq!(coverage[6]["review"], "登録資料確認済み");
    assert_eq!(refs["locations"]["note-C07"]["pointer"], "/notes/C07");
    assert_eq!(
        refs["locations"]["material-index-0"]["related"][0],
        "requirement-C07"
    );
    assert_eq!(
        refs["locations"]
            .as_object()
            .unwrap()
            .keys()
            .collect::<Vec<_>>(),
        pages["locations"]
            .as_object()
            .unwrap()
            .keys()
            .collect::<Vec<_>>()
    );
    let html = read("html/計算書情報.html");
    assert!(html.contains("<li>&lt;script&gt;") && !html.contains("<script>"));
    assert!(read("markdown/計算書情報.md").contains("別紙の検討"));
    let loc = &pages["locations"]["requirement-C07"][0];
    let docs = pages["documents"].as_array().unwrap();
    assert_eq!(docs[0]["page_count"], 4);
    assert_eq!(docs[1]["first_page"], 5);
    let dest = docs.iter().find(|d| d["id"] == loc["document"]).unwrap();
    assert_ne!(dest["id"], "volume-01");
    assert!(read("html/記載事項一覧.html").contains(&format!(
        "{}#page={}",
        dest["file"].as_str().unwrap(),
        loc["page"]
    )));
    assert_eq!(manifest["files"].as_array().unwrap().len(), archive.len());
    for doc in docs {
        let mut signature = [0; 5];
        archive
            .by_name(doc["file"].as_str().unwrap())
            .unwrap()
            .read_exact(&mut signature)
            .unwrap();
        assert_eq!(&signature, b"%PDF-");
    }
    assert!(app.core.scoped.results.is_none());
}

#[test]
#[ignore = "全ケースの分冊と掲載ページ索引を手元で照合する"]
fn 門形架構の一式を分冊で保存する() {
    let mut app = portal_with_axes();
    app.run_static_all();
    app.set_calculation_report_info(example_info()).unwrap();
    let snapshot = app
        .report_snapshot(
            ReportOptions::default(),
            ReportFormat::Combined,
            PrintOptions {
                pages_per_volume: std::num::NonZeroUsize::new(80),
                ..Default::default()
            },
        )
        .unwrap();
    save_fixture(&snapshot.generate().unwrap(), "portal");
}

fn save_fixture(output: &ReportOutput, name: &str) -> std::path::PathBuf {
    let dir = std::env::var_os("SEPIKA_REPORT_FIXTURES")
        .map(std::path::PathBuf::from)
        .unwrap_or_else(std::env::temp_dir);
    let path = dir.join(format!("{name}-{}.zip", uuid::Uuid::new_v4()));
    output.save(&path).unwrap();
    eprintln!("出力先　{}", path.display());
    path
}

#[test]
fn 別モデル読込後も出力開始時の記録値と判定と不足を一式に保持する() {
    let mut app = beam_with_recorded_verdicts();
    let result = &mut app.core.scoped.results.as_mut().unwrap().statics_mut()[0].1;
    result.support_reactions.as_mut().unwrap().total_n[2] = -123456.75;
    let snapshot = app
        .report_snapshot(
            ReportOptions::default(),
            ReportFormat::Combined,
            PrintOptions::default(),
        )
        .unwrap();
    assert!(app.load_model(crate::sample::portal_frame()));
    assert!(app.core.scoped.results.is_none());
    let output = snapshot.generate().unwrap();
    let path = save_fixture(&output, "beam");
    let bytes = std::fs::read(&path).unwrap();
    if std::env::var_os("SEPIKA_REPORT_FIXTURES").is_none() {
        std::fs::remove_file(path).unwrap();
    }
    let mut archive = zip::ZipArchive::new(std::io::Cursor::new(bytes)).unwrap();
    let mut read = |name: &str| std::io::read_to_string(archive.by_name(name).unwrap()).unwrap();
    let checks: Value = serde_json::from_str(&read("data/checks.json")).unwrap();
    let pages: Value = serde_json::from_str(&read("data/pages.json")).unwrap();
    let md = read("markdown/07_断面検定.md");
    let html = read("html/07_断面検定.html");
    for (i, ratio, ok, status) in [(0, 1.0004, Some(false), "超過"), (1, 0.5, None, "判定なし")]
    {
        let position = &checks["positions"][i];
        let id = position["evidence_id"].as_str().unwrap();
        assert_eq!(position["ratio"], ratio);
        assert_eq!(position["ok"].as_bool(), ok);
        let row = md
            .lines()
            .find(|row| row.ends_with(&format!("#{id})|")))
            .unwrap();
        assert!(row.contains(&format!("|{ratio}|{status}|")), "{row}");
        let row = html
            .split_once(&format!(" id=\"{id}\""))
            .unwrap()
            .1
            .split_once("</tr>")
            .unwrap()
            .0;
        assert!(
            row.contains(&format!(">{ratio}</a></td><td>{status}</td>")),
            "{row}"
        );
        let page = pages["locations"][id][0]["page"].as_u64().unwrap();
        assert!(row.contains(&format!("#page={page}\"")));
    }
    assert!(read("data/analysis.json").contains("-123456.75"));
    for name in ["html/06_応力解析.html", "markdown/06_応力解析.md"] {
        assert!(read(name).contains("-123.46"), "{name}");
    }
    let figures: Value = serde_json::from_str(&read("data/figures.json")).unwrap();
    let fig = figures["figures"]
        .as_array()
        .unwrap()
        .iter()
        .find(|f| f["items"].to_string().contains("1.0004　超過"))
        .unwrap();
    assert!(pages["figures"][fig["id"].as_str().unwrap()]["page"].is_number());
    let svg = read(fig["file"].as_str().unwrap());
    assert!(svg.contains("× 1.000") && svg.contains("1.0004　超過"));
    assert!(read("data/coverage.json").contains("未検定"));
    assert!(app.core.scoped.results.is_none());
}

#[test]
fn 対象外の十二項目を不足に含めず床板と二次部材を残す() {
    let app = App::default();
    let preview = app
        .preview_calculation_report(ReportOptions::default())
        .unwrap();
    let excluded: Vec<_> = preview
        .iter()
        .filter(|r| !r.in_scope)
        .map(|r| {
            assert!(!r.needs_review());
            assert_eq!(r.x.status, "SEPIKA対象外");
            assert_eq!(r.y.status, "SEPIKA対象外");
            assert!(r.x.in_route.is_none());
            r.id
        })
        .collect();
    assert_eq!(
        excluded,
        ["C08", "C09", "C10", "C11", "C12", "C13", "C35", "C36", "C37", "C38", "C39", "C40"]
    );
    assert!(preview
        .iter()
        .any(|r| r.id == "C33" && r.in_scope && r.needs_review()));
}

#[test]
fn 建物概要と資料確認が計算結果や方向別の不足を書き換えない() {
    let mut app = beam_with_recorded_verdicts();
    let mut info = example_info();
    info.outline.insert("unknown".into(), "入力".into());
    assert!(app.set_calculation_report_info(info).is_err());
    let mut info = example_info();
    info.materials[0].reviewer.clear();
    info.outline.insert("route_x".into(), "Xの根拠".into());
    app.set_calculation_report_info(info).unwrap();
    let rows = app
        .preview_calculation_report(ReportOptions::default())
        .unwrap();
    let item = |id| rows.iter().find(|r| r.id == id).unwrap();
    assert_eq!(item("C07").review, "登録資料要確認");
    assert!(item("C07").needs_review());
    assert!(item("C01")
        .x
        .details
        .iter()
        .any(|d| d.evidence_id.as_deref() == Some("outline-route_x")));
    assert!(!item("C01")
        .y
        .details
        .iter()
        .any(|d| d.evidence_id.as_deref() == Some("outline-route_x")));
    assert!(item("C28")
        .x
        .details
        .iter()
        .any(|d| d.status == "記録あり" && d.verdict == Some(false)));
    assert!(item("C29")
        .x
        .details
        .iter()
        .any(|d| d.status == "別量で比較"));
}

#[test]
fn 生成時に準備計算を更新せず古い記録を使わない() {
    let mut app = beam();
    let before = serde_json::to_vec(&app.core.scoped.preparation).unwrap();
    let expected: Value = serde_json::from_slice(&before).unwrap();
    assert!(expected.is_object());
    for stale in [false, true] {
        app.core.scoped.staleness.preparation_stale = stale;
        let report = Report::collect(&app).unwrap();
        let files = report.files().unwrap();
        let model: Value = serde_json::from_str(&files["data/model.json"]).unwrap();
        assert_eq!(
            model["preparation"],
            if stale { Value::Null } else { expected.clone() }
        );
        assert_eq!(
            serde_json::to_vec(&app.core.scoped.preparation).unwrap(),
            before
        );
        assert_eq!(app.core.scoped.staleness.preparation_stale, stale);
    }
}

#[test]
fn ゼロ応力でも許容値不使用の記録がなければ欠落を示す() {
    let app = beam_with_recorded_verdicts();
    for (unused, expected) in [
        (None, "未収録"),
        (
            Some(sepika_design_jp::UnusedLimit::BondZeroMoment),
            "不使用",
        ),
    ] {
        let check: SectionCheck = serde_json::from_value(serde_json::json!({
            "forces":[0.,0.,0.,0.,0.,0.],"side":"Continuous",
            "comparison":{"RcBond":{"demand_mpa":0.,"allowable_mpa":null,"long_term":true}},
            "unused_limit":unused
        }))
        .unwrap();
        let mut report = Report::collect(&app).unwrap();
        let c = report
            .checks
            .positions
            .iter_mut()
            .flat_map(|p| &mut p.components)
            .next()
            .unwrap();
        c.section_check = Some(&check);
        let id = c.evidence_id.clone();
        let (_, rows) = report.chapters().unwrap();
        let d = rows
            .iter()
            .find(|r| r.id == "C30")
            .unwrap()
            .x
            .details
            .iter()
            .find(|d| d.evidence_id.as_ref() == Some(&id))
            .unwrap();
        assert_eq!(d.status, expected);
        assert!(d.verdict.is_none());
    }
}

fn load_example() -> App {
    use sepika_core::{
        ids::{ElemId, NodeId},
        model::{LoadCase, LoadCaseKind::*, MemberLoad, MemberLoadKind, NodalLoad},
    };
    let mut app = portal_with_opening();
    let mut info = example_info();
    for (name, kind, category) in [
        ("積載", Live, ""),
        ("積雪", Snow, ""),
        ("風圧", Wind, ""),
        ("設備", Other, "特殊荷重"),
        ("水圧", Other, "土圧・水圧等"),
    ] {
        let id = app.core.model.load_cases.len() as u32;
        let case = LoadCase {
            id: LoadCaseId(id),
            name: name.into(),
            kind,
            origin: Default::default(),
            nodal: vec![NodalLoad::manual(NodeId(2), [0., 0., -1250., 0., 0., 0.])],
            member: vec![MemberLoad::manual(
                ElemId(2),
                [0., 0., -1.],
                MemberLoadKind::Distributed {
                    a: 500.,
                    b: 1500.,
                    w1: 2.,
                    w2: 3.,
                },
            )],
        };
        let mut b = LoadBasis {
            origin: "直接入力".into(),
            category: category.into(),
            condition: format!("{name}の検証用入力"),
            source: "照合用荷重表".into(),
            ..Default::default()
        };
        b.confirm(&case);
        info.load_bases.insert(id, b);
        app.core.model.load_cases.push(case);
    }
    app.set_calculation_report_info(info).unwrap();
    app
}

#[test]
fn 床荷重伏図を明細より先に開き床板から準備計算の値に戻れる() {
    let mut app = crate::app::result_contract_tests::direct_secondary_beam_app();
    for slab in &mut app.core.model.slabs {
        slab.reference_story = Some(app.core.model.stories[0].id);
        slab.plate.usage = Some(sepika_core::model::SlabUsage::Office);
    }
    app.run_preparation();
    let files = Report::collect(&app).unwrap().files().unwrap();
    let page = &files["html/05_荷重・外力.html"];
    let plan = page.find(r#"id="floor-loads-001" open"#).unwrap();
    assert!(plan < page.find("<table>").unwrap());
    let svg = &files["figures/floor-loads/floor-loads-001.svg"];
    assert!(svg.contains("架構 1.800 ／ 地震 0.800"));
    assert!(svg.contains("05_荷重・外力.html#slab-load-0"));
    app.core.scoped.staleness.preparation_stale = true;
    let stale = Report::collect(&app).unwrap().files().unwrap();
    assert!(!stale["html/05_荷重・外力.html"].contains("floor-loads-"));
}

#[test]
fn 地震力分布図で水平外力と層せん断力を区別して明細へリンクする() {
    let mut app = portal();
    let p = app.core.scoped.preparation.as_mut().unwrap();
    let row = &mut p.seismic.as_mut().unwrap().rows[0];
    row.pi = 12340.;
    row.qi = 56780.;
    let files = Report::collect(&app).unwrap().files().unwrap();
    let svg = &files["figures/seismic-loads/seismic-loads-001.svg"];
    assert!(svg.contains(">12.34 kN</text>"));
    assert!(svg.contains("層せん断力 Qi 56.78 kN"));
    assert!(svg.contains("05_荷重・外力.html#prep-ai-0"));
}

#[test]
fn 階をまたぐ斜材の荷重を伏図に重ねず通りの軸組図に示す() {
    use sepika_core::ids::{ElemId, NodeId};
    let mut app = load_example();
    let model = &mut app.core.model;
    let mut brace = model.elements[0].clone();
    brace.id = ElemId(model.elements.len() as u32);
    brace.kind = sepika_core::model::ElementKind::Brace;
    brace.nodes = [NodeId(0), NodeId(3)].into_iter().collect();
    let case = model
        .load_cases
        .iter_mut()
        .find(|c| c.name == "積雪")
        .unwrap();
    case.member[0].elem = brace.id;
    model.elements.push(brace);
    let report = Report::collect(&app).unwrap();
    let chapters = report.chapters().unwrap().0;
    let views: Vec<_> = chapters
        .iter()
        .flat_map(document::Chapter::figures)
        .filter(|f| f.title.contains("積雪") && f.items.iter().any(|i| i.label == "M1"))
        .collect();
    assert_eq!(views.len(), 1);
    assert!(views[0].title.contains("Y1通り　略軸組図"));
}

#[test]
fn 固定荷重と地震荷重は同じ部材に一つの記号を置き全明細への参照を残す() {
    use sepika_core::model::LoadCaseKind;
    let mut app = load_example();
    for (name, kind, xy, arrow) in [
        ("積雪", LoadCaseKind::Dead, [-2500., 0.], "← 2.50"),
        ("風圧", LoadCaseKind::Seismic, [0., 4250.], "↑ 4.25"),
    ] {
        let case = app
            .core
            .model
            .load_cases
            .iter_mut()
            .find(|l| l.name == name)
            .unwrap();
        case.kind = kind;
        case.nodal[0].values[..2].copy_from_slice(&xy);
        case.member.push(case.member[0].clone());
        let report = Report::collect(&app).unwrap();
        let chapters = report.chapters().unwrap().0;
        let f = chapters
            .iter()
            .flat_map(document::Chapter::figures)
            .find(|f| f.title.contains(name) && f.items.iter().any(|item| item.label == arrow))
            .unwrap();
        let members: Vec<_> = f
            .items
            .iter()
            .filter(|item| item.label.starts_with('M'))
            .collect();
        assert_eq!(members.len(), 2);
        assert!(members[0].point_mm.is_some());
        assert!(members[1].point_mm.is_none());
        assert!(members[1].target.as_deref().unwrap().ends_with("-member-1"));
    }
}

#[test]
fn 荷重分布は明細を参照し変更後の特殊荷重には以前の根拠を適用しない() {
    let mut app = load_example();
    let rows = app
        .preview_calculation_report(ReportOptions::default())
        .unwrap();
    for id in ["C18", "C20", "C21", "C23", "C24"] {
        assert!(
            rows.iter()
                .find(|r| r.id == id)
                .unwrap()
                .x
                .details
                .iter()
                .any(|d| d
                    .figure
                    .as_deref()
                    .is_some_and(|f| f.starts_with("figures/loads/"))),
            "{id}"
        );
    }
    let l = app
        .core
        .model
        .load_cases
        .iter_mut()
        .find(|l| l.name == "設備")
        .unwrap();
    l.nodal[0].values[2] = -1300.;
    let rows = app
        .preview_calculation_report(ReportOptions::default())
        .unwrap();
    assert!(rows
        .iter()
        .find(|r| r.id == "C24")
        .unwrap()
        .x
        .details
        .iter()
        .all(|d| d.figure.is_none()));
}

mod route_two {
    use crate::app::App;
    use sepika_core::ids::{ElemId, LoadCaseId, MaterialId, NodeId, SectionId};
    use sepika_core::model::{
        ElementKind, EndCondition, FrameSectionUse, LoadCase, LoadCaseKind, LoadCombination, Model,
    };
    use sepika_core::section_shape::SectionShape;
    include!("../../../tests/support/signed_earthquake.rs");

    pub(super) fn example() -> App {
        let mut app = route_two_input();
        app.run_combination(0);
        app.core.analysis_cfg.steel_route_two = true;
        app.run_design_check();
        app
    }
}

#[test]
fn ルート二の割増し記録だけで告示全体を適合としない() {
    let app = route_two::example();
    let report = Report::collect(&app).unwrap();
    assert!(report
        .checks
        .loads
        .iter()
        .any(|l| !l.route_two_stories.is_empty()));
    let rows = app
        .preview_calculation_report(ReportOptions::default())
        .unwrap();
    let r = rows.iter().find(|r| r.id == "R07").unwrap();
    assert!(r
        .x
        .details
        .iter()
        .any(|d| d.status == "別途照査" && d.verdict.is_none()));
    assert!(!r.y.details.iter().any(|d| d.element.contains("割増し")));
}

fn reinforced_example() -> App {
    use sepika_core::model::{FixedSlabReinforcement, SlabBars};
    let mut app = three_story_frame_with(|model| {
        use sepika_core::model::SupportMemberId;
        use sepika_core::section_shape::SectionShape;
        let sid = sepika_core::ids::SectionId(model.sections.len() as u32);
        let mut wide = SectionShape::SteelH {
            height: 400.,
            width: 400.,
            web_thick: 13.,
            flange_thick: 21.,
            root_r: Some(22.),
        }
        .to_section(sid, "梁 H-400x400x13x21".into());
        wide.frame_use = model.sections[2].frame_use;
        wide.material = model.sections[2].material;
        model.sections.push(wide);
        for i in 0..2 {
            let p = model.resolved_slab_placement(model.slabs[i].id).unwrap();
            for edge in [0, 2] {
                let SupportMemberId::Primary(id) = p.support_boundary[edge].support else {
                    panic!()
                };
                model.elements[id.index()].section = Some(sid);
            }
        }
    });
    let mut bars = [SlabBars::choices().nth(2).unwrap(); 6];
    bars[0] = SlabBars::choices().nth(3).unwrap();
    bars[3] = SlabBars::choices().last().unwrap();
    for (i, span_basis) in [
        sepika_core::model::SlabSpanBasis::default(),
        sepika_core::model::SlabSpanBasis::Clear,
    ]
    .into_iter()
    .enumerate()
    {
        let id = app.core.model.slabs[i].id;
        assert!(
            app.apply_model_edit(Box::new(sepika_edit::SetFixedSlabReinforcement {
                id,
                layout: Some(FixedSlabReinforcement { span_basis, bars })
            }))
        );
    }
    app.run_design_check();
    assert_eq!(app.core.scoped.last_error, None);
    app
}

#[test]
fn 床配筋の内法は支持材の偏心と回転に追随し離れた支持材を拒む() {
    use sepika_core::model::SlabSpanBasis::{BeamCenter, Clear};
    use sepika_core::model::SupportMemberId;
    use sepika_load::floor::slab_design_spans_mm;
    let mut model = three_story_frame().core.model.clone();
    let slab = model.slabs[0].clone();
    let p = model.resolved_slab_placement(slab.id).unwrap();
    let SupportMemberId::Primary(id) = p.support_boundary[3].support else {
        panic!()
    };
    let [a, b] = [p.top_boundary[0], p.top_boundary[1]];
    model.elements[id.index()].end_offsets_mm = [std::array::from_fn(|i| (b[i] - a[i]) / 120.); 2];
    assert_eq!(
        slab_design_spans_mm(&model, &slab, BeamCenter).unwrap(),
        [5950., 6000.]
    );
    assert_eq!(
        slab_design_spans_mm(&model, &slab, Clear).unwrap(),
        [5750., 5800.]
    );
    let rotate = |[x, y, z]: [f64; 3]| [0.6 * x - 0.8 * y, 0.8 * x + 0.6 * y, z];
    for n in &mut model.nodes {
        n.coord = rotate(n.coord);
    }
    for e in &mut model.elements {
        e.end_offsets_mm = e.end_offsets_mm.map(rotate);
    }
    let [x, y] = slab_design_spans_mm(&model, &slab, Clear).unwrap();
    assert!((x - 5750.).abs() < 1e-6 && (y - 5800.).abs() < 1e-6);
    model.elements[id.index()].end_offsets_mm = [[0., 0., -1000.]; 2];
    assert!(slab_design_spans_mm(&model, &slab, BeamCenter).is_err());
    assert!(slab_design_spans_mm(&model, &slab, Clear).is_err());
}

#[test]
fn 床配筋で小梁両側の内法を求め一方向伝達は未検定にする() {
    use sepika_core::model::{FixedSlabReinforcement, OneWayDir, SlabBars};
    let mut app = crate::app::result_contract_tests::direct_secondary_beam_app();
    let model = &mut app.core.model;
    for slab in &mut model.slabs {
        slab.plate.fixed_reinforcement = Some(FixedSlabReinforcement {
            span_basis: sepika_core::model::SlabSpanBasis::Clear,
            bars: [SlabBars::choices().next().unwrap(); 6],
        });
    }
    let (_, slabs, _) = sepika_design_jp::floor::floor_design_checks(model).unwrap();
    assert_eq!(slabs.len(), 2);
    for (_, s) in slabs {
        let mut spans = s.flexure.unwrap().spans_mm;
        spans.sort_by(f64::total_cmp);
        assert_eq!(spans, [1800., 3800.]);
    }
    model.slabs[0].plate.one_way = Some(OneWayDir::X);
    let (_, slabs, _) = sepika_design_jp::floor::floor_design_checks(model).unwrap();
    assert!(slabs[0].1.flexure.is_err());
    assert!(slabs[1].1.flexure.is_ok());
}

#[test]
fn 床配筋の六位置を伏図と明細に出力し再読込後の変更で旧記録を失効させる() {
    let mut app = reinforced_example();
    let slabs = &app.core.scoped.results.as_ref().unwrap().slab_checks;
    let (id, s) = &slabs[0];
    let id = *id;
    let center = s.flexure.as_ref().unwrap();
    let clear = slabs[1].1.flexure.as_ref().unwrap();
    assert_eq!(center.spans_mm, [6000.; 2]);
    assert_eq!(clear.spans_mm, [5800., 5600.]);
    assert_eq!(center.short_axis_label(), "X");
    assert_eq!(clear.short_axis_label(), "Y");
    assert_eq!(center.checks[0].depth_mm, 120.);
    assert_eq!(clear.checks[0].depth_mm, 103.);
    assert_eq!(clear.checks[3].depth_mm, 120.);
    assert!((center.checks[0].moment_nmm_per_mm + 9750.).abs() < 1e-6);
    assert!((clear.checks[0].moment_nmm_per_mm + 8493.333333).abs() < 1e-6);
    assert!(slabs[2].1.flexure.is_err());
    let files = Report::collect(&app).unwrap().files().unwrap();
    let plan = files
        .iter()
        .find(|(path, body)| {
            path.starts_with("figures/slab-plan/") && body.contains("#floor-slab-0")
        })
        .unwrap()
        .1;
    let html = &files["html/08_床板・二次部材.html"];
    for name in sepika_core::model::FixedSlabReinforcement::POSITIONS {
        assert!(plan.contains(name) && html.contains(name), "{name}");
    }
    let span_info = "床配筋の検定スパンには、内法寸法に代えて梁芯間寸法を使用しました。";
    let diagnostics = &files["html/13_計算診断.html"];
    assert_eq!(diagnostics.matches(span_info).count(), 1);
    let rows = app.recorded_diagnostics();
    let mut spans = rows
        .iter()
        .flat_map(|s| &s.rows)
        .filter(|g| g.diagnostic.code == "D07049");
    let info = spans.next().unwrap();
    assert_eq!(info.level(), "INFO");
    assert_eq!(info.diagnostic.position, Some(format!("床板 #{}", id.0)));
    assert_eq!(info.diagnostic.message, span_info);
    assert!(spans.next().is_none());
    assert!(html.contains("梁芯間 X 6000.0") && html.contains("内法 X 5800.0"));
    let second = &files["figures/slab-plan/slab-plan-002.svg"];
    assert!(second.contains("短手 Y") && second.contains("内法"));
    assert!(!files["figures/slab-plan/slab-plan-003.svg"].contains("短手"));
    assert!(plan.contains("短手 X") && plan.contains("梁芯間"));
    assert!(html.contains("D10・D13交互@100") && html.contains("D16@200"));
    assert!(plan.contains("#floor-slab-0-bar-5"));
    assert!(html.contains("RC規準2024 第10条2項") && !html.contains("<math"));
    let md = &files["markdown/08_床板・二次部材.md"];
    assert!(md.contains("- 周辺固定の長方形床") && !md.contains("195jA"));
    let path = std::env::temp_dir().join(format!("sepika-slab-bars-{}.ovika", std::process::id()));
    app.save_project_to(path.clone());
    let mut loaded = App::default();
    loaded.open_project_from(path.clone());
    std::fs::remove_file(path).unwrap();
    loaded.require_design_input().unwrap();
    assert_eq!(
        loaded.core.model.slabs[0].plate.fixed_reinforcement,
        app.core.model.slabs[0].plate.fixed_reinforcement
    );
    let mut layout = loaded.core.model.slabs[0]
        .plate
        .fixed_reinforcement
        .unwrap();
    assert_eq!(
        layout.span_basis,
        sepika_core::model::SlabSpanBasis::BeamCenter
    );
    assert_eq!(
        loaded.core.model.slabs[1]
            .plate
            .fixed_reinforcement
            .unwrap()
            .span_basis,
        sepika_core::model::SlabSpanBasis::Clear
    );
    layout.span_basis = sepika_core::model::SlabSpanBasis::Clear;
    assert!(
        loaded.apply_model_edit(Box::new(sepika_edit::SetFixedSlabReinforcement {
            id,
            layout: Some(layout)
        }))
    );
    assert!(loaded.require_design_input().is_err());
    assert!(!loaded.core.scoped.staleness.results_stale);
    loaded.run_design_check();
    loaded.require_design_input().unwrap();
    let checked = &loaded.core.scoped.results.as_ref().unwrap().slab_checks;
    assert_eq!(checked[0].1.flexure, checked[1].1.flexure);
    assert!(!loaded
        .recorded_diagnostics()
        .iter()
        .flat_map(|s| &s.rows)
        .any(|g| g.diagnostic.code == "D07049"));
}

fn floor_example() -> App {
    let mut app = crate::app::result_contract_tests::direct_secondary_beam_app();
    app.run_design_check();
    app
}

#[test]
fn 床の伏図は必要鉄筋量と小梁全体と端部接合の記録を分ける() {
    let mut app = crate::app::result_contract_tests::direct_secondary_beam_app();
    app.run_design_check();
    let results = app.core.scoped.results.as_mut().unwrap();
    results.slab_checks[0].1.as_req_per_m = 456.78;
    let beam = &mut results.beam_checks[0].2;
    beam.bending_ratio = 0.3123;
    beam.bolts.as_mut().unwrap().ratios = [Some(0.1324), Some(0.4231)];
    let files = Report::collect(&app).unwrap().files().unwrap();
    let slab = &files["figures/slab-plan/slab-plan-001.svg"];
    assert!(slab.contains("456.8 mm²/m") && slab.contains("#floor-slab-0"));
    let plan = &files["figures/secondary-plan/secondary-plan-001.svg"];
    for text in [
        "共通する基準階",
        "M 0.3123",
        "i端接合 ○ 0.1324",
        "j端接合 ○ 0.4231",
        "#secondary-0",
    ] {
        assert!(plan.contains(text), "{text}");
    }
}

#[test]
fn 床板と小梁の検定時の値を再算定せず出力する() {
    let mut app = floor_example();
    let results = app.core.scoped.results.as_mut().unwrap();
    let b = &mut results.beam_checks[0].2;
    assert_eq!(b.deflection_limit_denom, Some(300.));
    let t = b.transfer.as_mut().unwrap();
    assert!(t.primary.iter().all(Option::is_some));
    t.reactions_n[0] = 12345.67;
    assert!(
        results.slab_checks[0]
            .1
            .basis
            .as_ref()
            .unwrap()
            .reinforcement_available
    );
    let report = Report::collect(&app).unwrap();
    assert_eq!(
        report.checks.secondary_members[0]
            .2
            .transfer
            .as_ref()
            .unwrap()
            .reactions_n[0],
        12345.67
    );
    let rows = app
        .preview_calculation_report(ReportOptions::default())
        .unwrap();
    assert!(rows
        .iter()
        .find(|r| r.id == "C34")
        .unwrap()
        .x
        .details
        .iter()
        .any(|d| d.status == "記録あり"));
}

#[test]
#[ignore = "床板・二次部材、開口・荷重の電子版と印刷版の対照用"]
fn 代表架構の計算書に床と荷重の照合例を保存する() {
    for (name, app) in [
        ("floor", floor_example()),
        ("loads", load_example()),
        ("route", route_two::example()),
        ("three", reinforced_example()),
    ] {
        for (suffix, format) in [
            ("combined", ReportFormat::Combined),
            ("electronic", ReportFormat::Electronic),
        ] {
            let snapshot = app
                .report_snapshot(ReportOptions::default(), format, PrintOptions::default())
                .unwrap();
            save_fixture(&snapshot.generate().unwrap(), &format!("{name}-{suffix}"));
        }
    }
}

#[test]
#[ignore = "RC造・S造の方向別照合と電子版・印刷版の対照用"]
fn 代表架構の計算書を保存する() {
    use crate::app::{
        rc_wall_side_column_tests::fixture::expanded_model,
        tests::holding_clear_span::rc_rank_portal_input,
    };
    let rc = rc_rank_portal_input(expanded_model(), false, 3000.0, |_| {});
    for (name, mut app) in [("rc", rc), ("steel", portal_with_axes())] {
        use sepika_core::ids::LoadCombinationId;
        use sepika_core::model::{LoadCaseKind, LoadCombination};
        use sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose;
        if name == "steel" {
            let load = &mut app.core.model.load_cases[1];
            load.kind = LoadCaseKind::Live;
            load.name = "架構用P".into();
            load.nodal.clear();
            app.core.model.combinations = vec![LoadCombination {
                id: LoadCombinationId(0),
                name: "G+P".into(),
                terms: vec![(LoadCaseId(0), 1.), (LoadCaseId(1), 1.)],
                display_only: false,
            }];
        }
        app.run_preparation();
        app.sync_seismic_load_cases_action();
        for dir in [SeismicDir::X, SeismicDir::Y] {
            let id = app.seismic_case_id(dir).unwrap();
            let mut combo = app.core.model.combinations[0].clone();
            combo.id = LoadCombinationId(app.core.model.combinations.len() as u32);
            combo.name = format!("G+P+E{dir:?}");
            combo.terms.push((id, 1.));
            app.core.model.combinations.push(combo);
        }
        app.run_static_all();
        if name == "rc" {
            app.run_pushover();
            app.core.design_rank_auto = true;
            let step = app
                .core
                .scoped
                .results
                .as_ref()
                .unwrap()
                .pushover_x
                .as_ref()
                .unwrap()
                .capacity_curve
                .last()
                .unwrap()
                .step;
            for purpose in [EvaluationPurpose::Ds, EvaluationPurpose::HoldingCapacity] {
                app.start_holding_point(purpose);
                app.set_holding_point(purpose, step, "出力照合用の終端ステップ".into());
            }
            let _ = app.run_holding_review();
        }
        let report = Report::collect(&app).unwrap();
        assert!(
            report
                .checks
                .positions
                .iter()
                .any(|p| !p.components.is_empty()),
            "{name} {:?}",
            report.gaps
        );
        assert_eq!(report.checks.loads.len(), 3);
        if name == "rc" {
            assert!(report
                .holding
                .iter()
                .any(|h| h.record.is_some_and(|r| r.details.evaluation.is_some())));
        }
        assert!(
            report.analysis.iter().any(|a| !a.wall_shares.is_empty()),
            "{name} {:?}",
            report.gaps
        );
        for (suffix, format) in [
            ("combined", ReportFormat::Combined),
            ("electronic", ReportFormat::Electronic),
        ] {
            let snapshot = app
                .report_snapshot(
                    ReportOptions {
                        route_x: ReportRoute::Route3,
                        route_y: ReportRoute::Route2,
                        ..Default::default()
                    },
                    format,
                    PrintOptions {
                        pages_per_volume: std::num::NonZeroUsize::new(80),
                        ..Default::default()
                    },
                )
                .unwrap();
            save_fixture(&snapshot.generate().unwrap(), &format!("{name}-{suffix}"));
        }
    }
}

#[test]
fn 確認と該当なしは方向別に記録し不足と判定を保持する() {
    let mut app = beam_with_recorded_verdicts();
    let mut info = example_info();
    let review = RequirementReview {
        reviewer: "担当".into(),
        date: "2026-12-26".into(),
        reason: "対象部位を照合".into(),
        outside: true,
        revision: Some(3),
    };
    info.reviews
        .insert("C28".into(), [review, Default::default()]);
    app.set_calculation_report_info(info.clone()).unwrap();
    let report = Report::collect(&app).unwrap();
    let (_, rows) = report.chapters().unwrap();
    let item = rows.iter().find(|r| r.id == "C28").unwrap();
    assert_eq!(item.x.applicability, "設計者判断で該当なし");
    assert_eq!(item.y.applicability, "未確認");
    assert!(item.needs_review() && item.x.summary.failed > 0 && !item.x.gaps.is_empty());
    let files = report.files().unwrap();
    assert!(files["data/references.json"].contains("review-C28-0"));
    assert!(files["markdown/計算書情報.md"].contains("対象部位を照合"));
    info.revision += 1;
    app.set_calculation_report_info(info).unwrap();
    let rows = app.preview_calculation_report(Default::default()).unwrap();
    assert_eq!(
        rows.iter().find(|r| r.id == "C28").unwrap().x.applicability,
        "再確認"
    );
}

#[test]
fn 分担率は解析記録を使い欠落した部材を再集計しない() {
    let mut app = portal();
    let bundle = app.core.scoped.results.as_mut().unwrap();
    let v = bundle.statics_mut()[0].1.wall_shares[0]
        .result
        .as_mut()
        .unwrap();
    v.members[0].ratio = -0.125;
    v.members.pop().unwrap();
    let report = Report::collect(&app).unwrap();
    let files = report.files().unwrap();
    assert!(files["markdown/06_応力解析.md"].contains("-0.125"));
    let (_, rows) = report.chapters().unwrap();
    let x = &rows.iter().find(|r| r.id == "C26").unwrap().x;
    assert!(x.details.iter().any(|d| d.status == "未算定"));
    assert!(x
        .details
        .iter()
        .any(|d| d.status == "記録あり" && d.element == "部材別の水平力分担"));
}

#[test]
fn 結果図は入力図と分けて応力だけを同じ実行の索引と単独で開ける図にする() {
    let app = beam();
    assert!(app.result_drawing_snapshot(false, false).is_err());
    assert!(App::default().result_drawing_snapshot(false, true).is_err());
    assert!(app.result_drawing_snapshot(false, true).is_ok());
    let report = Report::collect(&app).unwrap();
    let run = &report.analysis[0].source_id;
    let output = app
        .result_drawing_snapshot(true, false)
        .unwrap()
        .generate()
        .unwrap();
    let path = save_fixture(&output, "result-sheets");
    let bytes = std::fs::read(&path).unwrap();
    std::fs::remove_file(path).unwrap();
    let mut zip = zip::ZipArchive::new(std::io::Cursor::new(bytes)).unwrap();
    let index = std::io::read_to_string(zip.by_name("index.html").unwrap()).unwrap();
    assert!(index.contains("計算結果図") && index.contains(run) && index.contains("断面リスト"));
    assert!(!index.contains("検定比図"));
    let mut names = std::collections::HashSet::new();
    for i in 0..zip.len() {
        let file = zip.by_index(i).unwrap();
        let name = file.name().unwrap().into_owned();
        if name == "index.html" {
            continue;
        }
        assert!(index.contains(&name) && names.insert(name));
        let svg = std::io::read_to_string(file).unwrap();
        assert!(!svg.contains("href="));
    }
    assert!(!names.is_empty());
}

#[test]
fn 構造図は入力版を固定し各図と断面リストを同じ物件から出力する() {
    use sepika_core::model::{
        Axis, AxisGroup, AxisGroupKind, AxisSource, GirderEnd, GirderEndProfile, ProfileAlignment,
        ProfileLength,
    };
    let mut m = crate::sample::portal_frame();
    for node in &mut m.nodes {
        node.story = Some(StoryId(u32::from(node.id.0 >= 2)));
    }
    m.axes.push(AxisGroup {
        name: "A".into(),
        kind: AxisGroupKind::Parallel {
            origin: [0., 0.],
            angle_deg: 0.,
        },
        axes: vec![Axis {
            name: "Y1<script>".into(),
            distance: Some(0.),
            source: AxisSource::Manual,
            nodes: m.nodes.iter().map(|n| n.id).collect(),
        }],
    });
    m.girder_profiles.push(GirderEndProfile {
        story: StoryId(1),
        symbol: m.sections[1].name.clone(),
        end: GirderEnd::I,
        shape: Some(sepika_core::section_shape::SectionShape::SteelH {
            height: 550.,
            width: 200.,
            web_thick: 8.,
            flange_thick: 13.,
            root_r: Some(13.),
        }),
        from_face: false,
        constant: ProfileLength::Mm(900.),
        haunch: ProfileLength::Ratio(0.1),
        alignment: ProfileAlignment::Top,
        splice: None,
    });
    let mut app = App::default();
    assert!(app.load_model(m));
    let before = app.input_reference();
    let snapshot = app.drawing_snapshot();
    app.core.model.stories[1].name = "変更後".into();
    let output = snapshot.generate().unwrap();
    assert_eq!(output.input, before);
    let path = std::env::temp_dir().join(format!("{}.zip", uuid::Uuid::new_v4()));
    output.save(&path).unwrap();
    let bytes = std::fs::read(&path).unwrap();
    std::fs::remove_file(path).unwrap();
    let mut zip = zip::ZipArchive::new(std::io::Cursor::new(bytes)).unwrap();
    let index = std::io::read_to_string(zip.by_name("index.html").unwrap()).unwrap();
    for expected in [
        "2F　略伏図",
        "略軸組図",
        "Y1&lt;script&gt;",
        "断面リスト",
        "550",
        "0.00 / 900.00 / 600.00",
        &before.project,
    ] {
        assert!(index.contains(expected), "{expected} / {index}");
    }
    assert!(!index.contains("変更後") && !index.contains("<script>"));
    assert!(zip.len() >= 6);
    for i in 0..zip.len() {
        let mut file = zip.by_index(i).unwrap();
        let name = file.name().unwrap().into_owned();
        if name == "index.html" {
            continue;
        }
        assert!(name.ends_with(".svg") && index.contains(&name));
        let mut svg = String::new();
        file.read_to_string(&mut svg).unwrap();
        assert!(svg.contains(&before.project));
        assert!(!svg.contains("<script>") && !svg.contains("href=") && !svg.contains("</a>"));
    }
}
