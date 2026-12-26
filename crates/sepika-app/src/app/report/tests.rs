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
    let files = report
        .files()
        .unwrap()
        .into_iter()
        .collect::<BTreeMap<_, _>>();
    let md = &files["markdown/10_層間変形角.md"];
    assert!(md.contains(&recorded.to_string()) && md.contains("Y方向"));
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
    assert_ne!(report.drift[0].source_id, report.drift[1].source_id);
    app.core.model.nodes[2].coord[0] += 10.;
    let stale = Report::collect(&app).unwrap();
    assert!(stale
        .drift
        .iter()
        .all(|d| d.angle.is_none() && d.reason.is_some()));
    assert!(stale.diagnostics.iter().any(|d| d.status == Status::Stale));
}

#[test]
fn 大梁の数値根拠から検定時配筋と応力源へ辿れ保存読込後も同じ判定になる() {
    let mut app = beam();
    let report = Report::collect(&app).unwrap();
    let checks = &report.checks;
    let ids: std::collections::HashSet<_> =
        checks.positions.iter().map(|p| &p.evidence_id).collect();
    assert_eq!(ids.len(), checks.positions.len());
    assert!(!checks.positions.is_empty(), "{:?}", report.gaps);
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
    let files = report
        .files()
        .unwrap()
        .into_iter()
        .collect::<BTreeMap<_, _>>();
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
    let m = &model["calculation_inputs"][&design.snapshot_id]["model"];
    assert_eq!(m["sections"][0]["name"], "G1");
    assert!(m["sections"][0]["shape"].to_string().contains("stirrup"));
    assert_eq!(m["materials"][0]["name"], "FC24");
    let path = std::env::temp_dir().join(format!("{}.ovika", uuid::Uuid::new_v4()));
    app.save_project_to(path.clone());
    let mut loaded = App::default();
    loaded.open_project_from(path.clone());
    std::fs::remove_file(path).unwrap();
    let restored = Report::collect(&loaded).unwrap();
    let after = restored
        .files()
        .unwrap()
        .into_iter()
        .collect::<BTreeMap<_, _>>();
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
    let files = report
        .files()
        .unwrap()
        .into_iter()
        .collect::<BTreeMap<_, _>>();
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
    let rows = report.coverage();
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
        let rows = report.coverage();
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
            "未収録"
        );
    }
}

#[test]
fn 片方向の不足と抜粋対象外を区別し全形式から同じ章を除外する() {
    let app = portal();
    let options = ReportOptions {
        route_x: ReportRoute::Route3,
        route_y: ReportRoute::Route2,
        checks: false,
        metrics: false,
        holding: false,
        drift: true,
    };
    let report = Report::collect_with(&app, options).unwrap();
    report.validate().unwrap();
    let files = report
        .files()
        .unwrap()
        .into_iter()
        .collect::<BTreeMap<_, _>>();
    assert!(files["index.html"].contains("X ルート3　／　Y ルート2"));
    for path in [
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
    saved.rows[0].metric.rs = Ok(0.5123);
    saved.rows[0].metric.rs_ok = Some(false);
    b.statics_mut()[0].1.disp.fill([0.; 6]);
    let report = Report::collect(&app).unwrap();
    report.validate().unwrap();
    assert_eq!(report.metrics.rows.len(), 2, "{:?}", report.gaps);
    assert_eq!(report.metrics.sources.len(), 2);
    let files = report
        .files()
        .unwrap()
        .into_iter()
        .collect::<BTreeMap<_, _>>();
    let md = &files["markdown/11_剛性率・偏心率等.md"];
    assert!(md.contains("0.5123|基準外"));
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
    report.validate().unwrap();
    report.checks.positions[1].evidence_id = report.checks.positions[0].evidence_id.clone();
    assert!(report.validate().is_err());
    let mut report = Report::collect(&app).unwrap();
    report.sources[0].upstream.push("unknown".into());
    assert!(report.validate().is_err());
    let mut report = Report::collect(&app).unwrap();
    report.checks.positions[0].components[0].method_id = "unknown";
    assert!(report.validate().is_err());
}

pub(in crate::app) fn assert_held_shortfall(app: &App) {
    use sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose;
    let report = Report::collect(app).unwrap();
    report.validate().unwrap();
    assert_eq!(report.holding.len(), 4);
    let record = report.holding[0]
        .record
        .unwrap_or_else(|| panic!("{:?}", report.gaps));
    assert!(record.reason.as_ref().unwrap().contains("付着未確認"));
    let e = record.details.evaluation.as_ref().unwrap();
    assert_eq!(e.ds.purpose, EvaluationPurpose::Ds);
    assert_eq!(e.capacity.purpose, EvaluationPurpose::HoldingCapacity);
    assert!(e.layers[0].comparison.is_err());
    assert!(!e.layers[1].comparison.as_ref().unwrap().1.ok);
    assert!(report.holding[1..].iter().all(|r| r.record.is_none()));
    let files = report
        .files()
        .unwrap()
        .into_iter()
        .collect::<BTreeMap<_, _>>();
    let md = &files["markdown/12_保有水平耐力.md"];
    assert!(md.contains("採用保留") && md.contains("耐力不足"));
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
    report.validate().unwrap();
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
    let files = report
        .files()
        .unwrap()
        .into_iter()
        .collect::<BTreeMap<_, _>>();
    let md = &files["markdown/07_断面検定.md"];
    for a in extra {
        assert!(md.contains(&a.record.evidence_id));
    }
    assert!(md.contains("詳細未確認") && md.contains("対象外"));
}

#[test]
fn 鉄骨門形架構の柱梁と層指標がプロジェクト再読込後も同じ根拠を指す() {
    let mut app = portal();
    app.run_seismic(SeismicDir::Y);
    app.run_linear_static(LoadCaseId(0));
    let before = Report::collect(&app).unwrap();
    before.validate().unwrap();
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
    let files = before
        .files()
        .unwrap()
        .into_iter()
        .collect::<BTreeMap<_, _>>();
    assert!(files["markdown/07_断面検定.md"].contains(&c.evidence_id));
    let path = std::env::temp_dir().join(format!("{}.ovika", uuid::Uuid::new_v4()));
    app.save_project_to(path.clone());
    let mut restored = App::default();
    restored.open_project_from(path.clone());
    std::fs::remove_file(path).unwrap();
    let after = Report::collect(&restored).unwrap();
    after.validate().unwrap();
    let saved = after
        .files()
        .unwrap()
        .into_iter()
        .collect::<BTreeMap<_, _>>();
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
fn 既存の章と計算記録を保って全章から同じ版を参照する() {
    let app = beam();
    let report = Report::collect(&app).unwrap();
    let files = report
        .files()
        .unwrap()
        .into_iter()
        .collect::<BTreeMap<_, _>>();
    let manifest: Value = serde_json::from_str(&files["manifest.json"]).unwrap();
    assert_eq!(manifest["report_id"], report.id);
    assert_eq!(manifest["schema_version"], 3);
    assert!(files["index.html"].contains("形式版 3"));
    assert!(files["index.html"].contains(&report.id));
    assert_eq!(
        files["data/checks.json"],
        serde_json::to_string_pretty(&report.checks).unwrap() + "\n"
    );
    assert_eq!(
        files["data/sources.json"],
        serde_json::to_string_pretty(&report.sources).unwrap() + "\n"
    );
    assert_eq!(
        files["data/drift.json"],
        serde_json::to_string_pretty(&report.drift).unwrap() + "\n"
    );
    for title in [
        "00_計算概要",
        "02_使用構造材料",
        "04_構造計算モデル",
        "05_荷重・外力",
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
}

#[test]
fn 検定成分から算出方法と計算時の材料をたどり材料から逆引きできる() {
    let app = beam();
    let report = Report::collect(&app).unwrap();
    let files = report
        .files()
        .unwrap()
        .into_iter()
        .collect::<BTreeMap<_, _>>();
    let index: Value = serde_json::from_str(&files["data/references.json"]).unwrap();
    assert_eq!(index["report_id"], report.id);
    let loc = &index["locations"];
    let p = &report.checks.positions[0];
    let c = p
        .components
        .iter()
        .find(|c| c.method_id == "rc-bending")
        .unwrap();
    let snapshot = &report
        .sources
        .iter()
        .find(|s| s.kind == ResultInputKey::Design)
        .unwrap()
        .snapshot_id;
    let section = format!("section-{snapshot}-{}", p.section.unwrap().0);
    let material = format!("material-{snapshot}-0");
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
    linked(&section, &material);
    linked(&p.evidence_id, &section);
    linked(&c.evidence_id, &p.evidence_id);
    linked(&c.evidence_id, "method-rc-bending");
    linked(
        &c.evidence_id,
        &format!("run-{}", report.checks.loads[0].source_id.as_ref().unwrap()),
    );
    linked(&format!("forces-{}", c.evidence_id), &c.evidence_id);
    linked("requirement-C31", &c.evidence_id);
    assert!(loc[&material]["pointer"]
        .as_str()
        .unwrap()
        .contains("/calculation_inputs/"));
    let current = &loc["material-current-0"]["backlinks"];
    assert!(current
        .as_array()
        .unwrap()
        .iter()
        .all(|id| id.as_str().unwrap().starts_with("section-current-")));
    let page = &files["html/07_断面検定.html"];
    assert!(page.contains("1.1355"));
    assert!(page.contains(&format!(
        r#"<td><a href="../html/07_断面検定.html#forces-{}""#,
        c.evidence_id
    )));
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
        let files = report
            .files()
            .unwrap()
            .into_iter()
            .collect::<BTreeMap<_, _>>();
        let index: Value = serde_json::from_str(&files["data/references.json"]).unwrap();
        let data: BTreeMap<_, Value> = files
            .iter()
            .filter(|(k, _)| k.ends_with(".json"))
            .map(|(&k, v)| (k, serde_json::from_str(v).unwrap()))
            .collect();
        for (id, dest) in index["locations"].as_object().unwrap() {
            let page = &files[dest["html"].as_str().unwrap()];
            assert_eq!(page.matches(&format!(" id=\"{id}\"")).count(), 1);
            assert!(files.contains_key(dest["markdown"].as_str().unwrap()));
            let target = &data[dest["data"].as_str().unwrap()];
            let ptr = dest["pointer"].as_str().unwrap();
            assert!(target.pointer(ptr).is_some(), "{id} {ptr}");
        }
        for (&path, body) in &files {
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
    let files = report
        .files()
        .unwrap()
        .into_iter()
        .collect::<BTreeMap<_, _>>();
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
    let mut chapters = report.chapters(&report.coverage()).unwrap();
    let duplicate = report.chapters(&report.coverage()).unwrap().pop().unwrap();
    chapters.push(duplicate);
    assert!(links::Index::build(&report.id, &chapters).is_err());
    let mut chapters = report.chapters(&report.coverage()).unwrap();
    chapters.retain(|c| c.data != "data/methods.json");
    assert!(links::Index::build(&report.id, &chapters).is_err());
}
