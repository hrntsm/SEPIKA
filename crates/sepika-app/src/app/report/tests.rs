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
