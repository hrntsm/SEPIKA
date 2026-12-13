use super::*;
use crate::app::rc_wall_side_column_tests::{fixture::input_model, wall_app};
use PushoverSign::{Negative, Positive};
use RcBondAdoption::{Confirmed, Failed, Pending};
use SeismicDir::{X, Y};

fn evidence(finding: Finding) -> Evidence {
    Evidence {
        finding: Some(finding),
        reason: match finding {
            Finding::Passed => "全段の応力度、打切り筋の必要延長とも適合",
            Finding::Failed => "付着余裕度0.95",
            Finding::Omitted => "付着割裂を生じないことを別途確認した想定",
        }
        .into(),
        reference: "試験用配筋詳細図 S-21（第3版）".into(),
    }
}

impl App {
    pub(crate) fn confirm_test_rc_bonds(&mut self) {
        let dir = self.core.scoped.pushover_view_dir;
        let sign = self.core.analysis_cfg.push_sign;
        let checks = self.rc_bond_adoptions(dir, sign);
        let records: Vec<_> = self
            .bond_members()
            .filter_map(|(id, _)| {
                checks
                    .record(id, evidence(Finding::Omitted))
                    .map(|r| (id, r))
            })
            .collect();
        for (id, record) in records {
            self.save_bond_record(id, dir, sign, record);
        }
    }

    pub(crate) fn fail_test_rc_bond(&mut self, id: ElemId) {
        let dir = self.core.scoped.pushover_view_dir;
        let sign = self.core.analysis_cfg.push_sign;
        let record = self
            .rc_bond_adoptions(dir, sign)
            .record(id, evidence(Finding::Failed))
            .unwrap();
        self.save_bond_record(id, dir, sign, record);
    }
}

fn reopen(mut app: App) -> App {
    let path = std::env::temp_dir().join(format!("bond-{}.ovika", uuid::Uuid::new_v4()));
    app.save_project_to(path.clone());
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    let mut loaded = App::default();
    loaded.open_project_from(path.clone());
    std::fs::remove_file(path).unwrap();
    assert!(
        loaded.core.scoped.last_error.is_none(),
        "{:?}",
        loaded.core.scoped.last_error
    );
    loaded
}

#[test]
fn external_pass_is_limited_to_confirmed_member_direction_and_conditions_after_reopening() {
    let mut app = wall_app(input_model());
    app.run_seismic(X);
    app.run_pushover();
    assert!(
        app.core.scoped.last_error.is_none(),
        "{:?}",
        app.core.scoped.last_error
    );
    let id = ElemId(0);
    let checks = app.rc_bond_adoptions(X, Positive);
    let mut missing = evidence(Finding::Omitted);
    missing.reference = "　".into();
    assert!(checks.record(id, missing).is_none());
    let mut missing = evidence(Finding::Passed);
    missing.reason.clear();
    assert!(checks.record(id, missing).is_none());
    let record = checks.record(id, evidence(Finding::Passed)).unwrap();
    app.save_bond_record(id, X, Positive, record);
    let mut app = reopen(reopen(app));
    assert_eq!(app.rc_bond_adoptions(X, Positive).for_member(id), Confirmed);
    let csv = crate::summary::build_report_csv(&app);
    assert!(csv.contains("別途照査で適合") && csv.contains("試験用配筋詳細図 S-21"));
    for (axis, sign, elem) in [
        (X, Negative, id),
        (Y, Positive, id),
        (X, Positive, ElemId(1)),
    ] {
        assert!(matches!(
            app.rc_bond_adoptions(axis, sign).for_member(elem),
            Pending(_)
        ));
    }
    app.core.ultimate_biaxial_shear = true;
    assert!(matches!(
        app.rc_bond_adoptions(X, Positive).for_member(id),
        Pending(_)
    ));
    app.core.ultimate_biaxial_shear = false;
    let section = app.core.model.element(id).unwrap().section.unwrap();
    let Some(SectionShape::RcColumnRect { rebar, .. }) =
        &mut app.core.model.sections[section.index()].shape
    else {
        panic!()
    };
    rebar.cover += 1.0;
    let app = reopen(app);
    assert!(matches!(
        app.rc_bond_adoptions(X, Positive).for_member(id),
        Pending(_)
    ));
    assert!(crate::summary::build_report_csv(&app).contains("再確認が必要"));
}

#[test]
fn external_failure_cannot_be_replaced_by_an_exemption_or_disabling_the_check() {
    let mut app = wall_app(input_model());
    let id = ElemId(0);
    app.confirm_test_rc_bonds();
    assert_eq!(app.rc_bond_adoptions(X, Positive).for_member(id), Confirmed);
    app.fail_test_rc_bond(id);
    app.core.ultimate_include_bond = false;
    app.core.design_rank_auto = false;
    let app = reopen(app);
    let checks = app.rc_bond_adoptions(X, Positive);
    assert!(matches!(checks.for_member(id), Failed(_)));
    assert!(checks.record(id, evidence(Finding::Omitted)).is_none());
    let csv = crate::summary::build_report_csv(&app);
    assert!(
        csv.contains("設計上FD") && csv.contains("Qu採用保留") && csv.contains("付着余裕度0.95")
    );
}

#[test]
fn restoring_the_same_point_after_a_save_preserves_column_bond_failure_over_an_exemption() {
    let mut app = wall_app(input_model());
    app.run_seismic(X);
    app.run_pushover();
    crate::app::tests::select_holding_points(&mut app);
    let elem = ElemId(0);
    let ds = EvaluationPurpose::Ds;
    app.adopt_holding_evaluation(ds).unwrap();
    app.confirm_test_rc_bonds();
    assert_eq!(
        app.rc_bond_adoptions(X, Positive).for_member(elem),
        Confirmed
    );
    let saved = &mut app
        .core
        .scoped
        .results
        .as_mut()
        .unwrap()
        .holding_evaluations[0];
    saved.test_column_bond_failure(elem);
    let original = saved.point.clone();
    let run = app
        .core
        .scoped
        .results
        .as_mut()
        .unwrap()
        .pushover_x
        .as_mut()
        .unwrap();
    let other = run
        .capacity_curve
        .iter()
        .find(|point| point.step != original.step)
        .unwrap()
        .step;
    run.ds_evaluation = Some(
        run.evaluation_point(ds, X, other, "別の評価点".into())
            .unwrap(),
    );
    app.adopt_holding_evaluation(ds).unwrap();
    let mut app = reopen(app);
    assert!(matches!(
        app.rc_bond_adoptions(X, Positive).for_member(elem),
        Pending(_)
    ));
    app.core
        .scoped
        .results
        .as_mut()
        .unwrap()
        .pushover_x
        .as_mut()
        .unwrap()
        .ds_evaluation = Some(original);
    app.adopt_holding_evaluation(ds).unwrap();
    let app = reopen(app);
    let checks = app.rc_bond_adoptions(X, Positive);
    assert!(matches!(checks.for_member(elem), Failed(_)));
    assert!(checks.record(elem, evidence(Finding::Omitted)).is_none());
    let report = crate::summary::build_report_csv(&app);
    assert!(
        report.contains("設計上FD")
            && report.contains("Qu採用保留")
            && report.contains("付着割裂の別途照査表 A-6 不適合")
    );
}

#[test]
fn changing_the_adopted_step_or_local_column_conditions_requires_reconfirmation() {
    let mut app = wall_app(input_model());
    app.run_seismic(X);
    app.run_pushover();
    crate::app::tests::select_holding_points(&mut app);
    app.adopt_holding_evaluation(EvaluationPurpose::Ds).unwrap();
    app.confirm_test_rc_bonds();
    let id = ElemId(0);
    let beam = ElemId(2);
    app.core
        .scoped
        .results
        .as_mut()
        .unwrap()
        .holding_evaluations[0]
        .test_confirm_through_main_bars(id, RcColumnLocalDirection::Y);
    let mut app = reopen(app);
    let checks = app.rc_bond_adoptions(X, Positive);
    assert!(matches!(checks.for_member(id), Pending(_)));
    assert_eq!(checks.for_member(beam), Confirmed);
    app.core
        .scoped
        .results
        .as_mut()
        .unwrap()
        .holding_evaluations[0]
        .point
        .step += 1;
    assert!(matches!(
        app.rc_bond_adoptions(X, Positive).for_member(beam),
        Pending(_)
    ));
}

#[cfg(feature = "gui")]
#[test]
fn recording_a_negative_direction_exemption_in_the_design_tab_is_visible_in_the_report() {
    use egui::{Event, PointerButton, Shape};
    let mut app = wall_app(input_model());
    let ctx = egui::Context::default();
    ctx.global_style_mut(|style| style.animation_time = 0.);
    let mut draw = |events| {
        ctx.run_ui(
            egui::RawInput {
                events,
                screen_rect: Some(egui::Rect::from_min_size(
                    egui::Pos2::ZERO,
                    egui::vec2(1800., 1800.),
                )),
                ..Default::default()
            },
            |ui| crate::ultimate_view::ultimate_table(ui, &mut app),
        )
        .shapes
    };
    for (label, text) in [
        ("RC梁・柱の付着照査と設計採用", None),
        ("負加力", None),
        ("省略", None),
        ("検討範囲と判断根拠", Some("付着割裂なしを全段で確認")),
        ("照査表や配筋図の出典", Some("S-15 改訂3")),
        ("この条件で記録", None),
    ] {
        draw(vec![]);
        let pos = draw(vec![])
            .into_iter()
            .find_map(|shape| match shape.shape {
                Shape::Text(t) if t.galley.text() == label => {
                    Some(t.galley.rect.translate(t.pos.to_vec2()).center())
                }
                _ => None,
            })
            .unwrap_or_else(|| panic!("{label} が見つかりません"));
        let click = |pressed| Event::PointerButton {
            pos,
            button: PointerButton::Primary,
            pressed,
            modifiers: Default::default(),
        };
        draw(vec![Event::PointerMoved(pos), click(true)]);
        draw(vec![click(false)]);
        if let Some(value) = text {
            draw(vec![Event::Text(value.into())]);
        }
    }
    let app = reopen(app);
    let csv = crate::summary::build_report_csv(&app);
    assert!(
        csv.contains(
            "X軸 負加力　付着による制約なし　省略（付着割裂なしを全段で確認、参照資料 S-15 改訂3）"
        ),
        "{csv}"
    );
    assert!(matches!(
        app.rc_bond_adoptions(X, Positive).for_member(ElemId(0)),
        Pending(_)
    ));
}
