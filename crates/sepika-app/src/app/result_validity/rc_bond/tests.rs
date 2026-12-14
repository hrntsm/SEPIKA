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
fn edit_bond_tab(app: &mut App, actions: &[(&str, Option<&str>)]) -> Vec<String> {
    use egui::{Event, PointerButton, Shape};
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
            |ui| crate::ultimate_view::ultimate_table(ui, app),
        )
        .shapes
    };
    for &(label, text) in actions {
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
    draw(vec![])
        .into_iter()
        .filter_map(|s| match s.shape {
            Shape::Text(t) => Some(t.galley.text().to_owned()),
            _ => None,
        })
        .collect()
}

#[cfg(feature = "gui")]
#[test]
fn recording_a_negative_direction_exemption_in_the_design_tab_is_visible_in_the_report() {
    let mut app = wall_app(input_model());
    edit_bond_tab(
        &mut app,
        &[
            ("RC梁・柱の付着照査と設計採用", None),
            ("負加力", None),
            ("省略", None),
            ("検討範囲と判断根拠", Some("付着割裂なしを全段で確認")),
            ("照査表や配筋図の出典", Some("S-15 改訂3")),
            ("この条件で記録", None),
        ],
    );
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

const BEAM: ElemId = ElemId(2);

fn beam_app() -> App {
    use sepika_core::model::{FrameSectionUse, ZoneSource};
    use sepika_core::section_shape::{RebarSize, StandardRebar};
    let mut model = crate::app::rc_wall_side_column_tests::fixture::expanded_model();
    model.elements.pop();
    for node in &mut model.nodes {
        if node.coord[0] > 0. {
            node.coord[0] = 2400.;
        }
    }
    for elem in &mut model.elements {
        elem.rigid_zone.source_i = ZoneSource::Manual;
        elem.rigid_zone.source_j = ZoneSource::Manual;
    }
    let section = &mut model.sections[1];
    let Some(SectionShape::RcBeamRect { rebar, .. }) = &mut section.shape else {
        unreachable!()
    };
    rebar.top = vec![2, 2];
    rebar.bottom = vec![2, 2];
    rebar.main_dia = RebarSize::Standard(StandardRebar::D19);
    rebar.stirrup.dia = RebarSize::Standard(StandardRebar::D10);
    let mut beam = SectionShape::RcBeamRect {
        b: 460.,
        d: 350.,
        rebar: rebar.clone(),
    }
    .to_section(section.id, section.name.clone());
    beam.material = section.material;
    beam.rebar_material = section.rebar_material;
    beam.shear_rebar_material = section.shear_rebar_material;
    beam.frame_use = Some(FrameSectionUse::Girder);
    *section = beam;
    let mut app = wall_app(model);
    app.core.ultimate_include_bond = true;
    app.core.ultimate_use_pushover = false;
    app
}

fn through() -> beam::BeamInput {
    beam::BeamInput {
        through: true,
        both_ends: Some(true),
        top: Some(false),
        distance_mm: 0.,
        mz_kn_m: 49.5,
        fy_mpa: 380.,
        representative: true,
        basis: "配筋図S-21・終局応力表B1".into(),
        layers: [beam::Layer {
            plane: beam::Plane::Unreinforced,
            clear_mm: 321.9,
            cover_mm: 49.95,
            count: 2,
            ..Default::default()
        }; 2],
    }
}

#[test]
fn beam_planes_reach_the_ultimate_table_and_report_only_in_the_recorded_direction() {
    let mut app = beam_app();
    for i in 0..app.core.model.load_cases.len() {
        app.run_linear_static(sepika_core::ids::LoadCaseId(i as u32));
        assert!(
            app.core.scoped.last_error.is_none(),
            "{:?}",
            app.core.scoped.last_error
        );
    }
    app.save_beam_bond(BEAM, X, Positive, through()).unwrap();
    let mut app = reopen(app);
    let checks = app.compute_ultimate_checks().unwrap();
    let beam = checks.iter().find(|r| r.elem == BEAM).unwrap();
    assert!(matches!(beam.bond_adoption(), Failed(_)), "{beam:?}");
    let layers = beam.beam_through_bond.as_ref().unwrap();
    assert_eq!(layers.controlling_layer().unwrap().0, 2);
    assert!((beam.bond_margin - 0.968368).abs() < 5e-7);
    assert!(beam.detail.contains("2段目") && beam.detail.contains("応力度NG"));
    let report = crate::summary::build_report_csv(&app);
    assert!(report.contains("配筋図S-21") && report.contains("算定済みの最小余裕度は2段目"));
    app.core.analysis_cfg.push_sign = Negative;
    assert!(app
        .compute_ultimate_checks()
        .unwrap()
        .iter()
        .all(|c| c.beam_through_bond.is_none()));
    for (dir, sign, id) in [
        (X, Negative, BEAM),
        (Y, Positive, BEAM),
        (X, Positive, ElemId(3)),
    ] {
        assert!(matches!(
            app.rc_bond_adoptions(dir, sign).for_member(id),
            Pending(_)
        ));
    }
}

#[test]
fn a_partial_beam_failure_survives_disabling_reopening_and_restoring_the_section() {
    let mut app = beam_app();
    let mut partial = through();
    partial.layers[0].plane = beam::Plane::Unconfirmed;
    app.save_beam_bond(BEAM, X, Positive, partial).unwrap();
    let mut passing = through();
    passing.both_ends = Some(false);
    assert!(app
        .save_beam_bond(BEAM, X, Positive, passing.clone())
        .is_err());
    app.core.ultimate_include_bond = false;
    let mut app = reopen(app);
    let checks = app.rc_bond_adoptions(X, Positive);
    assert!(matches!(checks.for_member(BEAM), Failed(_)));
    assert!(checks.record(BEAM, evidence(Finding::Omitted)).is_none());
    app.core.ultimate_include_bond = true;
    app.core.model.materials[0].fc = Some(27.);
    assert!(matches!(
        app.rc_bond_adoptions(X, Positive).for_member(BEAM),
        Pending(_)
    ));
    app.save_beam_bond(BEAM, X, Positive, passing).unwrap();
    assert_eq!(
        app.rc_bond_adoptions(X, Positive).for_member(BEAM),
        Confirmed
    );
    app.core.model.materials[0].fc = Some(24.);
    assert!(matches!(
        app.rc_bond_adoptions(X, Positive).for_member(BEAM),
        Failed(_)
    ));
}

#[test]
fn an_unknown_inner_plane_is_pending_until_separately_confirmed() {
    let mut app = beam_app();
    let mut input = through();
    input.through = false;
    assert!(app
        .save_beam_bond(BEAM, X, Positive, input.clone())
        .is_err());
    input.through = true;
    input.layers[1].plane = beam::Plane::Unconfirmed;
    app.save_beam_bond(BEAM, X, Positive, input.clone())
        .unwrap();
    let mut app = reopen(app);
    let checks = app.rc_bond_adoptions(X, Positive);
    assert!(matches!(checks.for_member(BEAM), Pending(_)));
    assert!(checks.beam_check(BEAM).unwrap().unwrap().layers[1]
        .stress
        .is_err());
    input.layers[1].plane = beam::Plane::Reinforced;
    input.layers[1].area_mm2 = 142.66;
    input.layers[1].spacing_mm = 100.;
    app.save_beam_bond(BEAM, X, Positive, input).unwrap();
    let mut app = reopen(app);
    let checks = app.rc_bond_adoptions(X, Positive);
    assert_eq!(checks.for_member(BEAM), Confirmed);
    let check = checks.beam_check(BEAM).unwrap().unwrap();
    assert_eq!(check.controlling_layer().unwrap().0, 1);
    assert!((check.layers[1].stress.unwrap().capacity_mpa - 2.25).abs() < 1e-12);
    app.core.ultimate_include_bond = false;
    assert!(matches!(
        app.rc_bond_adoptions(X, Positive).for_member(BEAM),
        Pending(_)
    ));
}

#[cfg(feature = "gui")]
#[test]
fn editing_yield_in_the_beam_panel_shows_and_records_inner_failure() {
    let mut app = beam_app();
    edit_bond_tab(&mut app, &[]);
    let mut input = through();
    input.both_ends = Some(false);
    app.save_beam_bond(BEAM, X, Positive, input).unwrap();
    assert_eq!(
        app.rc_bond_adoptions(X, Positive).for_member(BEAM),
        Confirmed
    );
    let labels = edit_bond_tab(
        &mut app,
        &[
            ("RC梁・柱の付着照査と設計採用", None),
            ("部材 ID 0 S0", None),
            ("部材 ID 2 S1", None),
            ("梁の通し筋の段別付着照査", None),
            ("両端降伏", None),
            ("段別照査を記録", None),
        ],
    );
    for expected in [
        "記録済みの段別照査",
        "1段目（その他の鉄筋） OK",
        "2段目（その他の鉄筋） NG",
        "余裕度 0.968368",
    ] {
        assert!(
            labels.iter().any(|label| label.contains(expected)),
            "{expected}: {labels:?}"
        );
    }
    let mut app = reopen(app);
    edit_bond_tab(&mut app, &[]);
    assert!(matches!(
        app.rc_bond_adoptions(X, Positive).for_member(BEAM),
        Failed(_)
    ));
}

#[test]
fn signed_bond_preview_requires_current_evidence_and_keeps_length_failure_after_reopen() {
    use sepika_core::model::{MemberLoad, MemberLoadKind};
    use sepika_design_jp::ultimate::{RcBeamBondLayout, RcUltimateBondMomentDistribution};
    let mut app = beam_app();
    let model = &mut app.core.model;
    let Some(SectionShape::RcBeamRect { rebar, .. }) = &mut model.sections[1].shape else {
        unreachable!()
    };
    rebar.top = vec![2];
    rebar.bottom = vec![2];
    model.load_cases[0].nodal.clear();
    model.load_cases[0].member.push(MemberLoad::manual(
        BEAM,
        [0., 0., -1.],
        MemberLoadKind::Distributed {
            a: 0.,
            b: 2400.,
            w1: 10.,
            w2: 10.,
        },
    ));
    let mut input = elastic::ElasticInput {
        nonyielding: true,
        basis: "S-11 非降伏・配筋詳細・荷重表".into(),
        representative: true,
        yield_mpa: 380.,
        factor: 1.5,
        distribution: Some(RcUltimateBondMomentDistribution::NearAntisymmetric),
        layouts: std::array::from_fn(|_| [RcBeamBondLayout::Through, RcBeamBondLayout::Through]),
        layers: [through().layers; 3],
    };
    #[cfg(feature = "gui")]
    {
        let labels = edit_bond_tab(
            &mut app,
            &[
                ("RC梁・柱の付着照査と設計採用", None),
                ("部材 ID 0 S0", None),
                ("部材 ID 2 S1", None),
                ("非降伏梁の主筋別付着照査", None),
                ("この加力方向で曲げ非降伏を確認済み", None),
                ("逆対称に近い", None),
            ],
        );
        assert!(
            labels.iter().any(|l| l.contains("材中央　上端筋 2本")),
            "{labels:?}"
        );
    }
    let old = app
        .preview_elastic_bond(BEAM, X, Positive, input.clone())
        .unwrap();
    assert!(old.details.iter().any(|s| s.contains("σL=")), "{old:?}");
    assert!(app
        .save_elastic_bond(BEAM, X, Negative, old.clone())
        .is_err());
    app.core.model.load_cases[0].member.clear();
    assert!(app.save_elastic_bond(BEAM, X, Positive, old).is_err());
    for row in &mut input.layouts {
        for layout in row {
            *layout = RcBeamBondLayout::Mixed {
                cutoff: vec![2],
                toward_j: true,
                unnecessary_mm: 20.,
                development_mm: 100.,
                common_plane: false,
                lengths_confirmed: false,
            };
        }
    }
    let pending = app
        .preview_elastic_bond(BEAM, X, Positive, input.clone())
        .unwrap();
    assert!(matches!(pending.summary.bond_adoption(), Pending(_)));
    for layout in input.layouts.iter_mut().flatten() {
        if let RcBeamBondLayout::Mixed {
            lengths_confirmed, ..
        } = layout
        {
            *lengths_confirmed = true;
        }
    }
    let record = app.preview_elastic_bond(BEAM, X, Positive, input).unwrap();
    assert_eq!(
        record.summary.development_length_ok(),
        Some(false),
        "{record:?}"
    );
    app.save_elastic_bond(BEAM, X, Positive, record).unwrap();
    let mut app = reopen(app);
    assert!(matches!(
        app.rc_bond_adoptions(X, Positive).for_member(BEAM),
        Failed(_)
    ));
    assert!(matches!(
        app.rc_bond_adoptions(X, Negative).for_member(BEAM),
        Pending(_)
    ));
    assert!(crate::summary::build_report_csv(&app).contains("S-11 非降伏"));
    app.core.ultimate_include_bond = false;
    assert!(matches!(
        app.rc_bond_adoptions(X, Positive).for_member(BEAM),
        Failed(_)
    ));
}

#[test]
fn one_layer_through_bond_uses_the_beam_section_with_slab_or_unset_plate() {
    use sepika_core::ids::{MaterialId, NodeId, SectionId};
    use sepika_core::model::{FrameSectionUse, PlateAssignment, SlabPlate};
    let mut app = beam_app();
    let m = &mut app.core.model;
    let Some(SectionShape::RcBeamRect { rebar, .. }) = &mut m.sections[1].shape else {
        unreachable!()
    };
    rebar.top = vec![2];
    rebar.bottom = vec![2];
    let mut input = through();
    input.both_ends = Some(false);
    let reference = input
        .check(m, BEAM)
        .unwrap()
        .controlling_layer()
        .unwrap()
        .1
        .margin();
    let id = SectionId(m.sections.len() as u32);
    let mut section = SectionShape::RcSlab { thickness: 150. }.to_section(id, "S15".into());
    section.frame_use = Some(FrameSectionUse::Slab);
    section.material = Some(MaterialId(0));
    m.sections.push(section);
    for (i, source) in [(4, 3), (5, 2)] {
        let mut node = m.nodes[source].clone();
        node.id = NodeId(i);
        node.coord[1] = 1500.;
        m.nodes.push(node);
    }
    m.add_enclosed_slab_from_nodes(
        &[NodeId(2), NodeId(3), NodeId(4), NodeId(5)],
        SlabPlate {
            section: Some(id),
            ..Default::default()
        },
    );
    let index = m.floor_assignment_regions.regions.len() - 1;
    for unset in [false, true] {
        if unset {
            app.core.model.floor_assignment_regions.regions[index].assignment =
                PlateAssignment::Unset;
            app.core.model.slabs.clear();
        }
        app.save_beam_bond(BEAM, X, Positive, input.clone())
            .unwrap();
        let checks = app.rc_bond_adoptions(X, Positive);
        assert_eq!(checks.for_member(BEAM), Confirmed);
        assert_eq!(
            checks
                .beam_check(BEAM)
                .unwrap()
                .unwrap()
                .controlling_layer()
                .unwrap()
                .1
                .margin(),
            reference
        );
    }
}
