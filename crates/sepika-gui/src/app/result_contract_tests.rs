use super::*;
use sepika_core::result_contract::{ANALYSIS_CONTRACT_VERSION, DESIGN_CONTRACT_VERSION};
use sepika_design_jp::joint_wiring::JointCheck;

include!("../../../sepika-app/tests/support/result_contract_fixtures.rs");

struct ContractFixture<'a>(&'a SavedResults);
impl serde::Serialize for ContractFixture<'_> {
    fn serialize<S: serde::Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        use serde::ser::SerializeMap;
        struct Bundle<'a>(&'a ResultsBundle);
        impl serde::Serialize for Bundle<'_> {
            fn serialize<S: serde::Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
                use serde::ser::SerializeMap;
                let mut map = serializer.serialize_map(None)?;
                map.serialize_entry("holding_evaluations", &self.0.holding_evaluations)?;
                map.serialize_entry("statics", &self.0.statics)?;
                map.serialize_entry("combos", &self.0.combos)?;
                map.serialize_entry("modal", &self.0.modal)?;

                map.serialize_entry("unassigned", &self.0.unassigned)?;
                map.serialize_entry("check_all_combinations", &self.0.check_all_combinations)?;
                map.serialize_entry("design_rows", &self.0.design_rows)?;
                map.serialize_entry("detail_index", &self.0.detail_index)?;
                map.serialize_entry("beam_checks", &self.0.beam_checks)?;
                map.serialize_entry("slab_checks", &self.0.slab_checks)?;

                map.serialize_entry("pushover_x", &self.0.pushover_x)?;
                map.serialize_entry("pushover_y", &self.0.pushover_y)?;
                map.serialize_entry("time_history", &self.0.time_history)?;
                map.serialize_entry("time_histories", &self.0.time_histories)?;
                map.serialize_entry("lumped", &self.0.lumped)?;
                map.serialize_entry("lumped_results", &self.0.lumped_results)?;
                map.serialize_entry("input_records", &self.0.input_records)?;
                if let Some(version) = self.0.analysis_contract_version {
                    map.serialize_entry("analysis_contract_version", &version)?;
                }
                if let Some(version) = self.0.design_contract_version {
                    map.serialize_entry("design_contract_version", &version)?;
                }
                map.end()
            }
        }
        let mut map = serializer.serialize_map(None)?;
        map.serialize_entry("bundle", &Bundle(&self.0.bundle))?;
        map.serialize_entry("last_static", &self.0.last_static)?;
        map.serialize_entry("last_run", &self.0.last_run)?;
        map.end()
    }
}

#[test]
fn gui_reports_old_contract_and_explicit_recheck_button_recovers_without_reanalysis() {
    fn text_position(shape: &egui::epaint::Shape, needle: &str, exact: bool) -> Option<egui::Pos2> {
        match shape {
            egui::epaint::Shape::Text(text)
                if if exact {
                    text.galley.text() == needle
                } else {
                    text.galley.text().contains(needle)
                } =>
            {
                Some(text.pos + text.galley.size() * 0.5)
            }
            egui::epaint::Shape::Vec(parts) => parts
                .iter()
                .find_map(|part| text_position(part, needle, exact)),
            _ => None,
        }
    }
    let app = calculated();
    let (mut loaded, path) = restore(
        &app,
        Some(ANALYSIS_CONTRACT_VERSION),
        Some(0),
        "gui-recheck",
    );
    let forces = loaded.session.core.scoped.results.as_ref().unwrap().statics[0]
        .1
        .member_forces
        .clone();
    let context = egui::Context::default();
    let rendered = context.run_ui(Default::default(), |ui| {
        crate::design_view::design_table(ui, &mut loaded)
    });
    assert!(rendered
        .shapes
        .iter()
        .any(|s| text_position(&s.shape, "旧契約", false).is_some()));
    let button = rendered
        .shapes
        .iter()
        .find_map(|s| text_position(&s.shape, "検定を再実行", true))
        .unwrap();
    assert_eq!(
        loaded
            .session
            .core
            .scoped
            .results
            .as_ref()
            .unwrap()
            .design_contract_version,
        None
    );
    for pressed in [true, false] {
        let input = egui::RawInput {
            events: vec![
                egui::Event::PointerMoved(button),
                egui::Event::PointerButton {
                    pos: button,
                    button: egui::PointerButton::Primary,
                    pressed,
                    modifiers: Default::default(),
                },
            ],
            ..Default::default()
        };
        let _ = context.run_ui(input, |ui| {
            crate::design_view::design_table(ui, &mut loaded)
        });
    }
    assert!(
        loaded.session.core.scoped.last_error.is_none(),
        "{:?}",
        loaded.session.core.scoped.last_error
    );
    let recovered = loaded.session.core.scoped.results.as_ref().unwrap();
    assert_eq!(
        recovered.design_contract_version,
        Some(DESIGN_CONTRACT_VERSION)
    );
    assert!(!recovered.member_checks.is_empty());
    assert_eq!(recovered.statics[0].1.member_forces, forces);
    std::fs::remove_file(path).unwrap();
}

#[test]
fn beam_eccentricity_edit_and_saved_reload_reject_results_from_previous_connection() {
    use result_validity::ResultInputKey;
    let mut app = calculated();
    let key = ResultInputKey::Static(StaticCaseKey::User(LoadCaseId(0)));
    app.require_result_input(key.clone()).unwrap();
    let original = app.result_input(&key);
    assert!(
        app.apply_model_edit(Box::new(sepika_edit::SetMemberEndOffsets {
            member: sepika_core::model::SupportMemberId::Primary(ElemId(2)),
            value: [[0.0, 0.0, 100.0]; 2]
        }))
    );
    assert_ne!(app.result_input(&key), original);
    assert!(app.require_result_input(key.clone()).is_err());
    let (mut loaded, path) = restore(
        &app,
        Some(ANALYSIS_CONTRACT_VERSION),
        Some(DESIGN_CONTRACT_VERSION),
        "734-eccentric-old-input",
    );
    assert_eq!(
        loaded.session.core.model.elements[2].end_offsets_mm,
        [[0.0, 0.0, 100.0]; 2]
    );
    assert!(loaded.require_result_input(key.clone()).is_err());
    loaded.run_linear_static(LoadCaseId(0));
    assert!(
        loaded.session.core.scoped.last_error.is_none(),
        "{:?}",
        loaded.session.core.scoped.last_error
    );
    loaded.require_result_input(key.clone()).unwrap();
    app.undo_action();
    assert_eq!(app.result_input(&key), original);
    assert!(app.session.core.scoped.staleness.results_stale);
    std::fs::remove_file(path).unwrap();
}

#[test]
fn issue901_egui_table_displays_statutory_failure() {
    fn contains(shape: &egui::epaint::Shape, needle: &str) -> bool {
        match shape {
            egui::epaint::Shape::Text(t) => t.galley.text().contains(needle),
            egui::epaint::Shape::Vec(parts) => parts.iter().any(|p| contains(p, needle)),
            _ => false,
        }
    }
    let mut app = issue901_calculated();
    let context = egui::Context::default();
    let rendered = context.run_ui(Default::default(), |ui| {
        crate::design_view::design_table(ui, &mut app)
    });
    for needle in ["有効細長比上限", "構造規定", "NG"] {
        assert!(
            rendered.shapes.iter().any(|s| contains(&s.shape, needle)),
            "{needle}"
        );
    }
}

#[test]
fn secondary_beam_design_button_event_rejects_invalid_section() {
    let mut app = direct_secondary_beam_app();
    app.run_design_check();
    assert!(app.current_design_results().is_some());
    let section_id = app
        .session
        .core
        .model
        .beams()
        .next()
        .unwrap()
        .section
        .unwrap();
    app.session.core.model.sections[section_id.index()].iy = 0.0;
    let context = egui::Context::default();
    let render = |app: &mut App, events| {
        context.run_ui(
            egui::RawInput {
                screen_rect: Some(egui::Rect::from_min_size(
                    egui::Pos2::ZERO,
                    egui::vec2(4000.0, 4000.0),
                )),
                events,
                ..Default::default()
            },
            |ui| crate::design_view::design_table(ui, app),
        )
    };
    let output = render(&mut app, vec![]);
    let pointer = output
        .shapes
        .iter()
        .find_map(|shape| match &shape.shape {
            egui::Shape::Text(text) if text.galley.text() == "検定を再実行" => {
                Some(text.pos + text.galley.size() / 2.0)
            }
            _ => None,
        })
        .expect("本番の検定ボタン");
    for pressed in [true, false] {
        render(
            &mut app,
            vec![
                egui::Event::PointerMoved(pointer),
                egui::Event::PointerButton {
                    pos: pointer,
                    button: egui::PointerButton::Primary,
                    pressed,
                    modifiers: egui::Modifiers::NONE,
                },
            ],
        );
    }
    let error = app.session.core.scoped.last_error.as_deref().unwrap();
    assert!(
        error.contains("小梁 0") && error.contains("断面二次モーメント"),
        "{error}"
    );
    assert!(app.current_design_results().is_none());
    let bundle = app.session.core.scoped.results.as_ref().unwrap();
    assert!(bundle.beam_checks.is_empty() && bundle.slab_checks.is_empty());
    assert_eq!(bundle.design_contract_version, None);
}

#[test]
fn rc_joint_1377_skipped_survives_json_ovika_and_report_and_design51_expires() {
    mod fixture {
        include!(concat!(
            env!("CARGO_MANIFEST_DIR"),
            "/../sepika-design-jp/tests/fixtures/rc_joint_model.rs"
        ));
    }
    let mut app = App::default();
    app.load_model(fixture::model());
    let joint_checks = sepika_design_jp::joint_wiring::collect_frame_joint_checks(
        &app.session.core.model,
        &[],
        &[],
        sepika_design_jp::LoadTerm::Short,
    );
    app.session.core.scoped.results = Some(ResultsBundle {
        unassigned: crate::app::FrameChecks {
            joint_checks,
            ..Default::default()
        },
        ..Default::default()
    });
    app.session.certify_design_fixture();
    let original = &app
        .session
        .core
        .scoped
        .results
        .as_ref()
        .unwrap()
        .joint_checks;
    assert!(original.iter().any(|check| {
        check.node == NodeId(0)
            && check.label.starts_with("接合部(RC)")
            && matches!(&check.outcome, sepika_design_jp::CheckOutcome::Skipped { reason }
                if reason.contains("柱"))
    }));
    let json = serde_json::to_value(original).unwrap();
    let ultimate = json
        .as_array()
        .unwrap()
        .iter()
        .find(|check| check["label"] == "接合部終局(RC)")
        .unwrap();
    assert_eq!(ultimate["node"], 0);
    assert!(ultimate["outcome"]["Skipped"]["reason"]
        .as_str()
        .unwrap()
        .contains("検討目的・設計状態"));
    assert!(ultimate["outcome"].get("Checked").is_none());
    let (loaded, path) = restore(
        &app,
        Some(ANALYSIS_CONTRACT_VERSION),
        Some(DESIGN_CONTRACT_VERSION),
        "rc-joint-1377-current",
    );
    assert_eq!(
        serde_json::to_value(
            &loaded
                .session
                .core
                .scoped
                .results
                .as_ref()
                .unwrap()
                .joint_checks
        )
        .unwrap(),
        json
    );
    let csv = crate::summary::build_report_csv(&loaded);
    assert!(
        csv.contains("接合部終局(RC),-,検定不能,静的検定では接合部終局を判定しません。"),
        "{csv}"
    );
    {
        let mut loaded = loaded;
        fn contains(shape: &egui::epaint::Shape, needle: &str) -> bool {
            match shape {
                egui::epaint::Shape::Text(text) => text.galley.text().contains(needle),
                egui::epaint::Shape::Vec(parts) => parts.iter().any(|part| contains(part, needle)),
                _ => false,
            }
        }
        let context = egui::Context::default();
        let rendered = context.run_ui(Default::default(), |ui| {
            crate::design_view::design_table(ui, &mut loaded)
        });
        let counts = format!("検定済み 0 面・項目、検定不能 {} 面・項目", original.len());
        for needle in [
            "接合部終局(RC)",
            &counts,
            "静的検定では接合部終局を判定しません",
        ] {
            assert!(
                rendered
                    .shapes
                    .iter()
                    .any(|shape| contains(&shape.shape, needle)),
                "{needle}"
            );
        }
    }
    std::fs::remove_file(path).unwrap();
    let (loaded, path) = restore(
        &app,
        Some(ANALYSIS_CONTRACT_VERSION),
        Some(51),
        "rc-joint-1377-design51",
    );
    assert!(loaded.current_design_results().is_none());
    assert!(!crate::summary::build_report_csv(&loaded).contains("接合部終局(RC),0"));
    std::fs::remove_file(path).unwrap();
}

#[test]
fn rc_joint_reference_ratio_stays_visible_without_a_pass_verdict() {
    use sepika_design_jp::{CheckComponent, CheckKind, CheckOutcome, CheckResult};

    let mut app = App::default();
    let label = "接合部(RC)（参考）";
    let reason = "偏心の影響は別途照査";
    let hoop = "接合部帯筋(RC)（算定値）";
    let hoop_basis = "接合部帯筋 D10、間隔 120 mm 以下";
    app.session.core.scoped.results = Some(ResultsBundle {
        unassigned: crate::app::FrameChecks {
            joint_checks: vec![
                JointCheck {
                    node: NodeId(0),
                    label: label.into(),
                    kind: sepika_design_jp::joint_wiring::JointKind::RcShear {
                        axis: 0,
                        positive_side: None,
                        role: sepika_design_jp::joint_wiring::RcJointRole::Reference,
                    },
                    seismic_scope: None,
                    outcome: CheckOutcome::Checked(CheckResult {
                        basis: reason.into(),
                        detail: String::new(),
                        components: vec![
                            CheckComponent {
                                section: None,
                                kind: CheckKind::Shear,
                                ratio: 0.4,
                                detail: "正加力".into(),
                            },
                            CheckComponent {
                                section: None,
                                kind: CheckKind::Shear,
                                ratio: 0.6,
                                detail: "負加力".into(),
                            },
                        ],
                    }),
                },
                JointCheck {
                    node: NodeId(0),
                    label: "接合部(RC) 別途照査".into(),
                    kind: sepika_design_jp::joint_wiring::JointKind::RcShear {
                        axis: 0,
                        positive_side: None,
                        role: sepika_design_jp::joint_wiring::RcJointRole::SeparateReview,
                    },
                    seismic_scope: None,
                    outcome: CheckOutcome::Skipped {
                        reason: reason.into(),
                    },
                },
                JointCheck {
                    node: NodeId(0),
                    label: hoop.into(),
                    kind: sepika_design_jp::joint_wiring::JointKind::RcHoopRecommendation,
                    seismic_scope: None,
                    outcome: CheckOutcome::Skipped {
                        reason: hoop_basis.into(),
                    },
                },
            ],
            ..Default::default()
        },
        ..Default::default()
    });
    app.session.certify_design_fixture();

    let (loaded, path) = restore(
        &app,
        Some(ANALYSIS_CONTRACT_VERSION),
        Some(DESIGN_CONTRACT_VERSION),
        "rc-joint-reference-current",
    );
    let csv = crate::summary::build_report_csv(&loaded);
    assert!(csv.contains(&format!("{label},0.6000,参考,{reason}")));
    assert!(csv.contains(&format!("接合部(RC) 別途照査,-,検定不能,{reason}")));
    assert!(csv.contains(&format!("{hoop},-,算定値,{hoop_basis}")));
    {
        fn text(shape: &egui::epaint::Shape, output: &mut Vec<String>) {
            match shape {
                egui::epaint::Shape::Text(text) => output.push(text.galley.text().to_string()),
                egui::epaint::Shape::Vec(parts) => {
                    for part in parts {
                        text(part, output);
                    }
                }
                _ => {}
            }
        }
        let mut loaded = loaded;
        let context = egui::Context::default();
        let rendered = context.run_ui(Default::default(), |ui| {
            crate::design_view::design_table(ui, &mut loaded);
        });
        let mut labels = Vec::new();
        for shape in &rendered.shapes {
            text(&shape.shape, &mut labels);
        }
        assert!(labels.iter().any(|label| label == "0.6000"));
        assert!(labels.iter().any(|label| label == "参考"));
        assert!(labels.iter().any(|label| label == "参考 1 面・項目"));
        assert!(labels.iter().any(|label| label.contains(reason)));
        assert!(labels.iter().any(|label| label == "算定値"));
        assert!(labels.iter().any(|label| label.contains(hoop_basis)));
        assert!(labels
            .iter()
            .all(|label| label != "OK" && label != "1.0000"));
    }
    std::fs::remove_file(path).unwrap();

    let (old, path) = restore(
        &app,
        Some(ANALYSIS_CONTRACT_VERSION),
        Some(154),
        "rc-joint-reference-design154",
    );
    assert!(old.current_design_results().is_none());
    let old_csv = crate::summary::build_report_csv(&old);
    assert!(!old_csv.contains(label));
    assert!(!old_csv.contains(hoop));
    std::fs::remove_file(path).unwrap();

    app.session
        .core
        .scoped
        .results
        .as_mut()
        .unwrap()
        .input_records
        .clear();
    let stale_csv = crate::summary::build_report_csv(&app);
    assert!(!stale_csv.contains(label));
    assert!(!stale_csv.contains(hoop));
    assert!(stale_csv.contains(&format!("接合部(RC) 別途照査,-,検定不能,{reason}")));
}
