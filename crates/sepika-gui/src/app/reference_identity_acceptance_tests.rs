use super::*;
use sepika_core::ids::{StoryId, WallPlateAssignmentRegionId, WallPlateId};
use sepika_core::model::*;

fn path(label: &str) -> std::path::PathBuf {
    std::env::temp_dir().join(format!(
        "sepika678-acceptance-{label}-{}.ovika",
        std::process::id()
    ))
}

fn bytes(value: &impl serde::Serialize) -> Vec<u8> {
    rmp_serde::to_vec_named(value).unwrap()
}

#[derive(Debug, PartialEq)]
struct RetainedState {
    model: Vec<u8>,
    results: Vec<u8>,
    preparation: Vec<u8>,
    generation: Vec<u8>,
    revision: u64,
    undo: Option<String>,
    redo: Option<String>,
    selection: String,
    project_path: Option<std::path::PathBuf>,
    staleness: String,
}

fn retained(app: &App) -> RetainedState {
    RetainedState {
        model: bytes(&app.session.core.model),
        results: bytes(&app.session.core.scoped.results),
        preparation: bytes(&app.session.core.scoped.preparation),
        generation: app.result_input(&result_validity::ResultInputKey::Modal),
        revision: app.session.core.scoped.undo.revision(),
        undo: app.session.core.scoped.undo.undo_label().map(str::to_owned),
        redo: app.session.core.scoped.undo.redo_label().map(str::to_owned),
        selection: format!("{:?}", app.ui.scoped.selection),
        project_path: app.session.core.scoped.project_path.clone(),
        staleness: format!("{:?}", app.session.core.scoped.staleness),
    }
}

fn existing_app() -> App {
    let mut app = App::default();
    let mut model = crate::sample::portal_frame();
    model.panel_zone = PanelZoneMode::None;
    assert!(app.load_model(model));
    app.session.core.analysis_cfg.threads = 1;
    app.run_linear_static(LoadCaseId(0));
    assert!(
        app.session.core.scoped.results.is_some(),
        "{:?}",
        app.session.core.scoped.last_error
    );
    assert!(app.session.core.scoped.preparation.is_some());
    for x_mm in [-100., -200.] {
        app.session.core.scoped.undo.run(
            &mut app.session.core.model,
            Box::new(sepika_edit::SetNodeCoord {
                node: NodeId(0),
                coord: [x_mm, 0., 0.],
            }),
        );
    }
    app.session
        .core
        .scoped
        .undo
        .undo(&mut app.session.core.model);
    assert!(app.session.core.scoped.undo.can_undo() && app.session.core.scoped.undo.can_redo());
    app.session.core.scoped.staleness.mark_edited();
    app.session.core.scoped.project_path = Some(path("current"));
    app.ui
        .scoped
        .selection
        .select_nodes(vec![NodeId(0)], Some(NodeId(0)));
    app
}

#[test]
fn reference_identity_rejected_load_and_correct_hash_open_preserve_app_state_and_history() {
    let mut app = existing_app();
    let before = retained(&app);
    let mut missing_section = crate::sample::portal_frame();
    missing_section.elements[0].section = Some(SectionId(678));
    let mut duplicate_case = crate::sample::portal_frame();
    duplicate_case.load_cases[1].id = LoadCaseId(0);
    for (label, invalid, expected) in [
        ("missing-section", missing_section, "Elem 0 -> Section 678"),
        ("duplicate-case", duplicate_case, "荷重ケース番号 0 が重複"),
    ] {
        let file = path(label);
        super::ovika_test_helpers::write_invalid_container(&file, &invalid);
        let original_file = std::fs::read(&file).unwrap();
        for open_file in [false, true] {
            if open_file {
                app.open_project_from(file.clone());
            } else {
                assert!(!app.load_model(invalid.clone()));
            }
            let reason = app.session.core.scoped.last_error.as_ref().unwrap();
            assert!(reason.contains(expected), "{reason}");
            assert_eq!(retained(&app), before);
            assert_eq!(std::fs::read(&file).unwrap(), original_file);
        }
        std::fs::remove_file(file).unwrap();
    }
    app.session
        .core
        .scoped
        .undo
        .undo(&mut app.session.core.model);
    assert_eq!(app.session.core.model.nodes[0].coord[0], 0.);
    app.session
        .core
        .scoped
        .undo
        .redo(&mut app.session.core.model);
    assert_eq!(bytes(&app.session.core.model), before.model);
    app.session
        .core
        .scoped
        .undo
        .redo(&mut app.session.core.model);
    assert_eq!(app.session.core.model.nodes[0].coord[0], -200.);
}

fn pushover(qu: f64) -> sepika_solver::nonlinear::pushover::PushoverResult {
    use sepika_solver::nonlinear::pushover::*;
    PushoverResult {
        target: None,
        wall_capacities: vec![],
        rc_wall_shear_method: Default::default(),
        steps: vec![],
        wall_history: None,
        wall_run: None,
        confirmed_history: None,
        ds_evaluation: None,
        capacity_evaluation: None,
        capacity_curve: vec![],
        hinges: vec![],
        shear_yields: vec![],
        shear_diagnostics: vec![],
        steel_design_issue: None,
        steel_limit_checks: vec![],
        mechanism: MechanismType::Partial,
        qu,
        member_response: vec![],
        member_history: vec![],
        fiber_states: vec![],
        termination: Default::default(),
        rc_wall_shear: None,
    }
}

#[test]
fn reference_identity_save_rejection_preserves_results_and_existing_file() {
    let mut app = existing_app();
    let file = path("existing-save");
    sepika_io::ovika::save_ovika(&file, &Model::default(), Default::default()).unwrap();
    let original_file = std::fs::read(&file).unwrap();
    app.session.core.model.elements[0].section = Some(SectionId(678));
    let bundle = app.session.core.scoped.results.as_mut().unwrap();

    bundle.pushover_x = Some(pushover(22.));
    bundle.pushover_y = Some(pushover(33.));
    app.session.core.scoped.pushover_view_dir = SeismicDir::Y;
    let before = retained(&app);
    app.save_project_to_opts(file.clone(), Some(false));
    let reason = app.session.core.scoped.last_error.as_ref().unwrap();
    assert!(reason.contains("Elem 0 -> Section 678"), "{reason}");
    assert_eq!(retained(&app), before);
    assert_eq!(std::fs::read(&file).unwrap(), original_file);
    assert!(sepika_io::ovika::load_ovika(&file)
        .unwrap()
        .model
        .elements
        .is_empty());
    std::fs::remove_file(file).unwrap();
}

#[test]
fn reference_identity_incomplete_models_save_and_load_without_gui_completion_requirements() {
    let mut model = crate::sample::portal_frame();
    for element in &mut model.elements {
        element.section = None;
    }
    let mut app = App::default();
    assert!(app.load_model(model));
    let before = bytes(&app.session.core.model);
    let file = path("none");
    app.save_project_to(file.clone());
    assert!(
        app.session.core.scoped.last_error.is_none(),
        "{:?}",
        app.session.core.scoped.last_error
    );
    assert_eq!(bytes(&app.session.core.model), before);
    assert_eq!(
        bytes(&sepika_io::ovika::load_ovika(&file).unwrap().model),
        before
    );
    assert!(!app.session.core.scoped.staleness.unsaved_changes);
    std::fs::remove_file(file).unwrap();

    let mut invalid = app.session.core.model.clone();
    invalid.sections[0].frame_use = None;
    assert!(!app.load_model(invalid));
    assert!(app
        .session
        .core
        .scoped
        .last_error
        .as_deref()
        .unwrap()
        .contains("用途が未指定"));
    assert_eq!(bytes(&app.session.core.model), before);
}

#[test]
fn reference_identity_wall_plate_without_parent_wall_region_keeps_stable_assignment_id() {
    let mut model = Model::default();
    for (index, coord) in [
        [0., 0., 0.],
        [1000., 0., 0.],
        [1000., 0., 1000.],
        [0., 0., 1000.],
    ]
    .into_iter()
    .enumerate()
    {
        model.nodes.push(Node {
            id: NodeId(index as u32),
            coord,
            restraint: Default::default(),
            mass: None,
            story: None,
            support_spring: None,
        });
    }
    model.add_enclosed_wall_plate_from_nodes(
        &[NodeId(0), NodeId(1), NodeId(2), NodeId(3)],
        WallPlate {
            opening_height_uses_beam_tops: false,
            id: WallPlateId(0),
            section: None,
            self_weight_shares: vec![],
            opening_weight: 0.,
            openings: vec![],
            loads: vec![],
            slit: Default::default(),
            dl_support: None,
        },
    );
    model.wall_assignment_regions.regions[0].id = WallPlateAssignmentRegionId(632);
    assert!(model.wall_regions.is_empty());
    model.validate_reference_ids().unwrap();
    assert!(model.wall_plates[0].has_quad_boundary(&model));
    let file = path("parentless-wall");
    sepika_io::ovika::save_ovika(&file, &model, Default::default()).unwrap();
    let loaded = sepika_io::ovika::load_ovika(&file).unwrap().model;
    assert_eq!(bytes(&loaded), bytes(&model));
    std::fs::remove_file(file).unwrap();
}

#[derive(Clone, Copy, Debug)]
enum InternalReference {
    NodeStory,
    StoryNode,
    DiaphragmStory,
    DiaphragmMaster,
    DiaphragmSlave,
    LinkMaster,
    LinkSlave,
    MpcMaster,
    MpcTerm,
    ManualLoad,
    AutoLoad,
    GeneratedMaster,
    CalculatedStory,
    RecordedDiaphragmStory,
    RecordedDiaphragmMaster,
    RecordedDiaphragmSlave,
    RecordedLinkMaster,
    RecordedLinkSlave,
    RecordedMpcMaster,
    RecordedMpcTerm,
    RecordedRestraint,
}

impl InternalReference {
    const ALL: [Self; 21] = [
        Self::NodeStory,
        Self::StoryNode,
        Self::DiaphragmStory,
        Self::DiaphragmMaster,
        Self::DiaphragmSlave,
        Self::LinkMaster,
        Self::LinkSlave,
        Self::MpcMaster,
        Self::MpcTerm,
        Self::ManualLoad,
        Self::AutoLoad,
        Self::GeneratedMaster,
        Self::CalculatedStory,
        Self::RecordedDiaphragmStory,
        Self::RecordedDiaphragmMaster,
        Self::RecordedDiaphragmSlave,
        Self::RecordedLinkMaster,
        Self::RecordedLinkSlave,
        Self::RecordedMpcMaster,
        Self::RecordedMpcTerm,
        Self::RecordedRestraint,
    ];

    fn target_kind(self) -> &'static str {
        match self {
            Self::NodeStory
            | Self::DiaphragmStory
            | Self::CalculatedStory
            | Self::RecordedDiaphragmStory => "Story",
            _ => "Node",
        }
    }

    fn model(self, mut model: Model, absent: Option<u32>) -> Model {
        use sepika_core::dof::{Dof, Dof6Mask};
        model.stories.clear();
        model.constraints.clear();
        model.seismic_weight_generation = None;
        for case in &mut model.load_cases {
            case.nodal
                .retain(|load| !matches!(load.source, LoadSource::SeismicAi(_)));
        }
        for node in &mut model.nodes {
            node.story = None;
        }
        model.stories.push(Story {
            id: StoryId(0),
            name: "基部".into(),
            elevation: Some(0.),
            sl_offset_mm: Some(0.0),
            node_ids: vec![],
            seismic_weight: None,
            weight_override: None,
            dynamic_mass: None,
            standard_floor_load: None,
            column_finish_area_weight: 0.,
            fireproof: Default::default(),
            wall_weights: vec![],
            level_kind: Default::default(),
            structure: Default::default(),
        });
        let master = NodeId(absent.unwrap_or(0));
        let slave = NodeId(absent.unwrap_or(1));
        let story = StoryId(absent.unwrap_or(0));
        let mut record = SeismicWeightGeneration {
            input_key: vec![],
            output_key: vec![],
            released_nodes: Vec::new(),
            calculated_weights: vec![],
            automatic_node_stories: Vec::new(),
            automatic_diaphragms: vec![],
            automatic_master_restraints: vec![],
        };
        match self {
            Self::NodeStory => model.nodes[0].story = Some(story),
            Self::StoryNode => model.stories[0].node_ids = vec![master],
            Self::DiaphragmStory => model.constraints.push(Constraint::rigid_diaphragm(
                story,
                NodeId(0),
                vec![NodeId(1)],
            )),
            Self::DiaphragmMaster => model.constraints.push(Constraint::rigid_diaphragm(
                StoryId(0),
                master,
                vec![NodeId(1)],
            )),
            Self::DiaphragmSlave => model.constraints.push(Constraint::rigid_diaphragm(
                StoryId(0),
                NodeId(0),
                vec![slave],
            )),
            Self::LinkMaster | Self::LinkSlave => model.constraints.push(Constraint::RigidLink {
                master: if matches!(self, Self::LinkMaster) {
                    master
                } else {
                    NodeId(0)
                },
                slaves: vec![if matches!(self, Self::LinkSlave) {
                    slave
                } else {
                    NodeId(1)
                }],
                dofs: Dof6Mask::FIXED,
            }),
            Self::MpcMaster | Self::MpcTerm => model.constraints.push(Constraint::Mpc {
                master: if matches!(self, Self::MpcMaster) {
                    master
                } else {
                    NodeId(0)
                },
                terms: vec![(
                    if matches!(self, Self::MpcTerm) {
                        slave
                    } else {
                        NodeId(1)
                    },
                    Dof::Ux,
                    1.,
                )],
            }),
            Self::ManualLoad => model.load_cases[0]
                .nodal
                .push(NodalLoad::manual(master, [1.; 6])),
            Self::AutoLoad => model.load_cases[0]
                .nodal
                .push(NodalLoad::auto(master, [1.; 6])),
            Self::GeneratedMaster => model.generated_masters = vec![master],
            Self::CalculatedStory => record.calculated_weights = vec![(story, 100.)],
            Self::RecordedDiaphragmStory => {
                record
                    .automatic_diaphragms
                    .push(Constraint::rigid_diaphragm(
                        story,
                        NodeId(0),
                        vec![NodeId(1)],
                    ))
            }
            Self::RecordedDiaphragmMaster => {
                record
                    .automatic_diaphragms
                    .push(Constraint::rigid_diaphragm(
                        StoryId(0),
                        master,
                        vec![NodeId(1)],
                    ))
            }
            Self::RecordedDiaphragmSlave => {
                record
                    .automatic_diaphragms
                    .push(Constraint::rigid_diaphragm(
                        StoryId(0),
                        NodeId(0),
                        vec![slave],
                    ))
            }
            Self::RecordedLinkMaster | Self::RecordedLinkSlave => {
                record.automatic_diaphragms.push(Constraint::RigidLink {
                    master: if matches!(self, Self::RecordedLinkMaster) {
                        master
                    } else {
                        NodeId(0)
                    },
                    slaves: vec![if matches!(self, Self::RecordedLinkSlave) {
                        slave
                    } else {
                        NodeId(1)
                    }],
                    dofs: Dof6Mask::FIXED,
                })
            }
            Self::RecordedMpcMaster | Self::RecordedMpcTerm => {
                record.automatic_diaphragms.push(Constraint::Mpc {
                    master: if matches!(self, Self::RecordedMpcMaster) {
                        master
                    } else {
                        NodeId(0)
                    },
                    terms: vec![(
                        if matches!(self, Self::RecordedMpcTerm) {
                            slave
                        } else {
                            NodeId(1)
                        },
                        Dof::Ux,
                        1.,
                    )],
                })
            }
            Self::RecordedRestraint => {
                record.automatic_master_restraints = vec![(master, Dof6Mask::FIXED)]
            }
        }
        if matches!(
            self,
            Self::CalculatedStory
                | Self::RecordedDiaphragmStory
                | Self::RecordedDiaphragmMaster
                | Self::RecordedDiaphragmSlave
                | Self::RecordedLinkMaster
                | Self::RecordedLinkSlave
                | Self::RecordedMpcMaster
                | Self::RecordedMpcTerm
                | Self::RecordedRestraint
        ) {
            model.seismic_weight_generation = Some(record);
        }
        model
    }
}

#[test]
fn internal_reference_app_entries_accept_existing_targets_and_preserve_rejected_state_and_files() {
    let existing_node_count = existing_app().core.model.nodes.len() as u32;
    for reference in InternalReference::ALL {
        let normal = reference.model(crate::sample::portal_frame(), None);
        let mut control = App::default();
        assert!(
            control.load_model(normal.clone()),
            "{reference:?}: {:?}",
            control.core.scoped.last_error
        );
        let normal_file = path(&format!("681-normal-{reference:?}"));
        control.save_project_to_opts(normal_file.clone(), Some(false));
        assert!(
            control.core.scoped.last_error.is_none(),
            "{reference:?}: {:?}",
            control.core.scoped.last_error
        );
        control.open_project_from(normal_file.clone());
        assert!(
            control.core.scoped.last_error.is_none(),
            "{reference:?}: {:?}",
            control.core.scoped.last_error
        );
        assert_eq!(bytes(&control.core.model), bytes(&normal), "{reference:?}");
        std::fs::remove_file(normal_file).unwrap();

        let next_absent = if reference.target_kind() == "Story" {
            1
        } else {
            existing_node_count
        };
        for absent in [next_absent, u32::MAX] {
            let invalid = reference.model(crate::sample::portal_frame(), Some(absent));
            let input = path(&format!("681-input-{reference:?}-{absent}"));
            super::ovika_test_helpers::write_invalid_container(&input, &invalid);
            let input_bytes = std::fs::read(&input).unwrap();
            let output = path(&format!("681-output-{reference:?}-{absent}"));
            sepika_io::ovika::save_ovika(&output, &normal, Default::default()).unwrap();
            let output_bytes = std::fs::read(&output).unwrap();
            let mut app = existing_app();
            let before_load = retained(&app);
            for open_file in [false, true] {
                if open_file {
                    app.open_project_from(input.clone());
                } else {
                    assert!(!app.load_model(invalid.clone()), "{reference:?}/{absent}");
                }
                let error = app.session.core.scoped.last_error.as_ref().unwrap();
                assert!(
                    error.contains(&format!("-> {} {absent}", reference.target_kind())),
                    "{reference:?}: {error}"
                );
                assert_eq!(retained(&app), before_load, "{reference:?}/{absent}");
                assert_eq!(std::fs::read(&input).unwrap(), input_bytes);
                assert_eq!(std::fs::read(&output).unwrap(), output_bytes);
            }

            app.session.core.model = reference.model(app.session.core.model.clone(), Some(absent));
            let bundle = app.session.core.scoped.results.as_mut().unwrap();

            bundle.pushover_y = Some(pushover(33.));
            app.session.core.scoped.pushover_view_dir = SeismicDir::Y;
            let before_save = retained(&app);
            app.save_project_to_opts(output.clone(), Some(false));
            let error = app
                .session
                .core
                .scoped
                .last_error
                .as_ref()
                .unwrap_or_else(|| panic!("{reference:?}/{absent}: 参照切れの保存を拒否する"));
            assert!(
                error.contains(&format!("-> {} {absent}", reference.target_kind())),
                "{reference:?}: {error}"
            );
            assert_eq!(retained(&app), before_save, "{reference:?}/{absent}");
            assert_eq!(std::fs::read(&input).unwrap(), input_bytes);
            assert_eq!(std::fs::read(&output).unwrap(), output_bytes);

            app.session
                .core
                .scoped
                .undo
                .undo(&mut app.session.core.model);
            assert_eq!(app.session.core.model.nodes[0].coord[0], 0.);
            app.session
                .core
                .scoped
                .undo
                .redo(&mut app.session.core.model);
            assert_eq!(bytes(&app.session.core.model), before_save.model);
            app.session
                .core
                .scoped
                .undo
                .redo(&mut app.session.core.model);
            assert_eq!(app.session.core.model.nodes[0].coord[0], -200.);
            std::fs::remove_file(input).unwrap();
            std::fs::remove_file(output).unwrap();
        }
    }
}

#[test]
fn internal_reference_app_roundtrip_keeps_stale_generation_and_inactive_owner() {
    use sepika_core::dof::Dof6Mask;
    let mut model = InternalReference::CalculatedStory.model(crate::sample::portal_frame(), None);
    let owner = NodeId(model.nodes.len() as u32);
    model.nodes.push(Node {
        id: owner,
        coord: [0., 0., 3500.],
        restraint: Dof6Mask::FIXED,
        mass: None,
        story: None,
        support_spring: None,
    });
    model.generated_masters = vec![owner];
    model.stories[0].seismic_weight = Some(200.);
    model.constraints.push(Constraint::rigid_diaphragm(
        StoryId(0),
        NodeId(0),
        vec![NodeId(1)],
    ));
    let record = model.seismic_weight_generation.as_mut().unwrap();
    record.input_key = vec![255];
    record.output_key = vec![254];
    record.automatic_diaphragms = vec![Constraint::rigid_diaphragm(
        StoryId(0),
        owner,
        vec![NodeId(1)],
    )];
    record.automatic_master_restraints = vec![(owner, Dof6Mask::FREE)];
    assert!(!model.is_automatic_seismic_diaphragm(&model.constraints[0]));
    assert!(!model.is_automatic_seismic_master_restraint(owner));
    let expected = bytes(&model);
    let mut app = App::default();
    assert!(app.load_model(model));
    let file = path("681-stale-record-inactive-owner");
    app.save_project_to_opts(file.clone(), Some(false));
    assert!(
        app.session.core.scoped.last_error.is_none(),
        "{:?}",
        app.session.core.scoped.last_error
    );
    assert_eq!(bytes(&app.session.core.model), expected);
    let mut reopened = existing_app();
    reopened.open_project_from(file.clone());
    assert!(
        reopened.session.core.scoped.last_error.is_none(),
        "{:?}",
        reopened.session.core.scoped.last_error
    );
    assert_eq!(bytes(&reopened.session.core.model), expected);
    std::fs::remove_file(file).unwrap();
}
