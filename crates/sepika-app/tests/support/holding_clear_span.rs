use super::App;
use sepika_core::model::Model;
use sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose;
use sepika_solver::statics::analysis::SeismicDir;

#[path = "frame_gravity.rs"]
mod frame_gravity;

pub fn rc_rank_portal(model: Model, circular_column: bool, story_height_mm: f64) -> App {
    rc_rank_portal_with_sections(model, circular_column, story_height_mm, |_| {})
}

pub fn rc_rank_portal_with_sections(
    model: Model,
    circular_column: bool,
    story_height_mm: f64,
    set_sections: impl FnOnce(&mut Model),
) -> App {
    let mut app = rc_rank_portal_input(model, circular_column, story_height_mm, set_sections);
    app.run_preparation();
    app.run_seismic(SeismicDir::X);
    app.run_seismic(SeismicDir::Y);
    app.run_pushover();
    assert!(
        app.core.scoped.last_error.is_none(),
        "高さ {story_height_mm} mm・円柱 {circular_column}: {:?}",
        app.core.scoped.last_error
    );
    app.core.design_rank_auto = true;
    let po = app
        .core
        .scoped
        .results
        .as_mut()
        .unwrap()
        .pushover_x
        .as_mut()
        .unwrap();
    let step = po.capacity_curve.last().unwrap().step;
    let mut ds = po
        .evaluation_point(
            EvaluationPurpose::Ds,
            SeismicDir::X,
            step,
            "終端確定ステップ".into(),
        )
        .unwrap();
    ds.member_capacities_n = po
        .member_response
        .iter()
        .map(|member| (member.elem, 1_000_000.0))
        .collect();
    po.ds_evaluation = Some(ds);
    po.capacity_evaluation = Some(
        po.evaluation_point(
            EvaluationPurpose::HoldingCapacity,
            SeismicDir::X,
            step,
            "終端確定ステップ".into(),
        )
        .unwrap(),
    );
    app
}

pub fn rc_rank_portal_input(
    mut model: Model,
    circular_column: bool,
    story_height_mm: f64,
    set_sections: impl FnOnce(&mut Model),
) -> App {
    use sepika_core::dof::{Dof, Dof6Mask};
    use sepika_core::ids::{ElemId, NodeId, SectionId};
    use sepika_core::model::{Constraint, EndCondition, GirderTorsionMode, Node};
    use sepika_core::section_shape::{CircleColumnHoop, RcCircleColumnRebar, SectionShape};

    model.elements.pop();
    model.sections.truncate(2);
    for node in &mut model.nodes[2..] {
        node.coord[2] = story_height_mm;
        for dof in [Dof::Rx, Dof::Ry] {
            node.restraint.set_fixed(dof);
        }
    }
    model.stories[1].elevation = Some(story_height_mm);
    let story = model.stories[1].id;
    let [left, right] = [model.nodes[2].id, model.nodes[3].id];
    let floor = if circular_column {
        let mut end_nodes = [NodeId(0); 2];
        for (end, existing) in [1, 3].into_iter().enumerate() {
            let mut node = model.nodes[existing].clone();
            node.id = NodeId(model.nodes.len() as u32);
            node.coord[1] += 2000.0;
            end_nodes[end] = node.id;
            model.nodes.push(node);
        }
        let mut column = model.elements[1].clone();
        column.id = ElemId(model.elements.len() as u32);
        column.section = Some(SectionId(2));
        column.nodes = end_nodes.into_iter().collect();
        model.elements.push(column);
        Constraint::rigid_diaphragm(story, right, vec![left, end_nodes[1]])
    } else {
        let master = NodeId(model.nodes.len() as u32);
        let midpoint_x = (model.nodes[2].coord[0] + model.nodes[3].coord[0]) / 2.0;
        model.nodes.push(Node {
            id: master,
            coord: [midpoint_x, 0.0, story_height_mm],
            restraint: Dof6Mask(0b011100),
            mass: None,
            story: Some(story),
            support_spring: None,
        });
        Constraint::rigid_diaphragm(story, master, vec![left, right])
    };
    model.constraints.push(floor);
    model.elements[2].end_cond = [EndCondition::Pinned; 2];
    if circular_column {
        // 両端ピンの梁・円柱が剛床回転を拘束しないので、矩形柱のねじりを保持する。
        model.girder_torsion = GirderTorsionMode::Keep;
        let section = &mut model.sections[0];
        let old = section.clone();
        *section = SectionShape::RcColumnCircle {
            d: 600.0,
            rebar: RcCircleColumnRebar {
                main_dia: sepika_core::section_shape::RebarSize::DiameterMm(22.0),
                count: 8,
                cover: 40.0,
                hoop: CircleColumnHoop {
                    kind: sepika_core::section_shape::CircleColumnHoopKind::Other,
                    dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                    pitch: 100.0,
                },
            },
        }
        .to_section(old.id, old.name);
        section.frame_use = old.frame_use;
        section.material = old.material;
        section.rebar_material = old.rebar_material;
        section.shear_rebar_material = old.shear_rebar_material;
        model.elements[0].end_cond = [EndCondition::Pinned; 2];
        model.elements[1].section = Some(SectionId(2));
        model.sections.push(sepika_core::model::Section {
            id: SectionId(2),
            name: "S2".into(),
            ..old
        });
    }

    set_sections(&mut model);
    let mut app = App::default();
    frame_gravity::select_frame_gravity(&mut model);
    app.load_model(model);
    app.core.design_frame = sepika_design_jp::secondary::holding_capacity::FrameType::RcFrame;
    app.core.analysis_cfg.threads = 1;
    app.core.analysis_cfg.push_apply_long_term = true;
    app.core.analysis_cfg.push_steps = 2;
    app.core.analysis_cfg.push_use_max_disp = false;
    app.core.analysis_cfg.push_use_drift_angle = false;
    app
}
