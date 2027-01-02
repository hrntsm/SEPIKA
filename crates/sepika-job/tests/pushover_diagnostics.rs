use sepika_core::dof::{Dof, Dof6Mask};
use sepika_core::ids::{ElemId, NodeId, StoryId};
use sepika_core::model::{
    default_combinations, default_load_cases, DamperAttr, DamperKind, DamperProps, DamperSpec,
    ElementData, ElementKind, EndCondition, LoadCfg, LocalAxis, Model, NodalLoad, Node, Story,
};
use sepika_job::compute::compute_pushover;
use sepika_job::{AnalysisSettings, JobError};
use sepika_load::ai::SoilClass;
use sepika_solver::nonlinear::pushover::PushoverSign;
use sepika_solver::statics::analysis::{AiMode, SeismicDir};

fn perfectly_plastic_damper_model() -> Model {
    let mut horizontal = Dof6Mask::FIXED;
    horizontal.set_free(Dof::Ux);
    let mut roof = Story::new(StoryId(1), "R".into(), Some(3000.0), Some(0.0));
    roof.node_ids = vec![NodeId(1)];
    roof.seismic_weight = Some(20_000.0);
    Model {
        nodes: vec![
            Node {
                id: NodeId(0),
                coord: [0.0, 0.0, 0.0],
                restraint: Dof6Mask::FIXED,
                mass: None,
                story: Some(StoryId(0)),
                support_spring: None,
            },
            Node {
                id: NodeId(1),
                coord: [3000.0, 0.0, 3000.0],
                restraint: horizontal,
                mass: None,
                story: Some(StoryId(1)),
                support_spring: None,
            },
        ],
        elements: vec![ElementData {
            id: ElemId(0),
            kind: ElementKind::Damper,
            nodes: [NodeId(0), NodeId(1)].into_iter().collect(),
            section: None,
            local_axis: LocalAxis {
                ref_vector: [0.0, 1.0, 0.0],
            },
            end_cond: [EndCondition::Pinned; 2],
            force_regime: Default::default(),
            rigid_zone: Default::default(),
            end_offsets_mm: [[0.0; 3]; 2],
            plastic_zone: None,
            spring: None,
        }],
        stories: vec![
            Story::new(StoryId(0), "B".into(), Some(0.0), Some(0.0)),
            roof,
        ],
        damper_attrs: vec![DamperAttr {
            elem: ElemId(0),
            props: DamperProps {
                kind: DamperKind::HystereticBilinear,
                kd: 1_000.0,
                qy: 10_000.0 * std::f64::consts::SQRT_2,
                k2_ratio: 0.0,
                ..Default::default()
            },
        }],
        load_cfg: Some(LoadCfg {
            dampers: vec![DamperSpec {
                elem: ElemId(0),
                total_weight: 1_000.0,
            }],
            ..Default::default()
        }),
        load_cases: default_load_cases(),
        combinations: default_combinations(),
        ultimate_gravity_combination: Some(0),
        ..Default::default()
    }
}

#[test]
fn 長期荷重と釣り合う状態がない場合は公開解析ジョブが収束失敗を返す() {
    let mut model = perfectly_plastic_damper_model();
    let cfg = AnalysisSettings {
        push_apply_long_term: true,
        push_use_max_disp: false,
        push_use_drift_angle: false,
        ..Default::default()
    };

    // 45度の完全弾塑性ダンパーの水平負担上限は10 kN。
    model.load_cases[0].nodal = vec![NodalLoad::manual(
        NodeId(1),
        [5_000.0, 0.0, 0.0, 0.0, 0.0, 0.0],
    )];
    let result = compute_pushover(model.clone(), cfg).expect("上限より小さい載荷は釣り合う");
    assert_eq!(result.steps[0].load_factor, 0.0);

    model.load_cases[0].nodal[0].values[0] = 15_000.0;
    let error = compute_pushover(model, cfg).unwrap_err();
    assert!(
        matches!(&error, JobError::Convergence(reason) if reason.contains("長期荷重の初期載荷")),
        "{error}"
    );
    assert!(error.to_string().starts_with("収束しませんでした: "));
}

#[test]
fn 水平荷重で確定ステップを得られない場合は公開解析ジョブが収束失敗を返す() {
    let mut model = perfectly_plastic_damper_model();
    model.stories[1].seismic_weight = Some(1_000_000.0);
    let cfg = AnalysisSettings {
        push_apply_long_term: false,
        push_steps: 1,
        push_use_max_disp: false,
        push_use_drift_angle: false,
        ..Default::default()
    };

    let run = compute_pushover(model.clone(), cfg).unwrap();
    assert_eq!(run.steps[0].load_factor, 1.0 / 32.0);
    assert!((run.steps[0].base_shear - 6250.0).abs() < 1e-6);

    // 基準水平力204,800 kNを14回半減しても12.5 kNで、水平負担上限10 kNを上回る。
    model.stories[1].seismic_weight = Some(1_024_000_000.0);
    let error = compute_pushover(model, cfg).unwrap_err();
    assert!(
        matches!(&error, JobError::Convergence(reason) if reason.contains("水平荷重の増分で確定ステップが得られません")),
        "{error}"
    );
}

#[test]
fn 増分の各層の正負せん断力は現在の標準地震荷重に一致する() {
    use sepika_job::auto_loads::{apply_auto_load_cases, compute_seismic_auto_load_cases};

    for (dir, sign, axis, factor) in [
        (SeismicDir::X, PushoverSign::Positive, 0, 1.0),
        (SeismicDir::X, PushoverSign::Negative, 0, -1.0),
        (SeismicDir::Y, PushoverSign::Positive, 1, 1.0),
        (SeismicDir::Y, PushoverSign::Negative, 1, -1.0),
    ] {
        let mut model = perfectly_plastic_damper_model();
        model.stories[1].elevation = Some(20_000.0);
        model.stories[1].seismic_weight = Some(15_000.0);
        model.nodes[1].coord = [0.0, 0.0, 20_000.0];
        model.nodes[1].coord[axis] = 20_000.0;
        if axis == 1 {
            model.nodes[1].restraint = Dof6Mask::FIXED;
            model.nodes[1].restraint.set_free(Dof::Uy);
            model.elements[0].local_axis.ref_vector = [1.0, 0.0, 0.0];
        }
        let mut roof = Story::new(StoryId(2), "RF".into(), Some(40_000.0), Some(0.0));
        roof.node_ids = vec![NodeId(2)];
        roof.seismic_weight = Some(5_000.0);
        model.stories.push(roof);
        let mut node = model.nodes[1].clone();
        node.id = NodeId(2);
        node.story = Some(StoryId(2));
        node.coord = node.coord.map(|v| 2.0 * v);
        model.nodes.push(node);
        let mut damper = model.elements[0].clone();
        damper.id = ElemId(1);
        damper.nodes = [NodeId(1), NodeId(2)].into_iter().collect();
        model.elements.push(damper);
        model.damper_attrs.push(DamperAttr {
            elem: ElemId(1),
            props: model.damper_attrs[0].props,
        });
        model.load_cfg.as_mut().unwrap().dampers.push(DamperSpec {
            elem: ElemId(1),
            total_weight: 1_000.0,
        });
        let old = compute_seismic_auto_load_cases(&model, &AnalysisSettings::default(), None);
        apply_auto_load_cases(&mut model, &old.cases);
        let cfg = AnalysisSettings {
            z: 0.8,
            soil: SoilClass::I,
            c0: 0.3,
            push_dir: dir,
            push_sign: sign,
            push_apply_long_term: false,
            push_steps: 2,
            push_use_drift_angle: false,
            ..Default::default()
        };
        let result = compute_pushover(model, cfg).unwrap();
        assert_eq!(result.wall_run.unwrap().sign, sign);
        assert_eq!(result.capacity_curve.len(), 2);
        // T=0.8 s、第一種地盤でRt=0.8、上層の累積重量比1/4でAi=31/17。
        for (point, lambda) in result.capacity_curve.iter().zip([0.5, 1.0]) {
            assert!(point.roof_disp * factor > 0.0);
            assert!((point.base_shear - factor * lambda * 3840.0).abs() < 1e-6);
            assert!((point.story_shear[0] - factor * lambda * 3840.0).abs() < 1e-6);
            assert!((point.story_shear[1] - factor * lambda * 29760.0 / 17.0).abs() < 1e-6);
        }
    }
}

#[test]
fn 地震荷重が生成できなければ旧荷重や既定値で増分解析を行わない() {
    use sepika_job::auto_loads::{apply_auto_load_cases, compute_seismic_auto_load_cases};
    let mut model = perfectly_plastic_damper_model();
    let mut cfg = AnalysisSettings::default();
    let old = compute_seismic_auto_load_cases(&model, &cfg, None);
    apply_auto_load_cases(&mut model, &old.cases);
    cfg.c0 = 0.1;
    assert!(
        matches!(compute_pushover(model.clone(), cfg), Err(JobError::InvalidInput(s)) if s.contains("C0"))
    );
    cfg.c0 = 0.2;
    cfg.ai_mode = AiMode::SemiPrecise;
    assert!(
        matches!(compute_pushover(model.clone(), cfg), Err(JobError::InvalidInput(s)) if s.contains("固有値"))
    );
    cfg.ai_mode = AiMode::Approx;
    model
        .constraints
        .push(sepika_core::model::Constraint::RigidDiaphragm {
            story: StoryId(1),
            master: NodeId(1),
            slaves: vec![],
            weight: Some(20_000.0),
            ci_override: Some(0.3),
        });
    assert!(
        matches!(compute_pushover(model, cfg), Err(JobError::InvalidInput(s)) if s.contains("Ci"))
    );
}

#[test]
fn 同じ長期架構用組合せの増分初期変位と無加振時変位が一致する() {
    use sepika_core::model::LoadCaseKind;
    use sepika_solver::dynamic::timehistory::GroundMotion;
    let mut model = perfectly_plastic_damper_model();
    model.load_cfg.as_mut().unwrap().dampers[0].total_weight = 0.;
    model.nodes[1].mass = Some([2., 0., 0., 0., 0., 0.]);
    let mut snow = model.load_cases[0].clone();
    snow.id = sepika_core::ids::LoadCaseId(77);
    snow.kind = LoadCaseKind::Snow;
    snow.name = "積雪".into();
    snow.nodal = vec![NodalLoad::manual(NodeId(1), [5000., 0., 0., 0., 0., 0.])];
    model.combinations[0].terms.push((snow.id, 0.7));
    model.load_cases.push(snow);
    let settings = AnalysisSettings {
        th_nonlinear: true,
        th_damping: 0.,
        th_record_every: 1,
        push_steps: 2,
        ..Default::default()
    };
    let wave = GroundMotion {
        dt: 0.01,
        accel_x: vec![0.; 3],
        accel_y: None,
    };
    let push = compute_pushover(model.clone(), settings).unwrap();
    let history = sepika_job::compute::compute_time_history(model, settings, wave).unwrap();
    assert_eq!(push.steps[0].load_factor, 0.);
    // 45度の軸ばねの水平剛性は 500 N/mm。積雪の水平荷重 3500 N で 7 mm。
    let initial_mm = push.steps[0].floor_disp[1][0];
    assert!((initial_mm - 7.).abs() < 1e-8, "{initial_mm}");
    for frame in history.recording.unwrap().node_disp {
        assert!((frame[1][0] - initial_mm).abs() < 1e-8);
    }
}
