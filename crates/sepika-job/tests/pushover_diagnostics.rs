use sepika_core::dof::{Dof, Dof6Mask};
use sepika_core::ids::{ElemId, NodeId, StoryId};
use sepika_core::model::{
    default_combinations, default_load_cases, DamperAttr, DamperKind, DamperProps, DamperSpec,
    ElementData, ElementKind, EndCondition, LoadCfg, LocalAxis, Model, NodalLoad, Node, Story,
};
use sepika_job::compute::compute_pushover;
use sepika_job::{AnalysisSettings, JobError};
use sepika_solver::nonlinear::pushover::PushoverSign;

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

    // 基準水平力200 kNを4回半減した12.5 kNも、ダンパーの水平負担上限10 kNを上回る。
    let error = compute_pushover(model, cfg).unwrap_err();
    assert!(
        matches!(&error, JobError::Convergence(reason) if reason.contains("水平荷重の増分で確定ステップが得られません")),
        "{error}"
    );
}

#[test]
fn 公開の増分解析ジョブは設定した符号で載荷する() {
    let model = perfectly_plastic_damper_model();
    let cfg = AnalysisSettings {
        push_apply_long_term: false,
        push_steps: 1,
        push_sign: PushoverSign::Negative,
        push_use_drift_angle: false,
        ..Default::default()
    };
    let result = compute_pushover(model, cfg).unwrap();
    assert_eq!(result.wall_run.unwrap().sign, PushoverSign::Negative);
    assert!(result.steps.last().unwrap().top_disp < 0.0);
    assert!(result.steps.last().unwrap().base_shear < 0.0);
}
