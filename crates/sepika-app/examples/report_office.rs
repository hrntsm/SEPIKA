//! 使い方ガイドの混構造2階建て事務所と電子計算書を生成する。
use sepika_app::{
    app::{App, LoadBasis, ReportInfo, ReportOptions, ReportRoute},
    design::{ColumnBeamRoute, WallSafetyRoute},
    geometry::{frame_model, BaseSupport, FrameSpec},
};
use sepika_core::{
    ids::{ElemId, MaterialId, NodeId, SecondaryMemberId, SectionId, SlabId, StoryId, WallPlateId},
    material_grade::material_presets,
    model::{
        ElementKind, EndCondition, FrameSectionUse, LoadCaseKind, Material, Model, PlateAssignment,
        SecondaryBeamBoltConnection, SecondaryMember, SecondaryMemberAnchor, SecondaryMemberEnds,
        SecondaryMemberKind, SlabUsage, SteelDesignAttr, WallDlSupport, WallPlate,
    },
    region_rebuild::rebuild_floor_regions,
    section_shape::{
        BeamStirrup, RcBeamRebar, RcRectColumnRebar,
        RebarSize::Standard,
        RectColumnHoop, SectionShape,
        StandardRebar::{D10, D13, D22, D25},
        WallBar, WallBars,
    },
    wall_region_rebuild::rebuild_wall_regions,
};
use sepika_edit::{DeleteMember, DeleteNode, EditCommand};
use sepika_solver::{
    nonlinear::pushover::{story_response::EvaluationPurpose, PushoverSign, PushoverTermination},
    statics::analysis::SeismicDir,
};
use std::{error::Error, fs, path::PathBuf};

const SECOND_FL_MM: f64 = 3500.;
const ROOF_FL_MM: f64 = SECOND_FL_MM + 3200.;
const SLAB_MM: f64 = 150.;
const RC_DEPTH_MM: f64 = 650.;
const ROOF_DEPTH_MM: f64 = 400.;
const SECONDARY_DEPTH_MM: f64 = 300.;
const FIRST_SL_MM: f64 = -RC_DEPTH_MM / 2.;
const SECOND_SL_MM: f64 = SECOND_FL_MM - RC_DEPTH_MM / 2.;
const ROOF_SL_MM: f64 = ROOF_FL_MM - SLAB_MM - ROOF_DEPTH_MM / 2.;
const BAY_MM: f64 = 6000.;
const CORE_MM: f64 = 4500.;
const FRONT_MM: f64 = 3600.;
const DEPTH_MM: f64 = 5400.;
const RIGHT_MM: f64 = 2. * BAY_MM + CORE_MM;
const BACK_MM: f64 = FRONT_MM + 2. * DEPTH_MM;

fn add_material(model: &mut Model, grade: &str) -> Result<MaterialId, String> {
    let preset = material_presets()
        .into_iter()
        .find(|m| m.name == grade)
        .ok_or_else(|| format!("材料がありません　{grade}"))?;
    let material = MaterialId(model.materials.len() as u32);
    model.materials.push(Material {
        id: material,
        name: grade.into(),
        category: preset.category,
        young: preset.young,
        poisson: preset.poisson,
        density: preset.density,
        shear: None,
        fc: preset.fc,
        fy: preset.fy,
        concrete_class: Default::default(),
        approved_rebar: Default::default(),
        strength_factor: None,
    });

    Ok(material)
}

fn office() -> Result<Model, String> {
    let mut model = frame_model(&FrameSpec {
        x_spans: vec![BAY_MM, CORE_MM, BAY_MM],
        y_spans: vec![FRONT_MM, DEPTH_MM, DEPTH_MM],
        story_heights: vec![SECOND_FL_MM, ROOF_FL_MM - SECOND_FL_MM],
        story_names: vec!["1F".into(), "2F".into(), "RF".into()],
        sl_offsets_mm: vec![
            Some(FIRST_SL_MM),
            Some(SECOND_SL_MM - SECOND_FL_MM),
            Some(ROOF_SL_MM - ROOF_FL_MM),
        ],
        base_support: BaseSupport::Pinned,
        slab_usage: Some(SlabUsage::Office),
        slab_concrete: "Fc24".into(),
        slab_thickness: SLAB_MM,
        ..Default::default()
    })?;
    model.ultimate_gravity_combination = Some(
        model
            .combinations
            .iter()
            .position(|c| c.name == "DL + LL")
            .ok_or("例題の長期架構用組合せがありません")?,
    );
    let slab_template = model.slabs[0].clone();
    model.slabs.clear();
    model.floor_regions.clear();
    model.floor_assignment_regions = Default::default();
    let setback: Vec<_> = model
        .nodes
        .iter()
        .rev()
        .filter(|n| n.coord[2] == ROOF_SL_MM && n.coord[1] == 0. && n.coord[0] > BAY_MM)
        .map(|n| n.id)
        .collect();
    let removed: Vec<_> = model
        .elements
        .iter()
        .rev()
        .filter(|e| e.nodes.iter().any(|id| setback.contains(id)))
        .map(|e| e.id)
        .collect();
    for id in removed {
        if let Some(reason) = (DeleteMember { id }).apply(&mut model).rejection() {
            return Err(reason.to_string());
        }
    }
    for id in setback {
        (DeleteNode { id }).apply(&mut model);
    }
    let concrete = model.sections[0].material.ok_or("床板の材料がありません")?;
    let rebar = add_material(&mut model, "SD345")?;
    let hoop = add_material(&mut model, "SD295")?;
    let tube = add_material(&mut model, "BCR295")?;
    let steel = add_material(&mut model, "SN400")?;
    let mut add = |name: &str, usage, material, shape: SectionShape| {
        let id = SectionId(model.sections.len() as u32);
        let mut section = shape.to_section(id, name.into());
        section.frame_use = Some(usage);
        section.material = Some(material);
        if material == concrete {
            section.rebar_material = Some(if usage == FrameSectionUse::Wall {
                hoop
            } else {
                rebar
            });
            section.shear_rebar_material = Some(hoop);
        }
        model.sections.push(section);
        id
    };
    let column = add(
        "C1",
        FrameSectionUse::Column,
        concrete,
        SectionShape::RcColumnRect {
            b: 600.,
            d: 600.,
            rebar: RcRectColumnRebar {
                main_dia: Standard(D25),
                x: vec![4],
                y: vec![4],
                cover: 45.,
                hoop: RectColumnHoop {
                    dia: Standard(D13),
                    pitch: 100.,
                    legs_x: 4,
                    legs_y: 4,
                },
            },
        },
    );
    let girder = add(
        "G1",
        FrameSectionUse::Girder,
        concrete,
        SectionShape::RcBeamRect {
            b: 350.,
            d: RC_DEPTH_MM,
            rebar: RcBeamRebar {
                main_dia: Standard(D22),
                top: vec![4],
                bottom: vec![4],
                cover: 40.,
                stirrup: BeamStirrup {
                    dia: Standard(D13),
                    pitch: 150.,
                    legs: 2,
                },
            },
        },
    );
    let wall = add(
        "W1",
        FrameSectionUse::Wall,
        concrete,
        SectionShape::RcWall {
            thickness: 180.,
            bars: WallBars::both(WallBar {
                dia: D10,
                pitch_mm: 200.,
                double: true,
            }),
        },
    );
    let steel_column = add(
        "SC1",
        FrameSectionUse::Column,
        tube,
        SectionShape::SteelBox {
            height: 300.,
            width: 300.,
            thick: 12.,
            horizontal_thick: 12.,
            corner_r: Some(30.),
        },
    );
    let roof_girder = add(
        "SG1",
        FrameSectionUse::Girder,
        steel,
        SectionShape::SteelH {
            height: ROOF_DEPTH_MM,
            width: 200.,
            web_thick: 8.,
            flange_thick: 13.,
            root_r: Some(13.),
        },
    );
    let beam = add(
        "SB1",
        FrameSectionUse::Beam,
        steel,
        SectionShape::SteelH {
            height: SECONDARY_DEPTH_MM,
            width: 150.,
            web_thick: 6.5,
            flange_thick: 9.,
            root_r: Some(13.),
        },
    );
    let brace = add(
        "V1",
        FrameSectionUse::Brace,
        tube,
        SectionShape::SteelBox {
            height: 175.,
            width: 175.,
            thick: 9.,
            horizontal_thick: 9.,
            corner_r: Some(22.5),
        },
    );
    for e in &mut model.elements {
        let [a, b] = [e.nodes[0], e.nodes[1]].map(|id| model.nodes[id.index()].coord[2]);
        e.section = Some(if a == b && a == ROOF_SL_MM {
            roof_girder
        } else if a == b {
            girder
        } else if a.min(b) == FIRST_SL_MM {
            column
        } else {
            model.steel_design_attrs.push(SteelDesignAttr {
                elem: e.id,
                lk_y_direct: Some(6400.),
                lk_z_direct: Some(6400.),
                lb_direct: None,
                lateral_brace_count: None,
                shear_areas_mm2: [None; 2],
                column_lateral_buckling_end_supports: None,
            });
            steel_column
        });
    }
    model.secondary_beam_bolts.insert(
        "SB1".into(),
        SecondaryBeamBoltConnection {
            count: 3,
            ..Default::default()
        },
    );
    add_walls_and_braces(&mut model, wall, brace)?;
    add_floor_beams(&mut model, beam, slab_template)?;
    Ok(model)
}

fn add_walls_and_braces(
    model: &mut Model,
    wall: SectionId,
    brace: SectionId,
) -> Result<(), String> {
    let node = |model: &Model, x, y, z| -> Result<NodeId, String> {
        model
            .nodes
            .iter()
            .find(|n| n.coord == [x, y, z])
            .map(|n| n.id)
            .ok_or_else(|| format!("節点がありません ({x}, {y}, {z})"))
    };
    for ([x, y], [top_x, top_y]) in [
        ([0., 0.], [BAY_MM, 0.]),
        ([RIGHT_MM, FRONT_MM], [RIGHT_MM - BAY_MM, FRONT_MM]),
        ([0., BACK_MM], [BAY_MM, BACK_MM]),
        ([RIGHT_MM, BACK_MM], [RIGHT_MM - BAY_MM, BACK_MM]),
        ([0., BACK_MM], [0., BACK_MM - DEPTH_MM]),
        ([RIGHT_MM, BACK_MM], [RIGHT_MM, BACK_MM - DEPTH_MM]),
    ] {
        let mut diagonal = model.elements[0].clone();
        diagonal.id = ElemId(model.elements.len() as u32);
        diagonal.section = Some(brace);
        diagonal.kind = ElementKind::Brace;
        diagonal.nodes = [
            node(model, x, y, SECOND_SL_MM)?,
            node(model, top_x, top_y, ROOF_SL_MM)?,
        ]
        .into_iter()
        .collect();
        diagonal.local_axis.ref_vector = if x == top_x {
            [1., 0., 0.]
        } else {
            [0., 1., 0.]
        };
        diagonal.end_cond = [EndCondition::Pinned; 2];
        model.elements.push(diagonal);
    }
    model.rebuild_wall_assignment_regions();
    for ([x, y], [end_x, end_y]) in [
        ([0., FRONT_MM], [0., FRONT_MM + DEPTH_MM]),
        ([RIGHT_MM, FRONT_MM], [RIGHT_MM, FRONT_MM + DEPTH_MM]),
        ([BAY_MM, FRONT_MM], [BAY_MM + CORE_MM, FRONT_MM]),
        (
            [BAY_MM, FRONT_MM + DEPTH_MM],
            [BAY_MM + CORE_MM, FRONT_MM + DEPTH_MM],
        ),
    ] {
        let boundary = [
            node(model, x, y, FIRST_SL_MM)?,
            node(model, end_x, end_y, FIRST_SL_MM)?,
            node(model, end_x, end_y, SECOND_SL_MM)?,
            node(model, x, y, SECOND_SL_MM)?,
        ];
        model
            .assign_enclosed_wall_plate_to_matching_region(
                &boundary,
                WallPlate {
                    id: WallPlateId(0),
                    section: Some(wall),
                    opening_height_uses_beam_tops: false,
                    dl_support: Some(WallDlSupport::HeightMidpoint),
                    self_weight_shares: vec![],
                    opening_weight: 0.,
                    openings: vec![],
                    loads: vec![],
                    slit: Default::default(),
                },
            )
            .ok_or("構面に壁版を割り当てられません")?;
    }
    for region in &mut model.wall_assignment_regions.regions {
        if region.assignment.is_unset() {
            region.assignment = PlateAssignment::NoPlate;
        }
    }
    if rebuild_wall_regions(model).wall_plates_assigned != 4 {
        return Err("壁版4枚の割当を確認してください".into());
    }
    Ok(())
}

fn add_floor_beams(
    model: &mut Model,
    beam: SectionId,
    template: sepika_core::model::Slab,
) -> Result<(), String> {
    use sepika_core::model::SupportMemberId;
    model.rebuild_floor_assignment_regions();
    for region in &model.floor_assignment_regions.regions {
        let mut supports = Vec::new();
        for edge in &region.boundary {
            let SupportMemberId::Primary(id) = edge.support else {
                continue;
            };
            let e = &model.elements[id.index()];
            let [a, b] = [e.nodes[0], e.nodes[1]].map(|id| model.nodes[id.index()].coord);
            if a[2] > FIRST_SL_MM && a[1] == b[1] {
                supports.push(edge.support);
            }
        }
        if supports.is_empty() {
            continue;
        }
        let pair: [SupportMemberId; 2] = supports
            .try_into()
            .map_err(|_| "小梁支持大梁の組がありません")?;
        let ends = pair.map(|support| SecondaryMemberAnchor {
            support,
            position: 0.5,
        });
        let sl_mm = model
            .floor_assignment_region_coords(region.id)
            .ok_or("小梁の階が不明です")?[0][2];
        let fl_mm = match sl_mm {
            SECOND_SL_MM => SECOND_FL_MM,
            ROOF_SL_MM => ROOF_FL_MM,
            _ => return Err("小梁の階が不明です".into()),
        };
        let dz_mm = fl_mm - SLAB_MM - SECONDARY_DEPTH_MM / 2. - sl_mm;
        model.unassigned_beams.push(SecondaryMember {
            id: SecondaryMemberId(model.unassigned_beams.len() as u32),
            kind: SecondaryMemberKind::Beam,
            ends: SecondaryMemberEnds::Supported(ends),
            section: Some(beam),
            name: String::new(),
            display_local_axis: None,
            end_offsets_mm: [[0., 0., dz_mm]; 2],
            gravity_end_shares: None,
            post_distances: None,
            lateral_bracing_exclusions: None,
        });
    }
    model.floor_assignment_regions = Default::default();
    if let Some(reason) = model.rebuild_floor_assignment_regions().rejection {
        return Err(reason);
    }
    for i in 0..model.floor_assignment_regions.regions.len() {
        let coords = model
            .floor_assignment_region_coords(model.floor_assignment_regions.regions[i].id)
            .ok_or("床板の頂点がありません")?;
        let mut slab = template.clone();
        slab.id = SlabId(i as u32);
        slab.reference_story = Some(match coords[0][2] {
            FIRST_SL_MM => StoryId(0),
            SECOND_SL_MM => {
                if coords.iter().all(|p| p[0] >= BAY_MM && p[1] <= FRONT_MM) {
                    slab.plate.usage = Some(SlabUsage::RoofResidential);
                }
                StoryId(1)
            }
            ROOF_SL_MM => {
                slab.plate.usage = Some(SlabUsage::RoofUnused);
                StoryId(2)
            }
            _ => return Err("床板の階が不明です".into()),
        });
        model.floor_assignment_regions.regions[i].assignment = PlateAssignment::Plate(slab.id);
        model.slabs.push(slab);
    }
    let report = rebuild_floor_regions(model);
    if report.slabs_assigned != 41 || report.unassigned_beams != 0 || model.beams().count() != 16 {
        return Err(format!("床板・小梁の割当を確認してください {report:?}"));
    }
    Ok(())
}

fn report_info(model: &Model) -> ReportInfo {
    let mut info = ReportInfo {
        project: "青葉事務所　電子計算書の閲覧例".into(),
        building: "青葉事務所（架空）".into(),
        scope: "1階RC造・2階S造の混構造。X・Y両方向のルート3で静的解析・断面検定・増分解析・終局検定・保有水平耐力の記録を読むための例。".into(),
        outline: [
            ("usage", "1階・2階は事務室。\n2階の前面にテラス、屋上は非歩行用。"),
            (
                "structure",
                concat!(
                    "1階RC造・2階S造、延べ437.4 m²。\n",
                    "16.5 m × 14.4 mの3×3スパン。\n",
                    "2階は正面右側の2スパンを3.6 m後退させたL形平面。",
                ),
            ),
            ("above", "2"),
            ("below", "0"),
            ("penthouse", "0"),
            ("area", "237.6"),
            ("floor_area", "437.4"),
            (
                "policy",
                concat!(
                    "静的解析と断面検定の後、X・Y各方向の正負で同じAi分布の増分解析を行う。\n",
                    "Qu用の層間変形角は1/150、Ds用は1/50を探索上限とする。\n",
                    "壁のせん断終局が先行するときはその確定点を共用する。\n",
                    "RC部材の終局検定には各方向のQu用の確定総応答を使う。\n",
                    "2FのRC大梁の長期たわみは下のRC柱C1の側面間を内法とする。",
                ),
            ),
            (
                "assumptions",
                concat!(
                    "1Fの支点16か所はピン支持。\n",
                    "ブレースは両端ピン。\n",
                    "SC1の座屈長さは両軸とも指定値6.4 m。\n",
                    "階高（FL間）は1階3.5 m、2階3.2 m。\n",
                    "床板上面をFLとし、節点は大梁芯のSLに置く。\n",
                    "SLは1F・2FでFL−325 mm、RFでFL−350 mm。\n",
                    "鉄骨梁の上端は床板下面にそろえる。",
                ),
            ),
            (
                "specifications",
                concat!(
                    "1階はRC柱C1・大梁G1、中央と両側に壁W1（厚180 mm）。\n",
                    "2階は角形鋼管柱SC1・H形鋼大梁SG1、X・Y方向にブレースV1。\n",
                    "2階床・屋根に鉄骨小梁SB1（各端F10T M20を3本）。\n",
                    "床板は厚150 mm、Fc24。",
                ),
            ),
            (
                "limits",
                concat!(
                    "閲覧用に設定した架空の建物。\n",
                    "2階の設計用Dsは未指定の柱脚・接合・横補剛・柱耐力低減・脆性破壊等に関する仮定のもとで採用する。\n",
                    "1階はX・Y正負で最大Dsを指定し、RC柱と耐力壁の設計用せん断力の割増しを省略する。\n",
                    "RC部材の終局検定には付着条件の不足などによる未検定項目がある。第13章で確認する。\n",
                    "崩壊形と建物全体の安全性は別途確認する。\n",
                    "RC造とS造の接合部・鉄骨小梁のRC大梁への定着の詳細設計、敷地条件・外装・設備・基礎の検討は含まない。",
                ),
            ),
        ]
        .into_iter()
        .map(|(k, v)| (k.to_owned(), v.to_owned()))
        .collect(),
        ..Default::default()
    };
    for case in &model.load_cases {
        let condition = match case.kind {
            LoadCaseKind::Dead => "柱・大梁・小梁・ブレース・壁版・床板の自重",
            LoadCaseKind::Live => "床の室用途に応じた架構用積載荷重",
            LoadCaseKind::LiveSeismic => "床の室用途に応じた地震用積載荷重",
            LoadCaseKind::Seismic => "各階の重量と地震荷重の設定による水平力",
            _ => continue,
        };
        let mut basis = LoadBasis {
            origin: "自動生成".into(),
            condition: condition.into(),
            source: "例題モデルの準備計算".into(),
            ..Default::default()
        };
        basis.confirm(case);
        info.load_bases.insert(case.id.0, basis);
    }
    info
}

fn check(app: &App) -> Result<(), String> {
    match &app.state().scoped.last_error {
        Some(error) => Err(error.clone()),
        None => Ok(()),
    }
}

fn run_route3(app: &mut App) -> Result<(), String> {
    app.set_ultimate_use_pushover(true);
    for dir in [SeismicDir::Y, SeismicDir::X] {
        for sign in [PushoverSign::Negative, PushoverSign::Positive] {
            run_direction(app, dir, sign)?;
        }
    }
    app.core.analysis_cfg.push_drift_denom = 150.;
    for dir in [SeismicDir::Y, SeismicDir::X] {
        app.set_pushover_view_dir(dir);
        for sign in [PushoverSign::Negative, PushoverSign::Positive] {
            app.core.analysis_cfg.push_sign = sign;
            app.run_adopted_ultimate_review()
                .map_err(|issue| format!("{dir:?}{} 終局検定　{}", sign.label(), issue.message))?;
        }
    }
    Ok(())
}

pub(crate) fn run_direction(
    app: &mut App,
    dir: SeismicDir,
    sign: PushoverSign,
) -> Result<(), String> {
    app.core.analysis_cfg.push_dir = dir;
    app.core.analysis_cfg.push_sign = sign;
    for (purpose, denominator) in [
        (EvaluationPurpose::HoldingCapacity, 150.),
        (EvaluationPurpose::Ds, 50.),
    ] {
        app.core.analysis_cfg.push_drift_denom = denominator;
        app.run_pushover();
        check(app).map_err(|reason| format!("{dir:?}{sign:?} {reason}"))?;
        let run = app.current_latest_holding_run()?;
        if !run.steps.iter().any(|s| s.load_factor.abs() > 0.)
            || run
                .confirmed_history
                .iter()
                .flatten()
                .any(|s| s.roof_panels.len() != 14)
        {
            return Err(format!(
                "{dir:?}{sign:?} 水平加力と屋上14か所の仕口パネルの確定履歴を確認できません"
            ));
        }
        eprintln!(
            "{dir:?}{sign:?} {purpose:?} 1/{denominator} {}ステップ、{}",
            run.steps.len(),
            run.termination.describe(),
        );
        if let Some(step) = run.rc_wall_shear_break().map(|failure| failure.step) {
            for selection in [EvaluationPurpose::Ds, EvaluationPurpose::HoldingCapacity] {
                if purpose == EvaluationPurpose::Ds
                    && selection == EvaluationPurpose::HoldingCapacity
                {
                    continue;
                }
                app.start_holding_point(selection);
                app.set_holding_point(
                    selection,
                    step,
                    "RC耐力壁のせん断終局に初めて達した確定点".into(),
                );
            }
            app.use_holding_ds_resisting_forces(true);
            app.set_holding_review_conditions(true, true);
            app.set_holding_maximum_ds_layers(vec![0]);
            app.adopt_holding_evaluation(EvaluationPurpose::Ds)?;
            if purpose == EvaluationPurpose::HoldingCapacity {
                app.adopt_holding_evaluation(EvaluationPurpose::HoldingCapacity)?;
            }
            break;
        }
        if run.termination != PushoverTermination::TargetReached || purpose == EvaluationPurpose::Ds
        {
            break;
        }
        app.adopt_holding_evaluation(purpose)?;
    }
    if let Err(reason) = app.run_holding_review().calculation {
        eprintln!(
            "{dir:?}{sign:?} {}",
            reason.lines().next().unwrap_or_default()
        );
    }
    Ok(())
}

pub(crate) fn prepare_office(app: &mut App) -> Result<(), String> {
    app.load_model(office()?);
    check(app)?;
    app.core.analysis_cfg.column_beam.routes = [ColumnBeamRoute::Route3; 2];
    app.core.design_rank_auto = true;
    app.core.design_frame = sepika_design_jp::secondary::holding_capacity::FrameType::RcWall;
    app.core.analysis_cfg.rc_wall_safety.route = Some(WallSafetyRoute::Route3);
    app.core.analysis_cfg.push_load_factor_limit = 20;
    app.run_preparation();
    check(app)?;
    app.run_static_all();
    check(app)
}

#[test]
fn 青葉の二階は圧縮側の上限と軸力反転を含む上限を分ける() {
    use sepika_solver::nonlinear::pushover::story_response::{CutForce, ForceGroup, StoryCut};
    let model = office().unwrap();
    let cut = StoryCut {
        layer: 1,
        elevation_mm: 5000.,
        external_n: 0.,
        reference_n: 0.,
        support_n: 0.,
        tolerance_n: 1.,
        unavailable: None,
        forces: model
            .elements
            .iter()
            .filter(|e| e.kind == ElementKind::Brace)
            .map(|e| CutForce {
                elem: e.id,
                group: ForceGroup::Brace,
                force_n: 0.,
            })
            .collect(),
    };
    assert_eq!(cut.forces.len(), 6);
    let positive = cut
        .brace_bounds(&model, SeismicDir::Y, PushoverSign::Positive)
        .unwrap();
    let negative = cut
        .brace_bounds(&model, SeismicDir::Y, PushoverSign::Negative)
        .unwrap();
    assert!((positive.directional_n - 514_893.).abs() < 1.);
    assert!((negative.directional_n - 3_187_744.).abs() < 1.);
    assert_eq!(positive.either_sign_n, negative.directional_n);
    for sign in [PushoverSign::Positive, PushoverSign::Negative] {
        let x = cut.brace_bounds(&model, SeismicDir::X, sign).unwrap();
        assert!((x.directional_n - 3_760_911.).abs() < 1.);
    }
}

fn main() -> Result<(), Box<dyn Error>> {
    let dir = PathBuf::from(
        std::env::args_os()
            .nth(1)
            .ok_or("出力先を指定してください")?,
    );
    let mut app = App::default();
    prepare_office(&mut app)?;
    run_route3(&mut app)?;
    app.set_calculation_report_info(report_info(&app.state().model))?;
    fs::create_dir_all(&dir)?;
    let project = dir.join("office.ovika");
    app.save_project_to(project.clone());
    check(&app)?;

    let mut app = App::default();
    app.open_project_from(project);
    check(&app)?;
    app.run_diagnostics();
    if app.state().scoped.results.is_none() {
        return Err("例題の解析結果を復元できません".into());
    }
    let view = sepika_app::section_view::perspective::svg(&app.state().model)
        .ok_or("架構パースを作成できません")?;
    fs::write(dir.join("frame.svg"), view)?;
    let zip = dir.join("office.zip");
    app.save_calculation_report_with_options(
        &zip,
        ReportOptions {
            route_x: ReportRoute::Route3,
            route_y: ReportRoute::Route3,
            holding: true,
            ..Default::default()
        },
    )?;
    zip::ZipArchive::new(fs::File::open(zip)?)?.extract(dir.join("report"))?;
    Ok(())
}

#[test]
fn 混構造の例題で壁とブレースを配置し両階の小梁荷重を大梁へ伝える() {
    let mut app = App::default();
    prepare_office(&mut app).unwrap();
    app.run_diagnostics();
    assert!(app
        .state()
        .scoped
        .diagnostics
        .iter()
        .all(|d| d.code != "D06067"));
    let model = &app.state().model;
    let cfg = &app.state().analysis_cfg;
    assert_eq!(cfg.column_beam.routes, [ColumnBeamRoute::Route3; 2]);
    assert_eq!(cfg.rc_wall_safety.route, Some(WallSafetyRoute::Route3));
    assert_eq!(cfg.push_load_factor_limit, 20);
    let gravity = &model.combinations[model.ultimate_gravity_combination.unwrap()];
    assert_eq!(
        gravity
            .terms
            .iter()
            .map(|(id, factor)| (model.load_cases[id.index()].kind, *factor))
            .collect::<Vec<_>>(),
        [(LoadCaseKind::Dead, 1.), (LoadCaseKind::Live, 1.)]
    );
    // 各構面の並進時せん断力を通りごとに別集計した値。
    for (dir, expected) in [
        (
            SeismicDir::X,
            [(0.131668129, 1.), (0.022042698, 1.080535159)],
        ),
        (
            SeismicDir::Y,
            [(0.033707757, 1.), (0.026464231, 1.484683482)],
        ),
    ] {
        let metrics = sepika_app::summary::seismic_story_metrics_for_dir(&app, dir);
        assert_eq!(metrics.len(), 2);
        for (m, (re, fes)) in metrics.iter().zip(expected) {
            assert!((m.re.as_ref().unwrap() - re).abs() < 1e-7);
            assert_eq!(m.re_ok, Some(true));
            assert!((m.fes().unwrap() - fes).abs() < 1e-7);
            assert!(m
                .rigidity_cases
                .as_ref()
                .unwrap()
                .coupling_warning
                .as_deref()
                .unwrap()
                .contains("鉛直変位"));
        }
    }
    assert_eq!(
        sepika_app::summary::build_report_csv(&app)
            .matches("Warn　偏心率 Re")
            .count(),
        1
    );
    for (story, (fl_mm, sl_mm)) in
        model
            .stories
            .iter()
            .zip([(0., -325.), (3500., 3175.), (6700., 6350.)])
    {
        assert_eq!(story.fl_mm(), Some(fl_mm));
        assert_eq!(story.sl_mm(), Some(sl_mm));
        assert!(story
            .node_ids
            .iter()
            .all(|&id| model.node(id).unwrap().coord[2] == sl_mm));
    }
    for slab in &model.slabs {
        let placement = model.resolved_slab_placement(slab.id).unwrap();
        assert_eq!(
            placement.top_z_mm,
            [0., 3500., 6700.][placement.reference_story.index()]
        );
    }
    for beam in model.beams() {
        let placement = model
            .beam_placement(sepika_core::model::SupportMemberId::Secondary(beam.id))
            .unwrap();
        for [_, _, z] in placement.actual_ends {
            assert!(matches!(z, 3200. | 6400.));
        }
    }
    let adjacency = sepika_core::adjacency::NodeAdjacency::primary_frame(model);
    let mut rc_count = 0;
    for girder in model.elements.iter().filter(|e| {
        model
            .element_section(e)
            .is_some_and(|s| s.frame_use == Some(FrameSectionUse::Girder))
    }) {
        assert_eq!(girder.end_offsets_mm, [[0.; 3]; 2]);
        if model.element_section(girder).unwrap().name == "G1" {
            let [i, j] =
                sepika_core::face_distance::girder_clear_span_faces(model, girder, &adjacency)
                    .unwrap()
                    .map(Result::unwrap);
            assert!(!i.extended && !j.extended);
            assert_eq!(i.face.position_mm, 300.);
            assert_eq!(j.face.length_mm - j.face.position_mm, 300.);
            rc_count += 1;
        }
    }
    assert_eq!(rc_count, 48);
    let roof = &model.stories[2].node_ids;
    assert_eq!(roof.len(), 14);
    let mut front: Vec<_> = roof
        .iter()
        .map(|id| model.node(*id).unwrap().coord)
        .filter(|p| p[1] == 0.)
        .map(|p| p[0])
        .collect();
    front.sort_by(f64::total_cmp);
    assert_eq!(front, [0., 6000.]);
    assert_eq!(
        model
            .slabs
            .iter()
            .filter(|s| s.plate.usage == Some(SlabUsage::RoofResidential))
            .count(),
        4
    );
    let view = sepika_app::section_view::perspective::svg(model).unwrap();
    assert!(view.contains(r#"class="profile""#));
    assert!(!view.contains("unresolved"));
    assert_eq!(model.wall_plates.len(), 4);
    assert_eq!(
        model
            .elements
            .iter()
            .filter(|e| e.kind == ElementKind::Brace)
            .count(),
        6
    );
    let results = app.state().scoped.results.as_ref().unwrap();
    let supports: Vec<_> = model
        .nodes
        .iter()
        .filter(|n| n.coord[2] == -325. && !model.is_automatic_seismic_master_restraint(n.id))
        .collect();
    assert_eq!(supports.len(), 16);
    let info = report_info(model);
    let mut conditions = info.outline["assumptions"].lines();
    assert_eq!(conditions.next(), Some("1Fの支点16か所はピン支持。"));
    assert_eq!(conditions.next(), Some("ブレースは両端ピン。"));
    assert!(supports
        .iter()
        .all(|n| n.restraint == sepika_core::dof::Dof6Mask::PINNED));
    assert_eq!(results.statics.len(), 5);
    assert_eq!(results.combos.len(), 5);
    for response in results
        .statics
        .iter()
        .map(|(_, r)| r)
        .chain((0..results.combos.len()).map(|i| results.combo_response(i).unwrap()))
    {
        let reactions = &response.support_reactions.as_ref().unwrap().nodes;
        for node in &supports {
            let (_, forces) = reactions.iter().find(|(id, _)| *id == node.id).unwrap();
            assert_eq!(forces[3..], [0.; 3]);
        }
    }
    let base = model.element(ElemId(30)).unwrap();
    assert_eq!(
        model.primary_frame_axis_ends(base).unwrap().unwrap(),
        [[0., 0., -325.], [6000., 0., -325.]]
    );
    assert_eq!(results.slab_checks.len(), 41);
    assert_eq!(results.beam_checks.len(), 16);
    for (_, _, beam) in &results.beam_checks {
        assert!(matches!(beam.span, 3600. | 5400.));
        assert!(!beam.unchecked);
        assert!(beam
            .transfer
            .as_ref()
            .unwrap()
            .primary
            .iter()
            .all(Option::is_some));
        assert!(beam.bolts.as_ref().unwrap().q_n.iter().all(|q| *q > 0.));
    }
}

#[test]
fn 青葉の基礎の柱梁接合部は短期四組合せで節点ごとに検定を保留する() {
    let mut app = App::default();
    prepare_office(&mut app).unwrap();
    let report = app.diagnostic_report();
    let rows = report.iter().flat_map(|s| &s.rows);
    assert!(!rows.clone().any(|r| r.diagnostic.code == "D07028"));
    for node in [0, 3, 6, 9, 12, 15, 18, 21, 24, 26, 29, 32, 35, 37, 40, 43] {
        let target = Some(sepika_core::diagnostic::DiagTarget::Node(
            sepika_core::ids::NodeId(node),
        ));
        assert_eq!(
            rows.clone()
                .filter(|r| r.diagnostic.target == target
                    && r.diagnostic.code == "D07027"
                    && r.diagnostic.contains("基礎の柱梁接合部は一律に検定を保留"))
                .count(),
            4
        );
    }
}

#[test]
fn 青葉の鋼ブレースの伝達力と確定ステップ別の梁の仮定を診断する() {
    let mut app = App::default();
    prepare_office(&mut app).unwrap();
    let prep = app.diagnostic_report();
    let braces: Vec<_> = prep
        .iter()
        .flat_map(|s| &s.rows)
        .filter(|r| r.diagnostic.code == "D03007")
        .collect();
    assert_eq!(braces.len(), 6);
    for (peak, horizontal, vertical, count) in [
        ("928.366", "820.562", "434.214", 4),
        ("1008.816", "869.637", "511.314", 2),
    ] {
        let matched = braces
            .iter()
            .filter(|r| {
                [peak, horizontal, vertical]
                    .iter()
                    .all(|value| r.diagnostic.contains(*value))
            })
            .count();
        assert_eq!(matched, count, "{braces:?}");
    }
    for row in braces {
        assert_eq!(row.level(), "INFO", "{}", row.diagnostic);
        assert!(
            row.diagnostic.contains("最大圧縮耐力")
                && row.diagnostic.contains("未照査")
                && row.diagnostic.contains("XYZ")
        );
    }
    app.core.analysis_cfg.push_dir = SeismicDir::X;
    app.core.analysis_cfg.push_steps = 50;
    app.core.analysis_cfg.push_use_drift_angle = false;
    app.core.analysis_cfg.push_use_max_disp = true;
    app.core.analysis_cfg.push_max_disp = 1.;
    app.run_pushover();
    check(&app).unwrap();
    let report = app.diagnostic_report();
    let warnings: Vec<_> = report
        .iter()
        .flat_map(|s| &s.rows)
        .filter(|r| r.diagnostic.code == "D03006" && r.level() == "WARN")
        .collect();
    let expected: Vec<_> = (30..=77)
        .filter(|id| ![34, 37, 43, 52, 58, 61, 67, 76].contains(id))
        .map(|id| Some(sepika_core::diagnostic::DiagTarget::Member(ElemId(id))))
        .collect();
    assert_eq!(
        warnings
            .iter()
            .map(|r| r.diagnostic.target)
            .collect::<Vec<_>>(),
        expected
    );
    assert!(warnings.iter().all(|r| r.diagnostic.contains("M/Q")));
    assert!(report.iter().flat_map(|s| &s.rows).any(|r| {
        r.diagnostic.code == "D06065" && r.diagnostic.contains("スラブ付きRC大梁40本")
    }));
    for r in warnings {
        assert!(!r.steps.is_empty() && r.steps.windows(2).all(|w| w[0] < w[1]));
        assert_eq!(r.occurrences, r.steps.len());
    }
}
