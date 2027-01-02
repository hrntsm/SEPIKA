//! 解析で実際に使用した非線形特性（M-θ 骨格 / N-M 相関 / N-M 曲面）の
//! 読み取り専用ビュー。GUI が解析と同じ計算経路・パラメータ解決でヒンジの
//! 背景曲線を描くための API。
//!
//! 単位: 長さ [mm]、力 [N]、モーメント [N·mm]、回転角 [rad]。

use sepika_core::error::RebarGeometryError;
use sepika_core::model::{
    AnalysisKind, ElementData, HysteresisModel, MemberPosition, Model, RcBeamReference, RigidZone,
    WallSideColumnIndex, STEEL_NM_END_SPRING_LABEL,
};
use sepika_section::fiber::Fiber;
use sepika_section::mn_surface::{
    build_surface, FiberRegion, MnSurface, PlasticFiber, StrengthParams, YieldModelKind,
};

use super::regime::{frame_analysis_method, FrameAnalysisMethod};
#[cfg(test)]
use super::springs::yield_moment_and_axial;
use super::springs::{
    build_flexural_springs, rc_reference_uses_center, uses_total_rotation_reference,
};
use super::{resolve_member_hysteresis, StrengthBasis};
use crate::frame::concentrated::MnInteraction;
use crate::frame::fiber::{
    build_section_fibers, fiber_strength_params, fiber_yield_covers_shape, resolve_fiber_yield,
    FIBER_ND, FIBER_NW,
};

/// 解析が要素ごとに使用する非線形モデルの種別。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum AnalysisHingeModel {
    /// 材端集中ばね（M-θ 骨格 + N-M 線形相関）。
    ConcentratedSpring,
    /// 鋼材端の軸力・二軸曲げ連成ばね。
    SteelCoupledSpring,
    RcColumnSpring,
    /// ファイバー要素（N-M 曲面）。
    Fiber,
    /// 非線形ヒンジモデルを持たない（線形・ブレース・壁・その他）。
    Other,
}

impl AnalysisHingeModel {
    /// M-θ 骨格に対応する回転角が、弦からの材端回転ではなく端ばね変形となる場合に真。
    pub fn uses_spring_rotation(self) -> bool {
        self == Self::ConcentratedSpring
    }
}

/// 増分解析のヒンジ表示の耐力評価位置（i端・j端の順）。
pub fn hinge_section_positions(data: &ElementData, model: &Model) -> [MemberPosition; 2] {
    if model.has_member_end_sections(data)
        && model.resolved_rc_beam_reference(data.id).is_some()
        && uses_total_rotation_reference(
            data,
            model,
            resolve_member_hysteresis(data, model, AnalysisKind::Incremental),
        )
        && rc_reference_uses_center(data, model)
        && resolves_to_concentrated_spring(data, model)
    {
        [MemberPosition::Center; 2]
    } else {
        [MemberPosition::I, MemberPosition::J]
    }
}

/// 解析で使用した非線形特性のビュー。
pub struct HingeView {
    /// 解析モデル種別。
    pub model: AnalysisHingeModel,
    /// M-θ 骨格 [theta(rad), moment(N·mm)]。持たないモデルは `None`。
    pub backbone: Option<Vec<[f64; 2]>>,
    /// 一軸回転ばねの総角骨格。backboneは弾性M/S控除後の追加角を表示する。
    pub total_backbone: Option<Vec<[f64; 2]>>,
    /// 局所負側の追加角骨格の絶対値。正負共通時は None。
    pub negative_backbone: Option<Vec<[f64; 2]>>,
    /// 逆対称基準で両端の配筋に代えて中央断面を全長に仮定する場合。
    pub assumed_center_section: bool,
    /// 非線形特性を算定できない場合の解析診断・対象外理由。
    pub unavailability_reason: Option<String>,
    /// N-M 線形相関（材端集中ばね）。持たないモデル・非対応の履歴則は `None`。
    pub mn_linear: Option<MnInteraction>,
    /// 3D N-M 曲面。鋼連成ばねの曲面にはせん断による低減を含めない。
    pub mn_surface: Option<MnSurface>,
}

impl HingeView {
    fn none(model: AnalysisHingeModel) -> Self {
        HingeView {
            model,
            backbone: None,
            total_backbone: None,
            negative_backbone: None,
            assumed_center_section: false,
            unavailability_reason: None,
            mn_linear: None,
            mn_surface: None,
        }
    }
}

/// ヒンジの骨格・曲面のキャッシュに使う方式と接続・履歴則の依存情報。
#[derive(Clone, Debug, PartialEq)]
pub struct HingeViewDependencies {
    concentrated: bool,
    coupled: bool,
    wall_side_column: bool,
    elastic_wall_girder: bool,
    wall_side_column_diagnostic: Option<String>,
    rigid_zone: Option<RigidZone>,
    rc_beam_reference: Option<RcBeamReference>,
    rc_reference_diagnostic: Option<String>,
    directional: Option<[super::DirectionalLimits; 2]>,
    hysteresis: Option<HysteresisModel>,
}

impl HingeViewDependencies {
    /// ステップと軸力をキャッシュの照合に含めるか。
    pub fn uses_step_response(&self) -> bool {
        self.concentrated && !self.coupled
    }
}

/// 骨格・曲面を生成せず、増分解析のヒンジビューの方式別依存情報を返す。
pub fn hinge_view_dependencies(
    data: &ElementData,
    model: &Model,
    basis: StrengthBasis,
) -> HingeViewDependencies {
    let kind = AnalysisKind::Incremental;
    let concentrated = resolves_to_concentrated_spring(data, model);
    let coupled = concentrated
        && (model.uses_steel_nm_end_springs(data) || model.uses_rc_column_springs(data, kind));
    HingeViewDependencies {
        concentrated,
        coupled,
        wall_side_column: crate::wall::side_column::wall_side_column_release(data, model).is_some(),
        elastic_wall_girder: crate::frame::beam::is_elastic_wall_girder(model, data),
        wall_side_column_diagnostic: super::wall_side_column_input_issue(data, model, Some(kind)),
        rigid_zone: concentrated.then_some(data.rigid_zone),
        rc_beam_reference: model.resolved_rc_beam_reference(data.id),
        directional: super::directional_limits(data, model, basis),
        rc_reference_diagnostic: super::rc_beam_reference_input_issue(data, model, kind, basis),
        hysteresis: (concentrated && !coupled)
            .then(|| resolve_member_hysteresis(data, model, kind)),
    }
}

/// ヒンジビューの方式に対応する履歴則の表示項目名と値。骨格・曲面は再生成しない。
pub fn hinge_history_label(
    data: &ElementData,
    model: &Model,
    kind: AnalysisKind,
    hinge_model: AnalysisHingeModel,
) -> Option<(&'static str, &'static str)> {
    match hinge_model {
        AnalysisHingeModel::ConcentratedSpring => Some((
            "履歴則",
            resolve_member_hysteresis(data, model, kind).label(),
        )),
        AnalysisHingeModel::RcColumnSpring => {
            Some(("材端ばね", sepika_core::model::RC_COLUMN_SPRING_LABEL))
        }
        AnalysisHingeModel::SteelCoupledSpring => Some(("材端ばね", STEEL_NM_END_SPRING_LABEL)),
        AnalysisHingeModel::Fiber => super::adopted_fiber_concrete_hysteresis(data, model, kind)
            .map(|rule| ("コンクリート除荷則", rule.label())),
        AnalysisHingeModel::Other => None,
    }
}

/// i 端の解析で実際に使用した非線形特性を返す。
/// 部材の適用条件を満たさない場合は、非線形特性に代えて解析診断を返す。
///
/// `axial_force_compression_positive` `[N]` は材端集中ばねの N-M 線形相関に用いる
/// 軸力。`MnInteraction::moment_limit` は絶対値のみを使うため引張正・圧縮正の
/// 別は問わない。`n_alpha`・`n_beta` は N-M 曲面の経線・周方向分割数。
pub fn build_hinge_view(
    data: &ElementData,
    model: &Model,
    basis: StrengthBasis,
    kind: AnalysisKind,
    axial_force_compression_positive: f64,
    n_alpha: usize,
    n_beta: usize,
) -> Result<HingeView, RebarGeometryError> {
    build_hinge_view_at_end(
        data,
        model,
        basis,
        kind,
        axial_force_compression_positive,
        [n_alpha, n_beta],
        0,
    )
}

/// i 端 (0) または j 端 (1) の骨格・曲面。軸力 \[N\] と曲面分割数 [経線, 周方向] を指定する。
pub fn build_hinge_view_at_end(
    data: &ElementData,
    model: &Model,
    basis: StrengthBasis,
    kind: AnalysisKind,
    axial_force_compression_positive: f64,
    [n_alpha, n_beta]: [usize; 2],
    end: usize,
) -> Result<HingeView, RebarGeometryError> {
    let position = MemberPosition::end(end);
    let index = WallSideColumnIndex::build(model);
    let steel_coupled = model.uses_steel_nm_end_springs(data);
    if let Some(reason) =
        super::wall_side_column_input_issue_with_index(data, model, Some(kind), &index)
    {
        let mut view = HingeView::none(AnalysisHingeModel::Other);
        view.unavailability_reason = Some(reason);
        return Ok(view);
    }
    let decision = super::input_check::frame_decision(data, model, kind, basis, &index);
    if let Some(Ok(d)) = &decision {
        if let Some(column) = &d.column {
            let mut view = HingeView::none(AnalysisHingeModel::RcColumnSpring);
            view.mn_surface = column.surface(end).display_surface(n_alpha);
            return Ok(view);
        }
    }
    match decision.map(|r| r.map(|d| d.method)) {
        Some(Err(reason)) => {
            let hinge_model = match frame_analysis_method(data, model, Some(kind)) {
                Some(FrameAnalysisMethod::ConcentratedSpring)
                    if model.uses_rc_column_springs(data, kind) =>
                {
                    AnalysisHingeModel::RcColumnSpring
                }
                Some(FrameAnalysisMethod::ConcentratedSpring) if steel_coupled => {
                    AnalysisHingeModel::SteelCoupledSpring
                }
                Some(FrameAnalysisMethod::ConcentratedSpring) => {
                    AnalysisHingeModel::ConcentratedSpring
                }
                Some(FrameAnalysisMethod::Fiber) => AnalysisHingeModel::Fiber,
                _ => AnalysisHingeModel::Other,
            };
            let mut view = HingeView::none(hinge_model);
            view.unavailability_reason = Some(reason);
            Ok(view)
        }
        Some(Ok(FrameAnalysisMethod::Elastic)) => {
            let mut view = HingeView::none(AnalysisHingeModel::Other);
            view.unavailability_reason =
                Some("壁上下の剛梁は弾性高剛性部材です。材料降伏は評価しません。".into());
            Ok(view)
        }
        Some(Ok(FrameAnalysisMethod::ConcentratedSpring)) if steel_coupled => {
            Ok(steel_spring_view(
                &model.member_at_position(data, position),
                model,
                basis,
                n_alpha,
                n_beta,
            ))
        }
        Some(Ok(FrameAnalysisMethod::ConcentratedSpring)) => Ok(spring_view(
            data,
            model,
            basis,
            kind,
            axial_force_compression_positive,
            end,
        )),
        Some(Ok(FrameAnalysisMethod::Fiber)) => fiber_view(
            &model.member_at_position(data, position),
            model,
            basis,
            kind,
            n_alpha,
            n_beta,
            end,
        ),
        None => {
            let mut view = HingeView::none(AnalysisHingeModel::Other);
            view.unavailability_reason = model
                .steel_section_primary_material_issue(data)
                .or_else(|| super::input_check::rc_reference_target_diagnostic(data, model, false));
            Ok(view)
        }
    }
}

/// [`build_hinge_view`] が `Beam` に対して材端集中ばね分岐を取るか。
/// 壁側柱では面内解放と併用できる方式に限る。
pub fn resolves_to_concentrated_spring(data: &ElementData, model: &Model) -> bool {
    frame_analysis_method(data, model, Some(AnalysisKind::Incremental))
        == Some(FrameAnalysisMethod::ConcentratedSpring)
        && super::wall_side_column_input_issue(data, model, Some(AnalysisKind::Incremental))
            .is_none()
}

fn spring_view(
    data: &ElementData,
    model: &Model,
    basis: StrengthBasis,
    kind: AnalysisKind,
    axial_force_compression_positive: f64,
    end: usize,
) -> HingeView {
    let rule = resolve_member_hysteresis(data, model, kind);
    let springs = build_flexural_springs(
        data,
        model,
        rule,
        basis.for_member_bending(data, model, kind),
    );
    let backbone = &springs[end].1;
    let mn = backbone.mn;
    let points = backbone.points_with_mn(axial_force_compression_positive);
    let total_reference = uses_total_rotation_reference(data, model, rule);
    let total_backbone = Some(points.clone());
    let points = points
        .into_iter()
        .map(|[theta, moment]| [theta - moment / backbone.k_rot, moment])
        .collect();
    HingeView {
        model: AnalysisHingeModel::ConcentratedSpring,
        backbone: Some(points),
        total_backbone,
        negative_backbone: backbone.negative_points.as_ref().map(|points| {
            points
                .iter()
                .map(|&[theta, moment]| [theta - moment / backbone.k_rot, moment])
                .collect()
        }),
        assumed_center_section: total_reference && rc_reference_uses_center(data, model),
        unavailability_reason: (model.element_material(data).is_some_and(|material| {
            material.category == sepika_core::model::MaterialCategory::Steel
        }))
        .then(|| {
            "この鋼断面は軸力・二軸曲げ連成ばねの適用対象外です。従来の集中ばねを使います。".into()
        }),
        mn_linear: mn,
        mn_surface: None,
    }
}

fn steel_spring_view(
    data: &ElementData,
    model: &Model,
    basis: StrengthBasis,
    n_alpha: usize,
    n_beta: usize,
) -> HingeView {
    let mut view = HingeView::none(AnalysisHingeModel::SteelCoupledSpring);
    let surface = match crate::frame::steel_concentrated::yield_surface(data, model, basis) {
        Ok(surface) => surface,
        Err(reason) => {
            view.unavailability_reason = Some(reason);
            return view;
        }
    };
    let [ny, mp_z, mp_y] = surface.capacities();
    let n_alpha = n_alpha.max(2);
    let n_beta = n_beta.max(4);
    let grid = (0..=n_alpha)
        .map(|i| {
            let n = ny * (2.0 * i as f64 / n_alpha as f64 - 1.0);
            let [limit_z, limit_y] = surface.moment_limits(n);
            (0..n_beta)
                .map(|j| {
                    let angle = std::f64::consts::TAU * j as f64 / n_beta as f64;
                    let z = limit_z * angle.sin();
                    let y = limit_y * angle.cos();
                    let (mut lo, mut hi) = (0.0_f64, 2.0_f64);
                    for _ in 0..40 {
                        let mid = lo.midpoint(hi);
                        if surface.utilization([n, mid * z, mid * y], [1.0; 2]) <= 1.0 {
                            lo = mid;
                        } else {
                            hi = mid;
                        }
                    }
                    [n, lo * y, lo * z]
                })
                .collect()
        })
        .collect();
    view.mn_surface = Some(MnSurface {
        kind: YieldModelKind::SteelCoupledSpring,
        grid,
        n_comp: -ny,
        n_tens: ny,
        mp_y,
        mp_z,
    });
    view
}

/// ファイバー要素（解析の `nw=12`, `nd=20`）の N-M 曲面。
fn fiber_view(
    data: &ElementData,
    model: &Model,
    basis: StrengthBasis,
    kind: AnalysisKind,
    n_alpha: usize,
    n_beta: usize,
    end: usize,
) -> Result<HingeView, RebarGeometryError> {
    let fibers = analysis_plastic_fibers(data, model, basis, kind, end)?;
    Ok(match fibers.filter(|f| !f.is_empty()) {
        Some(fibers) => HingeView {
            model: AnalysisHingeModel::Fiber,
            backbone: None,
            total_backbone: None,
            negative_backbone: None,
            assumed_center_section: false,
            unavailability_reason: None,
            mn_linear: None,
            mn_surface: Some(build_surface(
                &fibers,
                YieldModelKind::MultiFiber,
                n_alpha,
                n_beta,
            )),
        },
        None => HingeView::none(AnalysisHingeModel::Fiber),
    })
}

/// 解析が実際に生成する端部ファイバ断面を `PlasticFiber` 群へ変換する。
/// 断面未定義、または材料強度（Fc・fy）を解決できない場合は `Ok(None)`。
/// 実配筋を生成できない場合は [`RebarGeometryError`] を返す。
pub(crate) fn analysis_plastic_fibers(
    data: &ElementData,
    model: &Model,
    basis: StrengthBasis,
    kind: AnalysisKind,
    end: usize,
) -> Result<Option<Vec<PlasticFiber>>, RebarGeometryError> {
    let Some(sec) = data.section.and_then(|sid| model.sections.get(sid.index())) else {
        return Ok(None);
    };
    if super::input_check::member_strength_issue(data, model, FrameAnalysisMethod::Fiber, basis)
        .is_some()
    {
        return Ok(None);
    }
    let Ok(yield_) = resolve_fiber_yield(model, data, basis) else {
        return Ok(None);
    };
    if !fiber_yield_covers_shape(sec.shape.as_ref(), &yield_) {
        return Ok(None);
    }
    let strength = fiber_strength_params(
        data,
        model,
        basis.for_member_bending(data, model, kind),
        yield_,
    );
    let (section, mats) = build_section_fibers(
        data, end, model, basis, yield_, kind, sec.width, sec.depth, FIBER_NW, FIBER_ND,
    )?;
    Ok(Some(
        section
            .fibers
            .iter()
            .zip(mats.iter())
            .map(|(f, mat)| {
                to_plastic_fiber(f, &strength, mat.probe(0.0).1, mat.reference_stress())
            })
            .collect(),
    ))
}

/// 材料区分から全塑性計算用の限界応力・弾性係数・領域区分を決める。
fn to_plastic_fiber(
    f: &Fiber,
    strength: &StrengthParams,
    concrete_e: f64,
    reference_stress: f64,
) -> PlasticFiber {
    match f.material {
        1 | crate::frame::fiber::attached::WALL_BAR => PlasticFiber {
            y: f.y,
            z: f.z,
            area: f.area,
            sigma_t: reference_stress,
            sigma_c: -reference_stress,
            young: 205000.0,
            region: FiberRegion::Rebar,
        },
        2 => PlasticFiber {
            y: f.y,
            z: f.z,
            area: f.area,
            sigma_t: reference_stress,
            sigma_c: -reference_stress,
            young: strength.steel_e,
            region: FiberRegion::Steel,
        },
        _ => PlasticFiber {
            y: f.y,
            z: f.z,
            area: f.area,
            sigma_t: 0.0,
            sigma_c: -strength.concrete_fc,
            young: concrete_e,
            region: FiberRegion::Concrete,
        },
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sepika_core::dof::Dof6Mask;
    use sepika_core::ids::{ElemId, MaterialId, NodeId, SectionId, StoryId};
    use sepika_core::model::{
        Constraint, ElementKind, EndCondition, ForceRegime, HysteresisModel, LocalAxis, Material,
        MaterialCategory, Node, Section,
    };
    use sepika_core::section_shape::{
        RcBeamRebar, RcRectColumnRebar, RectColumnHoop, SectionShape,
    };

    fn make_model(shape: Option<SectionShape>, fc: Option<f64>) -> Model {
        Model {
            nodes: vec![
                Node {
                    id: NodeId(0),
                    coord: [0.0, 0.0, 0.0],
                    restraint: Dof6Mask::FIXED,
                    mass: None,
                    story: None,
                    support_spring: None,
                },
                Node {
                    id: NodeId(1),
                    coord: [5000.0, 0.0, 0.0],
                    restraint: Dof6Mask::FREE,
                    mass: None,
                    story: None,
                    support_spring: None,
                },
                Node {
                    id: NodeId(2),
                    coord: [0.0, 0.0, 3000.0],
                    restraint: Dof6Mask::FREE,
                    mass: None,
                    story: None,
                    support_spring: None,
                },
            ],
            constraints: vec![Constraint::rigid_diaphragm(
                StoryId(0),
                NodeId(2),
                vec![NodeId(1)],
            )],
            sections: vec![Section {
                frame_use: None,
                id: SectionId(0),
                name: "sec".into(),
                area: 8000.0,
                iy: 1.0e8,
                iz: 1.0e8,
                j: 1.0e8,
                depth: 400.0,
                width: 200.0,
                as_y: 6666.7,
                as_z: 6666.7,
                floor: None,
                panel_thickness: None,
                thickness: None,
                shape,
                material: Some(MaterialId(0)),
                rebar_material: None,
                shear_rebar_material: None,
                property_basis: Default::default(),
            }],
            materials: vec![Material {
                approved_rebar: Default::default(),
                strength_factor: None,
                concrete_class: Default::default(),
                id: MaterialId(0),
                name: "mat".into(),
                category: MaterialCategory::Steel,
                young: 205000.0,
                poisson: 0.3,
                density: 0.0,
                shear: None,
                fc,
                fy: Some(235.0),
            }],
            ..Default::default()
        }
    }

    fn elem(force_regime: ForceRegime, nodes: [NodeId; 2]) -> ElementData {
        ElementData {
            id: ElemId(0),
            kind: ElementKind::Beam,
            nodes: smallvec::smallvec![nodes[0], nodes[1]],
            section: Some(SectionId(0)),
            local_axis: LocalAxis {
                ref_vector: [0.0, 1.0, 0.0],
            },
            end_cond: [EndCondition::Fixed, EndCondition::Fixed],
            force_regime,
            rigid_zone: Default::default(),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            plastic_zone: None,
            spring: None,
        }
    }

    fn rc_shape() -> SectionShape {
        use sepika_core::section_shape::BeamStirrup;
        SectionShape::RcBeamRect {
            b: 400.0,
            d: 700.0,
            rebar: RcBeamRebar {
                main_dia: sepika_core::section_shape::RebarSize::DiameterMm(22.0),
                top: vec![4],
                bottom: vec![4],
                cover: 50.0,
                stirrup: BeamStirrup {
                    dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                    pitch: 100.0,
                    legs: 2,
                },
            },
        }
    }

    fn rc_column_shape() -> SectionShape {
        SectionShape::RcColumnRect {
            b: 400.0,
            d: 700.0,
            rebar: RcRectColumnRebar {
                main_dia: sepika_core::section_shape::RebarSize::DiameterMm(22.0),
                x: vec![4],
                y: vec![4],
                cover: 50.0,
                hoop: RectColumnHoop {
                    dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                    pitch: 100.0,
                    legs_x: 2,
                    legs_y: 2,
                },
            },
        }
    }

    #[test]
    fn asymmetric_steel_end_springs_use_center_stiffness_and_individual_yield_limits() {
        let mut model = make_model(None, None);
        for (id, area, iz) in [(1, 10_000.0, 2e8), (2, 12_000.0, 3e8)] {
            let mut end = model.sections[0].clone();
            end.id = SectionId(id);
            end.area = area;
            end.iz = iz;
            model.sections.push(end);
        }
        for (node, k_rot) in [(NodeId(1), 24_600_000_000.), (NodeId(2), 41_000_000_000.)] {
            let beam = elem(ForceRegime::ConcentratedSpring, [NodeId(0), node]);
            model.elements = vec![beam.clone()];
            for section in &mut model.sections {
                section.frame_use = Some(if node == NodeId(1) {
                    sepika_core::model::FrameSectionUse::Girder
                } else {
                    sepika_core::model::FrameSectionUse::Column
                });
            }
            model.set_member_end_sections(beam.id, [Some(SectionId(1)), Some(SectionId(2))]);
            let springs = build_flexural_springs(
                &beam,
                &model,
                HysteresisModel::Standard,
                StrengthBasis::Nominal,
            );
            for (end, (my_nmm, n_allow_n)) in [(235e6, 2_350_000.), (352.5e6, 2_820_000.)]
                .into_iter()
                .enumerate()
            {
                let (spring, backbone) = &springs[end];
                assert_eq!(spring.probe(0.0).1, k_rot);
                assert_eq!(backbone.mn.unwrap().n_allow, n_allow_n);
                assert_eq!(backbone.points[1][1], my_nmm);
                assert!((spring.probe(my_nmm / k_rot).0 - my_nmm).abs() < 1e-6);
                let view = build_hinge_view_at_end(
                    &beam,
                    &model,
                    StrengthBasis::Nominal,
                    AnalysisKind::TimeHistory,
                    n_allow_n / 2.,
                    [8, 24],
                    end,
                )
                .unwrap();
                assert_eq!(view.backbone.unwrap()[1][1], my_nmm / 2.);
            }
        }
    }

    #[test]
    fn rc_beam_and_column_springs_use_end_rebar_and_default_the_other_end_to_center() {
        for (shape, node) in [(rc_shape(), NodeId(1)), (rc_column_shape(), NodeId(2))] {
            let mut model = make_model(Some(shape), Some(24.));
            model.materials[0].category = MaterialCategory::Concrete;
            model.materials[0].fy = None;
            model.materials.push(Material {
                id: MaterialId(1),
                name: "SD345".into(),
                category: MaterialCategory::Rebar,
                fy: Some(345.),
                fc: None,
                ..model.materials[0].clone()
            });
            model.sections[0].rebar_material = Some(MaterialId(1));
            let mut end = model.sections[0].clone();
            end.id = SectionId(1);
            match end.shape.as_mut().unwrap() {
                SectionShape::RcBeamRect { rebar, .. } => rebar.bottom = vec![3],
                SectionShape::RcColumnRect { rebar, .. } => {
                    rebar.x = vec![3];
                    rebar.y = vec![3];
                }
                _ => unreachable!(),
            }
            model.sections.push(end);
            let beam = elem(ForceRegime::ConcentratedSpring, [NodeId(0), node]);
            model.set_member_end_sections(beam.id, [None, Some(SectionId(1))]);
            let [(_, i), (_, j)] = build_flexural_springs(
                &beam,
                &model,
                HysteresisModel::Standard,
                StrengthBasis::Nominal,
            );
            assert_eq!(i.k_rot, j.k_rot);
            assert!((j.points[1][1] / i.points[1][1] - 0.75).abs() < 1e-12);
        }
    }

    #[test]
    fn concentrated_spring_backbone_matches_material() {
        let model = make_model(None, None);
        let beam = elem(ForceRegime::ConcentratedSpring, [NodeId(0), NodeId(1)]);
        let basis = StrengthBasis::Nominal;
        let kind = AnalysisKind::Incremental;

        let view = build_hinge_view(&beam, &model, basis, kind, 0.0, 8, 24).expect("配筋は妥当");
        assert_eq!(view.model, AnalysisHingeModel::ConcentratedSpring);
        let mn = view.mn_linear.expect("標準型は N-M 線形相関を返す");
        let (yield_moment, n_allow) = yield_moment_and_axial(&beam, &model, basis);
        assert!((mn.my0 - yield_moment).abs() < 1e-9);
        assert!((mn.n_allow - n_allow.max(1.0)).abs() < 1e-9);

        let points = view.total_backbone.expect("集中ばねは骨格を返す");
        assert_eq!(points.len(), 3, "標準型は原点・降伏点・降伏後端点");
        assert_eq!(points[0], [0.0, 0.0]);

        let [(si, backbone), (_sj, _)] =
            build_flexural_springs(&beam, &model, HysteresisModel::Standard, basis);
        let theta_y = yield_moment / backbone.k_rot;
        assert!((points[1][0] - theta_y).abs() < 1e-12);
        assert!((points[1][1] - yield_moment).abs() < 1e-9);
        assert!((points[2][0] - 4.0 * theta_y).abs() < 1e-12);
        let expected_end = yield_moment + backbone.post_yield_stiffness * 3.0 * theta_y;
        assert!((points[2][1] - expected_end).abs() < 1e-9 * yield_moment);

        let (m_at_yield, k0) = si.probe(theta_y);
        assert!((k0 - backbone.k_rot).abs() < 1e-9 * backbone.k_rot);
        assert!((m_at_yield - yield_moment).abs() < 1e-6 * yield_moment);
        let (m_end, tangent) = si.probe(points[2][0]);
        assert_eq!(tangent, 0.0);
        assert_eq!(points[2][1], yield_moment);
        assert!((m_end - yield_moment).abs() < 1e-6 * yield_moment);
        assert!((m_end - points[2][1]).abs() < 1e-6 * yield_moment);
    }

    #[test]
    fn concentrated_spring_history_returns_backbone_without_mn_linear() {
        let basis = StrengthBasis::Nominal;
        let kind = AnalysisKind::Incremental;

        let mut rc_model = make_model(Some(rc_shape()), Some(24.0));
        let Some(SectionShape::RcBeamRect { rebar, .. }) = &mut rc_model.sections[0].shape else {
            unreachable!()
        };
        rebar.main_dia = sepika_core::section_shape::RebarSize::Standard(
            sepika_core::section_shape::StandardRebar::D22,
        );
        rc_model.materials[0].category = MaterialCategory::Concrete;
        rc_model.materials.push(Material {
            approved_rebar: Default::default(),
            strength_factor: None,
            concrete_class: Default::default(),
            id: MaterialId(1),
            name: "SD345".into(),
            category: MaterialCategory::Rebar,
            young: 205000.0,
            poisson: 0.3,
            density: 0.0,
            shear: None,
            fc: None,
            fy: Some(345.0),
        });
        rc_model.sections[0].rebar_material = Some(MaterialId(1));
        rc_model.set_member_hysteresis(ElemId(0), HysteresisModel::Takeda);
        rc_model.set_member_rc_beam_reference(
            ElemId(0),
            Some(sepika_core::model::RcBeamReference::AntisymmetricHalfMemberWithoutAxialForce),
        );
        rc_model.sections[0].iy = 400.0 * 700.0_f64.powi(3) / 12.0;
        rc_model.sections[0].iz = 700.0 * 400.0_f64.powi(3) / 12.0;
        rc_model.sections[0].depth = 700.0;
        rc_model.sections[0].width = 400.0;
        let rc_beam = elem(ForceRegime::ConcentratedSpring, [NodeId(0), NodeId(1)]);
        assert!(
            crate::factory::input_check::member_strength_issue(
                &rc_beam,
                &rc_model,
                FrameAnalysisMethod::ConcentratedSpring,
                basis
            )
            .is_none(),
            "正しい RC モデルは入力不備なし（早期 return 経路を通らない）"
        );
        let rc_view =
            build_hinge_view(&rc_beam, &rc_model, basis, kind, 0.0, 8, 24).expect("配筋は妥当");
        assert_eq!(rc_view.model, AnalysisHingeModel::ConcentratedSpring);
        assert!(
            rc_view.backbone.is_some(),
            "武田型（履歴材料）でも M-θ 骨格は返す"
        );
        assert!(
            rc_view.mn_linear.is_none(),
            "武田型（履歴材料）は N-M 線形相関を返さない"
        );
    }

    #[test]
    fn concentrated_spring_missing_section_or_strength_returns_no_backbone() {
        for missing_section in [true, false] {
            let mut model = make_model(None, None);
            let mut beam = elem(ForceRegime::ConcentratedSpring, [NodeId(0), NodeId(1)]);
            if missing_section {
                beam.section = None;
            } else {
                model.materials[0].fy = None;
            }
            let view = build_hinge_view(
                &beam,
                &model,
                StrengthBasis::Nominal,
                AnalysisKind::Incremental,
                0.0,
                8,
                24,
            )
            .expect("配筋は妥当");
            assert_eq!(view.model, AnalysisHingeModel::ConcentratedSpring);
            assert!(view.backbone.is_none());
            assert!(view.mn_linear.is_none());
        }
    }

    #[test]
    fn backbone_changes_with_hysteresis_rule() {
        let basis = StrengthBasis::Nominal;
        let kind = AnalysisKind::Incremental;
        let mut model = make_model(None, None);
        let beam = elem(ForceRegime::ConcentratedSpring, [NodeId(0), NodeId(1)]);
        model.elements.push(beam.clone());

        model.set_member_hysteresis(ElemId(0), HysteresisModel::Retrograde);
        let retro = build_hinge_view(&beam, &model, basis, kind, 0.0, 8, 24).expect("配筋は妥当");
        let [(_ri, retro_backbone), (_rj, _)] =
            build_flexural_springs(&beam, &model, HysteresisModel::Retrograde, basis);
        assert!(retro.mn_linear.is_none());
        assert_eq!(retro.total_backbone.unwrap(), retro_backbone.points);
        assert_eq!(retro_backbone.points.len(), 4, "逆行型はトリリニア");

        model.set_member_hysteresis(ElemId(0), HysteresisModel::SteelBuckling);
        let buckle = build_hinge_view(&beam, &model, basis, kind, 0.0, 8, 24).expect("配筋は妥当");
        let [(_bi, buckle_backbone), (_bj, _)] =
            build_flexural_springs(&beam, &model, HysteresisModel::SteelBuckling, basis);
        assert!(buckle.mn_linear.is_some());
        assert_eq!(buckle.total_backbone.unwrap(), buckle_backbone.points);
        assert_eq!(buckle_backbone.points.len(), 5, "座屈考慮型は 5 折れ点");
    }

    #[test]
    fn mn_limit_replaces_yield_points() {
        let model = make_model(None, None);
        let beam = elem(ForceRegime::ConcentratedSpring, [NodeId(0), NodeId(1)]);
        let basis = StrengthBasis::Nominal;
        let kind = AnalysisKind::Incremental;

        let axial = 2.0e5;
        let view = build_hinge_view(&beam, &model, basis, kind, axial, 8, 24).expect("配筋は妥当");
        let mn = view.mn_linear.expect("N-M 線形相関");
        let points = view.total_backbone.expect("骨格");
        let expected = mn.moment_limit(axial);
        let [(_i, backbone), (mut sj, _)] =
            build_flexural_springs(&beam, &model, HysteresisModel::Standard, basis);
        let theta_y = expected / backbone.k_rot;
        assert!((points[1][1] - expected).abs() < 1e-9 * expected.abs());
        assert!((points[1][0] - theta_y).abs() < 1e-12);
        assert!((points[2][0] - 4.0 * theta_y).abs() < 1e-12);
        let expected_end = expected + backbone.post_yield_stiffness * 3.0 * theta_y;
        assert!((points[2][1] - expected_end).abs() < 1e-9 * expected.abs());

        sj.set_yield(expected);
        for p in &points {
            let (m, _) = sj.probe(p[0]);
            assert!(
                (m - p[1]).abs() < 1e-6 * expected.abs(),
                "θ={} で材料応答 {} と骨格 {} が不一致",
                p[0],
                m,
                p[1]
            );
        }
    }

    #[test]
    fn standard_mn_points_match_set_yield_material() {
        let basis = StrengthBasis::Nominal;
        let kind = AnalysisKind::Incremental;
        let axial = 1.5e5;

        let rule = HysteresisModel::Standard;
        let mut model = make_model(None, None);
        let beam = elem(ForceRegime::ConcentratedSpring, [NodeId(0), NodeId(1)]);
        model.elements.push(beam.clone());
        model.set_member_hysteresis(ElemId(0), rule);

        let view = build_hinge_view(&beam, &model, basis, kind, axial, 8, 24).expect("配筋は妥当");
        let mn = view.mn_linear.expect("N-M 線形相関");
        let points = view.total_backbone.expect("骨格");
        assert_eq!(points.len(), 3);
        let expected = mn.moment_limit(axial);

        let [(_i, backbone), (mut sj, _)] = build_flexural_springs(&beam, &model, rule, basis);
        sj.set_yield(expected);
        for p in &points {
            let (m, _) = sj.probe(p[0]);
            assert!(
                (m - p[1]).abs() < 1e-6 * expected.abs(),
                "θ={} で材料応答 {} と骨格 {} が不一致",
                p[0],
                m,
                p[1]
            );
        }
        let theta_y = expected / backbone.k_rot;
        assert!((points[2][0] - 4.0 * theta_y).abs() < 1e-12);
        let expected_end = expected + backbone.post_yield_stiffness * 3.0 * theta_y;
        assert!((points[2][1] - expected_end).abs() < 1e-9 * expected.abs());
    }

    #[test]
    fn steel_buckling_mn_points_match_set_yield_material() {
        let mut model = make_model(None, None);
        let beam = elem(ForceRegime::ConcentratedSpring, [NodeId(0), NodeId(1)]);
        model.elements.push(beam.clone());
        model.set_member_hysteresis(ElemId(0), HysteresisModel::SteelBuckling);
        let basis = StrengthBasis::Nominal;
        let kind = AnalysisKind::Incremental;

        let axial = 1.0e5;
        let view = build_hinge_view(&beam, &model, basis, kind, axial, 8, 24).expect("配筋は妥当");
        let mn = view.mn_linear.expect("N-M 線形相関");
        let points = view.total_backbone.expect("骨格");
        let expected = mn.moment_limit(axial);
        assert_eq!(points.len(), 5);

        let [(_i, backbone), (mut sj, _)] =
            build_flexural_springs(&beam, &model, HysteresisModel::SteelBuckling, basis);
        sj.set_yield(expected);
        for p in &points {
            let (m, _) = sj.probe(p[0]);
            assert!(
                (m - p[1]).abs() < 1e-6 * expected.abs(),
                "θ={} で材料応答 {} と骨格 {} が不一致",
                p[0],
                m,
                p[1]
            );
        }
        assert!(backbone.mn.is_some());
    }

    #[test]
    fn fiber_surface_uses_analysis_fiber_section() {
        let model = make_model(None, None);
        let col = elem(ForceRegime::Fiber, [NodeId(0), NodeId(2)]);
        let basis = StrengthBasis::Nominal;
        let kind = AnalysisKind::Incremental;

        let lp = crate::factory::plastic_zone_length(&col, &model);
        let beam = crate::frame::fiber::FiberBeam::with_plastic_zone(&col, &model, lp, basis, kind);
        let analysis = &beam.gauss_points[0].section.fibers;

        let plastic = analysis_plastic_fibers(&col, &model, basis, kind, 0)
            .expect("配筋は妥当")
            .expect("断面ありはファイバを返す");
        assert_eq!(plastic.len(), analysis.len());
        for (p, f) in plastic.iter().zip(analysis.iter()) {
            assert_eq!(p.y, f.y);
            assert_eq!(p.z, f.z);
            assert_eq!(p.area, f.area);
            let tag = match p.region {
                FiberRegion::Concrete => 0,
                FiberRegion::Rebar => 1,
                FiberRegion::Steel => 2,
            };
            assert_eq!(tag, f.material);
        }

        let view = build_hinge_view(&col, &model, basis, kind, 0.0, 8, 24).expect("配筋は妥当");
        assert_eq!(view.model, AnalysisHingeModel::Fiber);
        assert!(view.backbone.is_none());
        let surface = view.mn_surface.expect("ファイバーは N-M 曲面を返す");
        let nc: f64 = plastic.iter().map(|p| p.sigma_c * p.area).sum();
        let nt: f64 = plastic.iter().map(|p| p.sigma_t * p.area).sum();
        assert!((surface.n_comp - nc).abs() < 1e-9 * nc.abs().max(1.0));
        assert!((surface.n_tens - nt).abs() < 1e-9 * nt.abs().max(1.0));
    }

    #[test]
    fn fiber_surface_uses_analysis_material_young_moduli() {
        let mut model = make_model(Some(rc_column_shape()), Some(24.0));
        model.materials[0].category = MaterialCategory::Concrete;
        model.materials[0].young = 12_345.0;
        model.materials.push(Material {
            approved_rebar: Default::default(),
            strength_factor: None,
            concrete_class: Default::default(),
            id: MaterialId(1),
            name: "SD345".into(),
            category: MaterialCategory::Rebar,
            young: 205_000.0,
            poisson: 0.3,
            density: 0.0,
            shear: None,
            fc: None,
            fy: Some(345.0),
        });
        model.sections[0].rebar_material = Some(MaterialId(1));
        let col = elem(ForceRegime::Fiber, [NodeId(0), NodeId(2)]);
        let basis = StrengthBasis::Nominal;
        let kind = AnalysisKind::Incremental;
        let beam = crate::frame::fiber::FiberBeam::with_plastic_zone(
            &col,
            &model,
            crate::factory::plastic_zone_length(&col, &model),
            basis,
            kind,
        );
        let plastic = analysis_plastic_fibers(&col, &model, basis, kind, 0)
            .expect("配筋は妥当")
            .expect("断面ありはファイバを返す");
        let (p, (_, mat)) = plastic
            .iter()
            .zip(
                beam.gauss_points[0]
                    .section
                    .fibers
                    .iter()
                    .zip(beam.gauss_points[0].mats.iter()),
            )
            .find(|(_, (fiber, _))| fiber.material == 0)
            .expect("コンクリートファイバー");
        let expected_concrete_e = 12_345.0;
        assert_eq!(p.young, expected_concrete_e);
        assert_eq!(mat.probe(0.0).1, expected_concrete_e);
        assert_eq!(p.young, mat.probe(0.0).1);
    }

    #[test]
    fn undefined_section_returns_no_surface() {
        let model = make_model(None, None);
        let mut col = elem(ForceRegime::Fiber, [NodeId(0), NodeId(2)]);
        col.section = None;
        let view = build_hinge_view(
            &col,
            &model,
            StrengthBasis::Nominal,
            AnalysisKind::Incremental,
            0.0,
            8,
            24,
        )
        .expect("配筋は妥当");
        assert_eq!(view.model, AnalysisHingeModel::Fiber);
        assert!(view.mn_surface.is_none());
        assert!(view.backbone.is_none());
    }

    #[test]
    fn concrete_shape_without_fc_returns_analysis_diagnostic_instead_of_surface() {
        let mut model = make_model(Some(rc_column_shape()), None);
        model.materials[0].category = MaterialCategory::Concrete;
        let col = elem(ForceRegime::Fiber, [NodeId(0), NodeId(2)]);
        model.elements.push(col.clone());
        let issues = super::super::nonlinear_input_issues(&model);
        let issue = issues.iter().find(|issue| issue.contains("Fc")).unwrap();
        assert!(issue.contains("Fc"), "Fc 未設定の経路を通る: {issue}");
        assert!(analysis_plastic_fibers(
            &col,
            &model,
            StrengthBasis::Nominal,
            AnalysisKind::Incremental,
            0,
        )
        .expect("配筋は妥当")
        .is_none());
        let view = build_hinge_view(
            &col,
            &model,
            StrengthBasis::Nominal,
            AnalysisKind::Incremental,
            0.0,
            8,
            24,
        )
        .expect("配筋は妥当");
        assert_eq!(view.model, AnalysisHingeModel::Fiber);
        assert!(view.mn_surface.is_none());
        assert_eq!(view.unavailability_reason.as_deref(), Some(issue.as_str()));
    }

    // 入力モデルには壁解析要素がないため、壁側柱の判定には壁展開後のモデルが必要になる。
    fn wall_side_column_model() -> (Model, ElementData) {
        let model = crate::factory::tests::wall_side_column_factory_model();
        let column = model.elements[3].clone();
        (model, column)
    }

    #[test]
    fn resolves_to_concentrated_spring_matches_build_hinge_view() {
        let basis = StrengthBasis::Nominal;
        let kind = AnalysisKind::Incremental;
        let check = |data: &ElementData, model: &Model| {
            let view = build_hinge_view(data, model, basis, kind, 0.0, 8, 24).expect("配筋は妥当");
            assert_eq!(
                resolves_to_concentrated_spring(data, model),
                view.model == AnalysisHingeModel::ConcentratedSpring,
                "要素種別・レジーム {:?} でヘルパーとビューの分岐が不一致",
                data.kind
            );
        };

        let model = make_model(None, None);
        check(
            &elem(ForceRegime::ConcentratedSpring, [NodeId(0), NodeId(1)]),
            &model,
        );
        check(&elem(ForceRegime::Fiber, [NodeId(0), NodeId(2)]), &model);

        let (wall_model, column) = wall_side_column_model();
        check(&column, &wall_model);
        assert!(
            !resolves_to_concentrated_spring(&column, &wall_model),
            "壁側柱は集中ばね分岐を取らない"
        );
    }

    #[test]
    fn steel_shape_without_fy_returns_no_surface() {
        let shape = SectionShape::SteelBox {
            height: 400.0,
            width: 200.0,
            thick: 9.0,
            horizontal_thick: 9.0,
            corner_r: Some(0.0),
        };
        let mut model = make_model(Some(shape), None);
        model.materials[0].fy = None;
        let col = elem(ForceRegime::Fiber, [NodeId(0), NodeId(2)]);
        assert!(analysis_plastic_fibers(
            &col,
            &model,
            StrengthBasis::Nominal,
            AnalysisKind::Incremental,
            0,
        )
        .expect("配筋は妥当")
        .is_none());
        let view = build_hinge_view(
            &col,
            &model,
            StrengthBasis::Nominal,
            AnalysisKind::Incremental,
            0.0,
            8,
            24,
        )
        .expect("配筋は妥当");
        assert_eq!(view.model, AnalysisHingeModel::Fiber);
        assert!(view.mn_surface.is_none());
    }
}
