//! バネ / 履歴則パラメータ算定。
//!
//! 材端曲げバネの構築は [`build_flexural_springs`]。

use sepika_core::model::{
    default_fiber_concrete_hysteresis, default_member_hysteresis, AnalysisKind, ElementData,
    HysteresisModel, MemberPosition, Model,
};
use sepika_material::uniaxial::{Bilinear, UniaxialMaterial};
use sepika_material::{HysteresisMaterial, HysteresisRule, SteelBuckling};

mod directional;
use super::regime::is_column_member;
use super::StrengthBasis;
use crate::frame::concentrated::MnInteraction;

/// 端部塑性化域モデルの塑性化域長 Lp `[mm]`。
pub fn plastic_zone_length(data: &ElementData, model: &Model) -> f64 {
    let depth = data
        .section
        .and_then(|sid| model.sections.get(sid.index()))
        .map(|s| s.depth)
        .filter(|d| *d > 0.0)
        .unwrap_or(200.0);
    data.plastic_zone.unwrap_or(0.5 * depth)
}

/// ファイバー梁の生成。
pub(super) fn build_fiber(
    data: &ElementData,
    model: &Model,
    basis: StrengthBasis,
    kind: AnalysisKind,
) -> crate::frame::fiber::FiberBeam {
    crate::frame::fiber::FiberBeam::try_for_member(data, model, basis, kind)
        .unwrap_or_else(|error| panic!("ファイバー梁要素を生成できません: {error}"))
}

/// 集中ばねの降伏モーメント My0 [N·mm] と軸許容耐力 [N]。
pub(super) fn yield_moment_and_axial(
    data: &ElementData,
    model: &Model,
    basis: StrengthBasis,
) -> (f64, f64) {
    let steel_yield_mpa = basis
        .steel_yield_mpa(data, model)
        .unwrap_or_else(|reason| panic!("{reason}"));
    let my_nmm = sepika_section::flexural_strength::member_flexural_yield_moment(
        data,
        model,
        sepika_section::flexural_strength::FlexuralStrengthFactors {
            steel_yield_mpa,
            rebar: basis.main_rebar_factor(model.element_rebar_material(data)),
        },
    );
    let area_mm2 = model.element_section(data).map_or(1.0e4, |s| s.area);
    (my_nmm, steel_yield_mpa.unwrap_or(235.0) * area_mm2)
}

/// 部材の可撓長さ [mm]（= 節点間長 − 両端剛域長。剛域控除後が非正なら全長）。
fn flexible_length(data: &ElementData, model: &Model) -> f64 {
    model
        .analysis_rigid_zone(data)
        .flexible_length_from(model.member_length(data))
}

/// 中央断面と強軸曲げの可撓長による材端ばねの初期回転剛性 [N·mm/rad]。
fn rotational_spring_stiffness(data: &ElementData, model: &Model) -> f64 {
    let sec = data.section.and_then(|sid| model.sections.get(sid.index()));
    let mat = model.element_material(data);
    let e = mat.map(|m| m.young).unwrap_or(205000.0);
    let iz = sec.map(|s| s.iz.max(s.iy)).unwrap_or(1.0e6);

    let l_eff = flexible_length(data, model);
    if l_eff > 0.0 {
        6.0 * e * iz / l_eff
    } else {
        1.0e12
    }
}

/// 断面形状がコンクリート系か否か。
pub(super) fn is_rc_like_section(data: &ElementData, model: &Model) -> bool {
    data.section
        .and_then(|sid| model.sections.get(sid.index()))
        .and_then(|s| s.shape.as_ref())
        .is_some_and(|s| s.is_concrete_like())
}

/// 解析種別に応じた部材個別指定のスロットを返す（増分用／時刻歴用）。
/// 時刻歴用の未指定は [`Model::member_hysteresis_th`] の規則で解決する。
fn specified_hysteresis(
    data: &ElementData,
    model: &Model,
    kind: AnalysisKind,
) -> Option<HysteresisModel> {
    match kind {
        AnalysisKind::Incremental => model.member_hysteresis(data.id),
        AnalysisKind::TimeHistory => model.member_hysteresis_th(data.id),
    }
}

/// 独立した材端回転ばねの曲げ履歴則を解決する。
/// 鋼材端 N–M 連成ばねでは、個別の曲げ履歴則を使用しない。
pub fn resolve_member_hysteresis(
    data: &ElementData,
    model: &Model,
    kind: AnalysisKind,
) -> HysteresisModel {
    match specified_hysteresis(data, model, kind) {
        Some(r) if r != HysteresisModel::Auto => r,
        _ => default_member_hysteresis(is_rc_like_section(data, model)),
    }
}

/// ファイバー断面のコンクリート除荷則を解決する。
pub fn resolve_fiber_concrete_hysteresis(
    data: &ElementData,
    model: &Model,
    kind: AnalysisKind,
) -> HysteresisModel {
    match specified_hysteresis(data, model, kind) {
        Some(r @ (HysteresisModel::Retrograde | HysteresisModel::OriginOriented)) => r,
        _ => default_fiber_concrete_hysteresis(kind),
    }
}

/// 採用済みファイバー梁のコンクリート除荷則。コンクリートのない断面では `None`。
pub fn adopted_fiber_concrete_hysteresis(
    data: &ElementData,
    model: &Model,
    kind: AnalysisKind,
) -> Option<HysteresisModel> {
    crate::frame::fiber::has_concrete_fibers(data, model)
        .then(|| resolve_fiber_concrete_hysteresis(data, model, kind))
}

/// 耐震壁の壁柱ファイバのコンクリート除荷則を解決する。
pub fn resolve_wall_concrete_hysteresis(
    data: &ElementData,
    model: &Model,
    kind: AnalysisKind,
) -> HysteresisModel {
    match specified_hysteresis(data, model, kind) {
        Some(r @ (HysteresisModel::Retrograde | HysteresisModel::OriginOriented)) => r,
        _ => HysteresisModel::OriginOriented,
    }
}

/// 耐震壁の面内せん断ばねの履歴則を解決する。
pub fn resolve_wall_shear_hysteresis(
    data: &ElementData,
    model: &Model,
    kind: AnalysisKind,
) -> HysteresisModel {
    match specified_hysteresis(data, model, kind) {
        Some(
            r @ (HysteresisModel::Retrograde
            | HysteresisModel::Standard
            | HysteresisModel::OriginOriented
            | HysteresisModel::MaxPointOriented
            | HysteresisModel::Takeda),
        ) => r,
        _ => HysteresisModel::MaxPointOriented,
    }
}

/// 材端曲げバネのひび割れモーメント Mc [N·mm]。RC 系は Mc=0.56·√Fc·Ze、
/// それ以外は My/3 とする。
fn crack_moment(data: &ElementData, model: &Model, my: f64) -> f64 {
    let sec = data.section.and_then(|sid| model.sections.get(sid.index()));
    let mat = model.element_material(data);
    let depth = sec.map(|s| s.depth.max(s.width)).unwrap_or(100.0);
    let iz = sec.map(|s| s.iz.max(s.iy)).unwrap_or(1.0e6);
    let ze = if depth > 0.0 { iz / (depth / 2.0) } else { 0.0 };
    match (is_rc_like_section(data, model), mat.and_then(|m| m.fc)) {
        (true, Some(fc)) if fc > 0.0 && ze > 0.0 => {
            sepika_section::rc_capacity::rc_crack_moment(fc, ze).clamp(my * 0.1, my * 0.9)
        }
        _ => my / 3.0,
    }
}

/// 材端曲げバネの降伏時剛性低下率 αy。
/// RC 矩形断面の梁（水平材）は菅野式で算定する。それ以外は 0.3 を用いる。
pub(super) fn flexural_alpha_y(data: &ElementData, model: &Model) -> f64 {
    flexural_alpha_y_checked(data, model).expect("RC梁のαy入力診断が必要です")
}

pub(super) fn flexural_alpha_y_checked(
    data: &ElementData,
    model: &Model,
) -> Result<f64, sepika_core::error::CoreError> {
    use sepika_core::section_shape::SectionShape;
    const DEFAULT_ALPHA_Y: f64 = 0.3;
    if is_column_member(data, model) {
        return Ok(DEFAULT_ALPHA_Y);
    }
    let sec = data.section.and_then(|sid| model.sections.get(sid.index()));
    let Some(shape) = sec.and_then(|s| s.shape.as_ref()) else {
        return Ok(DEFAULT_ALPHA_Y);
    };
    let (b, d, at, d_eff) = match shape {
        SectionShape::RcBeamRect { b, d, rebar } => {
            let bottom = rebar.bending_steel(*d, false).tension;
            let top = rebar.bending_steel(*d, true).tension;
            for steel in [bottom, top] {
                sepika_section::rc_capacity::rc_rebar_ratios(
                    *b,
                    *d,
                    steel.effective_depth_mm,
                    steel.area_mm2,
                    sepika_section::rc_capacity::RcAlphaSection::Rectangular,
                )?;
            }
            let steel = if bottom.area_mm2 <= top.area_mm2 {
                bottom
            } else {
                top
            };
            (*b, *d, steel.area_mm2, steel.effective_depth_mm)
        }
        _ => return Ok(DEFAULT_ALPHA_Y),
    };
    let pt_alpha_ratio = sepika_section::rc_capacity::rc_rebar_ratios(
        b,
        d,
        d_eff,
        at,
        sepika_section::rc_capacity::RcAlphaSection::Rectangular,
    )?
    .pt_alpha_ratio;
    let n = rc_beam_young_ratio(data, model)?;
    let l = model.member_length(data)
        - model.analysis_rigid_zone(data).rigid_length_i()
        - model.analysis_rigid_zone(data).rigid_length_j();
    sepika_section::rc_capacity::rc_alpha_y_sugano_checked(
        pt_alpha_ratio,
        l / (2.0 * d),
        d_eff / d,
        n,
    )
}

fn rc_beam_young_ratio(
    data: &ElementData,
    model: &Model,
) -> Result<f64, sepika_core::error::CoreError> {
    let ec = model
        .element_material(data)
        .ok_or_else(|| {
            sepika_core::error::CoreError::InvalidInput("RC梁のEc材料が未指定です".into())
        })?
        .young;
    let es = model
        .element_rebar_material(data)
        .ok_or_else(|| {
            sepika_core::error::CoreError::InvalidInput("RC梁のEs材料が未指定です".into())
        })?
        .young;
    for (role, value) in [("Ec", ec), ("Es", es)] {
        if !value.is_finite() || value <= 0.0 {
            return Err(sepika_core::error::CoreError::InvalidInput(format!(
                "RC梁の{role}は正の有限値が必要です"
            )));
        }
    }
    Ok(es / ec)
}

pub(super) fn uses_rc_alpha_reference(data: &ElementData, model: &Model) -> bool {
    !is_column_member(data, model)
        && matches!(
            model.element_section(data).and_then(|s| s.shape.as_ref()),
            Some(sepika_core::section_shape::SectionShape::RcBeamRect { .. })
        )
}

pub(super) fn uses_total_rotation_reference(
    data: &ElementData,
    model: &Model,
    rule: HysteresisModel,
) -> bool {
    uses_rc_alpha_reference(data, model)
        && matches!(
            rule,
            HysteresisModel::Takeda
                | HysteresisModel::Retrograde
                | HysteresisModel::MaxPointOriented
        )
}

/// 逆対称基準で両半部材の配筋が対称にならず、中央断面を全長に仮定する場合。
pub(super) fn rc_reference_uses_center(data: &ElementData, model: &Model) -> bool {
    use sepika_core::section_shape::SectionShape;
    if directional_areas(data, model).is_some() {
        return false;
    }
    let [i, j] = [MemberPosition::I, MemberPosition::J].map(|position| {
        model
            .member_section_at(data, position)
            .and_then(|s| s.shape.as_ref())
    });
    i != j || matches!(i, Some(SectionShape::RcBeamRect { rebar, .. }) if rebar.top != rebar.bottom)
}

fn rc_reference_member<'a>(
    data: &'a ElementData,
    model: &Model,
) -> std::borrow::Cow<'a, ElementData> {
    if rc_reference_uses_center(data, model) {
        std::borrow::Cow::Borrowed(data)
    } else {
        model.member_at_position(data, MemberPosition::I)
    }
}

fn checked_length_mm(data: &ElementData, model: &Model) -> Result<f64, String> {
    use sepika_core::model::EndCondition;
    if data
        .end_cond
        .iter()
        .any(|end| !matches!(end, EndCondition::Fixed))
    {
        return Err("RC梁基準の対象曲げ面に端部解放を設定できません".into());
    }
    if [
        data.rigid_zone.length_i,
        data.rigid_zone.length_j,
        data.rigid_zone.panel_offset_i,
        data.rigid_zone.panel_offset_j,
    ]
    .iter()
    .any(|value| !value.is_finite() || *value < 0.0)
    {
        return Err("剛域長・パネルオフセットは非負の有限値が必要です".into());
    }
    let l = model.member_length(data)
        - model.analysis_rigid_zone(data).rigid_length_i()
        - model.analysis_rigid_zone(data).rigid_length_j();
    if !l.is_finite() || l <= 0.0 {
        return Err("剛域控除後の柔部材長Lは正の有限値が必要です。全長へ代用しません".into());
    }
    Ok(l)
}

fn rc_reference_stiffness(data: &ElementData, model: &Model) -> Result<f64, String> {
    use sepika_core::model::RcBeamReference;
    use sepika_core::section_shape::SectionShape;
    match model.resolved_rc_beam_reference(data.id) {
        None => return Err("RC梁の逆対称・同一半部材の基準分布が未指定です".into()),
        Some(RcBeamReference::AntisymmetricHalfMember) => {
            return Err(
                "RC梁の旧基準には軸力を見込まない前提がありません。基準の再指定が必要です".into(),
            );
        }
        Some(RcBeamReference::AntisymmetricHalfMemberWithoutAxialForce) => {}
        Some(RcBeamReference::DirectionalHalfSpan { .. }) => {
            return Err("材端別基準は各端で評価します".into())
        }
    }
    let Some(SectionShape::RcBeamRect { b, d, rebar }) = model
        .element_section(&rc_reference_member(data, model))
        .and_then(|s| s.shape.as_ref())
    else {
        return Err("矩形RC梁の一様断面が必要です".into());
    };
    if rebar.top != rebar.bottom {
        return Err("逆対称基準には上下引張側が同じ配筋の両半部材が必要です".into());
    }
    let l = checked_length_mm(data, model)?;
    let beam = crate::frame::beam::BeamElement::try_new(data, model)?;
    let i0 = sepika_core::section_shape::rectangle_inertia_mm4(*b, *d);
    if !beam.iz.is_finite() || (beam.iz - i0).abs() > i0.abs() * 1e-10 {
        return Err(
            "対象曲げ軸の弾性梁Iと矩形コンクリート幾何I0が一致しません。付帯断面の代用は行いません"
                .into(),
        );
    }
    crate::rc_beam_backbone::RcBeamMomentDiagram::Antisymmetric {
        flexible_length_mm: l,
        identical_halves: true,
    }
    .initial_stiffness(beam.e * beam.iz)
    .map_err(|error| error.to_string())
}

fn rc_reference_yield_moment(
    data: &ElementData,
    model: &Model,
    basis: StrengthBasis,
    top: bool,
    slab_mm2: f64,
) -> Result<f64, String> {
    let Some(sepika_core::section_shape::SectionShape::RcBeamRect { d, rebar, .. }) = model
        .element_section(data)
        .and_then(|section| section.shape.as_ref())
    else {
        return Err("矩形RC梁の幾何断面が必要です".into());
    };
    let steel = rebar.bending_steel(*d, top);
    let tension = steel.tension;
    let area_mm2 = tension.area_mm2 + if top { slab_mm2 } else { 0.0 };
    let Some(material) = model.element_rebar_material(data) else {
        return Err("RC梁の降伏モーメントには主筋材料の指定が必要です".into());
    };
    let fy = sepika_core::material_grade::rc_standard_deformed_rebar_fy(material, rebar.main_dia)
        .ok_or(
        "RC梁の降伏モーメントには、材種と基準強度が一致するD41以下のJIS異形鉄筋が必要です",
    )? * basis.main_rebar_factor(Some(material));
    let lever_arm_mm = tension.effective_depth_mm - steel.compression.centroid_from_edge_mm;
    if !lever_arm_mm.is_finite() || lever_arm_mm <= 0.0 {
        return Err("RC梁の引張・圧縮主筋重心間距離は正の有限値が必要です".into());
    }
    Ok(area_mm2 * fy * lever_arm_mm)
}

fn rc_concrete_fc(data: &ElementData, model: &Model) -> Result<f64, String> {
    let concrete = model
        .element_material(data)
        .ok_or("RC梁のコンクリートが必要です")?;
    let fc = concrete.fc.ok_or("RC梁のFcが必要です")?;
    if concrete.concrete_class != sepika_core::units::ConcreteClass::Normal
        || !(18.0..=60.0).contains(&fc)
    {
        return Err("RC梁の集中ばねは普通コンクリートでFcが18〜60 N/mm²の範囲に限ります".into());
    }
    Ok(fc)
}

fn rc_reference_crack_moment(data: &ElementData, model: &Model) -> Result<f64, String> {
    let Some(sepika_core::section_shape::SectionShape::RcBeamRect { b, d, rebar }) = model
        .element_section(data)
        .and_then(|section| section.shape.as_ref())
    else {
        return Err("矩形RC梁の幾何断面が必要です".into());
    };
    let fc = rc_concrete_fc(data, model)?;
    let n = rc_beam_young_ratio(data, model).map_err(|err| err.to_string())?;
    let bar_area_mm2 = rebar.main_dia.area_mm2();
    let bars = rebar.bar_positions(*b, *d).map_err(|err| err.to_string())?;
    let reinforcement_inertia_mm4 =
        bar_area_mm2 * bars.iter().map(|bar| bar.y.powi(2)).sum::<f64>();
    let effective_inertia_mm4 = sepika_core::section_shape::rectangle_inertia_mm4(*b, *d)
        + (n - 1.0) * reinforcement_inertia_mm4;
    let mc = sepika_section::rc_capacity::rc_crack_moment(fc, effective_inertia_mm4 / (d / 2.0));
    if !mc.is_finite() || mc <= 0.0 {
        return Err("RC梁の換算断面によるMcは正の有限値が必要です".into());
    }
    Ok(mc)
}

pub(super) fn rc_reference_target_issue(
    data: &ElementData,
    model: &Model,
    concentrated: bool,
) -> Option<String> {
    if model.member_rc_beam_reference(data.id).is_some()
        && (!concentrated || !uses_rc_alpha_reference(data, model))
    {
        return Some(
            "指定RC梁基準は矩形RC梁の材端集中ばね専用です。現在の要素・断面・応力評価方式では使用できません".into(),
        );
    }
    None
}

pub(super) fn rc_reference_issue(
    data: &ElementData,
    model: &Model,
    rule: HysteresisModel,
    basis: StrengthBasis,
) -> Option<String> {
    if !uses_rc_alpha_reference(data, model) {
        return None;
    }

    let adopted = matches!(
        rule,
        HysteresisModel::Takeda | HysteresisModel::Retrograde | HysteresisModel::MaxPointOriented
    );
    if rule == HysteresisModel::OriginOriented {
        return Some(
            "原点指向型は初期K0とひび割れ点を持たないため採用RC梁αyの総角接続に未対応です".into(),
        );
    }
    if !adopted {
        if model.resolved_rc_beam_reference(data.id).is_some() {
            return Some(
                "指定履歴則は採用RC梁αy基準接続の対象外です（武田型・逆行型・最大点指向型のみ）"
                    .into(),
            );
        }
        if !matches!(
            rule,
            HysteresisModel::Standard | HysteresisModel::SteelBuckling
        ) {
            return Some(format!(
                "{}は集中RC梁の採用αy基準接続に未対応です。武田型へ代用しません",
                rule.label()
            ));
        }
        return None;
    }
    if let Some(areas) = directional_areas(data, model) {
        return directional::backbones(data, model, basis, areas).err();
    }
    let s = match rc_reference_stiffness(data, model) {
        Ok(s) => s,
        Err(error) => return Some(error),
    };
    let data = &*rc_reference_member(data, model);
    let my = match rc_reference_yield_moment(data, model, basis, false, 0.0) {
        Ok(my) => my,
        Err(error) => return Some(error),
    };
    let alpha = match flexural_alpha_y_checked(data, model) {
        Ok(alpha) => alpha,
        Err(error) => return Some(error.to_string()),
    };
    let mc = match rc_reference_crack_moment(data, model) {
        Ok(mc) => mc,
        Err(error) => return Some(error),
    };
    let result = match crate::rc_beam_backbone::rc_beam_yield_evaluation(my, alpha, s) {
        Ok(result) => result,
        Err(error) => return Some(error.to_string()),
    };
    if let Err(error) = result.additional_flexibility {
        return Some(error.to_string());
    }
    if let Err(error) =
        crate::rc_beam_backbone::rc_beam_second_slope(mc, my, mc / s, result.total_rotation_rad)
    {
        return Some(error.to_string());
    }
    None
}

/// 材端曲げバネの骨格種別。N-M 相関時の折れ点の置換規則を決める。
#[derive(Clone, Debug)]
enum FlexuralBackboneKind {
    /// 標準型（バイリニア）。
    Bilinear,
    /// 座屈考慮型。構築済みの材料を保持する。
    SteelBuckling(SteelBuckling),
    /// 履歴材料（武田型・逆行型・原点指向型・最大点指向型）。
    Explicit,
}

/// 材端曲げバネの M-θ 骨格と N-M 相関の適用可否。
#[derive(Clone, Debug)]
pub struct FlexuralSpringBackbone {
    /// 初期回転剛性 k_rot [N·mm/rad]。
    pub k_rot: f64,
    /// 材料構築に渡した降伏後接線剛性 [N·mm/rad]（バイリニア系のみ。他は 0）。
    pub post_yield_stiffness: f64,
    /// N-M 相関なしの折れ点 [theta(rad), moment(N·mm)]。
    pub points: Vec<[f64; 2]>,
    /// 局所負側の折れ点の絶対値。正負共通時は None。
    pub negative_points: Option<Vec<[f64; 2]>>,
    /// 当該端の N-M 線形相関。非対応の履歴則では None。
    pub mn: Option<MnInteraction>,
    kind: FlexuralBackboneKind,
}

impl FlexuralSpringBackbone {
    /// 軸力に対する N-M 線形相関後の折れ点 [theta(rad), moment(N·mm)]。
    /// `mn` が None、または N-M 相関非対応の履歴則では素の折れ点を返す。
    /// `axial_force` [N] は絶対値のみを用いるため符号は問わない。
    pub(crate) fn points_with_mn(&self, axial_force: f64) -> Vec<[f64; 2]> {
        let Some(mn) = self.mn else {
            return self.points.clone();
        };
        let m = mn.moment_limit(axial_force);
        match &self.kind {
            FlexuralBackboneKind::Bilinear => {
                if self.k_rot > 0.0 {
                    bilinear_backbone_points(self.k_rot, m, self.post_yield_stiffness)
                } else {
                    self.points.clone()
                }
            }
            FlexuralBackboneKind::SteelBuckling(template) => {
                let mut material = template.clone();
                material.set_yield(m);
                material.skeleton_points()
            }
            FlexuralBackboneKind::Explicit => self.points.clone(),
        }
    }
}

/// バイリニア系の折れ点 `[(0,0), (My/k, My), (4θy, My + k2·3θy)]`。
/// `k2` は材料構築に渡した降伏後接線 [N·mm/rad]。`k_rot<=0` は原点のみ。
fn bilinear_backbone_points(k_rot: f64, my: f64, k2: f64) -> Vec<[f64; 2]> {
    if k_rot <= 0.0 {
        return vec![[0.0, 0.0]];
    }
    let theta_y = my / k_rot;
    let theta_end = 4.0 * theta_y;
    vec![
        [0.0, 0.0],
        [theta_y, my],
        [theta_end, my + k2 * (theta_end - theta_y)],
    ]
}

/// i 端・j 端の順に材端ばね材料と骨格を返す。
pub(super) fn build_flexural_springs(
    data: &ElementData,
    model: &Model,
    rule: HysteresisModel,
    basis: StrengthBasis,
) -> [(Box<dyn UniaxialMaterial>, FlexuralSpringBackbone); 2] {
    let rc_reference = uses_total_rotation_reference(data, model, rule);
    if rc_reference {
        if let Some(areas) = directional_areas(data, model) {
            return directional::backbones(data, model, basis, areas)
                .expect("材端別基準の入力診断が必要です")
                .map(|[positive, negative]| hysteresis_spring(rule, positive, Some(negative)));
        }
    }
    let k_rot = if rc_reference {
        if let Some(issue) = rc_reference_issue(data, model, rule, basis) {
            panic!("{issue}");
        }
        rc_reference_stiffness(data, model).expect("RC基準剛性の入力診断が必要です")
    } else {
        rotational_spring_stiffness(data, model)
    };
    [MemberPosition::I, MemberPosition::J].map(|position| {
        let end = if rc_reference {
            rc_reference_member(data, model)
        } else {
            model.member_at_position(data, position)
        };
        build_end_spring(&end, model, rule, basis, k_rot, rc_reference)
    })
}

fn build_end_spring(
    data: &ElementData,
    model: &Model,
    rule: HysteresisModel,
    basis: StrengthBasis,
    k_rot: f64,
    rc_reference: bool,
) -> (Box<dyn UniaxialMaterial>, FlexuralSpringBackbone) {
    let (my, n_allow) = if rc_reference {
        let my = rc_reference_yield_moment(data, model, basis, false, 0.0)
            .expect("RC降伏モーメントの入力診断が必要です");
        (my, 0.0)
    } else {
        yield_moment_and_axial(data, model, basis)
    };
    if my <= 0.0 || k_rot <= 0.0 || rule == HysteresisModel::Standard {
        let my = my.max(1.0);
        let backbone = FlexuralSpringBackbone {
            k_rot,
            post_yield_stiffness: 0.01 * k_rot,
            points: bilinear_backbone_points(k_rot, my, 0.01 * k_rot),
            mn: Some(MnInteraction::new(my, n_allow)),
            negative_points: None,
            kind: FlexuralBackboneKind::Bilinear,
        };
        return (Box::new(Bilinear::new(k_rot, my, 0.01)), backbone);
    }
    if rule == HysteresisModel::SteelBuckling {
        let template = SteelBuckling::with_defaults(k_rot, my, 1.1);
        let spring = Box::new(template.clone());
        let backbone = FlexuralSpringBackbone {
            k_rot,
            post_yield_stiffness: 0.0,
            points: template.skeleton_points(),
            mn: Some(MnInteraction::new(my, n_allow)),
            negative_points: None,
            kind: FlexuralBackboneKind::SteelBuckling(template),
        };
        return (spring, backbone);
    }
    let mc = if rc_reference {
        rc_reference_crack_moment(data, model).expect("RC換算断面Mcの入力診断が必要です")
    } else {
        crack_moment(data, model, my)
    };
    let tc = if rc_reference {
        mc / k_rot
    } else {
        (mc / k_rot).max(1e-9)
    };
    let alpha_y = flexural_alpha_y(data, model);
    let ty = if rc_reference {
        let evaluation = crate::rc_beam_backbone::rc_beam_yield_evaluation(my, alpha_y, k_rot)
            .expect("RC降伏角の入力診断が必要です");
        evaluation
            .additional_flexibility
            .expect("RC受動接続の入力診断が必要です");
        crate::rc_beam_backbone::rc_beam_second_slope(mc, my, tc, evaluation.total_rotation_rad)
            .expect("RC折れ点の入力診断が必要です");
        evaluation.total_rotation_rad
    } else {
        (my / (alpha_y * k_rot)).max(tc * 1.5)
    };
    let mu = if rc_reference { my } else { 1.1 * my };
    hysteresis_spring(rule, Envelope { mc, tc, my, ty, mu }, None)
}

/// 局所 Mz の正・負順に並べたひび割れ・降伏モーメントの絶対値 [N·mm]。
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DirectionalLimits {
    pub crack_nmm: [f64; 2],
    pub yield_nmm: [f64; 2],
}

/// 材端別基準の i, j 端の限界値。未指定や入力診断で停止する場合は None。
pub fn directional_limits(
    data: &ElementData,
    model: &Model,
    basis: StrengthBasis,
) -> Option<[DirectionalLimits; 2]> {
    let areas = directional_areas(data, model)?;
    let ends = directional::backbones(data, model, basis, areas).ok()?;
    Some(ends.map(|pair| DirectionalLimits {
        crack_nmm: pair.map(|e| e.mc),
        yield_nmm: pair.map(|e| e.my),
    }))
}

pub(super) fn directional_areas(data: &ElementData, model: &Model) -> Option<[Option<u32>; 2]> {
    match model.resolved_rc_beam_reference(data.id)? {
        sepika_core::model::RcBeamReference::DirectionalHalfSpan {
            slab_tension_area_mm2,
        } => Some(slab_tension_area_mm2),
        _ => None,
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
struct Envelope {
    mc: f64,
    tc: f64,
    my: f64,
    ty: f64,
    mu: f64,
}

impl Envelope {
    fn material(self, rule: HysteresisModel) -> (HysteresisRule, Vec<[f64; 2]>) {
        let Self { mc, tc, my, ty, mu } = self;
        let crack = (mc, tc);
        let yield_point = (my, ty);
        let ultimate = (mu, 4.0 * ty);
        let material = match rule {
            HysteresisModel::Retrograde => HysteresisRule::Retrograde {
                crack,
                yield_point,
                ultimate,
            },
            HysteresisModel::MaxPointOriented => HysteresisRule::MaxPointOriented {
                crack,
                yield_point,
                ultimate,
            },
            HysteresisModel::OriginOriented => HysteresisRule::OriginOriented {
                yield_point,
                ultimate,
            },
            _ => HysteresisRule::Takeda {
                crack,
                yield_point,
                ultimate,
                alpha: 0.4,
            },
        };
        let mut points = vec![[0.0, 0.0]];
        if rule != HysteresisModel::OriginOriented {
            points.push([tc, mc]);
        }
        points.extend([[ty, my], [ultimate.1, ultimate.0]]);
        (material, points)
    }
}

fn hysteresis_spring(
    rule: HysteresisModel,
    positive: Envelope,
    negative: Option<Envelope>,
) -> (Box<dyn UniaxialMaterial>, FlexuralSpringBackbone) {
    let (positive, points) = positive.material(rule);
    let spring = HysteresisMaterial::new(positive);
    let (spring, negative_points) = if let Some(negative) = negative {
        let (negative, points) = negative.material(rule);
        (spring.with_negative_rule(negative), Some(points))
    } else {
        (spring, None)
    };
    (
        Box::new(spring),
        FlexuralSpringBackbone {
            k_rot: points[1][1] / points[1][0],
            post_yield_stiffness: 0.0,
            points,
            negative_points,
            mn: None,
            kind: FlexuralBackboneKind::Explicit,
        },
    )
}

/// RC梁の実験資料の鉄筋比を外れるときの準備計算用の注意。骨格の成立は別途診断する。
pub fn rc_beam_reference_notices(data: &ElementData, model: &Model) -> Vec<String> {
    use sepika_core::model::RcBeamReference;
    use sepika_section::rc_capacity::{
        rc_rebar_ratios, RcAlphaSection, RcRebarRatios, RC_BEAM_TEST_PT,
    };
    let mut notices = vec![];
    let Some(reference) = model.resolved_rc_beam_reference(data.id) else {
        return notices;
    };
    let mut report = |position: &str, ratios: RcRebarRatios, r: f64| {
        let mut outside = vec![];
        if !RC_BEAM_TEST_PT.contains(&ratios.pt_yield_ratio) {
            outside.push(format!("My用 {:.4}%", ratios.pt_yield_ratio * 100.0));
        }
        if r >= 2.0 && !RC_BEAM_TEST_PT.contains(&ratios.pt_alpha_ratio) {
            outside.push(format!("αy用 {:.4}%", ratios.pt_alpha_ratio * 100.0));
        }
        if !outside.is_empty() {
            notices.push(format!("部材 ID {} の{}の引張鉄筋比（{}）が解説の実験資料範囲0.4～2.8%を外れます。実値で計算するため、耐力の過大評価や変形の過小評価に注意してください。",data.id.0,position,outside.join("、")));
        }
    };
    let Ok(length_mm) = checked_length_mm(data, model) else {
        return notices;
    };
    let directional = matches!(reference, RcBeamReference::DirectionalHalfSpan { .. });
    if reference == RcBeamReference::AntisymmetricHalfMember {
        return notices;
    }
    for end in 0..if directional { 2 } else { 1 } {
        let member = if directional {
            model.member_at_position(data, MemberPosition::end(end))
        } else {
            rc_reference_member(data, model)
        };
        let Some(sepika_core::section_shape::SectionShape::RcBeamRect { b, d, rebar }) = model
            .element_section(&member)
            .and_then(|s| s.shape.as_ref())
        else {
            continue;
        };
        let flange = if directional && model.slab_attachment(data.id).is_some() {
            let Ok(geometry) = crate::frame::beam::end_geometry(model, data, *b, *d, end) else {
                continue;
            };
            let Some(area) = directional_areas(data, model).and_then(|a| a[end]) else {
                continue;
            };
            Some((geometry.width_mm, f64::from(area)))
        } else {
            None
        };
        for top in [false, true] {
            if top && !directional {
                continue;
            }
            let label = match (directional, end, top) {
                (false, _, _) => "両端上下共通",
                (_, 0, true) => "i端上端引張",
                (_, 0, false) => "i端下端引張",
                (_, _, true) => "j端上端引張",
                (_, _, false) => "j端下端引張",
            };
            let steel = rebar.bending_steel(*d, top).tension;
            let section = flange.map_or(RcAlphaSection::Rectangular, |(width, area)| {
                directional::alpha_section(true, width, top, area)
            });
            if let Ok(ratios) =
                rc_rebar_ratios(*b, *d, steel.effective_depth_mm, steel.area_mm2, section)
            {
                report(label, ratios, length_mm / (2.0 * d));
            }
        }
    }
    notices
}
