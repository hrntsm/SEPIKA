//! 応力図、CMQ 図、ヒンジと断面比較に用いる表示用データ。
use crate::app::Staleness;
use sepika_core::error::RebarGeometryError;
use sepika_core::geom::vec3::{self, dist as member_len3};
use sepika_core::ids::{ElemId, MaterialId};
use sepika_core::model::{
    wall_element_geometry, AnalysisKind, ElementData, ElementKind, LoadCase, Material,
    MaterialCategory, MemberPosition, Model, Section,
};
use sepika_core::section_shape::SectionShape;
use sepika_core::units::ConcreteClass;
use sepika_element::factory::{
    build_hinge_view_at_end, hinge_history_label, hinge_view_dependencies, AnalysisHingeModel,
    HingeView, HingeViewDependencies, StrengthBasis,
};
use sepika_element::frame::{beam::MemberForces, moment_curve::moment_curve_samples};
use sepika_job::{
    auto_loads::is_gravity_auto_case,
    cmq::{cmq_traces, CmqTrace},
};
use sepika_section::mn_surface::{
    initial_lp_mm, MThetaCurves, MnComparison, MnSurface, StrengthParams,
};
use sepika_solver::nonlinear::pushover::{
    aggregate_hinges_at, EndHinge, MemberHistory, PushoverResult,
};
use std::time::SystemTime;

/// パースの初期視点からの旋回・俯仰角 \[rad\] に対する画面右・下・手前方向の単位ベクトル。
pub fn orbit_axes(turn_rad: f64, tilt_rad: f64) -> [[f64; 3]; 3] {
    let (a, b) = (0.56 + turn_rad).sin_cos();
    let (d, e) = (0.48 + tilt_rad).sin_cos();
    [[b, a, 0.], [a * d, -b * d, -e], [a * e, -b * e, d]]
}

/// 応力図で表示できる成分。
///
/// 部材内力ベクトル `[N, Qy, Qz, Mx, My, Mz]` の 6 成分に 1 対 1 で対応し、
/// 列挙順＝内力ベクトルの添字である（`Self::force_index`）。
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum ForceComponent {
    /// 軸力 N（引張正）
    #[default]
    N,
    /// 強軸せん断 Qy（Mz 面）
    Qy,
    /// 弱軸せん断 Qz（My 面）
    Qz,
    /// ねじりモーメント Mx
    Mx,
    /// 弱軸曲げ My
    My,
    /// 強軸曲げ Mz
    Mz,
}

pub use sepika_element::frame::moment_curve::DiagramPlane;

impl ForceComponent {
    /// 投影した材軸の単位方向と局所軸から、画面上（右・下正）の正値の張り出し方向を返す。
    pub fn screen_normal(self, [x, y]: [f32; 2], out: [f32; 2]) -> [f32; 2] {
        let normal = [y, -x];
        let sense = if out[0] * normal[0] + out[1] * normal[1] < -1e-4 {
            -1.
        } else {
            1.
        };
        normal.map(|v| v * sense * self.plot_sign() as f32)
    }

    /// 表示順（凡例・チェックボックスの並び）。内力ベクトルの添字順と同じ。
    pub const ALL: [ForceComponent; 6] = [
        ForceComponent::N,
        ForceComponent::Qy,
        ForceComponent::Qz,
        ForceComponent::Mx,
        ForceComponent::My,
        ForceComponent::Mz,
    ];

    /// 部材内力ベクトル `[N, Qy, Qz, Mx, My, Mz]` 内の添字。
    pub fn force_index(self) -> usize {
        match self {
            ForceComponent::N => 0,
            ForceComponent::Qy => 1,
            ForceComponent::Qz => 2,
            ForceComponent::Mx => 3,
            ForceComponent::My => 4,
            ForceComponent::Mz => 5,
        }
    }

    /// 図・凡例・チェックボックスの記号ラベル。
    pub fn label(self) -> &'static str {
        match self {
            ForceComponent::N => "N",
            ForceComponent::Qy => "Qy",
            ForceComponent::Qz => "Qz",
            ForceComponent::Mx => "Mx",
            ForceComponent::My => "My",
            ForceComponent::Mz => "Mz",
        }
    }

    /// モーメント成分か（表示単位の切り替えに用いる）。
    pub fn is_moment(self) -> bool {
        matches!(
            self,
            ForceComponent::Mx | ForceComponent::My | ForceComponent::Mz
        )
    }

    /// 表示単位（内部単位 N・N·mm から換算した表示系）。
    pub fn unit(self) -> &'static str {
        if self.is_moment() {
            sepika_core::units::to_display::LABEL_MOMENT
        } else {
            sepika_core::units::to_display::LABEL_FORCE
        }
    }

    /// 内部単位（N・N·mm）から表示単位（kN・kN·m）への換算係数。
    pub fn display_scale(self) -> f64 {
        if self.is_moment() {
            sepika_core::units::to_display::moment_kn_m(1.0)
        } else {
            sepika_core::units::to_display::force_kn(1.0)
        }
    }

    /// 張り出し面。強軸曲げの組（Qy・Mz）と軸力・ねじりは局所 ey 面、
    /// 弱軸曲げの組（Qz・My）は局所 ez 面へ出す。これにより 6 成分を同時表示
    /// しても、直交 2 面に分かれて重なりが減る。
    pub fn plane(self) -> DiagramPlane {
        match self {
            ForceComponent::Qz | ForceComponent::My => DiagramPlane::Ez,
            _ => DiagramPlane::Ey,
        }
    }

    /// 局所軸の正方向を基準とする張り出しの符号。曲げは引張側（正の Mz は −y、正の My は +z）に描く。
    pub fn plot_sign(self) -> f64 {
        match self {
            ForceComponent::My | ForceComponent::Mz => -self.plane().moment_sign(),
            _ => 1.0,
        }
    }
}

/// 壁エレメントの応力図用材軸（壁柱）。
pub struct WallForceAxis {
    pub bottom_center: [f64; 3],
    pub top_center: [f64; 3],
    pub ex_bottom: [f64; 3],
    /// 未変形の壁高（ξ 正規化の材長）。
    pub model_height: f64,
}

/// 壁エレメントの応力図用材軸（壁柱）。上下辺中点を結び、局所 x は下辺方向。
///
/// 変形重ね時は四隅節点の変形後座標から中点・下辺方向を再算定する。内力の
/// 材長（ξ 正規化の分母）は未変形の壁高を使う。
pub fn wall_force_axis(
    elem: &ElementData,
    model: &Model,
    coords3: &[[f64; 3]],
) -> Option<WallForceAxis> {
    let geom = wall_element_geometry(elem, model)?;
    let b0 = geom.bottom[0].index();
    let b1 = geom.bottom[1].index();
    let t0 = geom.top[0].index();
    let t1 = geom.top[1].index();
    if [b0, b1, t0, t1].iter().any(|&i| i >= coords3.len()) {
        return None;
    }
    let pa = coords3[b0];
    let pb = coords3[b1];
    let pta = coords3[t0];
    let ptb = coords3[t1];
    let bc = vec3::midpoint(pa, pb);
    let tc = vec3::midpoint(pta, ptb);
    if member_len3(bc, tc) < 1e-9 {
        return None;
    }
    let ex = vec3::unit_from(pa, pb).unwrap_or(geom.ex_bottom);
    Some(WallForceAxis {
        bottom_center: bc,
        top_center: tc,
        ex_bottom: ex,
        model_height: geom.h,
    })
}

pub fn force_peaks(forces: &[(ElemId, MemberForces)]) -> [f64; 6] {
    let mut maxes = [0.0_f64; 6];
    for (_, mf) in forces {
        for (_, f) in &mf.at {
            for (m, v) in maxes.iter_mut().zip(f.iter()) {
                *m = m.max(v.abs());
            }
        }
    }

    maxes
}

/// 横軸は材軸比、縦軸は張り出し方向の力 \[N\] またはモーメント [N·mm]。
pub struct ForceTrace {
    pub samples: Vec<(f64, f64)>,
    pub interpolated: bool,
    pub peak: f64,
}

impl ForceComponent {
    /// 梁の曲げ成分だけを未変形長さ \[mm\] に基づいて補間する。
    pub fn trace(self, member: &MemberForces, kind: ElementKind, length_mm: f64) -> ForceTrace {
        let interpolated = kind == ElementKind::Beam && matches!(self, Self::My | Self::Mz);
        let samples = if interpolated {
            // 補間中の勾配をせん断力に合わせるため、引張側への反転は補間後に行う。
            moment_curve_samples(member, self.plane(), length_mm, 8)
                .into_iter()
                .map(|(xi, moment_nmm)| (xi, -moment_nmm))
                .collect()
        } else {
            let mut points: Vec<_> = member
                .at
                .iter()
                .map(|(xi, f)| (*xi, self.plot_sign() * f[self.force_index()]))
                .collect();
            points.sort_by(|a, b| a.0.partial_cmp(&b.0).unwrap_or(std::cmp::Ordering::Equal));
            points
        };
        let peak = samples.iter().map(|(_, v)| v.abs()).fold(0.0_f64, f64::max);
        ForceTrace {
            samples,
            interpolated,
            peak,
        }
    }
}

/// 選択した荷重・部材・表示面に共通の最大値と点列。
pub struct CmqDiagram {
    pub traces: Vec<CmqTrace>,
    pub max_c_nmm: f64,
    pub max_m_nmm: f64,
    pub max_q_n: f64,
    pub show_preparation_hint: bool,
}

pub fn cmq_diagram(
    model: &Model,
    case: &LoadCase,
    planes: &[DiagramPlane],
    include: impl Fn(ElemId) -> bool,
) -> Result<CmqDiagram, String> {
    let traces = cmq_traces(model, case, planes, include)?;
    let max_c = traces
        .iter()
        .map(|t| {
            let (c_i, c_j) = t.c;
            c_i.abs().max(c_j.abs())
        })
        .fold(0.0_f64, f64::max);
    let max_q = traces.iter().map(|t| t.max_q).fold(0.0_f64, f64::max);
    let max_m = traces.iter().map(|t| t.max_m).fold(0.0_f64, f64::max);
    Ok(CmqDiagram {
        show_preparation_hint: traces.is_empty() && is_gravity_auto_case(model, case.id),
        traces,
        max_c_nmm: max_c,
        max_m_nmm: max_m,
        max_q_n: max_q,
    })
}
/// N-M 相関曲面の格子解像度（経線方向・周方向）。
///
/// 2 つの画面で値を揃え、断面詳細ビューとヒンジ詳細で同じ精度の曲面を描く。
pub const N_ALPHA: usize = 24;
pub const N_BETA: usize = 48;

/// ヒンジ詳細用の骨格・曲面と算定不能時の診断を保持する。
pub struct HingeViewCache {
    key: HingeViewKey,
    view: Result<HingeView, RebarGeometryError>,
}

/// [`HingeViewCache`] のキー。骨格・曲面の生成に影響する入力を識別する。
#[derive(Clone, PartialEq, Debug)]
pub struct HingeViewKey {
    elem: ElemId,
    /// 選択ステップ添字（`records` 上の位置）。材端集中ばね以外は常に 0。
    step: usize,
    axial_force_n: Option<f64>,
    /// 解析結果の世代（最終実行時刻と要再計算フラグ）。
    pub generation: (Option<SystemTime>, bool),
    kind: ElementKind,
    /// 要素幾何（両端節点座標と局所軸基準ベクトル）。
    geometry: Option<ElementGeometry>,
    dependencies: HingeViewDependencies,
    end: usize,
    center: HingeSectionFingerprint,
    ends: [Option<HingeSectionFingerprint>; 2],
}

#[derive(Clone, PartialEq, Debug)]
struct HingeSectionFingerprint {
    section: Option<SectionFingerprint>,
    material: Option<MaterialFingerprint>,
    rebar_material: Option<MaterialFingerprint>,
}

impl HingeSectionFingerprint {
    fn new(model: &Model, elem: &ElementData) -> Self {
        Self {
            section: model.element_section(elem).map(SectionFingerprint::from),
            material: model.element_material(elem).map(MaterialFingerprint::from),
            rebar_material: model
                .element_rebar_material(elem)
                .map(MaterialFingerprint::from),
        }
    }
}

/// 要素の両端節点座標と局所軸の基準ベクトル。
#[derive(Clone, PartialEq, Debug)]
struct ElementGeometry {
    coord_i: [f64; 3],
    coord_j: [f64; 3],
    ref_vector: [f64; 3],
}

/// 要素の両端節点座標と局所軸基準ベクトルをキー用に取り出す（純粋関数）。
/// 節点が取得できない場合は `None`。
fn element_geometry(model: &Model, elem: &ElementData) -> Option<ElementGeometry> {
    let pi = model.nodes.get(elem.nodes.first()?.index())?;
    let pj = model.nodes.get(elem.nodes.get(1)?.index())?;
    Some(ElementGeometry {
        coord_i: pi.coord,
        coord_j: pj.coord,
        ref_vector: elem.local_axis.ref_vector,
    })
}

/// 断面のうち骨格・曲面生成に用いるフィールド。
#[derive(Clone, PartialEq, Debug)]
struct SectionFingerprint {
    frame_use: Option<sepika_core::model::FrameSectionUse>,
    shape: Option<SectionShape>,
    area: f64,
    iy: f64,
    iz: f64,
    j: f64,
    depth: f64,
    width: f64,
    as_y: f64,
    as_z: f64,
    panel_thickness: Option<f64>,
    thickness: Option<f64>,
    material: Option<MaterialId>,
    rebar_material: Option<MaterialId>,
    shear_rebar_material: Option<MaterialId>,
}

impl From<&Section> for SectionFingerprint {
    fn from(s: &Section) -> Self {
        SectionFingerprint {
            frame_use: s.frame_use,
            shape: s.shape.clone(),
            area: s.area,
            iy: s.iy,
            iz: s.iz,
            j: s.j,
            depth: s.depth,
            width: s.width,
            as_y: s.as_y,
            as_z: s.as_z,
            panel_thickness: s.panel_thickness,
            thickness: s.thickness,
            material: s.material,
            rebar_material: s.rebar_material,
            shear_rebar_material: s.shear_rebar_material,
        }
    }
}

/// 材料のうち骨格・曲面生成に用いるフィールド。
#[derive(Clone, PartialEq, Debug)]
struct MaterialFingerprint {
    name: String,
    category: MaterialCategory,
    young: f64,
    poisson: f64,
    fc: Option<f64>,
    fy: Option<f64>,
    strength_factor: Option<f64>,
    concrete_class: ConcreteClass,
}

impl From<&Material> for MaterialFingerprint {
    fn from(m: &Material) -> Self {
        MaterialFingerprint {
            name: m.name.clone(),
            category: m.category,
            young: m.young,
            poisson: m.poisson,
            fc: m.fc,
            fy: m.fy,
            strength_factor: m.strength_factor,
            concrete_class: m.concrete_class,
        }
    }
}

/// 骨格・曲面生成に影響する入力からキャッシュキーを組み立てる（純粋関数）。
/// 強度基準（[`StrengthBasis::MaterialStrength`]）と解析種別
/// （[`AnalysisKind::Incremental`]）は固定のため含めない。
fn view_key(model: &Model, elem: &ElementData, step: usize, staleness: &Staleness) -> HingeViewKey {
    let dependencies = hinge_view_dependencies(elem, model, StrengthBasis::MaterialStrength);
    HingeViewKey {
        elem: elem.id,
        step: if dependencies.uses_step_response() {
            step
        } else {
            0
        },
        axial_force_n: None,
        generation: (staleness.last_run, staleness.results_stale),
        kind: elem.kind,
        geometry: element_geometry(model, elem),
        dependencies,
        end: 0,
        center: HingeSectionFingerprint::new(model, elem),
        ends: [0, 1].map(|end| {
            let member = model.member_at_position(elem, MemberPosition::end(end));
            (member.section != elem.section).then(|| HingeSectionFingerprint::new(model, &member))
        }),
    }
}

/// 壁を展開したモデルと選択ステップの軸力 \[N\] から骨格・曲面を更新する。
pub fn ensure_hinge_view(
    model: &Model,
    cache: &mut Option<HingeViewCache>,
    elem: &ElementData,
    step: usize,
    staleness: &Staleness,
    axial_force_n: f64,
) {
    ensure_hinge_view_at_end(model, cache, elem, step, staleness, axial_force_n, 0)
}

/// i 端 (0) または j 端 (1) の断面を使ってヒンジの骨格・曲面を更新する。
pub fn ensure_hinge_view_at_end(
    model: &Model,
    cache: &mut Option<HingeViewCache>,
    elem: &ElementData,
    step: usize,
    staleness: &Staleness,
    axial_force_n: f64,
    end: usize,
) {
    let mut key = view_key(model, elem, step, staleness);
    key.end = end;
    key.axial_force_n = key
        .dependencies
        .uses_step_response()
        .then_some(axial_force_n);
    if cache.as_ref().is_some_and(|c| c.key == key) {
        return;
    }
    let view = build_hinge_view_at_end(
        elem,
        model,
        StrengthBasis::MaterialStrength,
        AnalysisKind::Incremental,
        axial_force_n,
        [N_ALPHA, N_BETA],
        end,
    );
    *cache = Some(HingeViewCache { key, view });
}

#[cfg(feature = "test-support")]
pub fn hinge_view_key(
    model: &Model,
    elem: &ElementData,
    step: usize,
    staleness: &Staleness,
) -> HingeViewKey {
    view_key(model, elem, step, staleness)
}

impl HingeViewCache {
    pub fn view(&self) -> Result<&HingeView, &RebarGeometryError> {
        self.view.as_ref()
    }

    #[cfg(feature = "test-support")]
    pub fn key(&self) -> &HingeViewKey {
        &self.key
    }
}

/// 更新されたヒンジ履歴から、表示対象の部材だけを材端ごとに返す。
pub fn hinge_markers(
    po: &PushoverResult,
    step: Option<usize>,
    include: impl Fn(ElemId) -> bool,
) -> Vec<EndHinge> {
    let mut markers = aggregate_hinges_at(&po.hinges, step);
    markers.retain(|m| include(m.elem));
    markers
}

pub fn wall_hinge_ends_mm(elem: &ElementData, model: &Model) -> Option<[[f64; 3]; 2]> {
    let geom = wall_element_geometry(elem, model)?;
    Some([geom.bottom_center, geom.top_center])
}

/// 選択した解析モデルに合わせた材端ごとの表示点列 [rad, N·mm]。
pub struct HingeResponse<'a> {
    pub interaction: HingeInteraction<'a>,
    pub history_label: Option<(&'static str, &'static str)>,
    pub bend_dir_z: bool,
    pub m_theta_i: Vec<[f64; 2]>,
    pub m_theta_j: Vec<[f64; 2]>,
}

impl<'a> HingeResponse<'a> {
    /// 確定した最終ステップで表示曲げ面を選ぶ。履歴が空のときは返さない。
    pub fn from_history(
        model: &Model,
        elem: &ElementData,
        view: &'a HingeView,
        history: &MemberHistory,
    ) -> Option<Self> {
        Self::from_history_at_end(model, elem, view, history, None)
    }

    /// 端指定時はその端の応答に限る。未指定なら従来通り両端の支配値で表示する。
    pub fn from_history_at_end(
        model: &Model,
        elem: &ElementData,
        view: &'a HingeView,
        history: &MemberHistory,
        end: Option<usize>,
    ) -> Option<Self> {
        Self::from_history_at_face(model, elem, view, history, end, None)
    }

    /// 表示する端と可撓端の軸を指定する。独立した集中ばねは強軸に限る。
    pub fn from_history_at_face(
        model: &Model,
        elem: &ElementData,
        view: &'a HingeView,
        history: &MemberHistory,
        end: Option<usize>,
        axis_z: Option<bool>,
    ) -> Option<Self> {
        let last = history.records.last()?;
        let moment = |r: &crate::analysis::MemberStepState, axis_z, end: usize| {
            r.moment_rotation(axis_z, false)[end][1]
        };
        let bend_dir_z = view.model.uses_spring_rotation()
            || axis_z.unwrap_or_else(|| match end {
                Some(end) => moment(last, true, end).abs() >= moment(last, false, end).abs(),
                None => last.bend_axis_z(view.model),
            });
        let (m_theta_i, m_theta_j) = history.m_theta_series(bend_dir_z, view.model);
        Some(Self {
            interaction: match mn_display(view) {
                MnDisplay::Linear => HingeInteraction::Linear {
                    curves: view
                        .mn_linear
                        .as_ref()
                        .expect("線形相関を確認済み")
                        .interaction_curves(41),
                    path: history.n_m_response_path(bend_dir_z, end),
                },
                MnDisplay::Surface => {
                    let surface = view.mn_surface.as_ref().expect("曲面を確認済み");
                    HingeInteraction::Surface {
                        surface,
                        curves: surface.meridians(bend_dir_z),
                        path: history.n_m_response_path(bend_dir_z, end),
                        surface_path: history.mn_surface_path(bend_dir_z, end),
                    }
                }
                MnDisplay::None => HingeInteraction::None,
            },
            history_label: hinge_history_label(elem, model, AnalysisKind::Incremental, view.model),
            bend_dir_z,
            m_theta_i,
            m_theta_j,
        })
    }
}

/// 応答経路には原点を先頭に含める。平面は [M, N]、曲面は [My, Mz, N]（N·mm, N）。
pub enum HingeInteraction<'a> {
    None,
    Linear {
        curves: [Vec<[f64; 2]>; 2],
        path: Vec<[f64; 2]>,
    },
    Surface {
        surface: &'a MnSurface,
        curves: [Vec<[f64; 2]>; 2],
        path: Vec<[f64; 2]>,
        surface_path: Vec<[f64; 3]>,
    },
}
/// ヒンジ詳細で表示する N-M 図の種別。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum MnDisplay {
    /// N-M 図を出さない（その他、または断面未定義で曲面なし）。
    None,
    /// 集中ばねの N-M 線形相関。
    Linear,
    /// N–My–Mz 曲面。
    Surface,
}

/// `HingeView` に対応する N-M 図の種別を返す（純粋関数）。
pub fn mn_display(view: &HingeView) -> MnDisplay {
    match view.model {
        AnalysisHingeModel::ConcentratedSpring if view.mn_linear.is_some() => MnDisplay::Linear,
        AnalysisHingeModel::RcColumnSpring
        | AnalysisHingeModel::SteelCoupledSpring
        | AnalysisHingeModel::Fiber
            if view.mn_surface.is_some() =>
        {
            MnDisplay::Surface
        }
        _ => MnDisplay::None,
    }
}

// 同じ添字の断面が編集・置換されるため、形状も照合する。
pub struct MnCache {
    section_idx: usize,
    shape: SectionShape,
    strength: StrengthParams,
    comparison: MnComparison,
    m_theta: Option<(MThetaKey, MThetaCurves)>,
}

#[derive(Clone, Copy, PartialEq)]
struct MThetaKey {
    axial_force_n: f64,
    lp_mm: f64,
    span_mm: f64,
    bend_dir_z: bool,
}

pub enum MnPlotMode {
    Slice {
        show: [bool; 2],
    },
    Backbone {
        lp_mm: f64,
        span_mm: f64,
        bend_dir_z: bool,
    },
}

/// 降伏曲面と同じ軸力における曲線。単純降伏ばね、マルチファイバーの順。
pub struct MnPlot<'a> {
    pub axial_force_n: f64,
    pub surfaces: [&'a MnSurface; 2],
    pub curves: MnCurves<'a>,
}

pub enum MnCurves<'a> {
    Slice([Vec<[f64; 2]>; 2]),
    Backbone(&'a MThetaCurves),
}

impl MnCache {
    /// 断面を選び直したら塑性化領域長さ \[mm\] を初期化する。配筋不正時は旧曲面を残さない。
    pub fn prepare(
        cache: &mut Option<Self>,
        section_idx: usize,
        shape: &SectionShape,
        strength: StrengthParams,
        lp_mm: &mut f64,
    ) -> Result<(), RebarGeometryError> {
        let same_section = cache
            .as_ref()
            .is_some_and(|c| c.section_idx == section_idx && &c.shape == shape);
        if !same_section {
            *lp_mm = initial_lp_mm(shape);
        } else if cache.as_ref().is_some_and(|c| c.strength == strength) {
            return Ok(());
        }
        *cache = None;
        let comparison = MnComparison::new(shape, &strength, N_ALPHA, N_BETA)?;
        *cache = Some(MnCache {
            section_idx,
            shape: shape.clone(),
            strength,
            comparison,
            m_theta: None,
        });
        Ok(())
    }

    pub fn surfaces(&self) -> [&MnSurface; 2] {
        [&self.comparison.simple, &self.comparison.fiber]
    }

    pub fn plot(&mut self, n_ratio: f64, mode: MnPlotMode) -> MnPlot<'_> {
        let axial_force_n = self.comparison.axial_force_n(n_ratio);
        let curves = match mode {
            MnPlotMode::Slice { show } => MnCurves::Slice([
                if show[0] {
                    self.comparison.simple_slice(axial_force_n, 64)
                } else {
                    Vec::new()
                },
                if show[1] {
                    self.comparison.fiber_slice(axial_force_n, 64)
                } else {
                    Vec::new()
                },
            ]),
            MnPlotMode::Backbone {
                lp_mm,
                span_mm,
                bend_dir_z,
            } => {
                let key = MThetaKey {
                    axial_force_n,
                    lp_mm,
                    span_mm,
                    bend_dir_z,
                };
                if self.m_theta.as_ref().is_none_or(|(saved, _)| *saved != key) {
                    self.m_theta = Some((
                        key,
                        self.comparison
                            .m_theta(axial_force_n, span_mm, lp_mm, bend_dir_z),
                    ));
                }
                MnCurves::Backbone(&self.m_theta.as_ref().expect("骨格を更新済み").1)
            }
        };
        MnPlot {
            axial_force_n,
            surfaces: self.surfaces(),
            curves,
        }
    }

    #[cfg(feature = "test-support")]
    pub fn shape(&self) -> &SectionShape {
        &self.shape
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn 初期パースは鉛直上向きで表示する() {
        let [right, down, _] = orbit_axes(0., 0.);
        assert_eq!(right[2], 0.);
        assert!(down[2] < 0. && right[0] > 0. && right[1] > 0.);
    }

    #[test]
    fn 正の曲げは梁と柱の局所軸に対して引張側へ張り出す() {
        use ForceComponent::*;
        for axis in [[1., 0.], [-1., 0.]] {
            assert_eq!(Mz.screen_normal(axis, [0., -1.]), [0., 1.]);
            assert_eq!(My.screen_normal(axis, [0., 1.]), [0., 1.]);
        }
        let column = [0., -1.];
        assert_eq!(Mz.screen_normal(column, [1., 0.]), [-1., 0.]);
        assert_eq!(My.screen_normal(column, [-1., 0.]), [-1., 0.]);
        for component in [N, Qy, Qz, Mx] {
            assert_eq!(component.screen_normal(column, [1., 0.]), [1., 0.]);
        }
    }

    #[test]
    fn 下向き等分布荷重を受ける両端固定梁は両端で上側に中央で下側に張り出す() {
        let forces = MemberForces {
            at: vec![
                (0., [0., 600., 0., 0., 0., -120_000.]),
                (1., [0., -600., 0., 0., 0., -120_000.]),
            ],
        };
        let mz = ForceComponent::Mz.trace(&forces, ElementKind::Beam, 1200.);
        assert_eq!(mz.samples[0], (0., 120_000.));
        assert_eq!(mz.samples[4], (0.5, -60_000.));
        assert_eq!(mz.samples[8], (1., 120_000.));
    }

    #[test]
    fn 梁の曲げだけを補間し曲げ面に応じて張り出し符号を選ぶ() {
        let forces = MemberForces {
            at: vec![
                (1.0, [0., 0., 0., 0., 40., 60.]),
                (0.0, [0., 0., 0., 0., 20., 10.]),
            ],
        };
        let my = ForceComponent::My.trace(&forces, ElementKind::Beam, 1500.);
        assert!(my.interpolated);
        assert_eq!(my.samples.len(), 9);
        assert_eq!(my.samples[4], (0.5, 30.));
        assert_eq!(my.peak, 40.);
        let mz = ForceComponent::Mz.trace(&forces, ElementKind::Wall, 1500.);
        assert!(!mz.interpolated);
        assert_eq!(mz.samples, [(0., -10.), (1., -60.)]);
        assert_eq!(
            force_peaks(&[(ElemId(0), forces)]),
            [0., 0., 0., 0., 40., 60.]
        );
    }

    #[test]
    fn 比較曲面と同じ軸力で可視のスライスだけを取得する() {
        let mut cache = None;
        let mut lp_mm = 0.;
        MnCache::prepare(
            &mut cache,
            0,
            &SectionShape::SteelRoundBar { dia: 100. },
            StrengthParams::default(),
            &mut lp_mm,
        )
        .unwrap();
        assert_eq!(lp_mm, 50.);
        let mut cache = cache.unwrap();
        let plot = cache.plot(
            0.,
            MnPlotMode::Slice {
                show: [true, false],
            },
        );
        assert_eq!(plot.axial_force_n, 0.);
        let MnCurves::Slice([simple, fiber]) = plot.curves else {
            panic!("スライスを選択")
        };
        assert_eq!(simple.len(), 64);
        assert_eq!(simple[0], [plot.surfaces[0].mp_y, 0.]);
        assert!(fiber.is_empty());
    }
}
