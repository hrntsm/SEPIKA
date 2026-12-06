use crate::common::assemble::{
    add_support_spring_diag, equivalent_nodal_load_or_zero, support_spring_terms,
};
use crate::common::constraint::Reducer;
use crate::common::csc_cache::CscCache;
use crate::common::linear_load::{
    assemble_linear_rhs, element_error, loaded_response, PhysicalLoadLedger,
};
use sepika_core::adjacency::NodeAdjacency;
use sepika_core::dof::DofMap;
use sepika_core::face_distance::{girder_column_faces, GirderColumnFace};
use sepika_core::ids::{ElemId, LoadCaseId, StoryId};
use sepika_core::model::{
    ElementData, ElementKind, FrameSectionUse, LoadCase, LoadCaseKind, MemberLoad, MemberLoadKind,
    Model,
};
use sepika_element::behavior::{Ctx, ElementBehavior};
use sepika_element::factory::build_behavior_with_axial_factor;
use sepika_element::frame::beam::MemberForces;
use sepika_element::frame::member_load::LoadedFrameSection;
use sepika_math::solver::{make_solver, LinearSolver, SolveError, SolverBackend};
use sepika_math::sparse::{assemble_csc, Triplet};
use std::collections::HashMap;

/// 長期軸力無効化（一貫構造計算プログラムの実務慣行）で断面積に乗じる縮小係数。
const AXIAL_DISABLE_FACTOR: f64 = 1.0e-6;

/// 部材が柱用途かどうかを断面用途で判定する。
fn is_column(elem: &ElementData, model: &Model) -> bool {
    matches!(elem.kind, ElementKind::Beam)
        && elem
            .section
            .and_then(|id| model.sections.get(id.index()))
            .and_then(|section| section.frame_use)
            == Some(FrameSectionUse::Column)
}

/// 長期応力解析で軸力を負担させない部材（対象: ブレース／柱）かどうかを、
/// `Model::stress_cfg` の指定に基づいて判定する。
fn is_axial_disabled_target(
    elem: &ElementData,
    model: &Model,
    cfg: &sepika_core::model::StressAnalysisCfg,
) -> bool {
    match elem.kind {
        ElementKind::Brace { .. } => cfg.no_long_axial_brace,
        ElementKind::Beam => cfg.no_long_axial_column && is_column(elem, model),
        _ => false,
    }
}

pub(crate) fn uses_long_axial_stiffness(model: &Model, kind: LoadCaseKind) -> bool {
    kind.is_long_term()
        && model
            .elements
            .iter()
            .any(|elem| is_axial_disabled_target(elem, model, &model.stress_cfg))
}

fn long_axial_factor(model: &Model, elem: &ElementData, apply_long_axial_settings: bool) -> f64 {
    if apply_long_axial_settings && is_axial_disabled_target(elem, model, &model.stress_cfg) {
        AXIAL_DISABLE_FACTOR
    } else {
        1.0
    }
}

pub(crate) struct StaticStiffness {
    pub(crate) solver: Box<dyn LinearSolver>,
    behaviors: Vec<crate::statics::BehaviorEntry>,
}

impl StaticStiffness {
    pub(crate) fn build(
        model: &Model,
        dofmap: &DofMap,
        reducer: &Reducer,
        apply_long_axial_settings: bool,
    ) -> Result<Self, SolveError> {
        let mut behaviors = Vec::with_capacity(model.elements.len());
        let mut triplets = Vec::new();
        for elem in &model.elements {
            let factor = long_axial_factor(model, elem, apply_long_axial_settings);
            let behavior = build_behavior_with_axial_factor(elem, model, factor);
            let gdofs = behavior.global_dofs(dofmap);
            triplets.extend(
                behavior
                    .tangent_stiffness(&Ctx { model })
                    .to_triplets(&gdofs),
            );
            behaviors.push((elem.id, behavior, gdofs));
        }
        add_support_spring_diag(model, dofmap, &mut triplets);
        let k_free = assemble_csc(dofmap.n_active(), triplets);
        let mut solver = make_solver(SolverBackend::DirectSparseCholesky);
        if reducer.n_indep > 0 {
            solver
                .factorize(&reducer.reduce_k(&k_free))
                .map_err(|error| match error {
                    SolveError::NotPositiveDefinite => SolveError::InvalidInput(
                        crate::statics::analysis::precheck::singular_diagnosis(model),
                    ),
                    other => other,
                })?;
        }
        Ok(Self { solver, behaviors })
    }
}

/// 線形弾性の剛床応答から求めた層剛性。
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct RigidFloorStoryRigidity {
    /// 純ねじり時の面内変位がゼロとなる位置 [mm]。
    pub center_xy_mm: [f64; 2],
    /// 純ねじり荷重を回転角で除したねじり剛性 [N·mm/rad]。
    pub torsional_stiffness_nmm: f64,
    /// 剛心での並進剛性行列の成分 [Kxx, Kxy, Kyy] [N/mm]。
    pub translational_stiffness_n_per_mm: [f64; 3],
}

pub type StoryRigidityEvaluation = (StoryId, Result<Option<RigidFloorStoryRigidity>, String>);

pub type StoryElementForces = (StoryId, Result<Vec<(ElemId, [f64; 2])>, String>);

/// 荷重成分別の断面力と、線材の接続節点における i/j 端の全体 Z 方向の端力 [N]。
pub struct StaticLoadComponent {
    pub response: StaticOnce,
    pub end_vertical_forces: Vec<(ElemId, [f64; 2])>,
}

/// 荷重組合せと、同じ剛性での成分応答。筋かいは合成荷重で無効と判定した要素。
pub struct ShortTermComponentSolution {
    pub total: StaticOnce,
    pub components: Vec<StaticLoadComponent>,
    pub inactive_braces: Vec<ElemId>,
}

/// 指定した符号の一次地震応答。筋かいはその荷重で無効と判定した要素。
pub struct SignedAiStorySolution {
    pub response: StaticOnce,
    pub cuts: Vec<StoryElementForces>,
    pub inactive_braces: Vec<ElemId>,
}

pub(crate) enum StaticSolveExtras<'a> {
    None,
    StoryCuts(
        usize,
        &'a mut Vec<StoryElementForces>,
        &'a mut Vec<ElemId>,
        bool,
    ),
    Components(
        &'a [LoadCase],
        &'a mut Vec<StaticLoadComponent>,
        &'a mut Vec<ElemId>,
    ),
}

/// 同じ EX/EY を剛床回転拘束で解き直した層の応答。
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct ParallelSeismicResponse {
    /// 上端階 ID と加力方向の層間変位 [mm]。上端変位から下端変位を引いた符号付きの値。
    pub story_drifts: Vec<(StoryId, f64)>,
    /// 上端階 ID と層下端を横切る要素の上側節点力 [N]（正方向は全体 X・Y 軸と同じ）。
    pub story_element_forces: Vec<StoryElementForces>,
}

#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct StaticOnce {
    /// 性能曲線と同じ物理節点力・支持反力による全層せん断 `[N]`。要素種別によらず X/Y 順。
    pub story_shears: Option<[Vec<f64>; 2]>,
    /// 地震静的と同じ弾性系の層剛性。同定対象外の従来評価は Ok(None)、保留は Err。
    #[serde(default)]
    pub story_rigidity: Vec<StoryRigidityEvaluation>,
    /// 標準 EX/EY の層・方向別耐力壁負担割合。
    #[serde(default)]
    pub wall_shares: Vec<StoryWallShare>,
    /// 標準 EX/EY の剛床回転を拘束した別解析。対象外の理由は Err。
    #[serde(default)]
    pub parallel_seismic: Option<Result<ParallelSeismicResponse, String>>,
    pub disp: Vec<[f64; 6]>,
    pub member_forces: Vec<(sepika_core::ids::ElemId, MemberForces)>,
    /// 通常柱のi/j各端直内側で、端側から部材内部に作用する全体水平力 [N]（X/Y順）。
    /// 対象の応答がない場合は空。算定不能な柱は理由付きエラーを保持する。
    #[serde(default)]
    pub column_end_horizontal_forces: Vec<(ElemId, ColumnEndHorizontalForces)>,
    /// 柱のi/j各端直内側の材軸力 [N]（圧縮が正）。算定不能な柱は理由付きエラーを保持する。
    #[serde(default)]
    pub column_end_axial_forces: Vec<(ElemId, ColumnEndAxialForces)>,
    /// 全体 X・Y 軸まわりの仕口パネルせん断モーメント `[MSX, MSY]` [N·mm] を節点ごとに保持する。
    /// パネルをモデル化していない場合は空。
    #[serde(default)]
    pub panel_moments: Vec<(sepika_core::ids::NodeId, [f64; 2])>,
    /// 大梁の実柱面の断面力。大梁IDごとにi/j順。幾何を決められない端は理由付きエラー。
    /// 対象の大梁がない場合とケース応答を持たない空の組合せでは空。
    #[serde(default)]
    pub girder_column_face_forces: Vec<(ElemId, GirderColumnFaceEnds)>,
    /// S造仕口パネルの上下フランジ位置で回収した、荷重込みの柱材軸力。
    pub steel_panel_column_face_forces: Vec<SteelPanelColumnFaceForce>,
    /// 通常RC柱検定の大梁面の断面力。該当柱のみ、i/j端順。
    #[serde(default)]
    pub rc_column_face_forces: Vec<(ElemId, RcColumnFaceEnds)>,
}

impl StaticOnce {
    pub(super) fn empty() -> Self {
        Self {
            story_shears: None,
            story_rigidity: Vec::new(),
            wall_shares: Vec::new(),
            parallel_seismic: None,
            disp: Vec::new(),
            member_forces: Vec::new(),
            column_end_horizontal_forces: Vec::new(),
            column_end_axial_forces: Vec::new(),
            panel_moments: Vec::new(),
            girder_column_face_forces: Vec::new(),
            rc_column_face_forces: Vec::new(),
            steel_panel_column_face_forces: Vec::new(),
        }
    }
}

mod rc_column_faces;
mod wall_shares;
pub use rc_column_faces::{
    superpose_rc_column_faces, RcColumnFaceEnds, RcColumnFaceForce, RcColumnSectionForces,
};
pub use wall_shares::{StoryWallShare, WallShare};
mod steel_panel_faces;
pub use steel_panel_faces::SteelPanelColumnFaceForce;

#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct GirderColumnFaceForces {
    pub face: GirderColumnFace,
    /// 梁局所系の `[N, Qy, Qz, Mx, My, Mz]` `[N, N·mm]`。算定不能時は理由付きエラー。
    pub forces: Result<[f64; 6], String>,
    /// 部材途中の実柱面における反対側の断面力。実材軸端には存在しない。
    pub opposite: Option<Result<[f64; 6], String>>,
}

pub type ColumnEndHorizontalForces = Result<[[f64; 2]; 2], String>;
pub type ColumnEndAxialForces = Result<[f64; 2], String>;

pub type GirderColumnFaceEnds = [Result<GirderColumnFaceForces, String>; 2];

/// 同じモデルのケース応答を係数倍して足し合わせる。部材・評価断面の順序は一致していること。
/// 引張専用反復を含む応答和は、合成荷重の active-set 解を保証しない。項が空なら空の結果を返す。
/// 係数または合成結果が非有限の場合は入力エラーを返す。
pub fn superpose_static(terms: &[(&StaticOnce, f64)]) -> Result<StaticOnce, SolveError> {
    let Some((first, _)) = terms.first() else {
        return Ok(StaticOnce::empty());
    };
    let mut disp = vec![[0.0; 6]; first.disp.len()];
    let mut member_forces: Vec<(ElemId, MemberForces)> = first
        .member_forces
        .iter()
        .map(|(id, mf)| {
            (
                *id,
                MemberForces {
                    at: mf.at.iter().map(|(xi, _)| (*xi, [0.0; 6])).collect(),
                },
            )
        })
        .collect();
    let mut panel_moments: Vec<(sepika_core::ids::NodeId, [f64; 2])> = first
        .panel_moments
        .iter()
        .map(|(node, _)| (*node, [0.0; 2]))
        .collect();
    let mut story_shears = first
        .story_shears
        .as_ref()
        .map(|values| values.each_ref().map(|axis| vec![0.0; axis.len()]));

    for (res, factor) in terms {
        if !factor.is_finite() {
            return Err(SolveError::InvalidInput("応答の係数が非有限です".into()));
        }
        // 係数ゼロの早期終了より先に、層せん断力の未算定を合成結果へ伝える必要がある。
        if let Some(sum) = &mut story_shears {
            match &res.story_shears {
                Some(values) if sum.each_ref().map(Vec::len) == values.each_ref().map(Vec::len) => {
                    if *factor != 0.0 {
                        for (out, current) in sum.iter_mut().zip(values) {
                            add_scaled_components(out, current, *factor);
                        }
                    }
                }
                _ => story_shears = None,
            }
        }
        if *factor == 0.0 {
            continue;
        }
        for (dst, src) in disp.iter_mut().zip(res.disp.iter()) {
            add_scaled_components(dst, src, *factor);
        }
        for ((_, dst), (_, src)) in member_forces.iter_mut().zip(res.member_forces.iter()) {
            for ((_, d6), (_, s6)) in dst.at.iter_mut().zip(src.at.iter()) {
                add_scaled_components(d6, s6, *factor);
            }
        }
        for ((_, dst), (_, src)) in panel_moments.iter_mut().zip(res.panel_moments.iter()) {
            add_scaled_components(dst, src, *factor);
        }
    }
    let result = StaticOnce {
        story_shears,
        story_rigidity: Vec::new(),
        wall_shares: Vec::new(),
        parallel_seismic: None,
        disp,
        member_forces,
        panel_moments,
        girder_column_face_forces: superpose_girder_column_faces(terms)?,
        rc_column_face_forces: superpose_rc_column_faces(terms),
        steel_panel_column_face_forces: steel_panel_faces::superpose(terms)?,
        column_end_horizontal_forces: superpose_column_end_forces(
            terms,
            |res| &res.column_end_horizontal_forces,
            |ends| ends.as_flattened_mut(),
            "水平力",
        ),
        column_end_axial_forces: superpose_column_end_forces(
            terms,
            |res| &res.column_end_axial_forces,
            |ends| ends,
            "軸力",
        ),
    };
    if let Some((id, _)) = result.member_forces.iter().find(|(_, forces)| {
        forces.at.iter().any(|(position, values)| {
            !position.is_finite() || values.iter().any(|v| !v.is_finite())
        })
    }) {
        return Err(SolveError::InvalidInput(format!(
            "部材 {} の合成内力または評価位置が非有限です",
            id.0
        )));
    }
    if let Some((node, _)) = result
        .panel_moments
        .iter()
        .find(|(_, moments)| moments.iter().any(|v| !v.is_finite()))
    {
        return Err(SolveError::InvalidInput(format!(
            "節点 {} の仕口パネルの合成内力が非有限です",
            node.0
        )));
    }
    if result.disp.iter().flatten().any(|v| !v.is_finite()) {
        return Err(SolveError::InvalidInput("合成変位が非有限です".into()));
    }
    if result
        .story_shears
        .iter()
        .flatten()
        .flatten()
        .any(|v| !v.is_finite())
    {
        return Err(SolveError::InvalidInput(
            "合成層せん断力が非有限です".into(),
        ));
    }
    Ok(result)
}

fn add_scaled_components(sum: &mut [f64], values: &[f64], factor: f64) {
    for (out, value) in sum.iter_mut().zip(values) {
        *out += factor * value;
    }
}

type ColumnEndResponses<T> = [(ElemId, Result<T, String>)];

fn superpose_column_end_forces<T: Copy + Default>(
    terms: &[(&StaticOnce, f64)],
    responses: fn(&StaticOnce) -> &ColumnEndResponses<T>,
    components: fn(&mut T) -> &mut [f64],
    quantity: &str,
) -> Vec<(ElemId, Result<T, String>)> {
    let cases = terms.iter().filter(|(_, factor)| *factor != 0.0);
    let Some((first, _)) = cases.clone().next().or_else(|| terms.first()) else {
        return Vec::new();
    };
    let mut sums: Vec<_> = responses(first)
        .iter()
        .map(|(id, _)| (*id, Ok(T::default())))
        .collect();
    for (res, factor) in cases {
        let current: HashMap<_, _> = responses(res)
            .iter()
            .map(|(id, force)| (*id, force))
            .collect();
        for (id, sum) in &mut sums {
            if let Ok(values) = sum {
                match current.get(id).copied() {
                    Some(Ok(ends)) => {
                        let mut ends = *ends;
                        add_scaled_components(components(values), components(&mut ends), *factor);
                    }
                    Some(Err(reason)) => *sum = Err(reason.clone()),
                    None => *sum = Err(format!("合成対象ケースの柱端{quantity}がありません")),
                }
            }
        }
    }
    for (_, sum) in &mut sums {
        if sum
            .as_mut()
            .is_ok_and(|ends| components(ends).iter().any(|value| !value.is_finite()))
        {
            *sum = Err(format!("合成した柱端{quantity}が非有限です"));
        }
    }
    sums
}

/// 同じ解析条件の符号付き実柱面断面力を係数付きで合成する。
pub fn superpose_girder_column_faces(
    terms: &[(&StaticOnce, f64)],
) -> Result<Vec<(ElemId, GirderColumnFaceEnds)>, SolveError> {
    let nonzero = || terms.iter().filter(|(_, factor)| *factor != 0.0);
    let base = nonzero().next().or_else(|| {
        terms
            .iter()
            .find(|(res, _)| !res.girder_column_face_forces.is_empty())
    });
    let mut sum = base.map_or_else(Vec::new, |(res, _)| res.girder_column_face_forces.clone());
    for face in sum
        .iter_mut()
        .flat_map(|(_, ends)| ends.iter_mut().flatten())
    {
        face.forces = Ok([0.0; 6]);
        face.opposite = None;
    }
    for (res, factor) in nonzero() {
        if sum.len() != res.girder_column_face_forces.len() {
            return Err(SolveError::InvalidInput(
                "合成する結果間で実柱面の大梁数が一致しません".into(),
            ));
        }
        for ((id, dest), (source_id, source)) in sum.iter_mut().zip(&res.girder_column_face_forces)
        {
            if id != source_id {
                return Err(SolveError::InvalidInput(format!(
                    "合成する結果間で実柱面の大梁IDが一致しません（{}と{}）",
                    id.0, source_id.0
                )));
            }
            for (side, (dest, source)) in dest.iter_mut().zip(source).enumerate() {
                let Ok(dest_face) = dest else { continue };
                let source_face = match source {
                    Ok(source_face) if dest_face.face == source_face.face => source_face,
                    Ok(_) => {
                        *dest = Err(column_face_reason(
                            *id,
                            side,
                            "合成する結果間で評価位置または支持柱が一致しません",
                        ));
                        continue;
                    }
                    Err(reason) => {
                        *dest = Err(reason.clone());
                        continue;
                    }
                };
                let accumulate =
                    |dest: &mut Result<[f64; 6], String>, source: &Result<[f64; 6], String>| {
                        if let Ok(values) = dest {
                            *dest = source.as_ref().map_err(Clone::clone).and_then(|current| {
                                let next = std::array::from_fn(|d| values[d] + factor * current[d]);
                                if next.iter().all(|value| value.is_finite()) {
                                    Ok(next)
                                } else {
                                    Err(column_face_reason(*id, side, "合成した断面力が非有限です"))
                                }
                            });
                        }
                    };
                if dest_face.opposite.is_some() || source_face.opposite.is_some() {
                    let opposite = dest_face
                        .opposite
                        .get_or_insert_with(|| dest_face.forces.clone());
                    accumulate(
                        opposite,
                        source_face.opposite.as_ref().unwrap_or(&source_face.forces),
                    );
                }
                accumulate(&mut dest_face.forces, &source_face.forces);
            }
        }
    }
    Ok(sum)
}

fn column_face_reason(id: ElemId, side: usize, reason: &str) -> String {
    format!("大梁 ID {} {}端の実柱面: {reason}", id.0, ["i", "j"][side])
}

fn recover_girder_column_faces(
    model: &Model,
    elem: &ElementData,
    adjacency: &NodeAdjacency,
    section: Option<&LoadedFrameSection>,
    results: &mut Vec<(ElemId, GirderColumnFaceEnds)>,
) {
    if let Some([i, j]) = girder_column_faces(model, elem, adjacency) {
        results.push((
            elem.id,
            [(0, i), (1, j)].map(|(side, face)| {
                face.map(|face| {
                    let cut_at = |right| {
                        section
                            .ok_or_else(|| "要素に荷重込みの断面力回収がありません".to_owned())
                            .and_then(|section| {
                                section.at_girder_check_end_mm(
                                    face.position_mm,
                                    face.length_mm,
                                    right,
                                )
                            })
                            .map_err(|reason| column_face_reason(elem.id, side, &reason))
                    };
                    let forces = cut_at(side == 0);
                    let opposite = (0.0 < face.position_mm
                        && face.position_mm < face.length_mm
                        && section.is_some_and(|s| s.has_point_load_at(face.position_mm)))
                    .then(|| cut_at(side != 0));
                    GirderColumnFaceForces {
                        face,
                        forces,
                        opposite,
                    }
                })
            }),
        ));
    }
}

/// 不存在の荷重ケース ID は、拘束状態・解析経路に関係なく ID を含む `SolveError::InvalidInput` を返す。
/// 全ケースの不正な部材荷重方向は、強度・拘束状態によらず `SolveError::InvalidInput` を返す。
/// 壁属性の参照先が不正なら、部材番号を含む `SolveError::InvalidInput` を返す。
pub fn linear_static_once(model: &Model, lc: LoadCaseId) -> Result<StaticOnce, SolveError> {
    model
        .validate_load_case_ids()
        .map_err(SolveError::InvalidInput)?;
    model
        .validate_wall_attr_refs()
        .map_err(|e| SolveError::InvalidInput(e.to_string()))?;
    sepika_core::panel_zone::validate_panel_connection_offsets(model)
        .map_err(SolveError::InvalidInput)?;
    for panel in model
        .elements
        .iter()
        .filter(|e| e.kind == ElementKind::PanelZone)
    {
        if let Some(node) = panel.nodes.first() {
            sepika_core::panel_zone::resolve_explicit_panel_joint(model, *node, &model.elements)
                .map_err(|reason| SolveError::InvalidInput(reason.to_string()))?;
        }
    }
    sepika_element::factory::ensure_wall_side_column_analysis(model, None, "線形解析", None)
        .map_err(SolveError::InvalidInput)?;
    model
        .validate_member_load_directions()
        .map_err(SolveError::InvalidInput)?;
    model
        .validate_frame_node_counts()
        .map_err(|e| SolveError::InvalidInput(e.to_string()))?;
    model
        .validate_section_properties()
        .map_err(|e| SolveError::InvalidInput(e.to_string()))?;
    model
        .validate_rc_section_usage()
        .map_err(|e| SolveError::InvalidInput(e.to_string()))?;
    model
        .validate_secondary_section_usage()
        .map_err(|e| SolveError::InvalidInput(e.to_string()))?;
    let load_case = model
        .load_cases
        .iter()
        .find(|c| c.id == lc)
        .ok_or_else(|| SolveError::InvalidInput(format!("荷重ケース {} が存在しません", lc.0)))?;
    for elem in model.elements.iter().filter(|elem| {
        elem.kind.is_primary_frame_support() || matches!(elem.kind, ElementKind::Brace { .. })
    }) {
        model
            .validate_element_section_usage(elem)
            .map_err(|e| SolveError::InvalidInput(e.to_string()))?;
        if let Some(reason) = sepika_element::factory::elastic_stiffness_input_issue(elem, model) {
            return Err(SolveError::InvalidInput(reason));
        }
    }
    sepika_math::parallelism::apply_to_faer();
    let dofmap = DofMap::build(model);
    let reducer = Reducer::build(model, &dofmap);
    solve_static_case(
        model,
        &dofmap,
        &reducer,
        load_case,
        None,
        TENSION_ONLY_MAX_ITER,
        StaticSolveExtras::None,
    )
}

pub(crate) fn solve_static_case(
    model: &Model,
    dofmap: &DofMap,
    reducer: &Reducer,
    load_case: &LoadCase,
    fixed: Option<&StaticStiffness>,
    max_iter: usize,
    extras: StaticSolveExtras<'_>,
) -> Result<StaticOnce, SolveError> {
    load_case
        .validate_standard_seismic_loads()
        .map_err(SolveError::InvalidInput)?;
    if sepika_core::model::standard_seismic_case_axis(&load_case.name).is_some() {
        crate::statics::analysis::validate_standard_seismic_diaphragms(model)?;
    }
    let physical = PhysicalLoadLedger::new(model, load_case)?;
    if reducer.n_indep > 0
        && model.stress_cfg.tension_only_iteration
        && has_tension_only_brace(model)
    {
        return solve_tension_only_iterative(model, dofmap, reducer, &physical, max_iter, extras);
    }
    let owned;
    let stiffness = match fixed {
        Some(fixed) => fixed,
        None => {
            owned = StaticStiffness::build(
                model,
                dofmap,
                reducer,
                physical.source.kind.is_long_term(),
            )?;
            &owned
        }
    };
    let entries: Vec<_> = stiffness
        .behaviors
        .iter()
        .map(|(id, behavior, gdofs)| (*id, behavior.as_ref(), gdofs.as_slice()))
        .collect();
    let rhs = assemble_linear_rhs(model, dofmap, &physical, &entries)?;
    let u_free = if reducer.n_indep == 0 {
        vec![0.0; dofmap.n_active()]
    } else {
        reducer.expand_u(&stiffness.solver.solve(&reducer.reduce_f(&rhs))?)
    };
    let cuts = match extras {
        StaticSolveExtras::StoryCuts(axis, cuts, _, _) => Some((axis, cuts)),
        StaticSolveExtras::Components(cases, results, _) => {
            solve_static_components(
                model,
                dofmap,
                reducer,
                stiffness.solver.as_ref(),
                &entries,
                cases,
                results,
            )?;
            None
        }
        StaticSolveExtras::None => None,
    };
    recover_static(model, dofmap, &u_free, &physical, &entries, cuts, None)
        .map(|(result, _)| result)
}

fn solve_static_components(
    model: &Model,
    dofmap: &DofMap,
    reducer: &Reducer,
    solver: &dyn LinearSolver,
    entries: &[(ElemId, &dyn ElementBehavior, &[usize])],
    cases: &[LoadCase],
    results: &mut Vec<StaticLoadComponent>,
) -> Result<(), SolveError> {
    for case in cases {
        let physical = PhysicalLoadLedger::new(model, case)?;
        let rhs = assemble_linear_rhs(model, dofmap, &physical, entries)?;
        let u_free = if reducer.n_indep == 0 {
            vec![0.0; dofmap.n_active()]
        } else {
            reducer.expand_u(&solver.solve(&reducer.reduce_f(&rhs))?)
        };
        let mut end_vertical_forces = Vec::new();
        let (response, _) = recover_static(
            model,
            dofmap,
            &u_free,
            &physical,
            entries,
            None,
            Some(&mut end_vertical_forces),
        )?;
        results.push(StaticLoadComponent {
            response,
            end_vertical_forces,
        });
    }
    Ok(())
}

/// 引張専用ブレースの active-set 反復の最大回数。
pub(crate) const TENSION_ONLY_MAX_ITER: usize = 50;

/// モデルに引張専用ブレース（`ElementKind::Brace { tension_only: true }`）が
/// 少なくとも1本存在するか。
pub(crate) fn has_tension_only_brace(model: &Model) -> bool {
    model
        .elements
        .iter()
        .any(|e| matches!(e.kind, ElementKind::Brace { tension_only: true }))
}

/// active-set 反復で追跡する引張専用ブレース1本の情報。
struct ToBrace {
    /// `model.elements` 内の要素 index。
    elem: usize,
    /// i 端・j 端の節点 index。
    ni: usize,
    nj: usize,
    /// 部材軸単位ベクトル（i→j）。軸伸び δ = t·(u_j − u_i) の判定に用いる。
    t: [f64; 3],
}

/// ケースの長期係数を採用して引張専用反復を行う。
/// active 集合が不変なら採用剛性で内力を回復し、上限到達は `NonConvergence` を返す。
fn solve_tension_only_iterative(
    model: &Model,
    dofmap: &DofMap,
    reducer: &Reducer,
    physical: &PhysicalLoadLedger<'_>,
    max_iter: usize,
    extras: StaticSolveExtras<'_>,
) -> Result<StaticOnce, SolveError> {
    let load_case = physical.source;
    let mut braces: Vec<ToBrace> = Vec::new();
    for (i, e) in model.elements.iter().enumerate() {
        if !matches!(e.kind, ElementKind::Brace { tension_only: true }) || e.nodes.len() < 2 {
            continue;
        }
        let (ni, nj) = (e.nodes[0].index(), e.nodes[1].index());
        let (Some(n0), Some(n1)) = (model.nodes.get(ni), model.nodes.get(nj)) else {
            continue;
        };
        let [p_i, p_j] = model
            .primary_frame_axis_ends(e)
            .map_err(SolveError::InvalidInput)?
            .unwrap_or([n0.coord, n1.coord]);
        let d = sepika_core::geom::vec3::sub(p_j, p_i);
        let l = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
        if l < 1e-12 {
            continue;
        }
        braces.push(ToBrace {
            elem: i,
            ni,
            nj,
            t: [d[0] / l, d[1] / l, d[2] / l],
        });
    }

    let n_active = dofmap.n_active();
    let require_stable_without_inactive_braces = matches!(
        extras,
        StaticSolveExtras::StoryCuts(_, _, _, true) | StaticSolveExtras::Components(..)
    );
    let slack_stiffness_factor = if require_stable_without_inactive_braces {
        0.0
    } else {
        AXIAL_DISABLE_FACTOR
    };
    let assembly = BraceIterAssembly::build(
        model,
        dofmap,
        &braces,
        load_case.kind,
        slack_stiffness_factor,
    );
    let mut k_free_cache = CscCache::new();
    let mut k_red_cache = CscCache::new();
    let mut solver = make_solver(SolverBackend::DirectSparseCholesky);

    let mut active = vec![true; braces.len()];

    for _ in 0..max_iter {
        let active_used = active.clone();
        let entries: Vec<_> = assembly
            .gdofs
            .iter()
            .enumerate()
            .map(|(i, gdofs)| {
                (
                    model.elements[i].id,
                    assembly.behavior_for(i, &active_used),
                    gdofs.as_slice(),
                )
            })
            .collect();
        let f_red = reducer.reduce_f(&assemble_linear_rhs(model, dofmap, physical, &entries)?);
        let triplets = assembly.triplets(&active_used);
        let k_free = k_free_cache.assemble(n_active, &triplets);
        let k_red = reducer.reduce_k_cached(&k_free, &mut k_red_cache);

        solver.factorize(&k_red).map_err(|error| match error {
            SolveError::NotPositiveDefinite => SolveError::InvalidInput(
                crate::statics::analysis::precheck::singular_diagnosis(model),
            ),
            other => other,
        })?;
        let u_indep = solver.solve(&f_red)?;
        let u_free = reducer.expand_u(&u_indep);

        let new_active: Vec<bool> = braces
            .iter()
            .map(|b| {
                let du = |ni: usize, d: usize| -> f64 {
                    let g = ni * sepika_core::dof::DOF_PER_NODE + d;
                    dofmap.active(g).map(|a| u_free[a as usize]).unwrap_or(0.0)
                };
                let physical = |node, side| {
                    let translation = [du(node, 0), du(node, 1), du(node, 2)];
                    let rotation = [du(node, 3), du(node, 4), du(node, 5)];
                    sepika_core::geom::vec3::add(
                        translation,
                        sepika_core::geom::vec3::cross(
                            rotation,
                            model.elements[b.elem].end_offsets_mm[side],
                        ),
                    )
                };
                let delta = sepika_core::geom::vec3::sub(physical(b.nj, 1), physical(b.ni, 0));
                sepika_core::geom::vec3::dot(b.t, delta) >= 0.0
            })
            .collect();

        if new_active == active_used {
            if require_stable_without_inactive_braces {
                for (brace, &active) in braces.iter().zip(&active_used) {
                    let elem = model.elements[brace.elem].id;
                    let mut loads =
                        physical
                            .member_loads(elem)
                            .iter()
                            .filter(|load| match load.kind {
                                MemberLoadKind::Point { p, .. } => p != 0.0,
                                MemberLoadKind::Distributed { w1, w2, .. } => {
                                    w1 != 0.0 || w2 != 0.0
                                }
                            });
                    if !active {
                        if loads.next().is_some() {
                            return Err(element_error(
                                elem,
                                "無効な引張専用筋かいに作用する部材荷重の伝達は別途照査してください",
                            ));
                        }
                    } else if loads.any(|load| {
                        use sepika_core::geom::vec3::{dot, norm};
                        dot(brace.t, load.dir).abs() > 1e-12 * norm(load.dir)
                    }) {
                        return Err(element_error(
                            elem,
                            "引張専用筋かいに軸方向の部材荷重があり、材内の圧縮の有無は別途照査してください",
                        ));
                    }
                }
            }
            let inactive = |out: &mut Vec<ElemId>| {
                out.extend(
                    braces
                        .iter()
                        .zip(&active_used)
                        .filter_map(|(brace, &active)| {
                            (!active).then_some(model.elements[brace.elem].id)
                        }),
                );
            };
            let cuts = match extras {
                StaticSolveExtras::StoryCuts(axis, cuts, inactive_braces, _) => {
                    inactive(inactive_braces);
                    Some((axis, cuts))
                }
                StaticSolveExtras::Components(cases, results, inactive_braces) => {
                    inactive(inactive_braces);
                    solve_static_components(
                        model,
                        dofmap,
                        reducer,
                        solver.as_ref(),
                        &entries,
                        cases,
                        results,
                    )?;
                    None
                }
                StaticSolveExtras::None => None,
            };
            return recover_static(model, dofmap, &u_free, physical, &entries, cuts, None)
                .map(|(result, _)| result);
        }
        active = new_active;
    }
    Err(SolveError::NonConvergence(format!(
        "荷重ケース「{}」(ID {}) の引張専用反復が上限 {} 回で収束しません",
        load_case.name, load_case.id.0, max_iter
    )))
}

/// active-set 反復1回分の要素アセンブリ情報。反復間で不変な
/// （global_dofs・局所剛性行列・内力回収用 behavior）を1回だけ計算して保持し、
/// 各反復では「引張専用ブレースの active/disabled のどちらの局所剛性を使うか」を
/// 選択して triplet 化するだけにする。
struct BraceIterAssembly {
    /// 要素ごとの global_dofs（active-set に依らず不変）。
    gdofs: Vec<smallvec::SmallVec<[usize; 24]>>,
    /// 要素ごとの「有効時」局所剛性行列（ケースの長期係数を採用）。
    k_active: Vec<sepika_element::behavior::LocalMat>,
    /// 引張専用ブレースだけが無効時の局所剛性行列を持つ。
    k_disabled: Vec<Option<sepika_element::behavior::LocalMat>>,
    /// 内力回収用の behavior（有効時）。
    behavior_active: Vec<Box<dyn ElementBehavior>>,
    /// 引張専用ブレース要素のみ Some：内力回収用の behavior（無効化時）。
    behavior_disabled: Vec<Option<Box<dyn ElementBehavior>>>,
    /// 要素 index → `braces` 配列上のインデックス（引張専用ブレースのみ）。
    brace_of_elem: HashMap<usize, usize>,
    /// 支点ばねの対角項（ブレースの有効/無効に依存せず不変）。
    spring_terms: Vec<(usize, f64)>,
}

impl BraceIterAssembly {
    /// `dofmap` は元モデル（`model`）から構築したもの。
    fn build(
        model: &Model,
        dofmap: &DofMap,
        braces: &[ToBrace],
        kind: LoadCaseKind,
        slack_stiffness_factor: f64,
    ) -> Self {
        let brace_of_elem: HashMap<usize, usize> = braces
            .iter()
            .enumerate()
            .map(|(k, b)| (b.elem, k))
            .collect();

        let n_elem = model.elements.len();
        let mut gdofs = Vec::with_capacity(n_elem);
        let mut k_active = Vec::with_capacity(n_elem);
        let mut k_disabled = Vec::with_capacity(n_elem);
        let mut behavior_active = Vec::with_capacity(n_elem);
        let mut behavior_disabled = Vec::with_capacity(n_elem);

        for (i, elem) in model.elements.iter().enumerate() {
            let factor = long_axial_factor(model, elem, kind.is_long_term());
            let b_active = build_behavior_with_axial_factor(elem, model, factor);
            let g = b_active.global_dofs(dofmap);
            let k = b_active.tangent_stiffness(&Ctx { model });

            if brace_of_elem.contains_key(&i) {
                let b_disabled =
                    build_behavior_with_axial_factor(elem, model, factor * slack_stiffness_factor);
                let kd = b_disabled.tangent_stiffness(&Ctx { model });
                k_disabled.push(Some(kd));
                behavior_disabled.push(Some(b_disabled));
            } else {
                k_disabled.push(None);
                behavior_disabled.push(None);
            }
            gdofs.push(g);
            k_active.push(k);
            behavior_active.push(b_active);
        }

        let spring_terms = support_spring_terms(model, dofmap);

        Self {
            gdofs,
            k_active,
            k_disabled,
            behavior_active,
            behavior_disabled,
            brace_of_elem,
            spring_terms,
        }
    }

    /// 要素 index の、現在の `active` 集合における局所剛性行列を返す。
    fn k_local_for(&self, i: usize, active: &[bool]) -> &sepika_element::behavior::LocalMat {
        match self.brace_of_elem.get(&i) {
            Some(&bidx) if !active[bidx] => self.k_disabled[i]
                .as_ref()
                .expect("引張専用ブレース要素は k_disabled を必ず持つ"),
            _ => &self.k_active[i],
        }
    }

    /// 要素 index の、現在の `active` 集合における内力回収用 behavior を返す。
    fn behavior_for(&self, i: usize, active: &[bool]) -> &dyn ElementBehavior {
        match self.brace_of_elem.get(&i) {
            Some(&bidx) if !active[bidx] => self.behavior_disabled[i]
                .as_deref()
                .expect("引張専用ブレース要素は behavior_disabled を必ず持つ"),
            _ => self.behavior_active[i].as_ref(),
        }
    }

    /// 現在の `active` 集合に基づき全体剛性 K（縮約前）の triplet 列を組み立てる。
    fn triplets(&self, active: &[bool]) -> Vec<Triplet> {
        let mut triplets = Vec::new();
        for i in 0..self.gdofs.len() {
            triplets.extend(self.k_local_for(i, active).to_triplets(&self.gdofs[i]));
        }
        for &(a, k) in &self.spring_terms {
            triplets.push(Triplet {
                row: a,
                col: a,
                val: k,
            });
        }
        triplets
    }
}

/// 荷重ベクトルの組み立て時に検証済みの要素と自由度対応を受け取る。
fn recover_static(
    model: &Model,
    dofmap: &DofMap,
    u_free: &[f64],
    physical: &PhysicalLoadLedger<'_>,
    entries: &[(ElemId, &dyn ElementBehavior, &[usize])],
    story_element_forces: Option<(usize, &mut Vec<StoryElementForces>)>,
    mut element_end_vertical_forces: Option<&mut Vec<(ElemId, [f64; 2])>>,
) -> Result<(StaticOnce, Vec<[f64; 6]>), SolveError> {
    let full = dofmap.including_restrained_node_dofs();
    let mut reactions: Vec<_> = physical
        .nodal
        .iter()
        .map(|values| values.map(|v| -v))
        .collect();
    let mut member_forces = Vec::new();
    let mut column_end_horizontal_forces = Vec::new();
    let mut column_end_axial_forces = Vec::new();
    let mut panel_moments = Vec::new();
    let adjacency = NodeAdjacency::primary_frame(model);
    let mut girder_column_face_forces = Vec::new();
    let mut rc_column_face_forces = Vec::new();
    let steel_panel_sections = steel_panel_faces::recovery_sections(model, &adjacency);
    let mut steel_panel_column_face_forces = Vec::new();
    let seismic_axis = story_element_forces
        .as_ref()
        .map(|(axis, _)| *axis)
        .or_else(|| sepika_core::model::standard_seismic_case_axis(&physical.source.name));
    let mut element_nodal = Vec::new();
    for (index, (elem, &(_, behavior, gdofs))) in model.elements.iter().zip(entries).enumerate() {
        let u_elem = crate::common::elem_loop::gather_u_elem(gdofs, u_free);
        let loads = physical.member_loads(elem.id);
        let rc_column_faces =
            sepika_core::face_distance::rc_column_girder_faces(model, elem, &adjacency)
                .map(|geometry| geometry.ends)
                .filter(|ends| ends.iter().any(Option::is_some));
        let mut nodal = Vec::<(usize, [f64; 6])>::new();
        let mut vertical = [0.0; 2];
        let mut add_nodal = |node: usize, d: usize, value: f64| {
            reactions[node][d] += value;
            if seismic_axis == Some(d) || (story_element_forces.is_some() && d < 2) {
                let mut force = [0.0; 6];
                force[d] = value;
                nodal.push((node, force));
            }
            if element_end_vertical_forces.is_some() && d == 2 && elem.nodes.len() == 2 {
                for (i, end) in elem.nodes.iter().enumerate() {
                    if end.index() == node {
                        vertical[i] += value;
                    }
                }
            }
        };
        if behavior.owns_frame_member_loads() {
            let response = loaded_response(elem, behavior, &u_elem, loads)?;
            let positions = behavior
                .recover_forces(&u_elem)
                .ok_or_else(|| element_error(elem.id, "部材内力の評価位置がありません"))?
                .at
                .iter()
                .map(|(xi, _)| *xi)
                .collect::<Vec<_>>();
            let forces = response
                .section
                .recover(&positions)
                .map_err(|reason| element_error(elem.id, reason))?;
            member_forces.push((elem.id, forces));
            if let Some(faces) = rc_column_faces {
                rc_column_face_forces.push((
                    elem.id,
                    rc_column_faces::recover(faces, Some(&response.section)),
                ));
            }
            if elem.kind.is_primary_frame_support()
                && model
                    .element_section(elem)
                    .and_then(|section| section.frame_use)
                    == Some(FrameSectionUse::Column)
            {
                let end_forces = response.section.inward_end_forces();
                column_end_horizontal_forces.push((elem.id, end_forces.horizontal));
                column_end_axial_forces.push((elem.id, end_forces.axial));
            }
            recover_girder_column_faces(
                model,
                elem,
                &adjacency,
                Some(&response.section),
                &mut girder_column_face_forces,
            );
            steel_panel_faces::recover(
                &steel_panel_sections[index],
                Some(&response.section),
                &mut steel_panel_column_face_forces,
            );
            for (i, node) in elem.nodes.iter().enumerate() {
                for d in 0..6 {
                    add_nodal(node.index(), d, response.nodal_residual.data[i * 6 + d]);
                }
            }
        } else {
            if let Some(faces) = rc_column_faces {
                rc_column_face_forces.push((elem.id, rc_column_faces::recover(faces, None)));
            }
            recover_girder_column_faces(
                model,
                elem,
                &adjacency,
                None,
                &mut girder_column_face_forces,
            );
            steel_panel_faces::recover(
                &steel_panel_sections[index],
                None,
                &mut steel_panel_column_face_forces,
            );
            if let Some(mut forces) = behavior.recover_forces(&u_elem) {
                superpose_member_loads(model, elem, loads, &mut forces);
                member_forces.push((elem.id, forces));
            }
            let k = behavior.tangent_stiffness(&Ctx { model });
            let physical_gdofs = behavior.global_dofs(&full);
            for (i, &a) in physical_gdofs.iter().enumerate() {
                if a == usize::MAX {
                    continue;
                }
                let g = full.global(a as u32);
                if full.is_node_dof(g) {
                    let force = u_elem
                        .iter()
                        .enumerate()
                        .map(|(j, u)| k.get(i, j) * u)
                        .sum::<f64>();
                    add_nodal(g / 6, g % 6, force);
                }
            }
            let equivalent = equivalent_nodal_load_or_zero(model, elem, loads);
            for (i, node) in elem.nodes.iter().take(2).enumerate() {
                for d in 0..6 {
                    add_nodal(node.index(), d, -equivalent.data[i * 6 + d]);
                }
            }
        }
        if let (Some(&node), Some(m)) = (elem.nodes.first(), behavior.panel_moments_from(&u_elem)) {
            panel_moments.push((node, m));
        }
        if seismic_axis.is_some() {
            element_nodal.push(nodal);
        }
        if let Some(forces) = &mut element_end_vertical_forces {
            if elem.nodes.len() == 2 {
                forces.push((elem.id, vertical));
            }
        }
    }
    ensure_line_member_forces(model, &member_forces)?;
    let nodal = reactions
        .iter()
        .zip(&physical.nodal)
        .enumerate()
        .map(|(i, (r, p))| (i, std::array::from_fn(|d| r[d] + p[d])))
        .collect();
    let fixed = crate::nonlinear::pushover::physical_response::fixed_dofs(model, dofmap);
    let state = crate::nonlinear::pushover::physical_response::PhysicalStep::from_nodal(
        model,
        dofmap,
        fixed.clone(),
        u_free,
        vec![nodal],
        physical.source.clone(),
        physical.source.clone(),
    )
    .map_err(SolveError::InvalidInput)?;
    let wall_shares = if let Some(axis) = seismic_axis {
        let cuts = crate::nonlinear::pushover::physical_response::PhysicalStep::from_nodal(
            model,
            dofmap,
            fixed,
            u_free,
            element_nodal,
            physical.source.clone(),
            physical.source.clone(),
        )
        .map_err(SolveError::InvalidInput)?;
        if let Some((_, story_element_forces)) = story_element_forces {
            *story_element_forces =
                wall_shares::recover_element_forces(model, &cuts, physical.source, axis);
            Vec::new()
        } else {
            wall_shares::recover(model, &cuts, physical.source, axis)
        }
    } else {
        Vec::new()
    };
    let story_shears = Some([
        state
            .capacity_forces(model, dofmap, crate::statics::analysis::SeismicDir::X)
            .map_err(SolveError::InvalidInput)?
            .story,
        state
            .capacity_forces(model, dofmap, crate::statics::analysis::SeismicDir::Y)
            .map_err(SolveError::InvalidInput)?
            .story,
    ]);
    Ok((
        StaticOnce {
            story_shears,
            story_rigidity: Vec::new(),
            wall_shares,
            parallel_seismic: None,
            disp: dofmap.expand_to_nodes(u_free, model.nodes.len()),
            member_forces,
            panel_moments,
            girder_column_face_forces,
            rc_column_face_forces,
            steel_panel_column_face_forces,
            column_end_horizontal_forces,
            column_end_axial_forces,
        },
        reactions,
    ))
}

/// 内力回収の欠落検出（線材）。
/// 線材（柱・梁・ブレース）は必ず
/// `ElementBehavior::recover_forces` を実装している必要がある。実装されていない
/// 要素は `recover_forces` が `None` を返し、線形静解析のループで**黙って
/// 読み飛ばされて** `member_forces` から丸ごと欠落する。欠落した部材は応力図・
/// 断面検定・柱梁接合部検定・設計用せん断力 QD のいずれにも現れず、
/// 「結果が空である」ことがユーザーからは正常な計算結果と区別できない。
pub(crate) fn ensure_line_member_forces(
    model: &Model,
    member_forces: &[(sepika_core::ids::ElemId, MemberForces)],
) -> Result<(), SolveError> {
    use std::collections::HashSet;

    let recovered: HashSet<sepika_core::ids::ElemId> =
        member_forces.iter().map(|(id, _)| *id).collect();
    let missing: Vec<u32> = model
        .elements
        .iter()
        .filter(|e| matches!(e.kind, ElementKind::Beam | ElementKind::Brace { .. }))
        .filter(|e| !recovered.contains(&e.id))
        .map(|e| e.id.0)
        .collect();
    if missing.is_empty() {
        return Ok(());
    }
    let head: Vec<String> = missing.iter().take(5).map(|id| id.to_string()).collect();
    let more = if missing.len() > 5 {
        format!(" 他{}件", missing.len() - 5)
    } else {
        String::new()
    };
    Err(SolveError::InvalidInput(format!(
        "線材の部材内力を回収できませんでした: 部材 ID {}{}。\
         要素実装の不具合です（このまま続けると応力図・断面検定から当該部材が\
         無言で欠落します）。",
        head.join(", "),
        more
    )))
}

/// 部材荷重の固定端内力を、`K·u` 由来の回復内力へ各断面で重ね合わせる。
/// 線形重ね合わせ: 実内力 = （等価節点力に対する応答 K·u）＋（両端固定梁のスパン内力）。
/// `loads` は当該要素に作用する部材荷重のみを、元の出現順で与える。
pub(crate) fn superpose_member_loads(
    model: &Model,
    elem: &sepika_core::model::ElementData,
    loads: &[MemberLoad],
    forces: &mut sepika_element::frame::beam::MemberForces,
) {
    if loads.is_empty() {
        return;
    }
    let Some((frame, length)) = crate::common::assemble::member_load_frame(model, elem) else {
        return;
    };
    for (xi, vals) in forces.at.iter_mut() {
        let fixed = sepika_element::frame::member_load::fixed_internal_local(
            loads,
            &frame,
            length,
            *xi,
            crate::common::assemble::span_load_transfer(elem),
        );
        for k in 0..6 {
            vals[k] += fixed[k];
        }
    }
}

#[cfg(test)]
mod tests;
