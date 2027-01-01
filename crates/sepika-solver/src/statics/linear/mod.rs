use crate::common::assemble::{add_support_spring_diag, equivalent_nodal_load_or_zero};
use crate::common::constraint::Reducer;
use crate::common::linear_load::{
    assemble_linear_rhs, element_error, loaded_response, PhysicalLoadLedger,
};
use sepika_core::adjacency::NodeAdjacency;
use sepika_core::dof::DofMap;
use sepika_core::face_distance::{girder_column_faces, GirderColumnFace};
use sepika_core::ids::{ElemId, LoadCaseId, StoryId};
use sepika_core::model::{
    ElementData, ElementKind, FrameSectionUse, LoadCase, LoadCaseKind, MemberLoad, Model,
};
use sepika_element::behavior::{Ctx, ElementBehavior};
use sepika_element::factory::build_behavior_with_axial_factor;
use sepika_element::frame::beam::MemberForces;
use sepika_element::frame::member_load::LoadedFrameSection;
use sepika_math::solver::{make_solver, LinearSolver, SolveError, SolverBackend};
use sepika_math::sparse::assemble_csc;
use std::collections::HashMap;

pub mod segments;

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
        ElementKind::Brace => cfg.no_long_axial_brace,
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
        Self::build_with_segments(
            model,
            dofmap,
            reducer,
            apply_long_axial_settings,
            &HashMap::new(),
        )
    }

    fn build_with_segments(
        model: &Model,
        dofmap: &DofMap,
        reducer: &Reducer,
        apply_long_axial_settings: bool,
        parents: &HashMap<ElemId, std::sync::Arc<segments::ParentBeam>>,
    ) -> Result<Self, SolveError> {
        let mut behaviors = Vec::with_capacity(model.elements.len());
        let mut triplets = Vec::new();
        for elem in &model.elements {
            let factor = long_axial_factor(model, elem, apply_long_axial_settings);
            let behavior = match parents.get(&elem.id) {
                Some(parent) => sepika_element::factory::build_elastic_segment(
                    &parent.beam,
                    elem,
                    model,
                    factor,
                ),
                None => build_behavior_with_axial_factor(elem, model, factor),
            };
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
    /// 純ねじり時の面内変位がゼロとなる位置 \[mm\]。
    pub center_xy_mm: [f64; 2],
    /// 純ねじり荷重を回転角で除したねじり剛性 [N·mm/rad]。
    pub torsional_stiffness_nmm: f64,
    /// 剛心での並進剛性行列の成分 [Kxx, Kxy, Kyy] [N/mm]。
    pub translational_stiffness_n_per_mm: [f64; 3],
}

pub type StoryRigidityEvaluation = (StoryId, Result<Option<RigidFloorStoryRigidity>, String>);

pub type StoryElementForces = (StoryId, Result<Vec<(ElemId, [f64; 2])>, String>);

/// 標準地震ケースの層切断力と、二節点要素の i/j 端に作用する全体 Z 方向の端力 \[N\]。
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct SeismicForces {
    /// 長期柱軸力による層別重心 \[mm\]。選択時のみ標準地震ケースに記録する。
    #[serde(default)]
    pub gravity_centers: Vec<(StoryId, Result<[f64; 2], String>)>,
    pub story_cuts: Vec<StoryElementForces>,
    pub end_vertical_forces: Vec<(ElemId, [f64; 2])>,
}

#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct ParallelSeismicResponse {
    /// 上端階 ID と加力方向の層間変位 \[mm\]。上端変位から下端変位を引いた符号付きの値。
    pub story_drifts: Vec<(StoryId, f64)>,
    /// 上端階 ID と層下端を横切る要素の上側節点力 \[N\]（正方向は全体 X・Y 軸と同じ）。
    pub story_element_forces: Vec<StoryElementForces>,
}

#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct SupportReactions {
    /// 節点ごとの全体座標系 [Fx, Fy, Fz, Mx, My, Mz] [N, N·mm]。構造物に作用する向き。
    pub nodes: Vec<(sepika_core::ids::NodeId, [f64; 6])>,
    /// 全支点の並進反力の合計 \[N\]。全体 X, Y, Z 順。
    pub total_n: [f64; 3],
}

impl SupportReactions {
    /// 基礎支持位置まわりの反力 [N, N·mm]。柱芯支持では柱芯反力の作用点を移す。
    pub fn at_foundation(&self, site: &sepika_core::model::Foundation) -> Option<[f64; 6]> {
        let mut r = self.nodes.iter().find(|(id, _)| *id == site.support)?.1;
        if !site.rigid() {
            for (row, col, value) in crate::common::constraint::foundation_terms(site.offset_mm) {
                r[col] += value * r[row];
            }
        }
        r.iter().all(|v| v.is_finite()).then_some(r)
    }
    fn from_nodes(nodes: Vec<(sepika_core::ids::NodeId, [f64; 6])>) -> Option<Self> {
        let mut total_n = [0.; 3];
        for (_, row) in &nodes {
            if !row.iter().all(|v| v.is_finite()) {
                return None;
            }
            add_scaled_components(&mut total_n, &row[..3], 1.);
        }
        total_n
            .iter()
            .all(|v| v.is_finite())
            .then_some(Self { nodes, total_n })
    }

    fn superpose(first: &StaticOnce, terms: &[(&StaticOnce, f64)]) -> Option<Self> {
        let mut nodes: Vec<_> = first
            .support_reactions
            .as_ref()?
            .nodes
            .iter()
            .map(|(id, _)| (*id, [0.; 6]))
            .collect();
        for &(r, factor) in terms {
            if factor == 0. {
                continue;
            }
            let rows = &r.support_reactions.as_ref()?.nodes;
            if rows.len() != nodes.len() {
                return None;
            }
            for ((id, dst), (source, src)) in nodes.iter_mut().zip(rows) {
                if id != source {
                    return None;
                }
                add_scaled_components(dst, src, factor);
            }
        }
        Self::from_nodes(nodes)
    }
}

#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct StaticOnce {
    /// 固定自由度・支持ばねの支点反力。未記録の場合は None。
    #[serde(default)]
    pub support_reactions: Option<SupportReactions>,
    /// 標準 EX/EY 単独の応答で保持する。
    #[serde(default)]
    pub seismic_forces: Option<Box<SeismicForces>>,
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
    /// 通常柱のi/j各端直内側で、端側から部材内部に作用する全体水平力 \[N\]（X/Y順）。
    /// 対象の応答がない場合は空。算定不能な柱は理由付きエラーを保持する。
    #[serde(default)]
    pub column_end_horizontal_forces: Vec<(ElemId, ColumnEndHorizontalForces)>,
    /// 柱のi/j各端直内側の材軸力 \[N\]（圧縮が正）。算定不能な柱は理由付きエラーを保持する。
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
    /// S造接合部パネル用の梁端力。鉛直化した下柱の側面で回収した i/j 端順。
    #[serde(default)]
    pub steel_panel_girder_face_forces: Vec<(ElemId, GirderColumnFaceEnds)>,
    /// 通常RC柱検定の大梁面の断面力。該当柱のみ、i/j端順。
    #[serde(default)]
    pub rc_column_face_forces: Vec<(ElemId, RcColumnFaceEnds)>,
}

impl StaticOnce {
    /// ケース応答を持たない空の組合せに対する節点変位・層せん断力の零応答。
    pub fn zero_for_model(model: &Model) -> Self {
        let layer_count = model.layers().len();
        Self {
            story_shears: Some(std::array::from_fn(|_| vec![0.0; layer_count])),
            disp: vec![[0.0; 6]; model.nodes.len()],
            ..Self::empty()
        }
    }

    pub(super) fn empty() -> Self {
        Self {
            support_reactions: None,
            story_shears: None,
            story_rigidity: Vec::new(),
            wall_shares: Vec::new(),
            parallel_seismic: None,
            seismic_forces: None,
            disp: Vec::new(),
            member_forces: Vec::new(),
            column_end_horizontal_forces: Vec::new(),
            column_end_axial_forces: Vec::new(),
            panel_moments: Vec::new(),
            girder_column_face_forces: Vec::new(),
            rc_column_face_forces: Vec::new(),
            steel_panel_column_face_forces: Vec::new(),
            steel_panel_girder_face_forces: Vec::new(),
        }
    }
}

mod rc_column_faces;
mod wall_shares;
pub use rc_column_faces::{
    superpose_rc_column_faces, RcColumnFaceEnds, RcColumnFaceForce, RcColumnSectionForces,
};
pub use wall_shares::{wall_group_flags, MemberShearShare, StoryWallShare, WallShare};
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
/// 項が空なら空の結果を返す。
/// 係数または合成結果が非有限の場合は入力エラーを返す。
pub fn superpose_static(terms: &[(&StaticOnce, f64)]) -> Result<StaticOnce, SolveError> {
    let result = superpose_recorded_responses(terms)?;
    validate_combined_forces(&result)?;
    Ok(result)
}

/// 表示用の組合せでは非有限の部材力・評価位置を許容しない。
pub fn validate_combined_forces(result: &StaticOnce) -> Result<(), SolveError> {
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
    Ok(())
}

/// 同じ順序の保存応答を合成する。欠落した部材断面力は非有限のまま残し、各検定で採否を決める。
/// 異なる位置同士は加算せず、その位置を未算定にする。
/// 係数がゼロでないケース間で節点変位の数や部材・仕口パネルの並びが異なる場合はエラー。
pub fn superpose_recorded_responses(
    terms: &[(&StaticOnce, f64)],
) -> Result<StaticOnce, SolveError> {
    let Some((first, _)) = terms
        .iter()
        .find(|(_, factor)| *factor != 0.0)
        .or_else(|| terms.first())
    else {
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
        if disp.len() != res.disp.len() {
            return Err(SolveError::InvalidInput(
                "構成ケース間で節点変位の数が一致しません".into(),
            ));
        }
        for (dst, src) in disp.iter_mut().zip(res.disp.iter()) {
            add_scaled_components(dst, src, *factor);
        }
        if member_forces
            .iter()
            .map(|row| row.0)
            .ne(res.member_forces.iter().map(|row| row.0))
            || panel_moments
                .iter()
                .map(|row| row.0)
                .ne(res.panel_moments.iter().map(|row| row.0))
        {
            return Err(SolveError::InvalidInput(
                "構成ケース間で部材またはパネルが一致しません".into(),
            ));
        }
        for ((_, dst), (_, src)) in member_forces.iter_mut().zip(&res.member_forces) {
            if dst.at.len() != src.at.len() {
                return Err(SolveError::InvalidInput(
                    "構成ケース間で評価断面数が一致しません".into(),
                ));
            }
            for ((xi, d6), (x, s6)) in dst.at.iter_mut().zip(&src.at) {
                if *xi != *x {
                    *xi = f64::NAN;
                    *d6 = [f64::NAN; 6];
                } else {
                    add_scaled_components(d6, s6, *factor);
                }
            }
        }
        for ((_, dst), (_, src)) in panel_moments.iter_mut().zip(res.panel_moments.iter()) {
            add_scaled_components(dst, src, *factor);
        }
    }
    let result = StaticOnce {
        support_reactions: SupportReactions::superpose(first, terms),
        story_shears,
        story_rigidity: Vec::new(),
        wall_shares: Vec::new(),
        parallel_seismic: None,
        seismic_forces: None,
        disp,
        member_forces,
        panel_moments,
        girder_column_face_forces: superpose_girder_column_faces(terms)?,
        rc_column_face_forces: superpose_rc_column_faces(terms),
        steel_panel_column_face_forces: steel_panel_faces::superpose(terms)?,
        steel_panel_girder_face_forces: superpose_faces(terms, |r| {
            &r.steel_panel_girder_face_forces
        })?,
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
    superpose_faces(terms, |r| &r.girder_column_face_forces)
}

fn superpose_faces(
    terms: &[(&StaticOnce, f64)],
    faces: fn(&StaticOnce) -> &Vec<(ElemId, GirderColumnFaceEnds)>,
) -> Result<Vec<(ElemId, GirderColumnFaceEnds)>, SolveError> {
    let nonzero = || terms.iter().filter(|(_, factor)| *factor != 0.0);
    let base = nonzero()
        .next()
        .or_else(|| terms.iter().find(|(res, _)| !faces(res).is_empty()));
    let mut sum = base.map_or_else(Vec::new, |(res, _)| faces(res).clone());
    for face in sum
        .iter_mut()
        .flat_map(|(_, ends)| ends.iter_mut().flatten())
    {
        face.forces = Ok([0.0; 6]);
        face.opposite = None;
    }
    for (res, factor) in nonzero() {
        if sum.len() != faces(res).len() {
            return Err(SolveError::InvalidInput(
                "合成する結果間で実柱面の大梁数が一致しません".into(),
            ));
        }
        for ((id, dest), (source_id, source)) in sum.iter_mut().zip(faces(res)) {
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
    panel_results: &mut Vec<(ElemId, GirderColumnFaceEnds)>,
) {
    let recover = |[i, j]: [Result<GirderColumnFace, String>; 2],
                   results: &mut Vec<(ElemId, GirderColumnFaceEnds)>| {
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
    };
    if let Some(faces) = girder_column_faces(model, elem, adjacency) {
        recover(faces, results);
        if let Some(faces) =
            sepika_core::face_distance::vertical_panel_girder_faces(model, elem, adjacency)
        {
            recover(faces, panel_results);
        }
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
        .check_frame_analysis()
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
        elem.kind.is_primary_frame_support() || matches!(elem.kind, ElementKind::Brace)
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
    solve_static_case(model, &dofmap, &reducer, load_case, None, None)
}

pub(crate) fn solve_static_case(
    model: &Model,
    dofmap: &DofMap,
    reducer: &Reducer,
    load_case: &LoadCase,
    fixed: Option<&StaticStiffness>,
    sections: Option<&mut HashMap<ElemId, LoadedFrameSection>>,
) -> Result<StaticOnce, SolveError> {
    load_case
        .validate_standard_seismic_loads()
        .map_err(SolveError::InvalidInput)?;
    if sepika_core::model::standard_seismic_case_axis(&load_case.name).is_some() {
        crate::statics::analysis::validate_standard_seismic_diaphragms(model)?;
    }
    let physical = PhysicalLoadLedger::new(model, load_case)?;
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
    recover_static(model, dofmap, &u_free, &physical, &entries, sections).map(|(result, _)| result)
}

/// 荷重ベクトルの組み立て時に検証済みの要素と自由度対応を受け取る。
fn recover_static(
    model: &Model,
    dofmap: &DofMap,
    u_free: &[f64],
    physical: &PhysicalLoadLedger<'_>,
    entries: &[(ElemId, &dyn ElementBehavior, &[usize])],
    mut sections: Option<&mut HashMap<ElemId, LoadedFrameSection>>,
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
    let mut steel_panel_girder_face_forces = Vec::new();
    let seismic_axis = sepika_core::model::standard_seismic_case_axis(&physical.source.name);
    let mut seismic_forces = seismic_axis.map(|_| {
        Box::new(SeismicForces {
            gravity_centers: Vec::new(),
            story_cuts: Vec::new(),
            end_vertical_forces: Vec::new(),
        })
    });
    let mut element_nodal = Vec::new();
    for (index, (elem, &(_, behavior, gdofs))) in model.elements.iter().zip(entries).enumerate() {
        let u_elem = crate::common::elem_loop::gather_u_elem(gdofs, u_free);
        let loads = physical.member_loads(elem.id);
        let rc_column_faces =
            sepika_core::face_distance::rc_column_check_faces(model, elem, &adjacency)
                .filter(|geometry| geometry.ends.iter().any(Option::is_some));
        let mut nodal = Vec::<(usize, [f64; 6])>::new();
        let mut vertical = [0.0; 2];
        let mut add_nodal = |node: usize, d: usize, value: f64| {
            reactions[node][d] += value;
            if seismic_axis.is_some() && d < 2 {
                let mut force = [0.0; 6];
                force[d] = value;
                nodal.push((node, force));
            }
            if seismic_axis.is_some() && d == 2 && elem.nodes.len() == 2 {
                for (i, end) in elem.nodes.iter().enumerate() {
                    if end.index() == node {
                        vertical[i] += value;
                    }
                }
            }
        };
        if behavior.owns_frame_member_loads() {
            let response = loaded_response(elem, behavior, &u_elem, loads)?;
            let mut positions = behavior
                .recover_forces(&u_elem)
                .ok_or_else(|| element_error(elem.id, "部材内力の評価位置がありません"))?
                .at
                .iter()
                .map(|(xi, _)| *xi)
                .collect::<Vec<_>>();
            if let Some(faces) = &rc_column_faces {
                faces.add_outer_stations(model.member_length(elem), &mut positions);
            }
            let forces = response
                .section
                .recover(&positions)
                .map_err(|reason| element_error(elem.id, reason))?;
            member_forces.push((elem.id, forces));
            if let Some(faces) = rc_column_faces {
                rc_column_face_forces.push((
                    elem.id,
                    rc_column_faces::recover(faces.ends, Some(&response.section)),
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
                &mut steel_panel_girder_face_forces,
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
            if let Some(out) = sections.as_deref_mut() {
                out.insert(elem.id, response.section);
            }
        } else {
            if let Some(faces) = rc_column_faces {
                rc_column_face_forces.push((elem.id, rc_column_faces::recover(faces.ends, None)));
            }
            recover_girder_column_faces(
                model,
                elem,
                &adjacency,
                None,
                &mut girder_column_face_forces,
                &mut steel_panel_girder_face_forces,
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
        if let Some(forces) = &mut seismic_forces {
            if elem.nodes.len() == 2 {
                forces.end_vertical_forces.push((elem.id, vertical));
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
        if let Some(forces) = &mut seismic_forces {
            forces.story_cuts =
                wall_shares::recover_element_forces(model, &cuts, physical.source, axis);
        }
        wall_shares::recover(model, &cuts, physical.source, axis)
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
            support_reactions: SupportReactions::from_nodes(state.support_rows(model)),
            story_shears,
            story_rigidity: Vec::new(),
            wall_shares,
            parallel_seismic: None,
            seismic_forces,
            disp: dofmap.expand_to_nodes(u_free, model.nodes.len()),
            member_forces,
            panel_moments,
            girder_column_face_forces,
            rc_column_face_forces,
            steel_panel_column_face_forces,
            steel_panel_girder_face_forces,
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
        .filter(|e| matches!(e.kind, ElementKind::Beam | ElementKind::Brace))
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

/// 全有効荷重項に一意に記録された同じ部材・断面の重力内力を合成する。
/// 欠落ケースはエラー。断面の欠落・重複はその断面を除き、非有限の成分はNaNで示す。
pub fn complete_design_gravity_forces<F, Rows>(
    terms: &[(LoadCaseId, f64)],
    mut force_of: F,
) -> Result<Vec<(ElemId, MemberForces)>, String>
where
    Rows: AsRef<[(ElemId, MemberForces)]>,
    F: FnMut(LoadCaseId) -> Option<Rows>,
{
    type Cuts = HashMap<u64, [f64; 6]>;
    let mut combined: Option<HashMap<ElemId, Cuts>> = None;
    let mut missing = Vec::new();
    for &(id, factor) in terms.iter().filter(|(_, factor)| *factor != 0.0) {
        if !factor.is_finite() {
            return Err(format!("荷重ケース {} の検定用重力係数が非有限です", id.0));
        }
        let Some(forces) = force_of(id).filter(|forces| !forces.as_ref().is_empty()) else {
            missing.push(id);
            continue;
        };
        let mut members: HashMap<ElemId, Option<Cuts>> = HashMap::new();
        for (elem, forces) in forces.as_ref() {
            members
                .entry(*elem)
                .and_modify(|cuts| *cuts = None)
                .or_insert_with(|| {
                    let mut cuts = Cuts::new();
                    for &(xi, components) in &forces.at {
                        if xi.is_finite() {
                            let position = if xi == 0.0 { 0.0 } else { xi }.to_bits();
                            cuts.entry(position)
                                .and_modify(|values| *values = [f64::NAN; 6])
                                .or_insert_with(|| components.map(|value| value * factor));
                        }
                    }
                    Some(cuts)
                });
        }
        if let Some(combined) = &mut combined {
            combined.retain(|elem, cuts| {
                let Some(Some(next)) = members.get(elem) else {
                    return false;
                };
                cuts.retain(|position, sum| {
                    let Some(components) = next.get(position) else {
                        return false;
                    };
                    for (sum, component) in sum.iter_mut().zip(components) {
                        *sum += component;
                    }
                    true
                });
                !cuts.is_empty()
            });
        } else {
            combined = Some(
                members
                    .into_iter()
                    .filter_map(|(elem, cuts)| Some((elem, cuts?)))
                    .collect(),
            );
        }
    }
    let combined = combined
        .filter(|_| missing.is_empty())
        .ok_or_else(|| format!("検定用重力応力が不足しています: {missing:?}"))?;
    let mut result: Vec<_> = combined
        .into_iter()
        .filter_map(|(elem, cuts)| {
            let mut at: Vec<_> = cuts
                .into_iter()
                .filter_map(|(position, values)| {
                    let values =
                        values.map(|value| if value.is_finite() { value } else { f64::NAN });
                    values
                        .iter()
                        .any(|value| value.is_finite())
                        .then_some((f64::from_bits(position), values))
                })
                .collect();
            at.sort_by(|(a, _), (b, _)| a.total_cmp(b));
            (!at.is_empty()).then_some((elem, MemberForces { at }))
        })
        .collect();
    result.sort_by_key(|(elem, _)| *elem);
    Ok(result)
}
