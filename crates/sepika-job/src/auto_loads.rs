//! 重力（DL/LL）・地震（EX/EY）荷重ケースの自動生成（モデルは書き換えない）。
//!
//! 算定と適用は別に行い、GUI は作業コピーの同期結果を Undo 可能な操作で採用する。

use sepika_core::ids::LoadCaseId;
#[cfg(test)]
use sepika_core::ids::{ElemId, NodeId};
use sepika_core::model::{
    LoadCase, LoadCaseKind, LoadPurpose, LoadSource, MemberLoad, MemberLoadKind, Model, NodalLoad,
    Slab, SlabTipLoad, DL_CASE_NAME, EX_CASE_NAME, EY_CASE_NAME, LL_FRAME_CASE_NAME,
    LL_SEISMIC_CASE_NAME,
};
use sepika_load::floor::{self, BeamLoad, LoadShape, LoadTarget};
use sepika_load::secondary::{resolve_nodal_to_primary, SPAN_TOL_MM};
use sepika_solver::statics::analysis::{self, AiMode, SeismicDir};

use crate::error::JobError;
use crate::settings::AnalysisSettings;

/// 先端辺の線荷重 [N/mm] を、ケース ID ごとの実梁区間 `[mm]` の等分布荷重に変換する。
/// 不正な取付き幾何・参照や、非ゼロ荷重に必要な支持先の不備は床板 ID と理由付きで拒否する。
pub fn compute_tip_loads(
    model: &Model,
) -> Result<Vec<(LoadCaseId, Vec<MemberLoad>)>, crate::error::JobError> {
    let sync = compute_tip_load_sync(model);
    if let Some((_, reason)) = sync.failures.into_iter().next() {
        return Err(crate::error::JobError::InvalidInput(reason));
    }
    Ok(sync.updates)
}

/// 先端荷重のケース別同期内容。拒否したケースの旧先端荷重は残さない。
pub struct TipLoadSync {
    /// `SlabTip` の置換内容。失敗した実在ケースは空の内容で置換する。
    pub updates: Vec<(LoadCaseId, Vec<MemberLoad>)>,
    /// 拒否したケース（実在しない参照も含む）と理由。
    pub failures: Vec<(LoadCaseId, String)>,
}

impl TipLoadSync {
    fn rejects(&self, id: LoadCaseId) -> bool {
        self.failures.iter().any(|(failed, _)| *failed == id)
    }

    pub(crate) fn reject(&mut self, id: LoadCaseId, reason: String) {
        if !self.rejects(id) {
            self.failures.push((id, reason));
        }
    }
}

pub(crate) fn auto_load_case_index(model: &Model, name: &str) -> Option<usize> {
    model.load_cases.iter().position(|case| case.name == name)
}

const STANDARD_GRAVITY_CASE_NAMES: [&str; 3] =
    [DL_CASE_NAME, LL_FRAME_CASE_NAME, LL_SEISMIC_CASE_NAME];

fn standard_gravity_case_indices(model: &Model) -> [Option<usize>; 3] {
    STANDARD_GRAVITY_CASE_NAMES.map(|name| auto_load_case_index(model, name))
}

const STANDARD_SEISMIC_AUTO_CASES: [(SeismicDir, &str); 2] =
    [(SeismicDir::X, EX_CASE_NAME), (SeismicDir::Y, EY_CASE_NAME)];

pub(crate) fn standard_seismic_case_indices(model: &Model) -> [Option<(SeismicDir, usize)>; 2] {
    STANDARD_SEISMIC_AUTO_CASES
        .map(|(dir, name)| auto_load_case_index(model, name).map(|index| (dir, index)))
}

/// Ai 自動荷重の同期先を方向順（X、Y）に返す。同期先は種別にかかわらず同名の先頭ケース。
pub fn standard_seismic_auto_cases(model: &Model) -> impl Iterator<Item = (SeismicDir, &LoadCase)> {
    standard_seismic_case_indices(model)
        .into_iter()
        .flatten()
        .map(|(dir, index)| (dir, &model.load_cases[index]))
}

/// 未採用の標準重力ケースから自動荷重を除き、対象のケース ID を返す。手入力は保持する。
pub fn clear_unsynced_gravity_loads(model: &mut Model) -> Vec<LoadCaseId> {
    standard_gravity_case_indices(model)
        .into_iter()
        .flatten()
        .map(|index| {
            let case = &mut model.load_cases[index];
            case.replace_auto_loads(Vec::new(), Vec::new());
            case.replace_tip_loads(Vec::new());
            case.id
        })
        .collect()
}

/// ケース単位で先端荷重を算定する。1 行でも拒否したケースには部分出力を残さない。
pub fn compute_tip_load_sync(model: &Model) -> TipLoadSync {
    let mut cases: Vec<_> = model
        .load_cases
        .iter()
        .map(|case| (case.id, Some(Vec::new())))
        .collect();
    let mut failures = Vec::new();
    for slab in &model.slabs {
        if slab.tip_loads.is_empty() {
            continue;
        }
        let tip_length = tip_edge_length(model, slab);
        let mut cover = None;
        for tip in &slab.tip_loads {
            let mut case = cases
                .get_mut(tip.case.index())
                .filter(|(id, _)| *id == tip.case)
                .map(|(_, loads)| loads);
            let result = (|| {
                let length = *tip_length.as_ref().map_err(Clone::clone)?;
                if !tip.intensity.is_finite() || tip.intensity < 0.0 {
                    return Err(format!("床板 {} の先端荷重強度が不正です", slab.id.0));
                }
                let Some(loads) = case.as_deref_mut() else {
                    return Err(format!("床板 {} の先端荷重ケースが存在しません", slab.id.0));
                };
                if let Some(loads) = loads.as_mut().filter(|_| tip.intensity != 0.0) {
                    let supports = cover
                        .get_or_insert_with(|| model.attached_slab_load_supports(slab))
                        .as_ref()
                        .map_err(ToString::to_string)?;
                    append_tip_loads(model, slab, tip, length, supports, loads)?;
                }
                Ok(())
            })();
            if let Err(reason) = result {
                if case.is_some_and(|loads| loads.take().is_none()) {
                    continue;
                }
                failures.push((tip.case, reason));
            }
        }
    }
    TipLoadSync {
        updates: cases
            .into_iter()
            .map(|(id, loads)| (id, loads.unwrap_or_default()))
            .collect(),
        failures,
    }
}

fn tip_edge_length(model: &Model, slab: &Slab) -> Result<f64, String> {
    let sepika_core::model::SlabShape::Attached {
        anchor:
            sepika_core::model::RegionAnchor::Line {
                transfer: sepika_core::model::LoadTransfer::Anchor,
                ..
            },
        extent,
    } = slab.shape
    else {
        return Err(format!("床板 {} は先端荷重の対象ではありません", slab.id.0));
    };
    model
        .validate_attached_slab_geometry(slab)
        .map_err(|error| error.to_string())?;
    let coords = slab
        .boundary_coords(model)
        .ok_or_else(|| format!("床板 {} の先端辺を解決できません", slab.id.0))?;
    let length = (coords[1][0] - coords[0][0]).hypot(coords[1][1] - coords[0][1]);
    let tip_length = length.hypot(extent[1] - extent[0]);
    if length <= 0.0 || !length.is_finite() || !tip_length.is_finite() {
        return Err(format!("床板 {} の辺の長さが不正です", slab.id.0));
    }
    Ok(tip_length)
}

fn append_tip_loads(
    model: &Model,
    slab: &Slab,
    tip: &SlabTipLoad,
    tip_length: f64,
    cover: &[sepika_core::model::AttachedSlabSupport],
    loads: &mut Vec<MemberLoad>,
) -> Result<(), String> {
    for part in cover {
        let elem = model
            .elements
            .iter()
            .find(|elem| elem.id == part.elem)
            .ok_or_else(|| format!("Slab {}: 支持梁 {} が存在しません", slab.id.0, part.elem.0))?;
        let beam_length = sepika_core::geom::vec3::dist(
            model.nodes[elem.nodes[0].index()].coord,
            model.nodes[elem.nodes[1].index()].coord,
        );
        let a = part.span[0].min(part.span[1]) * beam_length;
        let b = part.span[0].max(part.span[1]) * beam_length;
        let w = tip.intensity * tip_length * part.fraction / (b - a);
        if !w.is_finite() {
            return Err(format!("床板 {} の先端荷重が有限値を超えました", slab.id.0));
        }
        loads.push(MemberLoad {
            source: LoadSource::SlabTip,
            ..MemberLoad::auto(
                part.elem,
                tip.direction.vector(),
                MemberLoadKind::Distributed { a, b, w1: w, w2: w },
            )
        });
    }
    Ok(())
}

pub fn apply_tip_loads(model: &mut Model, cases: Vec<(LoadCaseId, Vec<MemberLoad>)>) {
    for (id, loads) in cases {
        if let Some(case) = model
            .load_cases
            .get_mut(id.index())
            .filter(|case| case.id == id)
        {
            case.replace_tip_loads(loads);
        }
    }
}

/// 重力と先端荷重をケース単位で同期し、拒否したケース ID と理由を返す。
/// 重力荷重を採用できない標準ケースには先端荷重だけを適用しない。
/// 拒否したケースの旧派生荷重は除去し、手入力と種別は保持する。
pub fn sync_gravity_and_tip_loads(
    model: &mut Model,
    gravity: Option<Vec<AutoLoadCaseContent>>,
) -> Vec<(LoadCaseId, String)> {
    let tips = compute_tip_load_sync(model);
    apply_gravity_and_tip_load_sync(model, gravity, tips)
}

pub(crate) fn apply_gravity_and_tip_load_sync(
    model: &mut Model,
    mut gravity: Option<Vec<AutoLoadCaseContent>>,
    mut tips: TipLoadSync,
) -> Vec<(LoadCaseId, String)> {
    for (name, index) in STANDARD_GRAVITY_CASE_NAMES
        .into_iter()
        .zip(standard_gravity_case_indices(model))
    {
        let Some(index) = index else {
            continue;
        };
        if gravity
            .as_ref()
            .is_none_or(|cases| !cases.iter().any(|case| case.name == name))
        {
            tips.reject(
                model.load_cases[index].id,
                "ケースの重力荷重が未採用です".into(),
            );
        }
    }
    if let Some(cases) = gravity.as_mut() {
        cases.retain(|computed| {
            auto_load_case_index(model, computed.name)
                .is_none_or(|index| !tips.rejects(model.load_cases[index].id))
        });
    }
    clear_rejected_case_loads(model, &tips.failures);
    if let Some(cases) = gravity {
        apply_auto_load_cases(model, &cases);
    }
    tips.updates
        .retain(|(id, _)| !tips.failures.iter().any(|(failed, _)| failed == id));
    apply_tip_loads(model, tips.updates);
    tips.failures
}

/// 拒否したケース ID の旧派生荷重を除く。手入力と種別は保持する。
pub fn clear_rejected_case_loads(model: &mut Model, failures: &[(LoadCaseId, String)]) {
    for (id, _) in failures {
        let index = id.index();
        if let Some(case) = model
            .load_cases
            .get_mut(index)
            .filter(|case| case.id == *id)
        {
            case.replace_auto_loads(Vec::new(), Vec::new());
            case.replace_tip_loads(Vec::new());
        }
    }
}

/// 自動同期対象の 1 荷重ケース分の内容（書き込み前）。
pub struct AutoLoadCaseContent {
    pub name: &'static str,
    pub kind: LoadCaseKind,
    pub nodal: Vec<NodalLoad>,
    pub member: Vec<MemberLoad>,
}

/// [`compute_auto_load_cases`] の戻り値。
pub struct AutoLoadComputeResult {
    pub cases: Vec<AutoLoadCaseContent>,
    pub notices: Vec<String>,
}

pub use sepika_load::slab_load::{beam_elem_map, slab_beam_loads_with, slab_load_case_content};
#[cfg(test)]
fn beam_key(a: NodeId, b: NodeId) -> (NodeId, NodeId) {
    if a.0 <= b.0 {
        (a, b)
    } else {
        (b, a)
    }
}

fn perimeter_beam_loads(
    model: &Model,
    purpose: Option<LoadPurpose>,
) -> Result<Vec<BeamLoad>, crate::error::JobError> {
    let mut loads = Vec::new();
    for slab in sepika_core::model::perimeter_slabs_for_load(model, purpose)
        .map_err(|e| crate::error::JobError::InvalidInput(e.to_string()))?
    {
        let Some(story) = model.stories.iter().find(|s| s.id == slab.story) else {
            return Err(crate::error::JobError::InvalidInput(format!(
                "外周スラブの階 {} が未解決です",
                slab.story.0
            )));
        };
        let Some(standard) = story.standard_floor_load else {
            continue;
        };
        let w = standard.intensity(purpose) * slab.extent_mm;
        if w == 0.0 {
            continue;
        }
        let beam = model.element(slab.beam).expect("外周スラブの境界部材");
        let invalid = |reason| {
            crate::error::JobError::InvalidInput(format!(
                "外周スラブ（階 {}、支持部材 {}）: {reason}",
                slab.story.0, slab.beam.0
            ))
        };
        model
            .element_section(beam)
            .ok_or_else(|| invalid("大梁用途を確認できません（断面なし）".into()))?
            .require_use(sepika_core::model::FrameSectionUse::Girder)
            .map_err(invalid)?;
        loads.push(BeamLoad {
            elem: slab.beam,
            target: LoadTarget::Span {
                nodes: [beam.nodes[0], beam.nodes[1]],
                t: [0.0, 1.0],
            },
            shape: LoadShape::Uniform { w },
            cmq: floor::Cmq {
                c_i: 0.0,
                c_j: 0.0,
                q_i: 0.0,
                q_j: 0.0,
            },
        });
    }
    Ok(loads)
}

/// 床の DL 分配 `BeamLoad` 列（スラブ固定荷重＋自立壁の等価面荷重）。
/// 荷重ケースの全部材荷重ではない（梁自重・取り付く壁版の線アンカーを含まない）。
/// 床板自重の参照が未解決、または参照鋼の物理単位重量が固定値を超える場合はエラー。
pub fn compute_dl_beam_loads(
    model: &Model,
) -> Result<Vec<BeamLoad>, sepika_load::floor::FloorDistributionError> {
    let beam_map = beam_elem_map(model);
    let extra_intensity = sepika_load::wall_attached::floor_region_wall_extra_intensity(model)
        .map_err(sepika_load::floor::FloorDistributionError::SelfWeight)?;
    let loads = slab_beam_loads_with(
        model,
        |slab| {
            model.slab_dead_intensity(slab) + extra_intensity.get(&slab.id).copied().unwrap_or(0.0)
        },
        true,
        &beam_map,
    )?;
    for slab in &model.slabs {
        model
            .validate_slab_design_self_weight(slab, "設計DL・地震用重量")
            .map_err(sepika_load::floor::FloorDistributionError::SelfWeight)?;
    }
    Ok(loads)
}

/// 重力系（DL・LL(架構用)・LL(地震用)）の自動生成内容を計算する。
pub fn compute_gravity_auto_load_cases(model: &Model) -> Result<AutoLoadComputeResult, JobError> {
    try_compute_gravity_auto_load_cases(model).map_err(|error| match error {
        GravityLoadError::DeadSlabSupport(error) | GravityLoadError::Other(error) => error,
    })
}

pub(crate) enum GravityLoadError {
    DeadSlabSupport(JobError),
    Other(JobError),
}

impl From<JobError> for GravityLoadError {
    fn from(error: JobError) -> Self {
        Self::Other(error)
    }
}

/// 一括算定した標準重力ケースを返す。失敗時はエラーも返す。
/// 固定面荷重の支持用途が不適格な場合のみ、完全に算定できた LL を返す。それ以外の失敗では `None`。
pub fn compute_gravity_for_load_sync(
    model: &Model,
) -> (Option<Vec<AutoLoadCaseContent>>, Option<JobError>) {
    match try_compute_gravity_auto_load_cases(model) {
        Ok(gravity) => (Some(gravity.cases), None),
        Err(GravityLoadError::DeadSlabSupport(error)) => (
            Some(
                compute_live_auto_load_cases(model)
                    .filter_map(Result::ok)
                    .collect(),
            ),
            Some(error),
        ),
        Err(GravityLoadError::Other(error)) => (None, Some(error)),
    }
}

pub(crate) fn try_compute_gravity_auto_load_cases(
    model: &Model,
) -> Result<AutoLoadComputeResult, GravityLoadError> {
    model
        .validate_wall_primary_materials()
        .map_err(crate::error::JobError::InvalidInput)?;
    model
        .validate_member_weight_refs()
        .map_err(|error| crate::error::JobError::InvalidInput(error.to_string()))?;
    for plate in &model.wall_plates {
        model
            .validate_wall_design_self_weight(plate)
            .map_err(crate::error::JobError::InvalidInput)?;
        model
            .wall_weight(plate)
            .map_err(crate::error::JobError::InvalidInput)?;
        if !plate.is_attached() {
            sepika_load::wall_plate_load::dl_ratios(model, plate)
                .map_err(crate::error::JobError::InvalidInput)?;
        } else if plate.dl_support.is_some() || !plate.self_weight_shares.is_empty() {
            return Err(crate::error::JobError::InvalidInput(format!(
                "壁版 {}: 取付き壁に梁三方式・任意辺率は適用できません",
                plate.id.0
            ))
            .into());
        }
    }
    for plate in model.wall_plates.iter().filter(|p| p.is_attached()) {
        model
            .wall_weight(plate)
            .and_then(|w| w.projected_design_line_loads())
            .map_err(crate::error::JobError::InvalidInput)?;
    }
    let mut full = compute_gravity_auto_load_cases_impl(model)?;
    if model.wall_plates.is_empty() {
        return Ok(full);
    }
    let mut without = model.clone();
    without.wall_plates.clear();
    let baseline = compute_gravity_auto_load_cases_impl(&without)?;
    let dead = full
        .cases
        .iter_mut()
        .find(|c| c.kind == LoadCaseKind::Dead)
        .unwrap();
    let base = baseline
        .cases
        .iter()
        .find(|c| c.kind == LoadCaseKind::Dead)
        .unwrap();
    let mut wall_nodes: Vec<NodalLoad> = Vec::new();
    for n in &dead.nodal {
        if let Some(w) = wall_nodes.iter_mut().find(|w| w.node == n.node) {
            for (v, x) in w.values.iter_mut().zip(n.values) {
                *v += x;
            }
        } else {
            wall_nodes.push(n.clone());
        }
    }
    for b in &base.nodal {
        if let Some(w) = wall_nodes.iter_mut().find(|w| w.node == b.node) {
            for (v, d) in w.values.iter_mut().zip(b.values) {
                *v -= d;
            }
        } else {
            let mut w = b.clone();
            for v in &mut w.values {
                *v = -*v;
            }
            wall_nodes.push(w);
        }
    }
    let mut wall_members = dead.member.clone();
    for b in &base.member {
        let matched = wall_members.iter_mut().find(|w| {
            w.elem == b.elem
                && w.dir == b.dir
                && match (&w.kind, &b.kind) {
                    (MemberLoadKind::Point { a, .. }, MemberLoadKind::Point { a: c, .. }) => a == c,
                    (
                        MemberLoadKind::Distributed { a, b, .. },
                        MemberLoadKind::Distributed { a: c, b: d, .. },
                    ) => a == c && b == d,
                    _ => false,
                }
        });
        if let Some(w) = matched {
            match (&mut w.kind, &b.kind) {
                (MemberLoadKind::Point { p, .. }, MemberLoadKind::Point { p: q, .. }) => *p -= q,
                (
                    MemberLoadKind::Distributed { w1, w2, .. },
                    MemberLoadKind::Distributed { w1: x, w2: y, .. },
                ) => {
                    *w1 -= x;
                    *w2 -= y;
                }
                _ => unreachable!(),
            }
        } else {
            let mut w = b.clone();
            match &mut w.kind {
                MemberLoadKind::Point { p, .. } => *p = -*p,
                MemberLoadKind::Distributed { w1, w2, .. } => {
                    *w1 = -*w1;
                    *w2 = -*w2;
                }
            }
            wall_members.push(w);
        }
    }
    wall_nodes.retain(|n| n.values.iter().any(|v| v.abs() > 1e-9));
    wall_members.retain(|m| match m.kind {
        MemberLoadKind::Point { p, .. } => p.abs() > 1e-9,
        MemberLoadKind::Distributed { w1, w2, .. } => w1.abs() > 1e-12 || w2.abs() > 1e-12,
    });
    for n in &mut wall_nodes {
        n.source = sepika_core::model::LoadSource::WallSelfWeight;
    }
    for m in &mut wall_members {
        m.source = sepika_core::model::LoadSource::WallSelfWeight;
    }
    dead.nodal = base.nodal.clone();
    dead.nodal.extend(wall_nodes);
    dead.member = base.member.clone();
    dead.member.extend(wall_members);
    Ok(full)
}

fn compute_gravity_auto_load_cases_impl(
    model: &Model,
) -> Result<AutoLoadComputeResult, GravityLoadError> {
    model
        .validate_attached_slabs_geometry()
        .map_err(|e| crate::error::JobError::InvalidInput(e.to_string()))?;
    sepika_load::floor::validate_one_way_directions(model)
        .map_err(|e| crate::error::JobError::InvalidInput(e.to_string()))?;
    model
        .validate_slab_placements()
        .map_err(crate::error::JobError::InvalidInput)?;
    sepika_load::story_gen::validate_cft_steel_materials(model)
        .map_err(crate::error::JobError::InvalidInput)?;
    let mut dl_beam_loads = compute_dl_beam_loads(model).map_err(|error| {
        let reason = JobError::InvalidInput(error.to_string());
        match error {
            floor::FloorDistributionError::AttachedSlabSupportUse(_) => {
                GravityLoadError::DeadSlabSupport(reason)
            }
            _ => GravityLoadError::Other(reason),
        }
    })?;
    dl_beam_loads.extend(perimeter_beam_loads(model, None)?);

    let (mut dl_nodal, mut dl_member) = slab_load_case_content(model, &dl_beam_loads);
    let load_cfg = model.load_cfg.clone().unwrap_or_default();
    let initialized =
        if model.stories.is_empty() && model.elements.iter().any(|e| model.is_rc_src_column(e)) {
            let mut initial = model.clone();
            initial.stories = sepika_load::story_gen::generate_stories_with_opts(
                model,
                &[],
                false,
                model.mass_method,
            )
            .map_err(crate::error::JobError::InvalidInput)?
            .stories;
            Some(initial)
        } else {
            None
        };
    let self_weight_model = initialized.as_ref().unwrap_or(model);
    let transfer = sepika_load::cascade::solve_with_basis(
        self_weight_model,
        |_| 0.0,
        true,
        sepika_load::cascade::SelfWeightBasis::MassEquiv,
    )
    .map_err(|e| crate::error::JobError::InvalidInput(e.to_string()))?;
    transfer
        .validate_resolved_reactions()
        .map_err(crate::error::JobError::InvalidInput)?;
    if !model.wall_plates.is_empty() && !transfer.cyclic.is_empty() {
        return Err(crate::error::JobError::InvalidInput(format!(
            "壁版 {:?}: 二次支持の循環 {:?}",
            model.wall_plates.iter().map(|p| p.id.0).collect::<Vec<_>>(),
            transfer.cyclic
        ))
        .into());
    }
    let (sw_nodal, sw_member) =
        sepika_load::self_weight::self_weight_case_content(self_weight_model, &load_cfg)
            .map_err(crate::error::JobError::InvalidInput)?;
    dl_nodal.extend(sw_nodal);
    dl_member.extend(sw_member);
    let attached_wall_loads = sepika_load::wall_attached::attached_wall_beam_loads(model)
        .map_err(crate::error::JobError::InvalidInput)?;
    let (aw_nodal, aw_member) = slab_load_case_content(model, &attached_wall_loads);
    dl_nodal.extend(aw_nodal);
    dl_member.extend(aw_member);
    let (dl_nodal, extra_member) = resolve_nodal_to_primary(model, dl_nodal, SPAN_TOL_MM);
    dl_member.extend(extra_member);

    let mut cases = vec![AutoLoadCaseContent {
        name: DL_CASE_NAME,
        kind: LoadCaseKind::Dead,
        nodal: dl_nodal,
        member: dl_member,
    }];
    for live in compute_live_auto_load_cases(model) {
        cases.push(live?);
    }
    Ok(AutoLoadComputeResult {
        cases,
        notices: Vec::new(),
    })
}

fn compute_live_auto_load_cases(
    model: &Model,
) -> impl Iterator<Item = Result<AutoLoadCaseContent, JobError>> + '_ {
    let beam_map = beam_elem_map(model);
    [
        (LoadPurpose::Frame, LL_FRAME_CASE_NAME, LoadCaseKind::Live),
        (
            LoadPurpose::Seismic,
            LL_SEISMIC_CASE_NAME,
            LoadCaseKind::LiveSeismic,
        ),
    ]
    .into_iter()
    .map(move |(purpose, name, kind)| {
        let mut loads =
            slab_beam_loads_with(model, |slab| slab.live_intensity(purpose), false, &beam_map)
                .map_err(|error| JobError::InvalidInput(error.to_string()))?;
        loads.extend(perimeter_beam_loads(model, Some(purpose))?);
        let (nodal, member) = slab_load_case_content(model, &loads);
        Ok(AutoLoadCaseContent {
            name,
            kind,
            nodal,
            member,
        })
    })
}

/// 地震系（EX・EY）の自動生成内容を計算する。
pub fn compute_seismic_auto_load_cases(
    model: &Model,
    settings: &AnalysisSettings,
    design_period: Option<f64>,
) -> AutoLoadComputeResult {
    let mut notices = Vec::new();
    let mut cases = Vec::new();

    if let Err(reason) = model.validate_wall_primary_materials() {
        return AutoLoadComputeResult {
            cases,
            notices: vec![reason],
        };
    }
    if model.stories.is_empty() {
        for name in [EX_CASE_NAME, EY_CASE_NAME] {
            notices.push(format!("{name} の Ai 地震力を再生成できません: 階と地震用重量が未定義です。明示準備を実行してください。"));
        }
        return AutoLoadComputeResult { cases, notices };
    }

    if let Err(reason) = model.validate_wall_weight_generation() {
        notices.push(reason);
        return AutoLoadComputeResult { cases, notices };
    }

    let t = match settings.ai_mode {
        AiMode::Approx => {
            let height_m = analysis::building_height_mm(model) / 1000.0;
            let steel_ratio = analysis::steel_height_ratio(model);
            Some(sepika_load::ai::approx_t(height_m, steel_ratio))
        }
        AiMode::SemiPrecise => design_period,
    };

    let Some(t) = t else {
        notices.push(
            "精算周期(固有値解析)が選択されていますが固有値解析が未実行です。\
             解析タブの固有値解析を先に実行してください\
             (EX/EY の旧 Auto 水平力は除去されます)。"
                .to_string(),
        );
        return AutoLoadComputeResult { cases, notices };
    };

    for (dir, name) in STANDARD_SEISMIC_AUTO_CASES {
        let cfg = analysis::SeismicCfg {
            dir,
            mode: settings.ai_mode,
            z: settings.z,
            soil: settings.soil,
            c0: settings.c0,
        };
        match analysis::build_seismic_load_case_from_model(model, cfg, t) {
            Ok(lc) => cases.push(AutoLoadCaseContent {
                name,
                kind: LoadCaseKind::Seismic,
                nodal: lc.nodal,
                member: lc.member,
            }),
            Err(error) => notices.push(format!("{name} の Ai 地震力を再生成できません: {error}")),
        }
    }

    AutoLoadComputeResult { cases, notices }
}

/// 標準 EX/EY の Ai 再生成失敗時に、旧 Auto 水平力を除去する同期内容を補う。
pub fn clear_failed_tip_seismic_cases(model: &Model, result: &mut AutoLoadComputeResult) {
    let complete = STANDARD_SEISMIC_AUTO_CASES.into_iter().all(|(_, name)| {
        result
            .cases
            .iter()
            .any(|case| case.name == name && !(case.nodal.is_empty() && case.member.is_empty()))
    });
    if complete {
        return;
    }
    result
        .cases
        .retain(|case| !matches!(case.name, EX_CASE_NAME | EY_CASE_NAME));
    for (_, name) in STANDARD_SEISMIC_AUTO_CASES {
        if auto_load_case_index(model, name)
            .is_some_and(|index| model.load_cases[index].kind == LoadCaseKind::Seismic)
        {
            result.cases.push(AutoLoadCaseContent {
                name,
                kind: LoadCaseKind::Seismic,
                nodal: Vec::new(),
                member: Vec::new(),
            });
        }
    }
}

/// 重力(DL/LL/LL地震用)＋地震(EX/EY)の自動生成内容を計算する（モデルは書き換えない）。
pub fn compute_auto_load_cases(
    model: &Model,
    settings: &AnalysisSettings,
    design_period: Option<f64>,
) -> Result<AutoLoadComputeResult, crate::error::JobError> {
    sepika_load::floor::validate_one_way_directions(model)
        .map_err(|e| crate::error::JobError::InvalidInput(e.to_string()))?;
    let gravity = compute_gravity_auto_load_cases(model)?;
    let mut seismic = compute_seismic_auto_load_cases(model, settings, design_period);
    clear_failed_tip_seismic_cases(model, &mut seismic);
    Ok(AutoLoadComputeResult {
        cases: gravity.cases.into_iter().chain(seismic.cases).collect(),
        notices: seismic.notices,
    })
}

/// `cases` の内容を model の同名ケースへ Auto 分として書き込む（無ければ作成）。undo なし。
pub fn apply_auto_load_cases(model: &mut Model, cases: &[AutoLoadCaseContent]) {
    use sepika_core::ids::LoadCaseId;

    for case in cases {
        if !case
            .nodal
            .iter()
            .all(|l| l.node.index() < model.nodes.len())
            || !case.member.iter().all(|l| model.element(l.elem).is_some())
        {
            continue;
        }

        let empty = case.nodal.is_empty() && case.member.is_empty();
        if let Some(idx) = auto_load_case_index(model, case.name) {
            model.load_cases[idx].apply_generated_kind(case.kind);
            model.load_cases[idx].replace_auto_loads(case.nodal.clone(), case.member.clone());
        } else if !empty {
            let new_id = LoadCaseId(model.load_cases.len() as u32);
            let mut lc = LoadCase {
                origin: sepika_core::model::LoadCaseOrigin::Generated,
                id: new_id,
                name: case.name.to_string(),
                kind: case.kind,
                nodal: Vec::new(),
                member: Vec::new(),
            };
            lc.replace_auto_loads(case.nodal.clone(), case.member.clone());
            model.load_cases.push(lc);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sepika_core::ids::{FloorRegionId, NodeId, SectionId, StoryId};
    use sepika_core::model::SlabPlate;
    use sepika_core::model::{
        AreaLoad, DistributionMethod, ElementData, ElementKind, EndCondition, FloorRegion,
        ForceRegime, FrameSectionUse, LocalAxis, Node,
    };
    use sepika_core::model::{
        LoadSource, LoadTransfer, RegionAnchor, Slab, SlabShape, SlabTipLoad, TipLoadDirection,
    };
    use sepika_core::model::{Section, StandardFloorLoad, Story};

    #[test]
    fn rounded_partial_supplied_gravity_returns_reason_without_partial_cases() {
        use sepika_core::ids::MaterialId;
        use sepika_core::model::{Material, MaterialCategory, PropertyBasis};
        use sepika_core::section_shape::SectionShape;
        let mut model = make_square_slab_model();
        model.materials.push(Material {
            id: MaterialId(0),
            name: "SN400B".into(),
            category: MaterialCategory::Steel,
            young: 205000.0,
            poisson: 0.3,
            density: 7.85e-9,
            shear: None,
            fc: None,
            fy: Some(235.0),
            concrete_class: Default::default(),
            strength_factor: None,
        });
        for (id, root_r) in [(0, Some(13.0)), (1, None)] {
            let mut sec = SectionShape::SteelH {
                height: 400.0,
                width: 200.0,
                web_thick: 8.0,
                flange_thick: 13.0,
                root_r,
            }
            .input_section(SectionId(id), format!("H{id}"))
            .unwrap();
            sec.frame_use = Some(sepika_core::model::FrameSectionUse::Girder);
            sec.material = Some(MaterialId(0));
            sec.area = 8184.0;
            sec.property_basis.area = PropertyBasis::Supplied;
            model.sections.push(sec);
            model.elements[id as usize].section = Some(SectionId(id));
        }
        resolve_massless_slab_sections(&mut model);
        let before = model.clone();
        let error = compute_gravity_auto_load_cases(&model)
            .err()
            .expect("部分成功なし")
            .to_string();
        assert!(error.contains("フィレット"), "{error}");
        assert_eq!(model.load_cases, before.load_cases);
        assert_eq!(model.stories, before.stories);
        assert_eq!(model.nodes, before.nodes);
        for elem in &mut model.elements {
            elem.section = Some(SectionId(0));
        }
        model.sections[1].frame_use = Some(sepika_core::model::FrameSectionUse::Beam);
        model
            .unassigned_beams
            .push(sepika_core::model::SecondaryMember {
                id: sepika_core::ids::SecondaryMemberId(0),
                section: Some(SectionId(1)),
                ends: sepika_core::model::SecondaryMemberEnds::Supported([
                    sepika_core::model::SecondaryMemberAnchor {
                        support: sepika_core::model::SupportMemberId::Primary(ElemId(0)),
                        position: 0.5,
                    },
                    sepika_core::model::SecondaryMemberAnchor {
                        support: sepika_core::model::SupportMemberId::Primary(ElemId(2)),
                        position: 0.5,
                    },
                ]),
                ..Default::default()
            });
        let error = compute_gravity_auto_load_cases(&model)
            .err()
            .expect("二次質量の部分成功なし")
            .to_string();
        assert!(error.contains("フィレット"), "{error}");
        assert_eq!(model.load_cases, before.load_cases);
        assert_eq!(model.stories, before.stories);
    }

    fn resolve_massless_slab_sections(model: &mut Model) {
        use sepika_core::ids::MaterialId;
        use sepika_core::model::{Material, MaterialCategory};
        let material_id = MaterialId(model.materials.len() as u32);
        model.materials.push(Material {
            id: material_id,
            name: "自重除外".into(),
            category: MaterialCategory::Steel,
            young: 205000.0,
            poisson: 0.3,
            density: 0.0,
            shear: None,
            fc: None,
            fy: Some(235.0),
            concrete_class: Default::default(),
            strength_factor: None,
        });
        let section_id = SectionId(model.sections.len() as u32);
        let mut section = sepika_core::section_shape::SectionShape::RcSlab { thickness: 100.0 }
            .to_section(section_id, "自重除外床板".into());
        section.frame_use = Some(sepika_core::model::FrameSectionUse::Slab);
        section.material = Some(material_id);
        model.sections.push(section);
        for section in &mut model.sections {
            if section.material.is_none() {
                section.material = Some(material_id);
            }
        }
        let frame_id = SectionId(model.sections.len() as u32);
        let mut frame = sepika_core::section_shape::SectionShape::SteelFlatBar {
            width: 200.,
            thick: 400.,
        }
        .to_section(frame_id, "自重除外支持梁".into());
        frame.material = Some(material_id);
        frame.frame_use = Some(sepika_core::model::FrameSectionUse::Girder);
        model.sections.push(frame);
        for element in &mut model.elements {
            if element.kind.is_weight_frame() && element.section.is_none() {
                element.section = Some(frame_id);
            }
        }
        if model.stories.is_empty() {
            model.stories.push(sepika_core::model::Story::new(
                sepika_core::ids::StoryId(0),
                "基準階".into(),
                Some(0.),
                Some(0.),
            ));
            model.stories.push(sepika_core::model::Story::new(
                sepika_core::ids::StoryId(1),
                "上階".into(),
                Some(3000.),
                Some(0.),
            ));
        }
        for slab in &mut model.slabs {
            slab.reference_story = Some(sepika_core::ids::StoryId(0));
            slab.vertical_eccentricity_mm = Some(0.);
            slab.plate.section = Some(section_id);
        }
    }

    fn make_square_slab_model() -> Model {
        let mk_node = |id: u32, x: f64, y: f64| Node {
            id: NodeId(id),
            coord: [x, y, 0.0],
            restraint: Default::default(),
            mass: None,
            story: None,
            support_spring: None,
        };
        let nodes = vec![
            mk_node(0, 0.0, 0.0),
            mk_node(1, 4000.0, 0.0),
            mk_node(2, 4000.0, 4000.0),
            mk_node(3, 0.0, 4000.0),
        ];
        let mk_beam = |id: u32, i: u32, j: u32| ElementData {
            id: ElemId(id),
            kind: ElementKind::Beam,
            nodes: [NodeId(i), NodeId(j)].into_iter().collect(),
            section: None,
            local_axis: LocalAxis {
                ref_vector: [0.0, 0.0, 1.0],
            },
            end_cond: [EndCondition::Fixed, EndCondition::Fixed],
            force_regime: ForceRegime::default(),
            rigid_zone: Default::default(),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            plastic_zone: None,
            spring: None,
        };
        let elements = vec![
            mk_beam(0, 0, 1),
            mk_beam(1, 1, 2),
            mk_beam(2, 2, 3),
            mk_beam(3, 3, 0),
        ];
        let mut model = Model {
            nodes,
            elements,
            ..Default::default()
        };
        let slab_id = model.add_enclosed_slab_from_nodes(
            &[NodeId(0), NodeId(1), NodeId(2), NodeId(3)],
            SlabPlate {
                top_reinforcement: None,
                section: None,
                loads: vec![AreaLoad {
                    kind: "DL".into(),
                    value: 0.005,
                }],
                usage: None,
                method: DistributionMethod::TriTrapezoid,
                one_way: None,
            },
        );
        let mut region = FloorRegion::new(
            FloorRegionId(0),
            vec![NodeId(0), NodeId(1), NodeId(2), NodeId(3)],
        );
        region.slab_ids.push(slab_id);
        model.floor_regions.push(region);
        model
    }

    #[test]
    fn issue561_gravity_auto_loads_preserve_true_area_and_support_edges() {
        use sepika_load::floor::{
            distribute_slab_resolved, distribute_slab_w_with_diagnostics, LoadTarget,
        };
        for (points, area_mm2, polygon) in [
            (
                [[0., 0.], [1000., 0.], [1500., 1000.], [500., 1000.]],
                1e6,
                true,
            ),
            (
                [[0., 0.], [4000., 0.], [4000., 3000.], [0., 3000.]],
                12e6,
                false,
            ),
        ] {
            for angle in [0_f64, std::f64::consts::PI / 6.] {
                for support_reverse in [false, true] {
                    let mut model = make_square_slab_model();
                    for (node, [x, y]) in model.nodes.iter_mut().zip(points) {
                        node.coord = [
                            x * angle.cos() - y * angle.sin() + 1e6,
                            x * angle.sin() + y * angle.cos() - 2e6,
                            0.,
                        ];
                    }
                    if support_reverse {
                        for element in &mut model.elements {
                            element.nodes.reverse();
                        }
                        for region in &mut model.floor_assignment_regions.regions {
                            for edge in &mut region.boundary {
                                edge.span = [1. - edge.span[0], 1. - edge.span[1]];
                            }
                        }
                    }
                    model.slabs[0].plate.loads[0].value = 0.003;
                    resolve_massless_slab_sections(&mut model);
                    let result = distribute_slab_w_with_diagnostics(
                        &model,
                        &model.slabs[0],
                        0.003,
                        Default::default(),
                    )
                    .unwrap();
                    assert_eq!(result.polygon.is_some(), polygon);
                    if let Some(d) = result.polygon {
                        assert!((d.polygon_area_mm2 - area_mm2).abs() < 1e-5);
                    }
                    let resolved =
                        distribute_slab_resolved(&model, &model.slabs[0], 0.003).unwrap();
                    assert!(
                        (resolved.iter().map(|l| l.cmq.q_i + l.cmq.q_j).sum::<f64>()
                            - area_mm2 * 0.003)
                            .abs()
                            < 1e-6
                    );
                    assert!(resolved
                        .iter()
                        .all(|l| matches!(l.target, LoadTarget::Span { .. })));
                    let gravity = compute_gravity_auto_load_cases(&model).unwrap();
                    let dl = gravity
                        .cases
                        .iter()
                        .find(|c| c.name == DL_CASE_NAME)
                        .unwrap();
                    let mut force_n = 0.;
                    for load in &dl.member {
                        assert!(model.elements.iter().any(|e| e.id == load.elem));
                        force_n += match load.kind {
                            sepika_core::model::MemberLoadKind::Distributed { a, b, w1, w2 } => {
                                (b - a) * (w1 + w2) / 2.
                            }
                            sepika_core::model::MemberLoadKind::Point { p, .. } => p,
                        };
                    }
                    force_n += dl.nodal.iter().map(|l| -l.values[2]).sum::<f64>();
                    assert!((force_n.abs() - area_mm2 * 0.003).abs() < 1e-6, "{force_n}");
                }
            }
        }
    }

    fn tip_model() -> Model {
        let mut section = sepika_core::section_shape::SectionShape::SteelFlatBar {
            width: 200.0,
            thick: 400.0,
        }
        .to_section(SectionId(0), "取付き大梁".into());
        section.frame_use = Some(sepika_core::model::FrameSectionUse::Girder);
        let node = |id, x| Node {
            id: NodeId(id),
            coord: [x, 0.0, 0.0],
            restraint: Default::default(),
            mass: None,
            story: None,
            support_spring: None,
        };
        let mut model = Model {
            nodes: vec![node(0, 0.0), node(1, 8000.0)],
            elements: vec![ElementData {
                id: ElemId(0),
                kind: ElementKind::Beam,
                nodes: [NodeId(0), NodeId(1)].into_iter().collect(),
                section: Some(section.id),
                local_axis: LocalAxis {
                    ref_vector: [0.0, 0.0, 1.0],
                },
                end_cond: [EndCondition::Fixed; 2],
                force_regime: ForceRegime::default(),
                rigid_zone: Default::default(),
                end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
                plastic_zone: None,
                spring: None,
            }],
            sections: vec![section],
            load_cases: sepika_core::model::default_load_cases(),
            ..Default::default()
        };
        model.load_cases.push(LoadCase {
            origin: Default::default(),
            id: LoadCaseId(5),
            name: "独自".into(),
            kind: LoadCaseKind::Other,
            nodal: Vec::new(),
            member: Vec::new(),
        });
        model.slabs.push(Slab {
            id: sepika_core::ids::SlabId(0),
            shape: SlabShape::Attached {
                anchor: RegionAnchor::Line {
                    nodes: [NodeId(0), NodeId(1)],
                    span: [0.25, 0.75],
                    transfer: LoadTransfer::Anchor,
                },
                extent: [1500.0, 1500.0],
            },
            plate: SlabPlate {
                loads: vec![AreaLoad {
                    kind: "DL".into(),
                    value: 0.005,
                }],
                ..Default::default()
            },
            reference_story: None,
            vertical_eccentricity_mm: None,
            tip_loads: vec![SlabTipLoad {
                case: LoadCaseId(0),
                intensity: 2.0,
                direction: TipLoadDirection::NegZ,
            }],
        });
        model
    }

    #[test]
    fn gravity_reports_unresolved_secondary_reactions_even_without_walls() {
        use sepika_core::ids::{MaterialId, SecondaryMemberId};
        use sepika_core::model::{
            Material, MaterialCategory, SecondaryMember, SecondaryMemberEnds,
        };
        let mut model = tip_model();
        model.slabs.clear();
        model.materials.push(Material {
            id: MaterialId(0),
            name: "SN400".into(),
            category: MaterialCategory::Steel,
            young: 205_000.0,
            poisson: 0.3,
            density: 7.85e-9,
            shear: None,
            fc: None,
            fy: Some(235.0),
            concrete_class: Default::default(),
            strength_factor: None,
        });
        model.sections[0].material = Some(MaterialId(0));
        model.sections.push(Section {
            id: SectionId(1),
            name: "J".into(),
            frame_use: Some(FrameSectionUse::Beam),
            ..model.sections[0].clone()
        });
        let key = SecondaryMemberId(17);
        model.unassigned_beams.push(SecondaryMember {
            id: key,
            ends: SecondaryMemberEnds::Detached([[0., 0., 0.], [0., 3000., 0.]]),
            ..Default::default()
        });
        assert!(compute_gravity_auto_load_cases(&model).is_ok());
        model.unassigned_beams[0].section = Some(SectionId(1));
        let before = model.clone();
        let diagnostic = sepika_load::cascade::solve(&model, |_| 0.0, true).unwrap();
        assert_eq!(diagnostic.unresolved, [key]);
        assert!(diagnostic.members[&key].reactions[1] > 0.0);
        let reason = compute_gravity_auto_load_cases(&model)
            .err()
            .unwrap()
            .to_string();
        assert!(
            reason.contains("二次部材 [17]") && reason.contains("非零反力"),
            "{reason}"
        );
        assert!(model.eq_ignoring_dofmap(&before));
    }

    #[test]
    fn unloaded_line_attachment_needs_no_load_receiver_but_tip_and_surface_loads_do() {
        let mut model = tip_model();
        model.elements.clear();
        resolve_massless_slab_sections(&mut model);
        let before = model.clone();
        assert!(compute_tip_loads(&model).is_err());
        let gravity = compute_gravity_auto_load_cases(&model)
            .err()
            .unwrap()
            .to_string();
        assert!(
            gravity.contains("Slab 0") && gravity.contains("荷重支持先が欠落"),
            "{gravity}"
        );
        assert!(compute_gravity_for_load_sync(&model).0.is_none());
        assert!(model.eq_ignoring_dofmap(&before));

        model.slabs[0].plate.loads.clear();
        model.slabs[0].tip_loads.clear();
        let cases = compute_gravity_auto_load_cases(&model).unwrap();
        assert!(cases
            .cases
            .iter()
            .all(|c| c.member.is_empty() && c.nodal.is_empty()));
        assert!(compute_tip_loads(&model)
            .unwrap()
            .iter()
            .all(|(_, loads)| loads.is_empty()));
    }

    fn two_tip_slabs() -> Model {
        use sepika_core::{ids::SlabId, model::FrameSectionUse};

        let mut model = tip_model();
        for (id, x) in [(2, 0.0), (3, 8000.0)] {
            model.nodes.push(Node {
                id: NodeId(id),
                coord: [x, 3000.0, 0.0],
                ..model.nodes[0].clone()
            });
        }
        let column = SectionId(1);
        model.sections.push(Section {
            id: column,
            name: "柱".into(),
            frame_use: Some(FrameSectionUse::Column),
            ..model.sections[0].clone()
        });
        model.elements.push(ElementData {
            id: ElemId(1),
            nodes: [NodeId(2), NodeId(3)].into_iter().collect(),
            ..model.elements[0].clone()
        });
        model.slabs.push(Slab {
            id: SlabId(1),
            shape: SlabShape::Attached {
                anchor: RegionAnchor::Line {
                    nodes: [NodeId(2), NodeId(3)],
                    span: [0.25, 0.75],
                    transfer: LoadTransfer::Anchor,
                },
                extent: [1500.0; 2],
            },
            ..model.slabs[0].clone()
        });
        model
    }

    #[test]
    fn zero_tip_line_does_not_block_an_independent_tip_load() {
        let expected = compute_tip_loads(&tip_model()).unwrap();
        assert_eq!(expected[0].1.len(), 1);
        let mut model = two_tip_slabs();
        for section in [None, Some(SectionId(1))] {
            model.elements[1].section = section;
            model.slabs[1].tip_loads[0].intensity = 0.0;
            assert_eq!(compute_tip_loads(&model).unwrap(), expected);

            model.slabs[1].tip_loads[0].intensity = 1.0;
            let reason = compute_tip_loads(&model).unwrap_err().to_string();
            for detail in ["Slab 1:", "支持部材 1", "大梁用途"] {
                assert!(reason.contains(detail), "{reason}");
            }
        }
    }

    #[test]
    fn tip_sync_is_atomic_per_case_and_clears_rejected_case_loads() {
        let mut model = two_tip_slabs();
        let case_a = LoadCaseId(0);
        let case_b = LoadCaseId(5);
        model.slabs[1].tip_loads[0].case = case_b;
        let initial = compute_tip_loads(&model).unwrap();
        apply_tip_loads(&mut model, initial);
        let old_a = model.load_cases[case_a.index()].member.clone();
        let old_b = model.load_cases[case_b.index()].member.clone();
        assert_eq!((old_a.len(), old_b.len()), (1, 1));
        let manual = MemberLoad::manual(
            ElemId(1),
            [0.0, 0.0, -1.0],
            MemberLoadKind::Point { a: 500.0, p: 100.0 },
        );
        model.load_cases[case_b.index()].member.push(manual.clone());
        model.elements[1].section = Some(SectionId(1));

        let before = model.clone();
        let sync = compute_tip_load_sync(&model);
        assert!(model.eq_ignoring_dofmap(&before));
        let [(rejected, reason)] = sync.failures.as_slice() else {
            panic!("{:?}", sync.failures);
        };
        assert_eq!(*rejected, case_b);
        assert!(
            reason.contains("Slab 1:") && reason.contains("大梁用途"),
            "{reason}"
        );
        assert!(compute_tip_loads(&model).is_err());
        apply_tip_loads(&mut model, sync.updates);
        assert_eq!(model.load_cases[case_a.index()].member, old_a);
        assert_eq!(model.load_cases[case_b.index()].member, [manual]);
        assert_eq!(model.slabs, before.slabs);
        assert_eq!(model.elements, before.elements);

        model.slabs[1].tip_loads[0].case = case_a;
        let sync = compute_tip_load_sync(&model);
        assert_eq!(sync.failures[0].0, case_a);
        apply_tip_loads(&mut model, sync.updates);
        assert!(model.load_cases[case_a.index()].member.is_empty());
    }

    #[test]
    fn public_preparation_errors_keep_only_complete_load_cases() {
        use crate::prepare::{prepare_model, prepare_model_for_analysis};
        use sepika_core::model::SlabUsage;

        let mut model = two_tip_slabs();
        resolve_massless_slab_sections(&mut model);
        model.slabs[0].plate.usage = Some(SlabUsage::Office);
        let independent = LoadCaseId(5);
        let dl_tip = model.slabs[0].tip_loads[0].clone();
        for case in [LoadCaseId(1), LoadCaseId(2), independent] {
            model.slabs[0].tip_loads.push(SlabTipLoad {
                case,
                ..dl_tip.clone()
            });
        }
        let settings = AnalysisSettings::default();
        assert!(prepare_model_for_analysis(&mut model, &settings, None).is_ok());
        let manual = NodalLoad::manual(NodeId(0), [0., 0., -500., 0., 0., 0.]);
        for case in &mut model.load_cases[..3] {
            assert!(case
                .member
                .iter()
                .any(|load| load.source == LoadSource::Auto));
            assert!(case
                .member
                .iter()
                .any(|load| load.source == LoadSource::SlabTip));
            case.nodal.push(manual.clone());
            case.nodal.push(NodalLoad {
                source: LoadSource::WallSelfWeight,
                ..manual.clone()
            });
        }
        for (surface, change_kind, rename, bad_live_frame) in [
            (false, false, false, false),
            (false, true, false, false),
            (true, false, false, false),
            (true, true, false, false),
            (false, false, true, false),
            (true, false, false, true),
        ] {
            let mut model = model.clone();
            let support = model.elements[1].section;
            model.elements[1].section = Some(SectionId(1));
            model.slabs[0].plate.usage = Some(SlabUsage::Classroom);
            if change_kind {
                model.load_cases[if surface { 1 } else { 0 }].kind = LoadCaseKind::Other;
            }
            if rename {
                model.load_cases[0].name = "改名した固定荷重".into();
            }
            for tip in &mut model.slabs[0].tip_loads {
                tip.intensity = 3.0;
            }
            if surface {
                model.slabs[1].tip_loads[0].intensity = 0.0;
            } else {
                model.slabs[1].plate.loads.clear();
            }
            if bad_live_frame {
                model.slabs[1].plate.usage = Some(SlabUsage::Custom {
                    floor: 0.0,
                    beam: 0.0,
                    frame: 0.001,
                    seismic: 0.0,
                });
            }
            model.validate_story_structure_inputs().unwrap();
            assert_eq!(compute_gravity_auto_load_cases(&model).is_err(), surface);
            let before = model.clone();
            for entry in [false, true] {
                let mut model = before.clone();
                let result = if entry {
                    prepare_model_for_analysis(&mut model, &settings, None)
                } else {
                    prepare_model(&mut model, &settings, None, false)
                };
                let reason = result.err().unwrap().to_string();
                assert!(
                    reason.contains("Slab 1:") && reason.contains("大梁用途"),
                    "{reason}"
                );
                for case in &model.load_cases[..3] {
                    if case.id == LoadCaseId(0) || (bad_live_frame && case.id == LoadCaseId(1)) {
                        assert!(case.member.is_empty(), "{}", case.name);
                        assert_eq!(case.kind, before.load_cases[case.id.index()].kind);
                        assert_eq!(case.name, before.load_cases[case.id.index()].name);
                    } else {
                        let auto_n: f64 = case
                            .member
                            .iter()
                            .filter_map(|load| match (load.source, &load.kind) {
                                (
                                    LoadSource::Auto,
                                    MemberLoadKind::Distributed { a, b, w1, w2 },
                                ) => Some((b - a) * (w1 + w2) / 2.0),
                                _ => None,
                            })
                            .sum();
                        // 教室の骨組用 2100、地震用 1100 N/m² を 6 m² に載荷する。
                        let expected_n = if case.id == LoadCaseId(1) {
                            12_600.0
                        } else {
                            6_600.0
                        };
                        assert!(
                            (auto_n - expected_n).abs() < 1e-6,
                            "{}: {auto_n}",
                            case.name
                        );
                        assert!(case
                            .member
                            .iter()
                            .any(|load| load.source == LoadSource::SlabTip
                                && matches!(
                                    load.kind,
                                    MemberLoadKind::Distributed {
                                        w1: 3.0,
                                        w2: 3.0,
                                        ..
                                    }
                                )));
                    }
                    assert_eq!(case.nodal.as_slice(), std::slice::from_ref(&manual));
                }
                let [tip] = model.load_cases[independent.index()].member.as_slice() else {
                    panic!("独立ケースには有効な先端荷重が一つ残る");
                };
                assert_eq!((tip.source, tip.elem), (LoadSource::SlabTip, ElemId(0)));
                assert!(matches!(
                    tip.kind,
                    MemberLoadKind::Distributed {
                        w1: 3.0,
                        w2: 3.0,
                        ..
                    }
                ));
                assert_eq!(model.slabs, before.slabs);
                assert_eq!(model.nodes, before.nodes);
                assert_eq!(model.elements, before.elements);
                assert_eq!(
                    model.floor_assignment_regions,
                    before.floor_assignment_regions
                );
                let rejected = model.clone();
                assert!(prepare_model_for_analysis(&mut model, &settings, None).is_err());
                assert!(model.eq_ignoring_dofmap(&rejected));
                model.elements[1].section = support;
                assert!(prepare_model_for_analysis(&mut model, &settings, None).is_ok());
            }
        }
    }

    #[test]
    fn failed_ai_clears_both_directions_and_keeps_manual() {
        let mut model = tip_model();
        model.slabs[0].tip_loads[0].case = LoadCaseId(3);
        model.load_cases[3]
            .nodal
            .push(NodalLoad::auto(NodeId(0), [100.0, 0.0, 0.0, 0.0, 0.0, 0.0]));
        model.load_cases[4]
            .nodal
            .push(NodalLoad::auto(NodeId(0), [0.0, 200.0, 0.0, 0.0, 0.0, 0.0]));
        let mut result =
            compute_seismic_auto_load_cases(&model, &AnalysisSettings::default(), None);
        clear_failed_tip_seismic_cases(&model, &mut result);
        assert_eq!(result.cases.len(), 2);
        assert_eq!(result.cases[0].name, EX_CASE_NAME);
        apply_auto_load_cases(&mut model, &result.cases);
        let tip_loads = compute_tip_loads(&model).unwrap();
        apply_tip_loads(&mut model, tip_loads);
        assert!(crate::compute::missing_seismic_horizontal_load(
            &model.load_cases[3]
        ));
        assert!(model.load_cases[4].nodal.is_empty());

        model.load_cases[3].nodal.push(NodalLoad::manual(
            NodeId(0),
            [50.0, 0.0, 0.0, 0.0, 0.0, 0.0],
        ));
        assert!(crate::compute::missing_seismic_horizontal_load(
            &model.load_cases[3]
        ));

        model.slabs.clear();
        model.load_cases[3]
            .nodal
            .push(NodalLoad::auto(NodeId(0), [100.0, 0.0, 0.0, 0.0, 0.0, 0.0]));
        model.load_cases[4]
            .nodal
            .push(NodalLoad::auto(NodeId(0), [0.0, 200.0, 0.0, 0.0, 0.0, 0.0]));
        let mut partial = AutoLoadComputeResult {
            cases: vec![AutoLoadCaseContent {
                name: EX_CASE_NAME,
                kind: LoadCaseKind::Seismic,
                nodal: vec![NodalLoad::auto(NodeId(0), [20.0, 0.0, 0.0, 0.0, 0.0, 0.0])],
                member: Vec::new(),
            }],
            notices: Vec::new(),
        };
        clear_failed_tip_seismic_cases(&model, &mut partial);
        assert_eq!(partial.cases[1].name, EY_CASE_NAME);
        apply_auto_load_cases(&mut model, &partial.cases);
        assert!(model.load_cases[3]
            .nodal
            .iter()
            .all(|load| load.source != LoadSource::Auto));
        assert!(model.load_cases[3]
            .nodal
            .iter()
            .any(|load| load.source == LoadSource::Manual));
        assert!(model.load_cases[4].nodal.is_empty());
    }

    #[test]
    fn prepare_does_not_keep_old_ai_when_tip_ex_has_no_stories() {
        let mut model = tip_model();
        model.slabs[0].tip_loads[0].case = LoadCaseId(3);
        model.load_cases[3]
            .nodal
            .push(NodalLoad::auto(NodeId(0), [100.0, 0.0, 0.0, 0.0, 0.0, 0.0]));
        resolve_massless_slab_sections(&mut model);
        crate::prepare::prepare_model_for_analysis(&mut model, &AnalysisSettings::default(), None)
            .unwrap();
        assert!(crate::compute::missing_seismic_horizontal_load(
            &model.load_cases[3]
        ));
        assert!(model.load_cases[3]
            .member
            .iter()
            .any(|load| load.source == LoadSource::SlabTip));
    }

    #[test]
    fn direct_tip_load_calculation_rejects_invalid_attached_slabs_without_panicking() {
        let base = tip_model();
        let mut models = vec![];
        for (span, extent) in [
            ([0.5, 0.5], [0.0; 2]),
            ([0.25, 0.75], [1000.0, -1000.0]),
            ([0.25, 0.75], [f64::NAN, 1000.0]),
            ([f64::INFINITY, 0.75], [1000.0; 2]),
        ] {
            let mut model = base.clone();
            model.slabs[0].shape = SlabShape::Attached {
                anchor: RegionAnchor::Line {
                    nodes: [NodeId(0), NodeId(1)],
                    span,
                    transfer: LoadTransfer::Anchor,
                },
                extent,
            };
            models.push(model);
        }
        let mut missing_reference = base.clone();
        missing_reference.nodes.pop();
        models.push(missing_reference);
        for value in [f64::NAN, f64::INFINITY, 0.0] {
            let mut model = base.clone();
            model.nodes[1].coord[0] = value;
            models.push(model);
        }
        let mut missing_support = base.clone();
        missing_support.elements.clear();
        models.push(missing_support);
        let mut ambiguous_support = base;
        let mut duplicate = ambiguous_support.elements[0].clone();
        duplicate.id = ElemId(1);
        ambiguous_support.elements.push(duplicate);
        models.push(ambiguous_support);
        for model in models {
            let expected = model.validate_attached_slabs().unwrap_err().to_string();
            let result = compute_tip_loads(&model);
            let Err(crate::error::JobError::InvalidInput(actual)) = result else {
                panic!("共通の理由付き入力エラーで拒否すること");
            };
            assert_eq!(actual, expected);
        }
    }

    #[test]
    fn short_tip_load_spans_preserve_actual_supports_and_resultant_across_split_and_reversal() {
        for split in [false, true] {
            for cross in [false, true] {
                for sign in [1.0, -1.0] {
                    for reversed in [false, true] {
                        let mut model = tip_model();
                        model.nodes[1].coord[0] = 4000.0;
                        if split {
                            let mut middle = model.nodes[0].clone();
                            middle.id = NodeId(2);
                            middle.coord[0] = 2000.0;
                            model.nodes.push(middle);
                            model.elements[0].nodes = vec![NodeId(0), NodeId(2)].into();
                            let mut second = model.elements[0].clone();
                            second.id = ElemId(1);
                            second.nodes = vec![NodeId(2), NodeId(1)].into();
                            model.elements.push(second);
                        }
                        let span = if cross {
                            [0.4995, 0.5005]
                        } else {
                            [0.5, 0.501]
                        };
                        model.slabs[0].shape = SlabShape::Attached {
                            anchor: RegionAnchor::Line {
                                nodes: if reversed {
                                    [NodeId(1), NodeId(0)]
                                } else {
                                    [NodeId(0), NodeId(1)]
                                },
                                span: if reversed {
                                    [1.0 - span[1], 1.0 - span[0]]
                                } else {
                                    span
                                },
                                transfer: LoadTransfer::Anchor,
                            },
                            extent: [if reversed {
                                -sign * 1000.0
                            } else {
                                sign * 1000.0
                            }; 2],
                        };
                        assert_eq!(model.validate_attached_slabs(), Ok(()));
                        let supports = model.attached_slab_supports(&model.slabs[0]).unwrap();
                        let loads = compute_tip_loads(&model).unwrap();
                        let expected = if split && cross {
                            vec![(ElemId(0), 1998.0, 2000.0), (ElemId(1), 0.0, 2.0)]
                        } else if split {
                            vec![(ElemId(1), 0.0, 4.0)]
                        } else if cross {
                            vec![(ElemId(0), 1998.0, 2002.0)]
                        } else {
                            vec![(ElemId(0), 2000.0, 2004.0)]
                        };
                        assert_eq!(supports.len(), expected.len());
                        assert_eq!(loads[0].1.len(), expected.len());
                        let mut total_n = 0.0;
                        for (elem, expected_a, expected_b) in expected {
                            let support = supports
                                .iter()
                                .find(|support| support.elem == elem)
                                .unwrap();
                            let beam_length_mm = if split { 2000.0 } else { 4000.0 };
                            assert!(
                                (support.span[0].min(support.span[1])
                                    - expected_a / beam_length_mm)
                                    .abs()
                                    < 1e-10
                            );
                            assert!(
                                (support.span[0].max(support.span[1])
                                    - expected_b / beam_length_mm)
                                    .abs()
                                    < 1e-10
                            );
                            assert!(
                                (support.fraction - if split && cross { 0.5 } else { 1.0 }).abs()
                                    < 1e-10
                            );
                            let load = loads[0].1.iter().find(|load| load.elem == elem).unwrap();
                            let MemberLoadKind::Distributed { a, b, w1, w2 } = load.kind else {
                                panic!("実梁区間への分布荷重");
                            };
                            assert!((a - expected_a).abs() < 1e-8);
                            assert!((b - expected_b).abs() < 1e-8);
                            assert!((w1 - 2.0).abs() < 1e-8);
                            assert!((w2 - 2.0).abs() < 1e-8);
                            total_n += (w1 + w2) / 2.0 * (b - a);
                        }
                        assert!((total_n - 8.0).abs() < 1e-8);
                    }
                }
            }
        }
    }

    #[test]
    fn tip_resultant_is_preserved_on_slightly_inclined_actual_supports() {
        for split in [false, true] {
            for reversed in [false, true] {
                let mut model = tip_model();
                model.nodes[1].coord[0] = 4000.0;
                for (id, coord) in [
                    (2, [0.0, -5.0, 0.0]),
                    (3, [4000.0, 5.0, 6.0]),
                    (4, [2000.0, 0.0, 3.0]),
                ] {
                    let mut node = model.nodes[0].clone();
                    node.id = NodeId(id);
                    node.coord = coord;
                    model.nodes.push(node);
                }
                model.elements[0].nodes = if split {
                    vec![NodeId(2), NodeId(4)]
                } else {
                    vec![NodeId(2), NodeId(3)]
                }
                .into();
                if split {
                    let mut second = model.elements[0].clone();
                    second.id = ElemId(1);
                    second.nodes = vec![NodeId(4), NodeId(3)].into();
                    model.elements.push(second);
                }
                model.slabs[0].shape = SlabShape::Attached {
                    anchor: RegionAnchor::Line {
                        nodes: if reversed {
                            [NodeId(1), NodeId(0)]
                        } else {
                            [NodeId(0), NodeId(1)]
                        },
                        span: [0.4995, 0.5005],
                        transfer: LoadTransfer::Anchor,
                    },
                    extent: [if reversed { -1000.0 } else { 1000.0 }; 2],
                };
                let supports = model.attached_slab_supports(&model.slabs[0]).unwrap();
                let loads = compute_tip_loads(&model).unwrap();
                assert_eq!(loads[0].1.len(), if split { 2 } else { 1 });
                let mut total_n = 0.0;
                for load in &loads[0].1 {
                    let support = supports
                        .iter()
                        .find(|support| support.elem == load.elem)
                        .unwrap();
                    let MemberLoadKind::Distributed { a, b, w1, w2 } = load.kind else {
                        panic!("実梁区間への等分布");
                    };
                    let elem = model.element(load.elem).unwrap();
                    let length_mm = sepika_core::geom::vec3::dist(
                        model.nodes[elem.nodes[0].index()].coord,
                        model.nodes[elem.nodes[1].index()].coord,
                    );
                    assert!((a - length_mm * support.span[0].min(support.span[1])).abs() < 1e-8);
                    assert!((b - length_mm * support.span[0].max(support.span[1])).abs() < 1e-8);
                    assert!((support.fraction - if split { 0.5 } else { 1.0 }).abs() < 1e-10);
                    let resultant_n = (b - a) * (w1 + w2) / 2.0;
                    assert!((resultant_n - if split { 4.0 } else { 8.0 }).abs() < 1e-8);
                    total_n += resultant_n;
                }
                assert!((total_n - 8.0).abs() < 1e-8);
            }
        }
    }

    #[test]
    fn tip_input_errors_remain_distinct_from_attached_geometry_validation() {
        for intensity in [f64::NAN, f64::INFINITY, -1.0] {
            let mut model = tip_model();
            model.elements[0].section = None;
            model.slabs[0].tip_loads[0].intensity = intensity;
            assert!(compute_tip_loads(&model)
                .unwrap_err()
                .to_string()
                .contains("先端荷重強度が不正"));
        }
        let mut model = tip_model();
        model.elements[0].section = None;
        model.slabs[0].tip_loads[0].intensity = 0.0;
        model.slabs[0].tip_loads[0].case = LoadCaseId(99);
        assert!(compute_tip_loads(&model)
            .unwrap_err()
            .to_string()
            .contains("先端荷重ケースが存在しません"));
        model.slabs[0].tip_loads[0].case = LoadCaseId(0);
        model.nodes[1].coord[0] = f64::NAN;
        assert!(compute_tip_loads(&model)
            .unwrap_err()
            .to_string()
            .contains("取付き先の節点座標が非有限"));
        model.slabs[0].shape = SlabShape::Attached {
            anchor: RegionAnchor::Point(NodeId(0)),
            extent: [1000.0; 2],
        };
        assert!(compute_tip_loads(&model)
            .unwrap_err()
            .to_string()
            .contains("先端荷重の対象ではありません"));
    }

    #[test]
    fn tip_load_partial_span_adds_to_surface_once() {
        let mut model = tip_model();
        let (surface_nodal, surface) = slab_load_case_content(
            &model,
            &slab_beam_loads_with(&model, |_| 0.005, false, &beam_elem_map(&model)).unwrap(),
        );
        assert!(surface_nodal.is_empty());
        let (_, surface_w) = surface
            .iter()
            .find_map(|l| match l.kind {
                MemberLoadKind::Distributed { w1, .. } => Some((l.elem, w1)),
                _ => None,
            })
            .unwrap();
        assert!((surface_w - 7.5).abs() < 1e-9);
        let loads = compute_tip_loads(&model).unwrap();
        let tip = &loads[0].1[0];
        assert_eq!(tip.dir, [0.0, 0.0, -1.0]);
        assert!(
            matches!(tip.kind, MemberLoadKind::Distributed { a, b, w1, w2 }
            if (a - 2000.0).abs() < 1e-9 && (b - 6000.0).abs() < 1e-9
            && w1 == 2.0 && w2 == 2.0)
        );
        model.load_cases[0].replace_auto_loads(Vec::new(), surface);
        apply_tip_loads(&mut model, loads);
        let total: f64 = model.load_cases[0]
            .member
            .iter()
            .map(|load| match load.kind {
                MemberLoadKind::Distributed { w1, .. } => w1,
                _ => 0.0,
            })
            .sum();
        assert!((total - 9.5).abs() < 1e-9);
    }

    #[test]
    fn tip_load_six_directions_cases_and_resync_preserve_other_loads() {
        let mut model = tip_model();
        let directions = [
            TipLoadDirection::PosX,
            TipLoadDirection::NegX,
            TipLoadDirection::PosY,
            TipLoadDirection::NegY,
            TipLoadDirection::PosZ,
            TipLoadDirection::NegZ,
        ];
        model.slabs[0].tip_loads = directions
            .iter()
            .enumerate()
            .map(|(i, direction)| SlabTipLoad {
                case: if i % 2 == 0 {
                    LoadCaseId(3)
                } else {
                    LoadCaseId(5)
                },
                intensity: 1.0,
                direction: *direction,
            })
            .collect();
        model.load_cases[3].member.push(MemberLoad::manual(
            ElemId(0),
            [1.0, 0.0, 0.0],
            MemberLoadKind::Point { a: 100.0, p: 1.0 },
        ));
        model.load_cases[3].replace_auto_loads(
            vec![NodalLoad::auto(NodeId(0), [100.0, 0.0, 0.0, 0.0, 0.0, 0.0])],
            Vec::new(),
        );
        let loads = compute_tip_loads(&model).unwrap();
        assert_eq!(loads[3].1.len(), 3);
        assert_eq!(loads[5].1.len(), 3);
        assert_eq!(loads[3].1[0].dir, [1.0, 0.0, 0.0]);
        assert_eq!(loads[5].1[2].dir, [0.0, 0.0, -1.0]);
        apply_tip_loads(&mut model, loads);
        model.slabs[0].tip_loads.clear();
        let cleared = compute_tip_loads(&model).unwrap();
        apply_tip_loads(&mut model, cleared);
        assert_eq!(model.load_cases[3].member.len(), 1);
        assert_eq!(model.load_cases[3].member[0].source, LoadSource::Manual);
        assert_eq!(model.load_cases[3].nodal[0].values[0], 100.0);
        assert!(model.load_cases[5].member.is_empty());
    }

    #[test]
    fn tip_load_resultant_and_support_are_preserved_for_normalized_triangles_and_reversal() {
        for (extent, vertices) in [
            ([0.0, 1000.0], 3),
            ([1e-10, 1000.0], 3),
            ([1000.0, 0.0], 3),
            ([1000.0, 1e-10], 3),
            ([1000.0, 2000.0], 4),
        ] {
            for sign in [1.0, -1.0] {
                for reversed in [false, true] {
                    let mut model = tip_model();
                    model.slabs[0].shape = SlabShape::Attached {
                        anchor: RegionAnchor::Line {
                            nodes: if reversed {
                                [NodeId(1), NodeId(0)]
                            } else {
                                [NodeId(0), NodeId(1)]
                            },
                            span: [0.25, 0.75],
                            transfer: LoadTransfer::Anchor,
                        },
                        extent: if reversed {
                            [-sign * extent[1], -sign * extent[0]]
                        } else {
                            extent.map(|value| sign * value)
                        },
                    };
                    assert_eq!(model.validate_attached_slabs(), Ok(()));
                    assert_eq!(
                        model.slabs[0].boundary_coords(&model).unwrap().len(),
                        vertices
                    );
                    let supports = model.attached_slab_supports(&model.slabs[0]).unwrap();
                    assert_eq!(supports.len(), 1);
                    assert_eq!(supports[0].elem, ElemId(0));
                    assert_eq!(
                        supports[0].span,
                        if reversed { [0.75, 0.25] } else { [0.25, 0.75] }
                    );
                    assert_eq!(supports[0].fraction, 1.0);
                    let loads = compute_tip_loads(&model).unwrap();
                    assert_eq!(loads[0].1.len(), 1);
                    let load = &loads[0].1[0];
                    assert_eq!(load.elem, ElemId(0));
                    assert_eq!(load.dir, [0.0, 0.0, -1.0]);
                    let MemberLoadKind::Distributed { a, b, w1, w2 } = load.kind else {
                        panic!("取付き実梁への分布荷重");
                    };
                    assert_eq!([a, b], [2000.0, 6000.0]);
                    // 先端辺 sqrt(4000² + 1000²) mm × 2 N/mm。
                    assert!(
                        ((w1 + w2) / 2.0 * (b - a) - 8246.21125123532).abs() < 1e-6,
                        "extent={extent:?} sign={sign} reversed={reversed}"
                    );
                }
            }
        }
    }

    #[test]
    fn tip_load_requires_real_beam_and_uses_oblique_tip_length() {
        let mut model = tip_model();
        if let SlabShape::Attached { extent, .. } = &mut model.slabs[0].shape {
            *extent = [0.0, 3000.0];
        }
        let loads = compute_tip_loads(&model).unwrap();
        let expected = 2.0 * (4000.0_f64.powi(2) + 3000.0_f64.powi(2)).sqrt() / 4000.0;
        assert!(
            matches!(loads[0].1[0].kind, MemberLoadKind::Distributed { w1, .. } if (w1 - expected).abs() < 1e-9)
        );
        model.elements.clear();
        assert!(compute_tip_loads(&model).is_err());

        let mut gap = tip_model();
        gap.nodes.push(Node {
            id: NodeId(2),
            coord: [4000.0, 0.0, 0.0],
            ..gap.nodes[0].clone()
        });
        gap.nodes.push(Node {
            id: NodeId(3),
            coord: [4005.0, 0.0, 0.0],
            ..gap.nodes[0].clone()
        });
        gap.elements[0].nodes = [NodeId(0), NodeId(2)].into_iter().collect();
        let mut second = gap.elements[0].clone();
        second.id = ElemId(1);
        second.nodes = [NodeId(3), NodeId(1)].into_iter().collect();
        gap.elements.push(second);
        assert!(compute_tip_loads(&gap).is_err(), "5 mm の未覆いも認めない");

        let mut split = tip_model();
        split.nodes.push(Node {
            id: NodeId(2),
            coord: [4000.0, 0.0, 0.0],
            ..split.nodes[0].clone()
        });
        split.elements[0].nodes = [NodeId(2), NodeId(0)].into_iter().collect();
        let mut second = split.elements[0].clone();
        second.id = ElemId(1);
        second.nodes = [NodeId(2), NodeId(1)].into_iter().collect();
        split.elements.push(second);
        let segments = compute_tip_loads(&split).unwrap();
        assert_eq!(segments[0].1.len(), 2);
        let total: f64 = segments[0]
            .1
            .iter()
            .map(|load| match load.kind {
                MemberLoadKind::Distributed { a, b, w1, .. } => (b - a) * w1,
                _ => 0.0,
            })
            .sum();
        assert!((total - 8000.0).abs() < 1e-9);
    }

    #[test]
    #[allow(clippy::field_reassign_with_default)]
    fn perimeter_slab_overhang_and_line_load_use_projected_column_dimension() {
        let mut model = Model::default();
        model.nodes = vec![
            Node {
                id: NodeId(0),
                coord: [0.0, 0.0, 3000.0],
                restraint: Default::default(),
                mass: None,
                story: None,
                support_spring: None,
            },
            Node {
                id: NodeId(1),
                coord: [6000.0, 0.0, 3000.0],
                restraint: Default::default(),
                mass: None,
                story: None,
                support_spring: None,
            },
            Node {
                id: NodeId(2),
                coord: [6000.0, 4000.0, 3000.0],
                restraint: Default::default(),
                mass: None,
                story: None,
                support_spring: None,
            },
            Node {
                id: NodeId(3),
                coord: [0.0, 4000.0, 3000.0],
                restraint: Default::default(),
                mass: None,
                story: None,
                support_spring: None,
            },
            Node {
                id: NodeId(4),
                coord: [0.0, 0.0, 0.0],
                restraint: Default::default(),
                mass: None,
                story: None,
                support_spring: None,
            },
            Node {
                id: NodeId(5),
                coord: [6000.0, 0.0, 0.0],
                restraint: Default::default(),
                mass: None,
                story: None,
                support_spring: None,
            },
        ];
        let element = |id: u32, nodes: [u32; 2], section: u32, ref_vector: [f64; 3]| ElementData {
            id: ElemId(id),
            kind: ElementKind::Beam,
            nodes: nodes.into_iter().map(NodeId).collect(),
            section: Some(SectionId(section)),
            local_axis: LocalAxis { ref_vector },
            end_cond: [EndCondition::Fixed; 2],
            force_regime: ForceRegime::default(),
            rigid_zone: Default::default(),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            plastic_zone: None,
            spring: None,
        };
        model.elements = vec![
            element(0, [0, 1], 0, [0.0, 0.0, 1.0]),
            element(1, [0, 4], 1, [1.0, 0.0, 0.0]),
            element(2, [1, 5], 1, [1.0, 0.0, 0.0]),
        ];
        model.sections = vec![
            Section {
                id: SectionId(0),
                name: "B".into(),
                frame_use: Some(sepika_core::model::FrameSectionUse::Girder),
                depth: 400.0,
                width: 200.0,
                ..Section::zero(SectionId(0), "B".into())
            },
            Section {
                id: SectionId(1),
                name: "C".into(),
                frame_use: Some(sepika_core::model::FrameSectionUse::Column),
                depth: 400.0,
                width: 600.0,
                ..Section::zero(SectionId(1), "C".into())
            },
        ];
        let mut region = FloorRegion::new(
            FloorRegionId(0),
            vec![NodeId(0), NodeId(1), NodeId(2), NodeId(3)],
        );
        region.slab_ids.push(sepika_core::ids::SlabId(0));
        model.floor_regions.push(region);
        model.stories.push(Story {
            wall_weights: Vec::new(),
            id: StoryId(0),
            name: "基部".into(),
            elevation: Some(0.0),
            sl_offset_mm: Some(0.0),
            node_ids: Vec::new(),
            seismic_weight: None,
            weight_override: None,
            structure: Default::default(),
            level_kind: Default::default(),
            dynamic_mass: None,
            standard_floor_load: None,
            column_finish_area_weight: 0.0,
            fireproof: Default::default(),
        });
        model.stories.push(Story {
            wall_weights: Vec::new(),
            id: StoryId(1),
            name: "1F".into(),
            elevation: Some(3000.0),
            sl_offset_mm: Some(0.0),
            node_ids: Vec::new(),
            seismic_weight: None,
            weight_override: None,
            structure: Default::default(),
            level_kind: Default::default(),
            dynamic_mass: None,
            column_finish_area_weight: 0.0,
            fireproof: Default::default(),
            standard_floor_load: Some(StandardFloorLoad {
                frame: 0.006,
                ..Default::default()
            }),
        });

        let loads = perimeter_beam_loads(&model, Some(LoadPurpose::Frame)).unwrap();
        assert_eq!(loads.len(), 1);
        assert_eq!(loads[0].elem, ElemId(0));
        assert!(matches!(loads[0].shape, LoadShape::Uniform { w } if (w - 1.8).abs() < 1e-12));
        let mut other = model.elements[1].clone();
        other.id = ElemId(3);
        other.section = Some(SectionId(0));
        model.elements.push(other);
        let with_other = perimeter_beam_loads(&model, Some(LoadPurpose::Frame)).unwrap();
        assert!(matches!(with_other[0].shape, LoadShape::Uniform { w } if (w - 1.8).abs() < 1e-12));
        for section in [None, Some(SectionId(0))] {
            model.elements[1].section = section;
            let before = model.clone();
            assert!(perimeter_beam_loads(&model, None).unwrap().is_empty());
            let reason = perimeter_beam_loads(&model, Some(LoadPurpose::Frame))
                .unwrap_err()
                .to_string();
            assert!(
                reason.contains("支持部材 0") && reason.contains("柱用途"),
                "{reason}"
            );
            assert!(model.eq_ignoring_dofmap(&before));
        }
        model.elements.pop();
        model.elements[1].section = Some(SectionId(1));
        model.elements[0].section = Some(SectionId(1));
        let before = model.clone();
        assert_eq!(
            sepika_core::model::perimeter_slabs(&model).unwrap().len(),
            1
        );
        assert!(perimeter_beam_loads(&model, None).unwrap().is_empty());
        let reason = perimeter_beam_loads(&model, Some(LoadPurpose::Frame))
            .unwrap_err()
            .to_string();
        assert!(
            reason.contains("外周スラブ")
                && reason.contains("支持部材 0")
                && reason.contains("大梁"),
            "{reason}"
        );
        assert!(model.eq_ignoring_dofmap(&before));
        model.stories[1].standard_floor_load = None;
        assert!(perimeter_beam_loads(&model, Some(LoadPurpose::Frame))
            .unwrap()
            .is_empty());
    }

    #[test]
    fn square_short_direction_stops_gravity_computation() {
        let mut model = make_square_slab_model();
        model.slabs[0].plate.method = DistributionMethod::OneWay;
        model.slabs[0].plate.one_way = Some(sepika_core::model::OneWayDir::Short);
        let error = match compute_gravity_auto_load_cases(&model) {
            Ok(_) => panic!("正方形の短辺方向を受け入れた"),
            Err(error) => error,
        };
        assert!(error.to_string().contains("正方形"));
        let error = match compute_auto_load_cases(&model, &AnalysisSettings::default(), None) {
            Ok(_) => panic!("正方形の短辺方向を受け入れた"),
            Err(error) => error,
        };
        assert!(error.to_string().contains("正方形"));
    }

    #[test]
    fn non_rectangular_short_direction_stops_gravity_computation() {
        let mut model = make_square_slab_model();
        model.nodes[2].coord = [3000.0, 4000.0, 0.0];
        model.slabs[0].plate.method = DistributionMethod::OneWay;
        model.slabs[0].plate.one_way = Some(sepika_core::model::OneWayDir::Short);

        let error = match compute_gravity_auto_load_cases(&model) {
            Ok(_) => panic!("非矩形床の短辺方向を受け入れた"),
            Err(error) => error,
        };
        assert!(error.to_string().contains("矩形床"));
    }

    /// 大梁の材軸中間（座標一致する節点が無い位置）へアンカーした小梁の反力が、
    /// 大梁の中間集中荷重として荷重ケース内容に載る（節点が無いことを理由に捨てない）。
    #[test]
    fn secondary_reaction_on_girder_midspan_becomes_member_point_load() {
        use sepika_core::ids::{MaterialId, SecondaryMemberId, SectionId};
        use sepika_core::model::{
            Material, MaterialCategory, SecondaryMember, SecondaryMemberEnds, Section,
        };

        const DENSITY: f64 = 7.85e-9;
        const DESIGN_UNIT_WEIGHT_N_PER_MM3: f64 = 78.5e-6;
        const AREA: f64 = 10_000.0;

        let mk_node = |id: u32, x: f64, y: f64| Node {
            id: NodeId(id),
            coord: [x, y, 0.0],
            restraint: Default::default(),
            mass: None,
            story: None,
            support_spring: None,
        };
        let mk_beam = |id: u32, i: u32, j: u32| ElementData {
            id: ElemId(id),
            kind: ElementKind::Beam,
            nodes: [NodeId(i), NodeId(j)].into_iter().collect(),
            section: None,
            local_axis: LocalAxis {
                ref_vector: [0.0, 0.0, 1.0],
            },
            end_cond: [EndCondition::Fixed, EndCondition::Fixed],
            force_regime: ForceRegime::default(),
            rigid_zone: Default::default(),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            plastic_zone: None,
            spring: None,
        };
        let mut model = Model {
            nodes: vec![
                mk_node(0, 0.0, 0.0),
                mk_node(1, 6000.0, 0.0),
                mk_node(2, 0.0, 4000.0),
                mk_node(3, 6000.0, 4000.0),
            ],
            elements: vec![mk_beam(0, 0, 1), mk_beam(1, 2, 3)],
            ..Default::default()
        };
        model.materials.push(Material {
            strength_factor: None,
            concrete_class: Default::default(),
            id: MaterialId(0),
            name: "SN400".into(),
            category: MaterialCategory::Steel,
            young: 205_000.0,
            poisson: 0.3,
            density: DENSITY,
            shear: None,
            fc: None,
            fy: Some(235.0),
        });
        model.sections.push(Section {
            frame_use: Some(FrameSectionUse::Girder),
            id: SectionId(0),
            name: "H".into(),
            floor: None,
            area: AREA,
            iy: 1.0e8,
            iz: 1.0e7,
            j: 1.0e6,
            depth: 400.0,
            width: 200.0,
            as_y: 0.0,
            as_z: 0.0,
            panel_thickness: None,
            thickness: None,
            shape: None,
            material: Some(MaterialId(0)),
            rebar_material: None,
            shear_rebar_material: None,
            steel_material: None,
            property_basis: Default::default(),
        });
        for element in &mut model.elements {
            element.section = Some(SectionId(0));
        }
        model.sections.push(Section {
            id: SectionId(1),
            name: "J".into(),
            frame_use: Some(FrameSectionUse::Beam),
            ..model.sections[0].clone()
        });
        model.unassigned_beams.push(SecondaryMember {
            display_local_axis: None,
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            gravity_end_shares: None,
            id: SecondaryMemberId(0),
            kind: sepika_core::model::SecondaryMemberKind::Beam,
            ends: SecondaryMemberEnds::Detached([[3000.0, 0.0, 0.0], [3000.0, 4000.0, 0.0]]),
            section: Some(SectionId(1)),
            name: "SB".into(),
        });

        let beam_map = beam_elem_map(&model);
        let beam_loads = slab_beam_loads_with(&model, |_| 0.0, true, &beam_map).unwrap();
        let (nodal, member) = slab_load_case_content(&model, &beam_loads);
        assert!(nodal.is_empty(), "{nodal:?}");
        let points: Vec<_> = member
            .iter()
            .filter(|m| matches!(m.kind, MemberLoadKind::Point { .. }))
            .collect();
        assert_eq!(points.len(), 2, "2 本の大梁へ 1 件ずつ: {member:?}");
        let expected = DESIGN_UNIT_WEIGHT_N_PER_MM3 * AREA * 2000.0;
        for m in points {
            let MemberLoadKind::Point { a, p } = m.kind else {
                unreachable!("Point で絞り込み済み")
            };
            assert!((a - 3000.0).abs() < 1e-6, "a={a}");
            assert!((p - expected).abs() / expected < 1e-9, "p={p}");
        }
    }

    #[test]
    fn apply_auto_load_cases_creates_dl_case() {
        let mut model = make_square_slab_model();
        model.validate().expect("valid model");
        resolve_massless_slab_sections(&mut model);
        let computed = compute_gravity_auto_load_cases(&model).unwrap();
        assert_eq!(computed.cases.len(), 3);
        apply_auto_load_cases(&mut model, &computed.cases);
        let dl = model
            .load_cases
            .iter()
            .find(|lc| lc.name == DL_CASE_NAME)
            .expect("DL case exists");
        assert_eq!(dl.kind, LoadCaseKind::Dead);
        let total_n: f64 = dl
            .member
            .iter()
            .map(|load| match load.kind {
                MemberLoadKind::Distributed { a, b, w1, w2 } => (b - a) * (w1 + w2) / 2.0,
                MemberLoadKind::Point { p, .. } => p,
            })
            .sum();
        assert!((total_n - 80000.0).abs() < 1e-6, "{total_n}");
        assert!(dl.member.iter().all(|load| load.source.is_auto()));
    }

    fn add_wall_self_weight_section(model: &mut Model) {
        use sepika_core::ids::{MaterialId, SectionId};
        use sepika_core::model::{Material, MaterialCategory, Section};

        model.materials.push(Material {
            strength_factor: None,
            concrete_class: Default::default(),
            id: MaterialId(0),
            name: "Fc24".into(),
            category: MaterialCategory::Concrete,
            young: 23000.0,
            poisson: 0.2,
            density: 2.4e-9,
            shear: None,
            fc: Some(24.0),
            fy: None,
        });
        model.sections.push(Section {
            frame_use: Some(FrameSectionUse::Wall),
            id: SectionId(0),
            name: "壁 t150".into(),
            area: 0.0,
            iy: 1.0,
            iz: 1.0,
            j: 1.0,
            depth: 0.0,
            width: 0.0,
            as_y: 1.0,
            as_z: 1.0,
            floor: None,
            panel_thickness: None,
            thickness: Some(150.0),
            shape: None,
            material: Some(MaterialId(0)),
            rebar_material: None,
            shear_rebar_material: None,
            steel_material: None,
            property_basis: Default::default(),
        });
    }

    /// 取り付く壁版（パラペット等）の自重が「DL」ケースへ合流すること
    /// （`sepika_load::wall_attached` の結線。dig 2026-08-27 Q2=A・Q3=B）。
    #[test]
    fn compute_gravity_includes_attached_wall_plate_self_weight() {
        use sepika_core::ids::{SectionId, WallPlateId};
        use sepika_core::model::{LoadTransfer, RegionAnchor, WallPlate, WallPlateShape};

        let mut model = make_square_slab_model();
        add_wall_self_weight_section(&mut model);
        let plate = WallPlate {
            src_wall_detailing_confirmed: false,
            src_steel_plate: None,
            dl_support: None,
            self_weight_shares: Vec::new(),
            id: WallPlateId(0),
            shape: WallPlateShape::Attached {
                anchor: RegionAnchor::Line {
                    nodes: [NodeId(0), NodeId(1)],
                    span: [0.0, 1.0],
                    transfer: LoadTransfer::Anchor,
                },
                extent: Some([500.0, 500.0]),
            },
            section: Some(SectionId(0)),
            opening_area: 0.0,
            opening_weight: 0.0,
            openings: Vec::new(),
            loads: vec![],
            slit: Default::default(),
        };
        let expected = model
            .wall_plate_self_weight(&plate, &model)
            .expect("自重が求まる");
        model.wall_plates.push(plate);
        model.validate().expect("valid model");

        let mut baseline = make_square_slab_model();
        resolve_massless_slab_sections(&mut baseline);
        let baseline = compute_gravity_auto_load_cases(&baseline).unwrap();
        let baseline_dl = baseline
            .cases
            .iter()
            .find(|c| c.name == DL_CASE_NAME)
            .unwrap();

        resolve_massless_slab_sections(&mut model);
        let result = compute_gravity_auto_load_cases(&model).unwrap();
        let dl = result
            .cases
            .iter()
            .find(|c| c.name == DL_CASE_NAME)
            .expect("DL");
        assert_eq!(
            dl.member.len(),
            baseline_dl.member.len() + 1,
            "辺0（節点0-1）へ壁の等分布荷重が1件加わるはず"
        );

        let beam0 = beam_elem_map(&model)[&beam_key(NodeId(0), NodeId(1))];
        let member_total_on = |members: &[sepika_core::model::MemberLoad]| -> f64 {
            members
                .iter()
                .filter(|m| m.elem == beam0)
                .map(|m| match m.kind {
                    sepika_core::model::MemberLoadKind::Distributed { a, b, w1, w2 } => {
                        0.5 * (w1 + w2) * (b - a)
                    }
                    _ => 0.0,
                })
                .sum()
        };
        let added = member_total_on(&dl.member) - member_total_on(&baseline_dl.member);
        assert!(
            (added - expected).abs() / expected < 1e-6,
            "added={added} expected={expected}"
        );
    }

    /// 台形の取り付く壁版が DL の部材荷重まで線形変化として届き、強度比と総和が保存される。
    #[test]
    fn compute_gravity_preserves_trapezoid_linear_shape_on_beam() {
        use sepika_core::ids::{SectionId, WallPlateId};
        use sepika_core::model::{LoadTransfer, RegionAnchor, WallPlate, WallPlateShape};

        let mut model = make_square_slab_model();
        add_wall_self_weight_section(&mut model);
        let plate = WallPlate {
            src_wall_detailing_confirmed: false,
            src_steel_plate: None,
            dl_support: None,
            self_weight_shares: Vec::new(),
            id: WallPlateId(0),
            shape: WallPlateShape::Attached {
                anchor: RegionAnchor::Line {
                    nodes: [NodeId(0), NodeId(1)],
                    span: [0.0, 1.0],
                    transfer: LoadTransfer::Anchor,
                },
                extent: Some([500.0, 1500.0]),
            },
            section: Some(SectionId(0)),
            opening_area: 0.0,
            opening_weight: 0.0,
            openings: Vec::new(),
            loads: vec![],
            slit: Default::default(),
        };
        let expected = model
            .wall_plate_self_weight(&plate, &model)
            .expect("自重が求まる");
        model.wall_plates.push(plate);
        model.validate().expect("valid model");

        resolve_massless_slab_sections(&mut model);
        let result = compute_gravity_auto_load_cases(&model).unwrap();
        let dl = result
            .cases
            .iter()
            .find(|c| c.name == DL_CASE_NAME)
            .expect("DL");
        let beam0 = beam_elem_map(&model)[&beam_key(NodeId(0), NodeId(1))];
        let wall_loads: Vec<_> = dl
            .member
            .iter()
            .filter(|m| m.elem == beam0)
            .filter_map(|m| match m.kind {
                sepika_core::model::MemberLoadKind::Distributed { a, b, w1, w2 } => {
                    Some((a, b, w1, w2))
                }
                _ => None,
            })
            .collect();
        let linear = wall_loads
            .iter()
            .copied()
            .find(|&(_, _, w1, w2)| w1 > 1e-12 && w2 > 1e-12 && (w1 - w2).abs() > 1e-12)
            .expect("台形壁の線形変化（両端とも正で不等）が部材荷重に載るはず");
        let (a, b, w1, w2) = linear;
        let h0 = 500.0;
        let h1 = 1500.0;
        assert!(
            ((w1 / w2) - (h0 / h1)).abs() < 1e-9,
            "w1/w2={} h0/h1={}",
            w1 / w2,
            h0 / h1
        );
        let added = 0.5 * (w1 + w2) * (b - a);
        assert!(
            (added - expected).abs() / expected < 1e-6,
            "added={added} expected={expected}"
        );
    }

    /// 自立壁（床領域アンカー）の自重が、床の固定荷重分配経由で DL の総和に乗る。
    #[test]
    fn compute_gravity_includes_floor_region_attached_wall_as_slab_extra() {
        use sepika_core::ids::{SectionId, WallPlateId};
        use sepika_core::model::{RegionAnchor, WallPlate, WallPlateShape};

        let mut model = make_square_slab_model();
        add_wall_self_weight_section(&mut model);
        // 自立壁は床領域の**内側**に置く（境界の辺上に置くと、厳密内包の判定で
        // 「床に載っていない」＝解析前チェックのエラー対象になる）。
        let n = model.nodes.len() as u32;
        for (i, x) in [1000.0f64, 3000.0].into_iter().enumerate() {
            model.nodes.push(sepika_core::model::Node {
                id: NodeId(n + i as u32),
                coord: [x, 2000.0, 0.0],
                restraint: Default::default(),
                mass: None,
                story: None,
                support_spring: None,
            });
        }
        let plate = WallPlate {
            src_wall_detailing_confirmed: false,
            src_steel_plate: None,
            dl_support: None,
            self_weight_shares: Vec::new(),
            id: WallPlateId(0),
            shape: WallPlateShape::Attached {
                anchor: RegionAnchor::FloorRegion {
                    nodes: [NodeId(n), NodeId(n + 1)],
                },
                extent: Some([500.0, 500.0]),
            },
            section: Some(SectionId(0)),
            opening_area: 0.0,
            opening_weight: 0.0,
            openings: Vec::new(),
            loads: vec![],
            slit: Default::default(),
        };
        let expected = model
            .wall_plate_self_weight(&plate, &model)
            .expect("自重が求まる");
        model.wall_plates.push(plate);
        model.validate().expect("valid model");

        let member_total = |members: &[sepika_core::model::MemberLoad]| -> f64 {
            members
                .iter()
                .map(|m| match m.kind {
                    sepika_core::model::MemberLoadKind::Distributed { a, b, w1, w2 } => {
                        0.5 * (w1 + w2) * (b - a)
                    }
                    sepika_core::model::MemberLoadKind::Point { p, .. } => p,
                })
                .sum()
        };
        let nodal_total = |nodal: &[sepika_core::model::NodalLoad]| -> f64 {
            nodal.iter().map(|nl| -nl.values[2]).sum()
        };

        let mut baseline = make_square_slab_model();
        resolve_massless_slab_sections(&mut baseline);
        let baseline = compute_gravity_auto_load_cases(&baseline).unwrap();
        let baseline_dl = baseline
            .cases
            .iter()
            .find(|c| c.name == DL_CASE_NAME)
            .unwrap();
        resolve_massless_slab_sections(&mut model);
        let result = compute_gravity_auto_load_cases(&model).unwrap();
        let dl = result
            .cases
            .iter()
            .find(|c| c.name == DL_CASE_NAME)
            .expect("DL");
        let added = member_total(&dl.member) + nodal_total(&dl.nodal)
            - member_total(&baseline_dl.member)
            - nodal_total(&baseline_dl.nodal);
        assert!(
            (added - expected).abs() / expected < 1e-6,
            "added={added} expected={expected}"
        );
    }

    #[test]
    fn compute_seismic_skips_when_semiprecise_without_period() {
        use sepika_core::ids::StoryId;
        use sepika_core::model::Story;

        let mut model = Model::default();
        model.stories.push(Story {
            wall_weights: Vec::new(),
            id: StoryId(0),
            name: "1F".into(),
            elevation: Some(0.0),
            sl_offset_mm: Some(0.0),
            node_ids: vec![],
            seismic_weight: Some(1.0e6),
            weight_override: None,
            structure: Default::default(),
            level_kind: Default::default(),
            dynamic_mass: None,
            standard_floor_load: None,
            column_finish_area_weight: 0.0,
            fireproof: Default::default(),
        });
        let settings = AnalysisSettings {
            ai_mode: AiMode::SemiPrecise,
            ..Default::default()
        };
        let result = compute_seismic_auto_load_cases(&model, &settings, None);
        assert!(result.cases.is_empty());
        assert_eq!(result.notices.len(), 1);
    }
}

#[cfg(test)]
mod attached_anchor_tests {
    //! 取り付き領域の取付き線が、分割された大梁に載る場合の荷重の割り付け。

    use super::*;
    use sepika_core::ids::{SectionId, SlabId};
    use sepika_core::model::{
        AreaLoad, ElementData, ElementKind, EndCondition, ForceRegime, FrameSectionUse,
        LoadTransfer, LocalAxis, MemberLoadKind, Node, RegionAnchor, Section, Slab, SlabPlate,
        SlabShape,
    };

    fn registered_girder() -> Section {
        Section {
            frame_use: Some(FrameSectionUse::Girder),
            ..Section::zero(SectionId(0), "G".into())
        }
    }

    fn node(id: u32, x: f64) -> Node {
        Node {
            id: NodeId(id),
            coord: [x, 0.0, 0.0],
            restraint: Default::default(),
            mass: None,
            story: None,
            support_spring: None,
        }
    }

    fn beam(id: u32, i: u32, j: u32) -> ElementData {
        ElementData {
            id: ElemId(id),
            kind: ElementKind::Beam,
            nodes: [NodeId(i), NodeId(j)].into_iter().collect(),
            section: Some(SectionId(0)),
            local_axis: LocalAxis {
                ref_vector: [0.0, 0.0, 1.0],
            },
            end_cond: [EndCondition::Fixed, EndCondition::Fixed],
            force_regime: ForceRegime::default(),
            rigid_zone: Default::default(),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            plastic_zone: None,
            spring: None,
        }
    }

    #[test]
    fn point_and_columns_transfer_to_specified_nodes_without_attachment_beam() {
        let mut model = Model {
            nodes: vec![node(0, 0.0), node(1, 4000.0), node(2, 0.0), node(3, 4000.0)],
            elements: vec![beam(0, 0, 2), beam(1, 1, 3)],
            ..Default::default()
        };
        model.nodes[2].coord[2] = -1000.0;
        model.nodes[3].coord[2] = -1000.0;
        for anchor in [
            RegionAnchor::Point(NodeId(0)),
            RegionAnchor::Line {
                nodes: [NodeId(0), NodeId(1)],
                span: [0.25, 0.75],
                transfer: LoadTransfer::Columns,
            },
        ] {
            let slab = Slab {
                id: SlabId(0),
                shape: SlabShape::Attached {
                    anchor,
                    extent: [1000.0, 2000.0],
                },
                plate: SlabPlate::default(),
                reference_story: None,
                vertical_eccentricity_mm: None,
                tip_loads: vec![],
            };
            let loads = sepika_load::floor::distribute_slab_resolved(&model, &slab, 0.003).unwrap();
            let (nodal, member) = slab_load_case_content(&model, &loads);
            assert!(member.is_empty());
            let expected = if matches!(anchor, RegionAnchor::Point(_)) {
                6000.0
            } else {
                9000.0
            };
            assert!(
                (nodal.iter().map(|load| -load.values[2]).sum::<f64>() - expected).abs() < 1e-6
            );
            assert!(nodal
                .iter()
                .all(|load| load.node == NodeId(0) || load.node == NodeId(1)));
        }
    }
    #[test]
    fn attached_shapes_preserve_load_resultant_on_actual_supports() {
        for split in [false, true] {
            for slope in [0.0, 1000.0] {
                let mut model = Model {
                    sections: vec![registered_girder()],
                    nodes: vec![node(0, 0.0), node(1, 4000.0), node(2, 2000.0)],
                    ..Default::default()
                };
                model.nodes[1].coord[2] = slope;
                model.nodes[2].coord[2] = slope / 2.0;
                model.elements = if split {
                    vec![beam(0, 0, 2), beam(1, 2, 1)]
                } else {
                    vec![beam(0, 0, 1)]
                };
                for (extent, expected) in [
                    ([1000.0, 2000.0], 9000.0),
                    ([-1000.0, -2000.0], 9000.0),
                    ([0.0, 2000.0], 6000.0),
                    ([2000.0, 0.0], 6000.0),
                    ([0.0, -2000.0], 6000.0),
                    ([-2000.0, 0.0], 6000.0),
                ] {
                    let slab = Slab {
                        id: SlabId(0),
                        shape: SlabShape::Attached {
                            anchor: RegionAnchor::Line {
                                nodes: [NodeId(0), NodeId(1)],
                                span: [0.25, 0.75],
                                transfer: LoadTransfer::Anchor,
                            },
                            extent,
                        },
                        plate: SlabPlate::default(),
                        reference_story: None,
                        vertical_eccentricity_mm: None,
                        tip_loads: vec![],
                    };
                    let loads =
                        sepika_load::floor::distribute_slab_resolved(&model, &slab, 0.003).unwrap();
                    let (nodal, member) = slab_load_case_content(&model, &loads);
                    assert!(nodal.is_empty());
                    assert_eq!(member.len(), if split { 2 } else { 1 });
                    let sum: f64 = member
                        .iter()
                        .map(|load| match load.kind {
                            MemberLoadKind::Distributed { a, b, w1, w2 } => {
                                (w1 + w2) / 2.0 * (b - a)
                            }
                            _ => panic!("分布荷重"),
                        })
                        .sum();
                    assert!(
                        (sum - expected).abs() < 1e-6,
                        "split={split} slope={slope} extent={extent:?} total={sum}"
                    );
                    let mut reversed = slab.clone();
                    reversed.shape = SlabShape::Attached {
                        anchor: RegionAnchor::Line {
                            nodes: [NodeId(1), NodeId(0)],
                            span: [0.25, 0.75],
                            transfer: LoadTransfer::Anchor,
                        },
                        extent: [-extent[1], -extent[0]],
                    };
                    let reversed_loads =
                        sepika_load::floor::distribute_slab_resolved(&model, &reversed, 0.003)
                            .unwrap();
                    let (reversed_nodal, mut reversed_member) =
                        slab_load_case_content(&model, &reversed_loads);
                    assert!(reversed_nodal.is_empty());
                    let mut original_member = member.clone();
                    original_member.sort_by_key(|load| load.elem);
                    reversed_member.sort_by_key(|load| load.elem);
                    assert_eq!(original_member.len(), reversed_member.len());
                    for (original, reversed) in original_member.iter().zip(&reversed_member) {
                        assert_eq!(original.elem, reversed.elem);
                        assert_eq!(original.dir, reversed.dir);
                        let (
                            MemberLoadKind::Distributed {
                                a: a0,
                                b: b0,
                                w1: w0,
                                w2: v0,
                            },
                            MemberLoadKind::Distributed {
                                a: a1,
                                b: b1,
                                w1,
                                w2: v1,
                            },
                        ) = (&original.kind, &reversed.kind)
                        else {
                            panic!("分布荷重");
                        };
                        assert!((a0 - a1).abs() < 1e-9);
                        assert!((b0 - b1).abs() < 1e-9);
                        assert!((w0 - w1).abs() < 1e-9);
                        assert!((v0 - v1).abs() < 1e-9);
                    }
                }
                for anchor in [
                    RegionAnchor::Point(NodeId(0)),
                    RegionAnchor::Line {
                        nodes: [NodeId(0), NodeId(1)],
                        span: [0.25, 0.75],
                        transfer: LoadTransfer::Columns,
                    },
                ] {
                    let slab = Slab {
                        id: SlabId(0),
                        shape: SlabShape::Attached {
                            anchor,
                            extent: [1000.0, 2000.0],
                        },
                        plate: SlabPlate::default(),
                        reference_story: None,
                        vertical_eccentricity_mm: None,
                        tip_loads: vec![],
                    };
                    let loads =
                        sepika_load::floor::distribute_slab_resolved(&model, &slab, 0.003).unwrap();
                    let (nodal, member) = slab_load_case_content(&model, &loads);
                    assert!(member.is_empty());
                    let expected = if matches!(anchor, RegionAnchor::Point(_)) {
                        6000.0
                    } else {
                        9000.0
                    };
                    assert!(
                        (nodal.iter().map(|load| -load.values[2]).sum::<f64>() - expected).abs()
                            < 1e-6
                    );
                }
            }
        }
    }
    /// 取付き線 A—B の下の大梁が A—M—B の 2 本に分割されていても、片持ちの等分布は
    /// 両方の梁へ分布荷重として載る（節点への集中荷重に化けない）。
    #[test]
    fn test_attached_anchor_spans_subdivided_beams() {
        const L: f64 = 4000.0;
        const D: f64 = 1500.0;
        const W: f64 = 0.003;

        let mut model = Model {
            sections: vec![registered_girder()],
            nodes: vec![node(0, 0.0), node(1, L / 2.0), node(2, L)],
            elements: vec![beam(0, 0, 1), beam(1, 1, 2)],
            ..Default::default()
        };
        model.slabs = vec![Slab {
            id: SlabId(0),
            shape: SlabShape::Attached {
                anchor: RegionAnchor::Line {
                    nodes: [NodeId(0), NodeId(2)],
                    span: [0.0, 1.0],
                    transfer: LoadTransfer::Anchor,
                },
                extent: [D, D],
            },
            plate: SlabPlate {
                loads: vec![AreaLoad {
                    kind: "DL".into(),
                    value: W,
                }],
                ..Default::default()
            },
            reference_story: None,
            vertical_eccentricity_mm: None,
            tip_loads: Vec::new(),
        }];

        let beam_map = beam_elem_map(&model);
        let beam_loads =
            slab_beam_loads_with(&model, |s| model.slab_dead_intensity(s), false, &beam_map)
                .unwrap();
        let (nodal, member) = slab_load_case_content(&model, &beam_loads);

        assert!(nodal.is_empty(), "節点荷重へ落ちない: {nodal:?}");
        assert_eq!(member.len(), 2, "2 本の梁へ分布荷重が載る: {member:?}");

        let mut total = 0.0;
        for ml in &member {
            let MemberLoadKind::Distributed { a, b, w1, w2 } = ml.kind else {
                panic!("分布荷重でない: {ml:?}");
            };
            assert!((w1 - W * D).abs() < 1e-12 && (w2 - W * D).abs() < 1e-12);
            assert!((b - a - L / 2.0).abs() < 1e-9, "梁の全長に載る");
            total += (b - a) * (w1 + w2) / 2.0;
        }
        assert!((total - W * L * D).abs() / (W * L * D) < 1e-9, "{total}");
    }

    #[test]
    fn test_attached_anchor_partial_span_loads_only_covered_segment() {
        const L: f64 = 4000.0;
        const D: f64 = 1500.0;
        const W: f64 = 0.003;
        for (span, a_expected, b_expected) in [
            ([0.25, 0.75], 1000.0, 3000.0),
            ([0.0, 0.5], 0.0, 2000.0),
            ([0.5, 1.0], 2000.0, 4000.0),
        ] {
            let mut model = Model {
                sections: vec![registered_girder()],
                nodes: vec![node(0, 0.0), node(1, L)],
                elements: vec![beam(0, 0, 1)],
                ..Default::default()
            };
            model.slabs = vec![Slab {
                id: SlabId(0),
                shape: SlabShape::Attached {
                    anchor: RegionAnchor::Line {
                        nodes: [NodeId(0), NodeId(1)],
                        span,
                        transfer: LoadTransfer::Anchor,
                    },
                    extent: [D, D],
                },
                plate: SlabPlate {
                    loads: vec![AreaLoad {
                        kind: "DL".into(),
                        value: W,
                    }],
                    ..Default::default()
                },
                reference_story: None,
                vertical_eccentricity_mm: None,
                tip_loads: Vec::new(),
            }];

            let beam_map = beam_elem_map(&model);
            let beam_loads =
                slab_beam_loads_with(&model, |s| model.slab_dead_intensity(s), false, &beam_map)
                    .unwrap();
            let (nodal, member) = slab_load_case_content(&model, &beam_loads);

            assert!(nodal.is_empty(), "節点荷重へ落ちない: {nodal:?}");
            assert_eq!(member.len(), 1, "区間全体が1本の梁に載る: {member:?}");

            let MemberLoadKind::Distributed { a, b, w1, w2 } = member[0].kind else {
                panic!("分布荷重でない: {:?}", member[0]);
            };
            assert!((a - a_expected).abs() < 1e-6, "a={a} expected={a_expected}");
            assert!((b - b_expected).abs() < 1e-6, "b={b} expected={b_expected}");
            assert!((w1 - 4.5).abs() < 1e-12 && (w2 - 4.5).abs() < 1e-12);

            let total = (b - a) * (w1 + w2) / 2.0;
            assert!((total - 9000.0).abs() < 1e-6, "{total}");
        }
    }

    /// `LoadTransfer::Columns`（出隅・雑壁の柱伝達に相当）で部分区間を使う場合、
    /// 総荷重の作用点は区間の中点（無次元位置 `t_mid`）にあるため、単純梁の
    /// 集中荷重反力公式（R0 = P(1-t)、R1 = P・t）で両端の柱へ按分する。
    /// 全長（`t = [0, 1]`、`t_mid = 0.5`）なら従来どおり半分ずつになる。
    #[test]
    fn test_attached_anchor_columns_transfer_partial_span_splits_by_lever_arm() {
        const L: f64 = 4000.0;
        const D: f64 = 1500.0;
        const W: f64 = 0.003;
        const T: [f64; 2] = [0.75, 1.0]; // 覆う区間: x=3000..4000、区間中点 t_mid=0.875

        let mut model = Model {
            nodes: vec![node(0, 0.0), node(1, L)],
            elements: vec![beam(0, 0, 1)],
            ..Default::default()
        };
        model.slabs = vec![Slab {
            id: SlabId(0),
            shape: SlabShape::Attached {
                anchor: RegionAnchor::Line {
                    nodes: [NodeId(0), NodeId(1)],
                    span: T,
                    transfer: LoadTransfer::Columns,
                },
                extent: [D, D],
            },
            plate: SlabPlate {
                loads: vec![AreaLoad {
                    kind: "DL".into(),
                    value: W,
                }],
                ..Default::default()
            },
            reference_story: None,
            vertical_eccentricity_mm: None,
            tip_loads: Vec::new(),
        }];

        let beam_map = beam_elem_map(&model);
        let beam_loads =
            slab_beam_loads_with(&model, |s| model.slab_dead_intensity(s), false, &beam_map)
                .unwrap();
        let (nodal, member) = slab_load_case_content(&model, &beam_loads);

        assert!(
            member.is_empty(),
            "柱集中荷重は分布荷重を生じない: {member:?}"
        );
        assert_eq!(nodal.len(), 2, "両端の柱へ集中: {nodal:?}");

        let covered_len = L * (T[1] - T[0]);
        let total_w = W * D * covered_len;
        let t_mid = 0.5 * (T[0] + T[1]);
        let r0 = nodal
            .iter()
            .find(|nl| nl.node == NodeId(0))
            .map(|nl| -nl.values[2])
            .unwrap_or(0.0);
        let r1 = nodal
            .iter()
            .find(|nl| nl.node == NodeId(1))
            .map(|nl| -nl.values[2])
            .unwrap_or(0.0);
        assert!(
            (r0 - total_w * (1.0 - t_mid)).abs() / total_w < 1e-9,
            "r0={r0}"
        );
        assert!((r1 - total_w * t_mid).abs() / total_w < 1e-9, "r1={r1}");
        assert!(
            ((r0 + r1) - total_w).abs() / total_w < 1e-9,
            "総和保存: {}",
            r0 + r1
        );
    }

    /// 取付き線の部分区間が、下の大梁の分割点（中間節点）をまたいでいても、
    /// 覆っている両方の梁へ正しく分割して載る。
    #[test]
    fn test_attached_anchor_partial_span_crosses_beam_split() {
        const L: f64 = 4000.0;
        const D: f64 = 1500.0;
        const W: f64 = 0.003;
        const T: [f64; 2] = [0.25, 0.75];

        let mut model = Model {
            sections: vec![registered_girder()],
            nodes: vec![node(0, 0.0), node(1, L / 2.0), node(2, L)],
            elements: vec![beam(0, 0, 1), beam(1, 1, 2)],
            ..Default::default()
        };
        model.slabs = vec![Slab {
            id: SlabId(0),
            shape: SlabShape::Attached {
                anchor: RegionAnchor::Line {
                    nodes: [NodeId(0), NodeId(2)],
                    span: T,
                    transfer: LoadTransfer::Anchor,
                },
                extent: [D, D],
            },
            plate: SlabPlate {
                loads: vec![AreaLoad {
                    kind: "DL".into(),
                    value: W,
                }],
                ..Default::default()
            },
            reference_story: None,
            vertical_eccentricity_mm: None,
            tip_loads: Vec::new(),
        }];

        let beam_map = beam_elem_map(&model);
        let beam_loads =
            slab_beam_loads_with(&model, |s| model.slab_dead_intensity(s), false, &beam_map)
                .unwrap();
        let (nodal, member) = slab_load_case_content(&model, &beam_loads);

        assert!(nodal.is_empty(), "節点荷重へ落ちない: {nodal:?}");
        assert_eq!(member.len(), 2, "分割点の両側それぞれへ載る: {member:?}");

        let mut total = 0.0;
        for ml in &member {
            let MemberLoadKind::Distributed { a, b, w1, w2 } = ml.kind else {
                panic!("分布荷重でない: {ml:?}");
            };
            assert!((w1 - W * D).abs() < 1e-12 && (w2 - W * D).abs() < 1e-12);
            total += (b - a) * (w1 + w2) / 2.0;
        }
        let covered_len = L * (T[1] - T[0]);
        assert!(
            (total - W * covered_len * D).abs() / (W * covered_len * D) < 1e-9,
            "{total}"
        );
    }

    /// 重複部材（同じ区間を覆う梁が 2 本）があるときは幾何割付を使わない。
    ///
    /// 被覆長の単純合計で判定すると、重なりのぶんだけ長さが水増しされ、隙間があっても
    /// 全長を覆えたと誤判定する。前半へ二重に載り、後半が無荷重になるため、
    #[test]
    fn test_overlapping_beams_reject_attached_slab() {
        const L: f64 = 4000.0;
        const D: f64 = 1500.0;
        const W: f64 = 0.003;

        let mut model = Model {
            nodes: vec![node(0, 0.0), node(1, L / 2.0), node(2, L)],
            elements: vec![beam(0, 0, 1), beam(1, 0, 1)],
            ..Default::default()
        };
        model.slabs = vec![Slab {
            id: SlabId(0),
            shape: SlabShape::Attached {
                anchor: RegionAnchor::Line {
                    nodes: [NodeId(0), NodeId(2)],
                    span: [0.0, 1.0],
                    transfer: LoadTransfer::Anchor,
                },
                extent: [D, D],
            },
            plate: SlabPlate {
                loads: vec![AreaLoad {
                    kind: "DL".into(),
                    value: W,
                }],
                ..Default::default()
            },
            reference_story: None,
            vertical_eccentricity_mm: None,
            tip_loads: Vec::new(),
        }];

        let error = sepika_load::floor::distribute_slab_resolved(&model, &model.slabs[0], 0.003)
            .unwrap_err();
        assert!(error.to_string().contains("Slab 0:"));
        assert!(error.to_string().contains("複数"));
    }

    #[test]
    fn test_point_load_on_coverage_boundary_is_placed_once() {
        const L: f64 = 4000.0;
        let model = Model {
            nodes: vec![node(0, 0.0), node(1, L / 2.0), node(2, L)],
            elements: vec![beam(0, 0, 1), beam(1, 1, 2)],
            ..Default::default()
        };
        let bl = sepika_load::floor::BeamLoad {
            elem: ElemId(u32::MAX),
            target: LoadTarget::Span {
                nodes: [NodeId(0), NodeId(2)],
                t: [0.0, 1.0],
            },
            shape: sepika_load::floor::LoadShape::Point {
                p: 1000.0,
                x: L / 2.0,
            },
            cmq: sepika_load::floor::Cmq {
                c_i: 0.0,
                c_j: 0.0,
                q_i: 0.0,
                q_j: 0.0,
            },
        };
        let (nodal, member) = slab_load_case_content(&model, &[bl]);
        assert!(nodal.is_empty());
        assert_eq!(member.len(), 1, "1 本の梁へ 1 度だけ載る: {member:?}");
    }
}

#[cfg(test)]
mod cascade_tests {
    use super::*;
    use sepika_core::ids::{FloorRegionId, MaterialId, NodeId, SectionId};
    use sepika_core::model::{
        AreaLoad, DistributionMethod, ElementData, ElementKind, EndCondition, FloorRegion,
        ForceRegime, FrameSectionUse, LocalAxis, Material, MaterialCategory, Node, SecondaryMember,
        SecondaryMemberKind, Section, SlabPlate,
    };

    /// 6000×6000 の床領域を、小梁 A（中央を Y 方向に通す）で 2 枚の床板に分け、
    /// さらに小梁 B を A の中央から右側の大梁へ架けたモデル。
    ///
    /// B の端点（A の中央）はどの大梁の材軸上にもないため、逐次伝達がないと B の
    /// 反力は非構造節点で捨てられる。
    fn beam_on_beam_model() -> Model {
        let mk_node = |id: u32, x: f64, y: f64| Node {
            id: NodeId(id),
            coord: [x, y, 0.0],
            restraint: Default::default(),
            mass: None,
            story: None,
            support_spring: None,
        };
        let nodes = vec![
            mk_node(0, 0.0, 0.0),
            mk_node(1, 6000.0, 0.0),
            mk_node(2, 6000.0, 6000.0),
            mk_node(3, 0.0, 6000.0),
            mk_node(4, 3000.0, 0.0),
            mk_node(5, 3000.0, 6000.0),
            mk_node(6, 3000.0, 3000.0),
            mk_node(7, 6000.0, 3000.0),
        ];
        let mk_beam = |id: u32, i: u32, j: u32| ElementData {
            id: ElemId(id),
            kind: ElementKind::Beam,
            nodes: [NodeId(i), NodeId(j)].into_iter().collect(),
            section: Some(SectionId(1)),
            local_axis: LocalAxis {
                ref_vector: [0.0, 0.0, 1.0],
            },
            end_cond: [EndCondition::Fixed, EndCondition::Fixed],
            force_regime: ForceRegime::default(),
            rigid_zone: Default::default(),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            plastic_zone: None,
            spring: None,
        };
        let elements = vec![
            mk_beam(0, 0, 1),
            mk_beam(1, 1, 2),
            mk_beam(2, 2, 3),
            mk_beam(3, 3, 0),
        ];
        let plate = SlabPlate {
            top_reinforcement: None,
            section: None,
            loads: vec![AreaLoad {
                kind: "DL".into(),
                value: 0.005,
            }],
            usage: None,
            method: DistributionMethod::TriTrapezoid,
            one_way: None,
        };
        let beam_a = SecondaryMember {
            display_local_axis: None,
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            gravity_end_shares: None,
            id: sepika_core::ids::SecondaryMemberId(4),
            kind: SecondaryMemberKind::Beam,
            ends: sepika_core::model::SecondaryMemberEnds::Supported([
                sepika_core::model::SecondaryMemberAnchor {
                    support: sepika_core::model::SupportMemberId::Primary(ElemId(0)),
                    position: 0.5,
                },
                sepika_core::model::SecondaryMemberAnchor {
                    support: sepika_core::model::SupportMemberId::Primary(ElemId(2)),
                    position: 0.5,
                },
            ]),
            section: Some(SectionId(0)),
            name: "A".into(),
        };
        let beam_b = SecondaryMember {
            display_local_axis: None,
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            gravity_end_shares: None,
            id: sepika_core::ids::SecondaryMemberId(6),
            kind: SecondaryMemberKind::Beam,
            ends: sepika_core::model::SecondaryMemberEnds::Supported([
                sepika_core::model::SecondaryMemberAnchor {
                    support: sepika_core::model::SupportMemberId::Secondary(
                        sepika_core::ids::SecondaryMemberId(4),
                    ),
                    position: 0.5,
                },
                sepika_core::model::SecondaryMemberAnchor {
                    support: sepika_core::model::SupportMemberId::Primary(ElemId(1)),
                    position: 0.5,
                },
            ]),
            section: Some(SectionId(0)),
            name: "B".into(),
        };
        let mut model = Model {
            nodes,
            elements,
            unassigned_beams: vec![beam_a.clone()],
            ..Default::default()
        };
        model.rebuild_floor_assignment_regions();
        let first = model
            .assign_enclosed_slab_to_matching_region(
                &[NodeId(0), NodeId(4), NodeId(5), NodeId(3)],
                plate.clone(),
            )
            .expect("左半分の割当領域");
        let second = model
            .assign_enclosed_slab_to_matching_region(
                &[NodeId(4), NodeId(1), NodeId(2), NodeId(5)],
                plate,
            )
            .expect("右半分の割当領域");
        let mut region = FloorRegion::new(
            FloorRegionId(0),
            vec![NodeId(0), NodeId(1), NodeId(2), NodeId(3)],
        );
        region.slab_ids = vec![first, second];
        region.secondary_beams = vec![beam_a, beam_b];
        let materials = vec![Material {
            id: MaterialId(0),
            name: "SN400".into(),
            category: MaterialCategory::Steel,
            young: 205_000.0,
            poisson: 0.3,
            density: 7.85e-9,
            shear: None,
            fc: None,
            fy: Some(235.0),
            concrete_class: Default::default(),
            strength_factor: None,
        }];
        let mut sections = vec![Section {
            frame_use: Some(FrameSectionUse::Beam),
            id: SectionId(0),
            name: "H".into(),
            floor: None,
            area: 10_000.0,
            iy: 1.0e8,
            iz: 1.0e7,
            j: 1.0e6,
            depth: 400.0,
            width: 200.0,
            as_y: 0.0,
            as_z: 0.0,
            panel_thickness: None,
            thickness: None,
            shape: None,
            material: Some(MaterialId(0)),
            rebar_material: None,
            shear_rebar_material: None,
            steel_material: None,
            property_basis: Default::default(),
        }];
        let mut girder = sections[0].clone();
        girder.id = SectionId(1);
        girder.name = "G".into();
        girder.frame_use = Some(FrameSectionUse::Girder);
        sections.push(girder);
        model.unassigned_beams.clear();
        model.floor_regions.push(region);
        model.materials = materials;
        model.sections = sections;
        model
    }

    /// 小梁に支持された小梁があっても、床の面荷重は 1 N も失わずに主架構へ届く。
    ///
    /// 逐次伝達が無いと、小梁 B の反力は大梁の材軸上に無い節点 6 へ載り、
    /// `DofMap::build` が非構造節点として黙って捨てる（§3.4 F10）。
    #[test]
    fn beam_on_beam_delivers_all_floor_load_to_primary() {
        let model = beam_on_beam_model();
        model.validate().expect("valid model");

        let beam_map = beam_elem_map(&model);
        let beam_loads =
            slab_beam_loads_with(&model, |s| model.slab_dead_intensity(s), false, &beam_map)
                .unwrap();
        let (nodal, mut member) = slab_load_case_content(&model, &beam_loads);
        let (nodal, extra) = sepika_load::secondary::resolve_nodal_to_primary(
            &model,
            nodal,
            sepika_load::secondary::SPAN_TOL_MM,
        );
        member.extend(extra);

        let connected = sepika_load::secondary::node_connected_flags(&model);
        let mut delivered = 0.0_f64;
        let mut dropped = 0.0_f64;
        for nl in &nodal {
            let w = -nl.values[2];
            if connected.get(nl.node.index()).copied().unwrap_or(false) {
                delivered += w;
            } else {
                dropped += w;
            }
        }
        for ml in &member {
            let total = match ml.kind {
                MemberLoadKind::Distributed { a, b, w1, w2 } => (w1 + w2) / 2.0 * (b - a),
                MemberLoadKind::Point { p, .. } => p,
            };
            delivered += total * -ml.dir[2];
        }

        let expected = 0.005 * 6000.0 * 6000.0;
        assert!(
            dropped.abs() < 1e-6,
            "非構造節点で捨てられる荷重 {dropped} N"
        );
        assert!(
            (delivered - expected).abs() / expected < 1e-9,
            "主架構へ届いた荷重 {delivered} N != 期待 {expected} N"
        );
    }

    /// 架け側（B）の反力は受け側（A）の集中荷重として渡り、A の反力に含まれる。
    #[test]
    fn reaction_of_supported_beam_lands_on_supporting_beam() {
        use sepika_load::cascade::{self as cascade, SupportAt};

        let model = beam_on_beam_model();
        let transfer = cascade::solve(&model, |s| model.slab_dead_intensity(s), false).unwrap();

        let ka = sepika_core::ids::SecondaryMemberId(4);
        let kb = sepika_core::ids::SecondaryMemberId(6);
        let b = transfer.members.get(&kb).expect("B");
        let i6 = 0;
        assert!(
            matches!(b.supports[i6], SupportAt::Secondary { key, .. } if key == ka),
            "B の端は A に載る: {:?}",
            b.supports
        );

        let a = transfer.members.get(&ka).expect("A");
        assert_eq!(
            a.supports,
            [SupportAt::Primary, SupportAt::Primary],
            "A の両端は大梁で終端する"
        );
        let has_point = a.member_loads.iter().any(
            |l| matches!(l, MemberLoadKind::Point { p, .. } if (p - b.reactions[i6]).abs() < 1e-9),
        );
        assert!(
            has_point || b.reactions[i6].abs() < 1e-9,
            "A の荷重に B の反力 {} が集中荷重として入る: {:?}",
            b.reactions[i6],
            a.member_loads
        );
    }
}
