//! 重力（DL/LL）・地震（EX/EY）荷重ケースの自動生成（モデルは書き換えない）。
//!
//! 算定と適用は別に行い、GUI は作業コピーの同期結果を Undo 可能な操作で採用する。

use sepika_core::ids::LoadCaseId;
#[cfg(test)]
use sepika_core::ids::{ElemId, NodeId};
use sepika_core::model::{
    LoadCase, LoadCaseKind, LoadPurpose, MemberLoad, MemberLoadKind, Model, NodalLoad,
    DL_CASE_NAME, EX_CASE_NAME, EY_CASE_NAME, LL_FRAME_CASE_NAME, LL_SEISMIC_CASE_NAME,
};
use sepika_load::floor::{self, BeamLoad, LoadShape, LoadTarget};
use sepika_load::secondary::{resolve_nodal_to_primary, SPAN_TOL_MM};
use sepika_solver::statics::analysis::{self, SeismicDir};

use crate::error::JobError;
use crate::settings::AnalysisSettings;

/// 同じケース ID の基準案に対する自動生成荷重の差。比較元がない場合は差を返さない。
pub struct AutoLoadComparison {
    pub nodal_count: usize,
    pub nodal_force_n: [f64; 3],
    pub nodal_difference_n: Option<[f64; 3]>,
    pub member_count: usize,
    pub member_changed: Option<bool>,
}

/// 手入力を除き、節点荷重の合計と案−基準の差を全体座標 XYZ 順 [N] で返す。
pub fn compare_auto_loads(case: &LoadCase, baseline: &Model) -> AutoLoadComparison {
    fn nodal(case: &LoadCase) -> (usize, [f64; 3]) {
        let mut count = 0;
        let mut sum = [-0.0; 3];
        for load in case.nodal.iter().filter(|l| l.source.is_auto()) {
            count += 1;
            for (total, v) in sum.iter_mut().zip(load.values) {
                *total += v;
            }
        }
        (count, sum)
    }
    fn members(case: &LoadCase) -> Vec<&MemberLoad> {
        case.member.iter().filter(|l| l.source.is_auto()).collect()
    }
    let base = baseline.load_cases.iter().find(|other| other.id == case.id);
    let (nodal_count, nodal_force_n) = nodal(case);
    let nodal_difference_n = base.map(|other| {
        let (_, base_force_n) = nodal(other);
        std::array::from_fn(|i| nodal_force_n[i] - base_force_n[i])
    });
    let current = members(case);
    // PartialEq では同じビット列の NaN が不一致になり、符号付きゼロの違いも失われる。
    let member_changed = base.map(|other| {
        bincode::serialize(&members(other)).unwrap() != bincode::serialize(&current).unwrap()
    });
    AutoLoadComparison {
        nodal_count,
        nodal_force_n,
        nodal_difference_n,
        member_count: current.len(),
        member_changed,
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
            case.id
        })
        .collect()
}

/// 標準重力荷重を同期する。失敗時は旧自動荷重を除去し、手入力は保持する。
pub fn sync_gravity_loads(
    model: &mut Model,
    gravity: Option<Vec<AutoLoadCaseContent>>,
) -> Vec<(LoadCaseId, String)> {
    if let Some(cases) = gravity {
        apply_auto_load_cases(model, &cases);
        Vec::new()
    } else {
        clear_unsynced_gravity_loads(model)
            .into_iter()
            .map(|id| (id, "ケースの重力荷重が未採用です".into()))
            .collect()
    }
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

/// 床の DL 分配 `BeamLoad` 列。
/// 荷重ケースの全部材荷重ではない（梁・壁版の自重を含まない）。
/// 床板自重の参照が未解決、または参照鋼の物理単位重量が固定値を超える場合はエラー。
pub fn compute_dl_beam_loads(
    model: &Model,
) -> Result<Vec<BeamLoad>, sepika_load::floor::FloorDistributionError> {
    let beam_map = beam_elem_map(model);
    let loads = slab_beam_loads_with(
        model,
        |slab| model.slab_dead_intensity(slab),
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
        sepika_load::wall_plate_load::dl_ratios(model, plate).map_err(JobError::InvalidInput)?;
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

fn compute_gravity_auto_load_cases_impl(model: &Model) -> Result<AutoLoadComputeResult, JobError> {
    sepika_load::floor::validate_one_way_directions(model)
        .map_err(|e| crate::error::JobError::InvalidInput(e.to_string()))?;
    model
        .validate_slab_placements()
        .map_err(crate::error::JobError::InvalidInput)?;
    let mut dl_beam_loads =
        compute_dl_beam_loads(model).map_err(|error| JobError::InvalidInput(error.to_string()))?;
    dl_beam_loads.extend(perimeter_beam_loads(model, None)?);

    let (mut dl_nodal, mut dl_member) = slab_load_case_content(model, &dl_beam_loads);
    let load_cfg = model.load_cfg.clone().unwrap_or_default();
    let initialized =
        if model.stories.is_empty() && model.elements.iter().any(|e| model.is_rc_column(e)) {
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
        )));
    }
    let (sw_nodal, sw_member) =
        sepika_load::self_weight::self_weight_case_content(self_weight_model, &load_cfg)
            .map_err(crate::error::JobError::InvalidInput)?;
    dl_nodal.extend(sw_nodal);
    dl_member.extend(sw_member);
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

    if let Err(reason) = analysis::validate_standard_seismic_diaphragms(model) {
        notices.push(reason.to_string());
        return AutoLoadComputeResult { cases, notices };
    }

    if let Err(reason) = model.validate_wall_weight_generation() {
        notices.push(reason);
        return AutoLoadComputeResult { cases, notices };
    }

    let t = settings.seismic_period_s(model, design_period);
    let Some(t) = t else {
        notices.push(
            "固有値解析の周期を用いる標準地震力は未対応です。略算を選択してください。".into(),
        );
        return AutoLoadComputeResult { cases, notices };
    };

    let cfg = settings.seismic_cfg(SeismicDir::X);
    match analysis::build_standard_seismic_cases(model, cfg, t) {
        Ok(pair) => {
            for ((_, name), lc) in STANDARD_SEISMIC_AUTO_CASES.into_iter().zip(pair) {
                let resultants = analysis::seismic_layer_resultants(model, &lc);
                notices.extend(resultants.into_iter().filter_map(|row| {
                    row.resultant.err().map(|reason| {
                        format!(
                            "{name} の層 {} の Ai 地震力の合力位置を算定できません: {reason}",
                            row.story_id.0
                        )
                    })
                }));
                cases.push(AutoLoadCaseContent {
                    name,
                    kind: lc.kind,
                    nodal: lc.nodal,
                    member: lc.member,
                });
            }
        }
        Err(error) => {
            for (_, name) in STANDARD_SEISMIC_AUTO_CASES {
                notices.push(format!("{name} の Ai 地震力を再生成できません: {error}"));
            }
        }
    }

    AutoLoadComputeResult { cases, notices }
}

/// 標準 EX/EY の Ai 再生成失敗時に、旧 Auto 水平力を除去する同期内容を補う。
pub fn clear_failed_seismic_cases(model: &Model, result: &mut AutoLoadComputeResult) {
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
    clear_failed_seismic_cases(model, &mut seismic);
    Ok(AutoLoadComputeResult {
        cases: gravity.cases.into_iter().chain(seismic.cases).collect(),
        notices: seismic.notices,
    })
}

/// `cases` の内容を model の同名ケースへ Auto 分として書き込む（無ければ作成）。undo なし。
pub fn apply_auto_load_cases(model: &mut Model, cases: &[AutoLoadCaseContent]) {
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
            let Some(new_id) = model.next_load_case_id() else {
                continue;
            };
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
        let shapes = [
            SectionShape::SteelH {
                height: 400.0,
                width: 200.0,
                web_thick: 8.0,
                flange_thick: 13.0,
                root_r: Some(13.0),
            },
            SectionShape::SteelBox {
                height: 400.0,
                width: 200.0,
                thick: 12.0,
                horizontal_thick: 12.0,
                corner_r: None,
            },
        ];
        for (id, shape) in (0..).zip(shapes) {
            let mut sec = shape
                .input_section(SectionId(id), format!("S{id}"))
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
        assert!(error.contains("角R") || error.contains("外角"), "{error}");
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
        assert!(error.contains("角R") || error.contains("外角"), "{error}");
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

    fn bare_beam_model() -> Model {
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
        model
    }

    #[test]
    fn gravity_reports_unresolved_secondary_reactions_even_without_walls() {
        use sepika_core::ids::{MaterialId, SecondaryMemberId};
        use sepika_core::model::{
            Material, MaterialCategory, SecondaryMember, SecondaryMemberEnds,
        };
        let mut model = bare_beam_model();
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
            lateral_bracing_exclusions: None,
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
    fn rejected_gravity_sync_keeps_manual_and_independent_case_loads() {
        let mut model = bare_beam_model();
        let id = sepika_core::ids::ElemId(0);
        let manual = MemberLoad::manual(
            id,
            [0.0, 0.0, -1.0],
            MemberLoadKind::Point { a: 100.0, p: 2.0 },
        );
        let generated = MemberLoad::auto(
            id,
            [0.0, 0.0, -1.0],
            MemberLoadKind::Point { a: 200.0, p: 3.0 },
        );
        model.load_cases = [DL_CASE_NAME, "設備"]
            .into_iter()
            .enumerate()
            .map(|(i, name)| LoadCase {
                id: LoadCaseId(i as u32),
                name: name.into(),
                kind: if i == 0 {
                    LoadCaseKind::Dead
                } else {
                    LoadCaseKind::Other
                },
                origin: Default::default(),
                nodal: Vec::new(),
                member: vec![manual.clone(), generated.clone()],
            })
            .collect();
        let independent = model.load_cases[1].clone();
        let rejected = sync_gravity_loads(&mut model, None);
        assert_eq!(
            rejected.iter().map(|(id, _)| *id).collect::<Vec<_>>(),
            [LoadCaseId(0)]
        );
        assert_eq!(model.load_cases[0].kind, LoadCaseKind::Dead);
        assert_eq!(model.load_cases[0].member, vec![manual]);
        assert_eq!(model.load_cases[1], independent);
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
            ai_mode: analysis::AiMode::SemiPrecise,
            ..Default::default()
        };
        let result = compute_seismic_auto_load_cases(&model, &settings, None);
        assert!(result.cases.is_empty());
        assert_eq!(result.notices.len(), 1);
    }
}

#[cfg(test)]
mod nodal_reaction_tests {

    use super::*;
    use sepika_core::ids::SectionId;
    use sepika_core::model::{
        ElementData, ElementKind, EndCondition, ForceRegime, LocalAxis, Node,
    };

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
            lateral_bracing_exclusions: None,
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
            lateral_bracing_exclusions: None,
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
