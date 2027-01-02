//! 階（Story）生成の本体。

use super::breakdown::{Basis, Recorder};
use super::*;
use crate::simple_beam::static_reactions;
use sepika_core::model::{MemberLoadKind, ReleasedNodeWeight, WallWeightTotals};
use std::collections::HashSet;
use std::ops::Add;

#[derive(Clone)]
struct WallMass {
    source: String,
    origin: WeightSource,
    band: WallWeightTotals,
    center_xy_mm: [f64; 2],
    horizontal_inertia_t_mm2: [f64; 3],
}

fn add_secondary_wall_mass(
    model: &Model,
    levels_mm: &[f64],
    rows: &mut [Vec<WallMass>],
) -> Result<(), String> {
    let axes = model.secondary_beam_axes();
    for w in model
        .secondary_line_weights
        .iter()
        .filter(|w| w.full_height_wall)
    {
        let source = format!("小梁 {} の階高全体の壁「{}」", w.member.0, w.name);
        let axis = axes
            .iter()
            .find(|ax| ax.member == w.member)
            .ok_or_else(|| format!("{source}: 材軸が未設定です"))?;
        let i = levels_mm
            .iter()
            .position(|z| {
                [axis.a, axis.b]
                    .iter()
                    .all(|p| (p[2] - z).abs() <= DIAPHRAGM_LEVEL_TOL_MM)
            })
            .ok_or_else(|| format!("{source}: 支持点を同じ階の SL に揃えてください"))?;
        if i + 1 >= rows.len() {
            return Err(format!("{source}: 直上階がありません"));
        }
        let MemberLoadKind::Distributed { a, b, .. } = w.distributed(axis.len)? else {
            unreachable!()
        };
        let half_n = w.weight_n_per_mm * (b - a) * 0.5;
        if half_n == 0. {
            continue;
        }
        let [dx, dy] = [0, 1].map(|k| (axis.b[k] - axis.a[k]) / axis.len);
        let center_xy_mm = [
            axis.a[0] + dx * (a + b) * 0.5,
            axis.a[1] + dy * (a + b) * 0.5,
        ];
        let inertia =
            sepika_core::units::to_internal::weight_n_to_mass(half_n) * (b - a).powi(2) / 12.;
        if !inertia.is_finite() || !center_xy_mm.iter().all(|v| v.is_finite()) {
            return Err(format!("{source}: 重心・慣性が非有限です"));
        }
        let mass = WallMass {
            origin: WeightSource::FullHeightWall(w.member),
            source,
            band: WallWeightTotals {
                design_n: half_n,
                physical_n: half_n,
                matrix_n: 0.,
            },
            center_xy_mm,
            horizontal_inertia_t_mm2: [inertia * dy * dy, inertia * dx * dx, inertia * dx * dy],
        };
        rows[i].push(mass.clone());
        rows[i + 1].push(mass);
    }
    Ok(())
}

/// 生成結果。[`Model`] へ適用するのは呼び出し側（EditCommand 経由）。
#[derive(Clone, Debug, PartialEq)]
pub struct StoryGenResult {
    pub wall_weight_generation: sepika_core::model::WallWeightGenerationMode,
    pub released_nodes: Vec<ReleasedNodeWeight>,
    pub master_coupling_t_mm: Vec<(NodeId, [f64; 2])>,
    pub former_masters: Vec<(NodeId, NodeId)>,
    /// 所属が自動または階別設定から再現できる剛床のみ。専用代表は全剛床に作る。
    pub automatic_diaphragms: Vec<Constraint>,
    /// 階 ID と自動算定重量 `[N]`。手入力採用値とは独立。
    pub calculated_weights: Vec<(StoryId, f64)>,
    /// 入力と同順・同じ ID の階。
    pub stories: Vec<Story>,
    /// 各節点の所属階（`model.nodes` と同順）。
    /// 長さは `model.nodes.len()`（新規に生成される代表節点は含まない。
    /// 代表節点の所属階は `rep_nodes` 側の `story` フィールドが正）。
    pub node_story: Vec<Option<StoryId>>,
    /// 各階の剛床拘束（`Reducer` が読む `model.constraints` 用）。
    pub constraints: Vec<Constraint>,
    /// 生成・更新される剛床代表節点（座標＝慣性力重心、拘束・所属階設定済み）。
    /// ID が既存の `model.nodes` 範囲内なら置換（再利用）、範囲外なら新規追加。
    pub rep_nodes: Vec<Node>,
    /// 適用後の `model.generated_masters` の全量。
    pub generated_masters: Vec<NodeId>,
    /// 部材別ダンパー指定と配置の生成記録（空指定も記録する）。
    pub damper_mass_generation: sepika_core::model::DamperMassGeneration,
}

/// 明示入力済みの階へ節点・剛床・地震用重量を割り付ける。
/// FL・ΔSL 不足、階順・所属・剛床不成立はエラー。階定義と既存節点座標を保持する。
/// 自重同期済み DL は [`generate_stories_with_synced_self_weight`] を使う。
pub fn generate_stories_multi(
    model: &Model,
    gravity_lcs: &[LoadCaseId],
) -> Result<StoryGenResult, String> {
    generate_stories_with_opts(model, gravity_lcs, true, MassMethod::default())
}

/// 剛床代表節点（マスター）の拘束を、スレーブが実際にその方向へ動けるかで決める。
/// 構造節点のスレーブだけを可動性の判定対象とする。Rz は並進が 1 つでも自由なときだけ自由にする。
fn master_restraint(
    model: &Model,
    common: Dof6Mask,
    slaves: &[NodeId],
    structural: &[bool],
) -> Dof6Mask {
    let free_slave = |dof: Dof| {
        slaves.iter().any(|n| {
            structural.get(n.index()).copied().unwrap_or(false)
                && !model.foundations.rigid_center(*n)
                && model
                    .nodes
                    .get(n.index())
                    .is_some_and(|s| !s.restraint.is_fixed(dof))
        })
    };
    let mut m = common;
    let (ux_free, uy_free) = (free_slave(Dof::Ux), free_slave(Dof::Uy));
    if !ux_free {
        m.set_fixed(Dof::Ux);
    }
    if !uy_free {
        m.set_fixed(Dof::Uy);
    }
    if !ux_free && !uy_free {
        m.set_fixed(Dof::Rz);
    }
    m
}

fn check_former_master(
    model: &Model,
    node: &Node,
    structural: bool,
    restraint: Dof6Mask,
    [gx, gy]: [f64; 2],
    story_name: &str,
    number: usize,
) -> Result<(), String> {
    let id = node.id;
    let rotation_free = !restraint.is_fixed(Dof::Rz);
    if !structural {
        if model
            .weight_settings
            .assignments
            .iter()
            .any(|a| matches!(a.scope, sepika_core::model::WeightScope::Node(n) if n == id))
        {
            return Err(format!("階 {story_name} の剛床 {number} の旧代表節点 N{} は架構に接続していないため、集中重量の取付先には所属する構造節点を指定してください。", id.0));
        }
        if node.mass.is_some()
            || node.support_spring.is_some()
            || [Dof::Ux, Dof::Uy, Dof::Rz]
                .into_iter()
                .any(|d| node.restraint.is_fixed(d))
            || model
                .load_cases
                .iter()
                .flat_map(|lc| &lc.nodal)
                .any(|l| l.node == id && !l.source.is_auto())
        {
            return Err(format!("階 {story_name} の剛床 {number} の旧代表節点 N{} は架構に接続していないため、質量・荷重・面内支持を所属節点に保持できません。構造節点への入力を確認してください。", id.0));
        }
    }
    if !rotation_free && !node.restraint.is_fixed(Dof::Rz) {
        return Err(format!("階 {story_name} の剛床 {number} の旧代表節点 N{} は Rz が自由です。水平並進を拘束した専用代表では面内回転の拘束を保持できません。", id.0));
    }
    for (dof, arm_mm) in [
        (Dof::Ux, gy - node.coord[1]),
        (Dof::Uy, node.coord[0] - gx),
        (Dof::Rz, 0.),
    ] {
        let reason = if node.restraint.is_fixed(dof) {
            (!restraint.is_fixed(dof) || (rotation_free && arm_mm != 0.)).then_some("固定支持")
        } else if model.foundations.rigid_center(id) || (dof == Dof::Rz && !rotation_free) {
            None
        } else {
            model.constraints.iter().find_map(|c| match c {
                Constraint::RigidLink { slaves, dofs, .. }
                    if slaves.contains(&id) && dofs.is_fixed(dof) =>
                {
                    Some("剛体連結")
                }
                Constraint::Mpc { master, terms }
                    if *master == id && terms.iter().any(|(_, d, _)| *d == dof) =>
                {
                    Some("MPC")
                }
                _ => None,
            })
        };
        if let Some(reason) = reason {
            return Err(format!("階 {story_name} の剛床 {number} の旧代表節点 N{} を所属節点にすると {dof:?} の{reason}を保持できません。面内拘束を確認してください。", id.0));
        }
    }
    Ok(())
}

/// 自重の算入方法。
#[derive(Clone, Copy, PartialEq, Eq)]
pub enum SelfWeightMode {
    /// 密度から直接算入する（重力ケースに自重が含まれないモデル）。
    Density,
    /// `gravity_lcs` のケース内容だけを算入する。モデル自重の置換もしない。
    GravityCasesOnly,
    /// 呼び出し側が `gravity_lcs` に自重同期済み DL（`compute_gravity_auto_load_cases` が
    /// 生成した自動荷重）を含むことを保証する前提で、質量のみ物理質量へ置換する。
    /// 不整合により置換後の質量相当重量が負になる場合はエラー。
    SyncedGravityCases,
}

/// [`generate_stories_multi`] の自重算入方法を選べる版。
///
/// `include_density_self_weight = true` は密度から直接算入し
/// （[`generate_stories_multi`] と同じ）、`false` は密度からの直接算入を行わず
/// `gravity_lcs` のケース内容だけを算入する。`false` は質量も重力ケースの内容のみ
/// とし、モデル自重の置換・質量行列分の控除をしない。
/// 重力ケースへ自重を同期済みの標準構成で質量を物理質量へ置換する場合は
/// [`generate_stories_with_synced_self_weight`] を使う。
pub fn generate_stories_with_opts(
    model: &Model,
    gravity_lcs: &[LoadCaseId],
    include_density_self_weight: bool,
    mass_method: MassMethod,
) -> Result<StoryGenResult, String> {
    let mode = if include_density_self_weight {
        SelfWeightMode::Density
    } else {
        SelfWeightMode::GravityCasesOnly
    };
    generate_stories_with_record(model, gravity_lcs, mode, mass_method, false)
        .map(|(result, _)| result)
}

/// 呼び出し側が `gravity_lcs` に自重同期済みの DL（`compute_gravity_auto_load_cases` が
/// 生成した自動荷重）を含むことを保証すること。不整合により置換後の質量相当重量が
/// 負になる場合はエラー。
///
/// `gravity_lcs` のケース内容だけを階の設計地震用重量へ算入し、そのうち自重相当分を
/// 物理質量へ置換して質点質量を算定する（質量行列に計上される分は控除する）。
/// 床板の設計自重が未算定または密度条件に不適合ならエラー。
pub fn generate_stories_with_synced_self_weight(
    model: &Model,
    gravity_lcs: &[LoadCaseId],
    mass_method: MassMethod,
) -> Result<StoryGenResult, String> {
    generate_stories_with_record(
        model,
        gravity_lcs,
        SelfWeightMode::SyncedGravityCases,
        mass_method,
        false,
    )
    .map(|(result, _)| result)
}

/// 階生成と同時に、指定時のみ入力階順に自動重量と物理質量の内訳を記録する。
pub fn generate_stories_with_record(
    model: &Model,
    gravity_lcs: &[LoadCaseId],
    mode: SelfWeightMode,
    mass_method: MassMethod,
    record: bool,
) -> Result<(StoryGenResult, Vec<StoryWeightBreakdown>), String> {
    model.validate_wall_primary_materials()?;
    model
        .validate_wall_attr_refs()
        .map_err(|error| error.to_string())?;
    model
        .validate_member_weight_refs()
        .map_err(|error| error.to_string())?;
    for (index, &id) in model.generated_masters.iter().enumerate() {
        if model.nodes.get(id.index()).is_none_or(|node| node.id != id) {
            return Err(format!(
                "generated_masters[{index}] -> 存在しない Node {}",
                id.0
            ));
        }
    }
    model.validate_damper_weights()?;
    if model
        .nodes
        .iter()
        .all(|node| model.generated_masters.contains(&node.id))
    {
        return Err("節点がありません".into());
    }
    model.validate_story_plans()?;
    let mut nodes_by_story = model.checked_story_nodes()?;
    let story_levels: Vec<f64> = model.stories.iter().map(|s| s.sl_mm().unwrap()).collect();
    let structural = sepika_core::dof::structural_nodes_without_diaphragms(model);

    let mut trace = record.then(|| Recorder::new(&nodes_by_story, model.nodes.len()));
    let mut node_weight = vec![0.0f64; model.nodes.len()];
    let load_cfg = model.load_cfg.clone().unwrap_or_default();
    let damper_inputs = model.damper_mass_inputs()?;
    for damper in load_cfg.dampers.iter().filter(|d| d.total_weight > 0.0) {
        let elem = model.element(damper.elem).expect("検証済みの部材参照");
        for id in &elem.nodes {
            if !nodes_by_story.iter().any(|nodes| nodes.contains(id)) {
                return Err(format!(
                    "部材 {} のダンパー総重量の節点 {} の帰属階を解決できません",
                    elem.id.0, id.0
                ));
            }
        }
    }

    let mut is_base_node = vec![false; model.nodes.len()];
    for e in &model.elements {
        if !matches!(e.kind, ElementKind::Brace) {
            for n in &e.nodes {
                if let Some(slot) = is_base_node.get_mut(n.index()) {
                    *slot = true;
                }
            }
        }
    }

    let k_brace_redistribute =
        |add: &mut dyn FnMut(usize, f64), ni: usize, nj: usize, wi: f64, wj: f64| match (
            is_base_node[ni],
            is_base_node[nj],
        ) {
            (true, false) => add(ni, wi + wj),
            (false, true) => add(nj, wi + wj),
            (true, true) | (false, false) => {
                add(ni, wi);
                add(nj, wj);
            }
        };

    let mut secondary_only = model.clone();
    secondary_only.clear_story_weight_walls();
    let wall_weights = if mode == SelfWeightMode::GravityCasesOnly {
        Vec::new()
    } else {
        model
            .wall_plates
            .iter()
            .map(|p| {
                model.validate_wall_design_self_weight(p)?;
                model.wall_weight(p)
            })
            .collect::<Result<Vec<_>, _>>()?
    };
    let mut wall_bands = vec![Vec::new(); story_levels.len()];
    for w in &wall_weights {
        for (rows, band) in wall_bands.iter_mut().zip(w.floor_bands(&model.stories)?) {
            rows.push(band);
        }
    }

    let mut masses: Vec<Vec<WallMass>> = wall_bands
        .iter()
        .map(|bands| {
            bands
                .iter()
                .map(|w| WallMass {
                    source: format!("壁版 {}", w.plate.0),
                    origin: WeightSource::Wall(w.plate),
                    band: w.band,
                    center_xy_mm: w.center_xy_mm,
                    horizontal_inertia_t_mm2: w.horizontal_inertia_t_mm2,
                })
                .collect()
        })
        .collect();
    if mode != SelfWeightMode::GravityCasesOnly {
        add_secondary_wall_mass(model, &story_levels, &mut masses)?;
    }
    let self_weight_items = if mode == SelfWeightMode::GravityCasesOnly {
        Vec::new()
    } else {
        enumerate_self_weight(model, &load_cfg)?
    };

    let distribute =
        |target: &mut [f64], item: &SelfWeightItem, basis: Basis, trace: &mut Option<Recorder>| {
            let source = match item {
                SelfWeightItem::Node { node, .. } => WeightSource::Added(model.nodes[*node].id),
                SelfWeightItem::Line { elem_idx, .. } | SelfWeightItem::Girder { elem_idx, .. } => {
                    WeightSource::Member(model.elements[*elem_idx].id)
                }
                SelfWeightItem::Upstand { elem_idx, .. } => {
                    WeightSource::Upstand(model.elements[*elem_idx].id)
                }
                SelfWeightItem::Damper { elem_idx, .. } => {
                    WeightSource::Damper(model.elements[*elem_idx].id)
                }
            };
            let mut add = |node: usize, n: f64| {
                target[node] += n;
                if let Some(t) = trace {
                    t.member(node, source, basis, n);
                }
            };
            match item {
                SelfWeightItem::Node { node, weight_n } => {
                    if basis != Basis::Matrix {
                        add(*node, *weight_n);
                    }
                }
                SelfWeightItem::Girder {
                    elem_idx,
                    design,
                    physical,
                    body,
                } => {
                    let elem = &model.elements[*elem_idx];
                    let load = match basis {
                        Basis::Load => design,
                        Basis::MassEquiv => physical,
                        Basis::Matrix => body,
                    };
                    let (i, j) = static_reactions(load, model.member_length(elem));
                    add(elem.nodes[0].index(), i);
                    add(elem.nodes[1].index(), j);
                }
                SelfWeightItem::Upstand { elem_idx, segments } => {
                    if basis != Basis::Matrix {
                        let elem = &model.elements[*elem_idx];
                        for segment in segments {
                            let load = match basis {
                                Basis::Load => &segment.design_load,
                                Basis::MassEquiv => &segment.mass_equivalent_load,
                                Basis::Matrix => unreachable!(),
                            };
                            let (a, b) = static_reactions(load, model.member_length(elem));
                            add(elem.nodes[0].index(), a);
                            add(elem.nodes[1].index(), b);
                        }
                    }
                }
                SelfWeightItem::Line {
                    elem_idx,
                    load,
                    mass_equiv,
                    matrix_mass_equiv,
                    extra_bottom_load,
                    extra_bottom_mass_equiv,
                    is_column,
                } => {
                    let (total, extra) = match basis {
                        Basis::Load => (*load, *extra_bottom_load),
                        Basis::MassEquiv => (*mass_equiv, *extra_bottom_mass_equiv),
                        Basis::Matrix => (*matrix_mass_equiv, 0.0),
                    };
                    let elem = &model.elements[*elem_idx];
                    let ni = elem.nodes[0].index();
                    let nj = elem.nodes[1].index();
                    if *is_column {
                        let (ci, cj) = (model.nodes[ni].coord, model.nodes[nj].coord);
                        let (top, bottom) = if ci[2] <= cj[2] { (nj, ni) } else { (ni, nj) };
                        add(top, total / 2.0);
                        add(bottom, total / 2.0 + extra);
                    } else if matches!(elem.kind, ElementKind::Brace)
                        && load_cfg.k_brace_rule == KBraceWeightRule::BaseNodesOnly
                    {
                        k_brace_redistribute(&mut add, ni, nj, total / 2.0, total / 2.0);
                    } else {
                        add(ni, total / 2.0);
                        add(nj, total / 2.0);
                    }
                }
                SelfWeightItem::Damper {
                    elem_idx: _,
                    ni,
                    nj,
                    load,
                    mass_equiv,
                } => {
                    let total = match basis {
                        Basis::Load => *load,
                        Basis::MassEquiv => *mass_equiv,
                        Basis::Matrix => 0.0,
                    };
                    add(*ni, total / 2.0);
                    add(*nj, total / 2.0);
                }
            }
        };

    let mut node_mass_equiv = vec![0.0f64; model.nodes.len()];
    let mut node_matrix_mass_equiv = vec![0.0f64; model.nodes.len()];
    let mut distribute_self_weight = |design: &mut [f64],
                                      physical: &mut [f64],
                                      trace: &mut Option<Recorder>|
     -> Result<(), String> {
        use crate::cascade::SelfWeightBasis;
        for item in &self_weight_items {
            distribute(design, item, Basis::Load, trace);
            distribute(physical, item, Basis::MassEquiv, trace);
            distribute(&mut node_matrix_mass_equiv, item, Basis::Matrix, trace);
        }
        let mut receive =
            |basis, elem, id: NodeId, n: f64, source: fn(WeightReceiver) -> WeightSource| {
                let i = id.index();
                let recorded = match basis {
                    SelfWeightBasis::Design => {
                        design[i] += n;
                        Basis::Load
                    }
                    SelfWeightBasis::MassEquiv => {
                        physical[i] += n;
                        Basis::MassEquiv
                    }
                };
                if let Some(t) = trace {
                    let to = match elem {
                        Some(id) => WeightReceiver::Member(id),
                        None => WeightReceiver::Node(id),
                    };
                    t.member(i, source(to), recorded, n);
                }
            };
        let synced = mode == SelfWeightMode::SyncedGravityCases;
        for basis in [SelfWeightBasis::Design, SelfWeightBasis::MassEquiv] {
            crate::wall_plate_load::accumulate_wall_and_secondary_with_basis(
                &secondary_only,
                |elem, id, n| receive(basis, elem, id, n, WeightSource::Secondary),
                basis,
                synced,
            )?;
        }
        if synced {
            crate::slab_load::accumulate_synced_self_weight(model, |basis, elem, id, n| {
                receive(basis, elem, id, n, WeightSource::Slab)
            })?;
        }
        Ok(())
    };

    if mode == SelfWeightMode::Density {
        distribute_self_weight(&mut node_weight, &mut node_mass_equiv, &mut trace)?;
    }

    let elem_idx_by_id: std::collections::HashMap<sepika_core::ids::ElemId, usize> = model
        .elements
        .iter()
        .enumerate()
        .map(|(i, e)| (e.id, i))
        .collect();
    let mut seen_lcs: std::collections::HashSet<LoadCaseId> = std::collections::HashSet::new();
    let mut gravity_weight = vec![0.0f64; model.nodes.len()];
    for &lc_id in gravity_lcs {
        if !seen_lcs.insert(lc_id) {
            continue;
        }
        let Some(lc) = model.load_cases.iter().find(|c| c.id == lc_id) else {
            continue;
        };
        let synced_dl = mode == SelfWeightMode::SyncedGravityCases
            && lc.kind == sepika_core::model::LoadCaseKind::Dead
            && lc.name == sepika_core::model::DL_CASE_NAME;
        let mut gravity =
            |receiver, source: sepika_core::model::LoadSource, node: usize, n: f64| {
                gravity_weight[node] += n;
                if let Some(t) = &mut trace {
                    let manual = !source.is_auto();
                    let origin = (manual || !synced_dl).then_some(WeightSource::Gravity {
                        case: lc_id,
                        manual,
                        receiver,
                    });
                    t.gravity(node, origin, n);
                }
            };
        for nl in &lc.nodal {
            if mode == SelfWeightMode::SyncedGravityCases
                && nl.source == sepika_core::model::LoadSource::WallSelfWeight
            {
                continue;
            }
            if nl.values[2] < 0.0 {
                gravity(
                    WeightReceiver::Node(nl.node),
                    nl.source,
                    nl.node.index(),
                    -nl.values[2],
                );
            }
        }
        for ml in &lc.member {
            if mode == SelfWeightMode::SyncedGravityCases
                && ml.source == sepika_core::model::LoadSource::WallSelfWeight
            {
                continue;
            }
            let Some(elem) = elem_idx_by_id
                .get(&ml.elem)
                .map(|&i| &model.elements[i])
                .filter(|e| e.nodes.len() >= 2)
            else {
                continue;
            };
            let dz = ml.dir[2];
            if dz >= 0.0 {
                continue;
            }
            let ni = elem.nodes[0].index();
            let nj = elem.nodes[1].index();
            let len = model.member_length(elem);
            let (ri, rj) = static_reactions(&ml.kind, len);
            let scale = -dz;
            let mut add = |node, n| gravity(WeightReceiver::Member(ml.elem), ml.source, node, n);
            if matches!(elem.kind, ElementKind::Brace)
                && load_cfg.k_brace_rule == KBraceWeightRule::BaseNodesOnly
            {
                k_brace_redistribute(&mut add, ni, nj, ri * scale, rj * scale);
            } else {
                add(ni, ri * scale);
                add(nj, rj * scale);
            }
        }
    }

    if mode == SelfWeightMode::SyncedGravityCases && masses.iter().any(|rows| !rows.is_empty()) {
        let mut tagged = 0.0;
        for lc in model
            .load_cases
            .iter()
            .filter(|lc| gravity_lcs.contains(&lc.id))
        {
            for n in lc
                .nodal
                .iter()
                .filter(|n| n.source == sepika_core::model::LoadSource::WallSelfWeight)
            {
                tagged -= n.values[2];
            }
            for m in lc
                .member
                .iter()
                .filter(|m| m.source == sepika_core::model::LoadSource::WallSelfWeight)
            {
                let e = model
                    .element(m.elem)
                    .ok_or("同期壁荷重の支持部材がありません")?;
                let (a, b) = static_reactions(&m.kind, model.member_length(e));
                tagged += (a + b) * -m.dir[2];
            }
        }
        let expected: f64 = masses.iter().flatten().map(|w| w.band.design_n).sum();
        if (tagged - expected).abs() > 1e-6 * expected.max(1.0) {
            return Err(format!(
                "壁版 {:?}: 同期DLの壁自重記録が未生成または古いです（同期{} N、総量{} N）",
                wall_weights.iter().map(|w| w.plate.0).collect::<Vec<_>>(),
                tagged,
                expected
            ));
        }
    }

    for i in 0..model.nodes.len() {
        node_weight[i] += gravity_weight[i];
    }
    match mode {
        SelfWeightMode::Density => {
            for i in 0..model.nodes.len() {
                node_mass_equiv[i] += gravity_weight[i];
            }
        }
        SelfWeightMode::GravityCasesOnly => {
            node_mass_equiv.copy_from_slice(&gravity_weight);
        }
        SelfWeightMode::SyncedGravityCases => {
            // 負の置換質量をclampすると、重力ケースから欠落した設計自重を見逃す。
            let mut design_sw = vec![0.0f64; model.nodes.len()];
            let mut physical_sw = vec![0.0f64; model.nodes.len()];
            distribute_self_weight(&mut design_sw, &mut physical_sw, &mut trace)?;
            if let Some(t) = &mut trace {
                t.remaining_dead(&design_sw);
            }
            for i in 0..model.nodes.len() {
                node_mass_equiv[i] = node_weight[i] - design_sw[i] + physical_sw[i];
            }
            let tol = |i: usize| {
                1e-9 * (node_weight[i].abs() + design_sw[i].abs() + physical_sw[i].abs()).max(1.0)
            };
            if let Some(i) = (0..model.nodes.len())
                .find(|&i| !node_mass_equiv[i].is_finite() || node_mass_equiv[i] < -tol(i))
            {
                return Err(format!(
                    "重力ケースに想定した自重が含まれていません（節点 {} の質量相当重量が {} に \
                     なります）",
                    model.nodes[i].id.index(),
                    node_mass_equiv[i]
                ));
            }
        }
    }

    // 補正質点方式では、節点の物理質量相当重量から要素質量行列の負担分を差し引いた
    // 残りを代表質点へ置く。差を0へ切り上げると、負差の分だけ公称総質量が増える。
    // 負差・非有限は質量として配置せず、節点と内訳を示して停止する。
    let node_correction: Option<Vec<f64>> = if mass_method == MassMethod::CorrectedLumped {
        let mut corrections = Vec::with_capacity(model.nodes.len());
        for idx in 0..model.nodes.len() {
            let physical = node_mass_equiv[idx];
            let matrix = node_matrix_mass_equiv[idx];
            let correction = physical - matrix;
            if !physical.is_finite() || !matrix.is_finite() || !correction.is_finite() {
                return Err(format!(
                    "節点 {} の補正質量相当重量が非有限です（物理質量相当 {physical} N、\
                     要素質量行列負担 {matrix} N、差 {correction} N）",
                    model.nodes[idx].id.0
                ));
            }
            // 躯体分は同じ有効質量特性から求めるが、複数項の加算と減算の丸めで
            // 数 ulp の負差が生じ得る。減算の誤差上限 |fl(a-b)-(a-b)| は
            // ε(|a|+|b|) 程度なので、余裕をみた上限を超える負差だけを実質的な負値とみなす。
            // 上限内の負差は数学上の非負値が丸めで負になったものとして0にする。
            let roundoff = 64.0 * f64::EPSILON * (physical.abs() + matrix.abs()).max(1.0);
            if correction < -roundoff {
                return Err(format!(
                    "節点 {} の補正質量相当重量が負になります（物理質量相当 {physical} N、\
                     要素質量行列負担 {matrix} N、差 {correction} N）。\
                     付加線重量・仕上げ面重量など質量行列に含まれない重量の負値や、\
                     自重同期した重力ケースの不足を確認してください",
                    model.nodes[idx].id.0
                ));
            }
            corrections.push(if correction < 0.0 { 0.0 } else { correction });
        }
        Some(corrections)
    } else {
        None
    };

    let mut stories = Vec::new();
    let mut node_story = vec![None; model.nodes.len()];
    let mut released_nodes = Vec::new();
    let mut master_coupling_t_mm = Vec::new();
    let mut former_masters = Vec::new();
    let mut automatic_diaphragms = Vec::new();
    let mut calculated_weights = Vec::new();
    let mut constraints = Vec::new();
    let mut rep_nodes: Vec<Node> = Vec::new();
    let mut generated_masters: Vec<NodeId> = Vec::new();

    let reserved_masters: HashSet<_> = model
        .constraints
        .iter()
        .filter_map(|constraint| {
            if let Constraint::RigidDiaphragm { master, .. } = constraint {
                Some(*master)
            } else {
                None
            }
        })
        .collect();
    let mut reuse_masters = model
        .generated_masters
        .iter()
        .copied()
        .filter(|id| !reserved_masters.contains(id));
    let mut assigned_masters = HashSet::new();
    let mut next_new_id = model.nodes.len() as u32;

    let mut rep_restraint_base = Dof6Mask::FREE;
    rep_restraint_base.set_fixed(Dof::Uz);
    rep_restraint_base.set_fixed(Dof::Rx);
    rep_restraint_base.set_fixed(Dof::Ry);

    for (si, &elev) in story_levels.iter().enumerate() {
        let wall = &masses[si];
        if let Some(t) = &mut trace {
            for w in wall {
                t.add(si, w.origin, w.band.design_n, w.band.physical_n);
            }
        }
        let wall_design: f64 = wall.iter().map(|w| w.band.design_n).sum();
        let wall_physical: f64 = wall.iter().map(|w| w.band.physical_n).sum();
        let story_id = StoryId(si as u32);
        let node_ids: Vec<NodeId> = std::mem::take(&mut nodes_by_story[si]);

        let prev = &model.stories[si];
        let name = prev.name.clone();
        let level_kind = prev.level_kind;
        let weight_override = prev.weight_override;

        let weight: f64 =
            node_ids.iter().map(|n| node_weight[n.index()]).sum::<f64>() + wall_design;
        calculated_weights.push((story_id, weight));

        let mut dynamic_mass = {
            let w_sum: f64 = node_ids
                .iter()
                .map(|n| node_mass_equiv[n.index()])
                .sum::<f64>()
                + wall_physical;
            let (gx, gy) = if w_sum > 0.0 {
                (
                    node_ids
                        .iter()
                        .map(|n| node_mass_equiv[n.index()] * model.nodes[n.index()].coord[0])
                        .sum::<f64>()
                        .add(
                            wall.iter()
                                .map(|w| w.band.physical_n * w.center_xy_mm[0])
                                .sum::<f64>(),
                        )
                        / w_sum,
                    node_ids
                        .iter()
                        .map(|n| node_mass_equiv[n.index()] * model.nodes[n.index()].coord[1])
                        .sum::<f64>()
                        .add(
                            wall.iter()
                                .map(|w| w.band.physical_n * w.center_xy_mm[1])
                                .sum::<f64>(),
                        )
                        / w_sum,
                )
            } else if node_ids.is_empty() {
                (0.0, 0.0)
            } else {
                (
                    node_ids
                        .iter()
                        .map(|n| model.nodes[n.index()].coord[0])
                        .sum::<f64>()
                        / node_ids.len() as f64,
                    node_ids
                        .iter()
                        .map(|n| model.nodes[n.index()].coord[1])
                        .sum::<f64>()
                        / node_ids.len() as f64,
                )
            };
            let mut horizontal_inertia = [0.0; 3];
            let mut add_mass = |weight_n: f64, [x, y]: [f64; 2], [jx, jy, jxy]: [f64; 3]| {
                let mi = sepika_core::units::to_internal::weight_n_to_mass(weight_n);
                let dx = x - gx;
                let dy = y - gy;
                horizontal_inertia[0] += jx + mi * dy * dy;
                horizontal_inertia[1] += jy + mi * dx * dx;
                horizontal_inertia[2] += jxy + mi * dx * dy;
            };
            for n in &node_ids {
                let [x, y, _] = model.nodes[n.index()].coord;
                add_mass(node_mass_equiv[n.index()], [x, y], [0.0; 3]);
            }
            for w in wall {
                add_mass(
                    w.band.physical_n,
                    w.center_xy_mm,
                    w.horizontal_inertia_t_mm2,
                );
            }
            let inertia = if w_sum > 0.0 {
                horizontal_inertia[0] + horizontal_inertia[1]
            } else {
                0.0
            };
            StoryDynamicMass {
                mass_equiv_weight_n: w_sum,
                center_xy_mm: [gx, gy],
                inertia_t_mm2: inertia,
                horizontal_inertia_t_mm2: horizontal_inertia,
                lumped_mass: None,
            }
        };

        let slaves: Vec<NodeId> = node_ids
            .iter()
            .copied()
            .filter(|n| (model.nodes[n.index()].coord[2] - elev).abs() <= DIAPHRAGM_LEVEL_TOL_MM)
            .collect();

        for n in &node_ids {
            node_story[n.index()] = Some(story_id);
        }

        let planned = model.story_plan(prev.id).and_then(|p| p.groups.as_deref());
        if slaves.is_empty() || planned.is_some_and(|g| g.is_empty()) {
            if let Some(w) = wall.iter().find(|w| match mass_method {
                MassMethod::CorrectedLumped => w.band.physical_n - w.band.matrix_n > 0.0,
                MassMethod::LumpedOnly => w.band.physical_n > 0.0,
            }) {
                return Err(format!(
                    "{}: 階 {} の物理質量を代表節点へ配置できません（床面スレーブ節点なし）",
                    w.source, name
                ));
            }
            if let Some(damper) = load_cfg.dampers.iter().find(|d| {
                d.total_weight > 0.0
                    && model
                        .element(d.elem)
                        .is_some_and(|e| e.nodes.iter().any(|id| node_ids.contains(id)))
            }) {
                return Err(format!("部材 {} のダンパー総重量を階 {} の床面代表質点へ配置できません（床面スレーブ節点なし）", damper.elem.0, name));
            }
        }

        let existing: Vec<_> = model.diaphragms_of(prev.id).collect();
        let mut seen = std::collections::HashMap::new();
        for (i, d) in existing.iter().enumerate() {
            if let Some(first) = seen.insert(d.master, i + 1) {
                return Err(format!("階 {name} の剛床 {first} と {} で代表節点 N{} が重複し、重量・物理質量を一意に帰属できません。", i + 1, d.master.0));
            }
        }
        let all_generated = existing.len() > 1
            && existing.iter().all(|d| {
                model.constraints.iter().any(|c| {
                    matches!(c,Constraint::RigidDiaphragm{master,..} if *master==d.master)
                        && model.is_automatic_seismic_diaphragm(c)
                })
            });
        let mut groups: Vec<_> = if let Some(plan) = planned {
            plan.iter()
                .enumerate()
                .map(|(i, g)| (existing.get(i).copied(), g.nodes.clone(), true))
                .collect()
        } else if existing.is_empty() {
            if slaves.is_empty() {
                Vec::new()
            } else {
                vec![(None, slaves.clone(), true)]
            }
        } else {
            existing
                .iter()
                .enumerate()
                .filter_map(|(index,diaphragm)| {
                    let automatic = model.constraints.iter().any(|constraint| {
                        matches!(constraint, Constraint::RigidDiaphragm { master, .. } if *master == diaphragm.master)
                            && model.is_automatic_seismic_diaphragm(constraint)
                    });
                    if automatic && (slaves.is_empty() || (all_generated && index>0)) { return None; }
                    Some((
                        Some(*diaphragm),
                        if automatic {
                            slaves.clone()
                        } else {
                            diaphragm.slaves.to_vec()
                        },
                        automatic,
                    ))
                })
                .collect()
        };
        let mut owners = std::collections::HashMap::new();
        for (i, (existing, members, _)) in groups.iter_mut().enumerate() {
            let number = i + 1;
            if let Some(d) = existing.filter(|d| !model.generated_masters.contains(&d.master)) {
                members.insert(0, d.master);
            }
            let mut unique = HashSet::new();
            members.retain(|id| unique.insert(*id));
            for id in members.iter().copied() {
                if !slaves.contains(&id) {
                    return Err(format!(
                        "階 {name} の剛床 {number} の節点 N{} はこの階の SL 面に所属していません。",
                        id.0
                    ));
                }
                if let Some(first) = owners.insert(id, number) {
                    return Err(format!("階 {name} の剛床 {first} と {number} で節点 N{} の所属が重複し、重量・物理質量を一意に帰属できません。", id.0));
                }
            }
        }
        let net_i = |idx: usize| node_correction.as_ref().unwrap_or(&node_mass_equiv)[idx];
        let partial = matches!(planned, Some([_])) && owners.len() < slaves.len();
        let free = planned == Some(&[]);
        let released_start = released_nodes.len();
        if partial || (free && si > 0 && weight_override.unwrap_or(weight) > 0.) {
            if partial
                && damper_inputs.iter().any(|d| {
                    d.weight_n > 0.
                        && d.nodes.iter().any(|id| {
                            node_story[id.index()] == Some(story_id) && !owners.contains_key(id)
                        })
                })
            {
                return Err(format!(
                    "階 {name} のダンパー総重量を解除後の床面代表質点に配置できません"
                ));
            }
            let mut total_t = 0.;
            for id in &node_ids {
                let mass_t = model.nodes[id.index()].mass.map_or(0., |m| m[0]);
                if !mass_t.is_finite()
                    || mass_t < 0.
                    || (free && mass_t > 0. && !structural[id.index()])
                {
                    return Err(format!(
                        "階 {name} の節点 N{} の水平質量または架構への接続が不正です",
                        id.0
                    ));
                }
                total_t += mass_t;
            }
            if !total_t.is_finite() {
                return Err(format!("階 {name} の水平質量合計が非有限です"));
            }
            if partial || total_t == 0. {
                if !wall.is_empty() {
                    return Err(format!(
                        "階 {name} の壁重量・物理質量の帰属を剛床解除後に確定できません"
                    ));
                }
                for &id in &node_ids {
                    if owners.contains_key(&id) {
                        continue;
                    }
                    let idx = id.index();
                    let weight_n = node_weight[idx];
                    let lumped_mass_t = if partial {
                        sepika_core::units::to_internal::weight_n_to_mass(net_i(idx))
                    } else {
                        0.
                    };
                    if !weight_n.is_finite()
                        || weight_n < 0.
                        || !lumped_mass_t.is_finite()
                        || lumped_mass_t < 0.
                    {
                        return Err(format!(
                            "階 {name} の解除節点 N{} の重量・物理質量には有限の非負値が必要です",
                            id.0
                        ));
                    }
                    if weight_n == 0. && lumped_mass_t == 0. {
                        continue;
                    }
                    if !structural[idx]
                        || (partial
                            && !model.on_diaphragm_level(story_id, model.nodes[idx].coord[2]))
                    {
                        return Err(format!("階 {name} の節点 N{} の重量・物理質量の帰属または架構への接続を確認してください", id.0));
                    }
                    released_nodes.push(ReleasedNodeWeight {
                        node: id,
                        weight_n,
                        lumped_mass_t,
                    });
                }
                if free && released_nodes.len() == released_start {
                    return Err(format!("階 {name} は剛床なしで節点質量・地震用重量の内訳がなく、水平力を分配できません"));
                }
            }
        }
        let direct = &released_nodes[released_start..];
        if groups.len() > 1 && !wall.is_empty() {
            return Err(format!("階 {name} の壁重量・物理質量を複数剛床へ一意に帰属できません。剛床の所属設定を確認してください。"));
        }
        if !groups.is_empty() && !partial {
            let required = if groups.len() > 1 { &node_ids } else { &slaves };
            if let Some(id) = required.iter().find(|id| {
                !owners.contains_key(id)
                    && (node_weight[id.index()] != 0.0 || node_mass_equiv[id.index()] != 0.0)
            }) {
                return Err(format!("階 {name} の節点 N{} はどの剛床にも所属せず、重量・物理質量を一意に帰属できません。所属節点が不足しています。", id.0));
            }
        }
        let group_start = constraints.len();
        for (index, (existing, group_slaves, automatic)) in groups.iter().enumerate() {
            let group_nodes: Vec<_> = if groups.len() == 1 && !partial {
                node_ids.clone()
            } else {
                group_slaves.clone()
            };
            let group_weight: f64 = group_nodes
                .iter()
                .map(|id| node_weight[id.index()])
                .sum::<f64>()
                + wall_design;
            let center = |axis: usize| -> f64 {
                if group_weight > 0.0 {
                    group_nodes
                        .iter()
                        .map(|id| node_weight[id.index()] * model.nodes[id.index()].coord[axis])
                        .sum::<f64>()
                        .add(
                            wall.iter()
                                .map(|w| w.band.design_n * w.center_xy_mm[axis])
                                .sum::<f64>(),
                        )
                        / group_weight
                } else {
                    group_nodes
                        .iter()
                        .map(|id| model.nodes[id.index()].coord[axis])
                        .sum::<f64>()
                        / group_nodes.len() as f64
                }
            };
            let (gx, gy) = (center(0), center(1));
            let previous_master = existing
                .filter(|d| model.generated_masters.contains(&d.master))
                .map(|d| &model.nodes[d.master.index()]);
            let master = previous_master.map(|node| node.id).unwrap_or_else(|| {
                reuse_masters.next().unwrap_or_else(|| {
                    let id = NodeId(next_new_id);
                    next_new_id += 1;
                    id
                })
            });
            if !assigned_masters.insert(master) {
                return Err(format!("階 {name} の剛床代表節点 {} が別の階・剛床にも割り当てられています。代表節点を分けてください。", master.0));
            }
            let wall_net: f64 = wall
                .iter()
                .map(|w| match mass_method {
                    MassMethod::CorrectedLumped => w.band.physical_n - w.band.matrix_n,
                    MassMethod::LumpedOnly => w.band.physical_n,
                })
                .sum();
            let mt_weight: f64 =
                group_nodes.iter().map(|id| net_i(id.index())).sum::<f64>() + wall_net;
            let mass = if mt_weight > 0.0 {
                let mt = sepika_core::units::to_internal::weight_n_to_mass(mt_weight);
                let mut coupling_t_mm = [0.; 2];
                let mut inertia = 0.;
                let mut accumulate = |weight_n, [x, y]: [f64; 2], own_inertia_t_mm2: f64| {
                    let mass_t = sepika_core::units::to_internal::weight_n_to_mass(weight_n);
                    let (dx, dy) = (x - gx, y - gy);
                    coupling_t_mm[0] -= mass_t * dy;
                    coupling_t_mm[1] += mass_t * dx;
                    inertia += own_inertia_t_mm2 + mass_t * (dx * dx + dy * dy);
                };
                for id in &group_nodes {
                    let [x, y, _] = model.nodes[id.index()].coord;
                    accumulate(net_i(id.index()), [x, y], 0.);
                }
                for w in wall {
                    let net = match mass_method {
                        MassMethod::CorrectedLumped => w.band.physical_n - w.band.matrix_n,
                        MassMethod::LumpedOnly => w.band.physical_n,
                    };
                    let ratio = if w.band.physical_n > 0.0 {
                        net / w.band.physical_n
                    } else {
                        0.0
                    };
                    let [ix, iy, _] = w.horizontal_inertia_t_mm2;
                    accumulate(net, w.center_xy_mm, ratio * (ix + iy));
                }
                if coupling_t_mm != [0.; 2] {
                    master_coupling_t_mm.push((master, coupling_t_mm));
                }
                Some([mt, mt, 0.0, 0.0, 0.0, inertia])
            } else {
                None
            };
            let restraint = previous_master
                .filter(|_| !model.is_automatic_seismic_master_restraint(master))
                .map_or_else(
                    || master_restraint(model, rep_restraint_base, group_slaves, &structural),
                    |node| node.restraint,
                );
            let former = existing.and_then(|d| {
                if previous_master.is_none() {
                    return Some(d.master);
                }
                model
                    .seismic_weight_generation
                    .as_ref()?
                    .former_masters
                    .iter()
                    .find_map(|&(id, old)| {
                        (id == master && group_slaves.contains(&old)).then_some(old)
                    })
            });
            if let Some(id) = former {
                check_former_master(
                    model,
                    &model.nodes[id.index()],
                    structural[id.index()],
                    restraint,
                    [gx, gy],
                    &name,
                    index + 1,
                )?;
                former_masters.push((master, id));
            }
            rep_nodes.push(Node {
                id: master,
                coord: [gx, gy, elev],
                restraint,
                mass,
                story: Some(story_id),
                support_spring: previous_master.and_then(|node| node.support_spring),
            });
            generated_masters.push(master);
            if !load_cfg.dampers.is_empty() && groups.len() == 1 {
                dynamic_mass.lumped_mass = Some(sepika_core::model::StoryLumpedMass {
                    master,
                    mass_method,
                    mass,
                    damper_weight_n: damper_inputs
                        .iter()
                        .map(|d| {
                            d.nodes.iter().filter(|id| group_nodes.contains(id)).count() as f64
                                * (d.weight_n / 2.0)
                        })
                        .sum(),
                });
            }
            let constraint = Constraint::RigidDiaphragm {
                story: story_id,
                master,
                slaves: group_slaves.clone(),
                weight: if let Some(plan) = planned {
                    Some(
                        plan[index]
                            .weight_n
                            .unwrap_or(if groups.len() == 1 && !partial {
                                weight_override.unwrap_or(weight)
                            } else {
                                group_weight
                            }),
                    )
                } else if *automatic {
                    Some(group_weight)
                } else {
                    existing.and_then(|d| d.weight)
                },
                ci_override: existing.and_then(|d| d.ci_override),
            };
            if *automatic {
                automatic_diaphragms.push(constraint.clone());
            }
            constraints.push(constraint);
        }

        if partial || !direct.is_empty() {
            let residual_n = constraints[group_start..].iter().filter_map(|c| match c {
                Constraint::RigidDiaphragm { weight, .. } => *weight,
                _ => None,
            });
            Story::check_released_weights(
                &name,
                weight_override.unwrap_or(weight),
                residual_n.chain(direct.iter().map(|e| e.weight_n)),
            )?;
        } else if planned.is_some()
            && (groups.len() > 1 || planned.is_some_and(|v| v.iter().any(|g| g.weight_n.is_some())))
        {
            Story::check_diaphragm_weights(
                &name,
                weight_override.unwrap_or(weight),
                constraints[group_start..].iter().map(|c| match c {
                    Constraint::RigidDiaphragm { weight, .. } => *weight,
                    _ => None,
                }),
            )?;
        }
        stories.push(Story {
            wall_weights: std::mem::take(&mut wall_bands[si]),
            id: story_id,
            name,
            elevation: prev.elevation,
            sl_offset_mm: prev.sl_offset_mm,
            node_ids,
            seismic_weight: Some(weight_override.unwrap_or(weight)),
            weight_override,
            structure: Default::default(),
            level_kind,
            dynamic_mass: Some(dynamic_mass),
            standard_floor_load: prev.standard_floor_load,
            column_finish_area_weight: prev.column_finish_area_weight,
            fireproof: prev.fireproof,
        });
    }

    if stories.is_empty() {
        return Err("階を構成する節点が見つかりませんでした。".into());
    }

    assign_story_structures(model, &node_story, &mut stories);

    for id in model.generated_masters.iter().copied() {
        if generated_masters.contains(&id) {
            continue;
        }
        rep_nodes.push(Node {
            id,
            coord: model.nodes[id.index()].coord,
            restraint: Dof6Mask::FIXED,
            mass: None,
            story: None,
            support_spring: None,
        });
        generated_masters.push(id);
    }

    let damper_mass_generation =
        model.capture_damper_mass_generation(&rep_nodes, &constraints, &node_story, &stories)?;
    let result = StoryGenResult {
        wall_weight_generation: if mode == SelfWeightMode::GravityCasesOnly {
            sepika_core::model::WallWeightGenerationMode::GravityCasesOnly
        } else {
            sepika_core::model::WallWeightGenerationMode::Geometry
        },
        calculated_weights,
        released_nodes,
        master_coupling_t_mm,
        former_masters,
        automatic_diaphragms,
        stories,
        node_story,
        constraints,
        rep_nodes,
        generated_masters,
        damper_mass_generation,
    };
    let details = trace.map(|t| t.finish(&result)).unwrap_or_default();
    Ok((result, details))
}

/// 柱・梁を最も高い材端節点の所属階で数え、各階の主要構造種別を更新する。
/// 断面形状のない数値入力断面も主材料で分類し、ブレースは含めない。
fn assign_story_structures(model: &Model, node_story: &[Option<StoryId>], stories: &mut [Story]) {
    use sepika_core::model::StoryStructure;
    let mut counts: std::collections::HashMap<StoryId, (usize, usize)> =
        std::collections::HashMap::with_capacity(stories.len());
    for e in &model.elements {
        if !e.kind.is_weight_frame() || e.nodes.len() < 2 {
            continue;
        }
        if e.section.is_none() {
            continue;
        }
        let top = e
            .nodes
            .iter()
            .filter_map(|nid| model.nodes.get(nid.index()))
            .max_by(|a, b| a.coord[2].total_cmp(&b.coord[2]));
        let Some(story) = top.and_then(|n| node_story.get(n.id.index()).copied().flatten()) else {
            continue;
        };
        let slot = counts.entry(story).or_default();
        match StoryStructure::of_structure_kind(sepika_core::structure_kind::member_structure_kind(
            model, e,
        )) {
            StoryStructure::Rc => slot.0 += 1,
            StoryStructure::S => slot.1 += 1,
        }
    }
    for story in stories.iter_mut() {
        let (n_rc, n_s) = counts.get(&story.id).copied().unwrap_or_default();
        story.structure = StoryStructure::majority(n_rc, n_s);
    }
}

/// 節点 Z 座標から階を自動生成する。
/// `gravity_lc` を渡した場合はその 1 ケースのみを地震用重量に算入する。
pub fn generate_stories(
    model: &Model,
    gravity_lc: Option<LoadCaseId>,
) -> Result<StoryGenResult, String> {
    let lcs: Vec<LoadCaseId> = gravity_lc.into_iter().collect();
    generate_stories_multi(model, &lcs)
}
