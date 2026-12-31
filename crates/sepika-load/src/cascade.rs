//! 二次部材の反力の逐次伝達。
//!
//! 二次部材（小梁・間柱）は解析要素ではないため、受け持った荷重は単純梁の両端反力に
//! 変えて支持相手へ渡す。支持相手が主架構（大梁）なら、そこで終端して梁の中間集中荷重
//! （CMQ）になる。**支持相手が別の二次部材のときは、その相手の集中荷重として渡し、
//! 相手が主架構へ行き着くまで同じ操作を繰り返す。**
//!
//! 交点は常にピン受け・架けとする（剛接十字は扱わない）。受け側・架け側は幾何で決まる。
//! 反力の分配則は支点まわりのモーメントつり合いによる。鉛直な間柱はつり合いが退化する
//! ため、利用者が指定した端部負担率で配分する。未指定の場合は解析前エラーとなる。

use std::collections::{HashMap, HashSet};

use sepika_core::geom::vec3::dist as dist3;
use sepika_core::geom::{same_member_endpoint, MEMBER_AXIS_TOL_MM};
use sepika_core::ids::{NodeId, SecondaryMemberId};
use sepika_core::model::{
    EndSupport, MemberLoadKind, Model, SecondaryMember, SecondaryMemberKind, Slab,
};

use sepika_core::ids::SlabId;

use crate::floor::{
    beam_distribution_is_ready, beam_mass_equiv_udl, beam_self_weight_udl,
    secondary_beam_distribution, simple_reactions, BeamLoad, Cmq, FloorDistributionError,
    LoadShape, LoadTarget,
};
use crate::secondary::project_on_segment;

/// 二次部材 1 本の識別キー（安定 ID）。
///
/// 二次部材はモデル節点を持たないため、安定 [`SecondaryMemberId`] で識別する
/// （`Model::validate` が ID の重複を拒否する）。
pub type SecondaryKey = SecondaryMemberId;

#[derive(Clone, Debug, Default)]
pub(crate) struct SupportIssues {
    pub(crate) local: bool,
    messages: Vec<String>,
    blocked: HashMap<SecondaryKey, String>,
}

impl SupportIssues {
    pub(crate) fn report(&mut self, reason: &str) -> Result<(), FloorDistributionError> {
        if !self.local {
            return Err(FloorDistributionError::Support(reason.into()));
        }
        self.messages.push(reason.into());
        Ok(())
    }

    pub(crate) fn block(&mut self, key: SecondaryKey, reason: &str) {
        self.blocked.entry(key).or_insert_with(|| reason.into());
    }
}

/// 二次部材の端部が載る先。
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum SupportAt {
    /// 主架構（要素が接続する節点、または大梁のスパン上）。逐次伝達の終端。
    Primary,
    /// 別の二次部材の内部。逐次伝達を 1 段進める。`a` は受け側の材軸上の位置 `[mm]`
    /// （受け側の材軸始端からの距離）。
    Secondary { key: SecondaryKey, a: f64 },
    /// 自由端（片持ちの自由端）。荷重はこの端から出ていかない。
    Free,
    /// どこにも載っていない。荷重の行き先がない（診断のエラー対象）。
    Unresolved,
}

/// 逐次伝達を解いた二次部材 1 本。
#[derive(Clone, Debug)]
pub struct TransferredMember {
    /// 二次部材の安定 ID。
    pub member: SecondaryMemberId,
    /// 両端座標 `[mm]`（端番号順。片持ちは支持端 0・自由端 1）。
    pub end_points: [[f64; 3]; 2],
    /// 支持間距離 `[mm]`。
    pub span: f64,
    /// この部材が受け持つ全荷重（材軸局所。端 0 を原点とする）。
    /// 床分配の辺荷重・自重・架け側から渡された集中荷重の重ね合わせ。
    pub member_loads: Vec<MemberLoadKind>,
    /// 両端反力 `[N]`（下向きの荷重に対して正）。`end_points` と同じ並び。
    pub reactions: [f64; 2],
    /// 各端の支持相手。`end_points` と同じ並び。
    pub supports: [SupportAt; 2],
    /// 床の支持境界と割当を確認済み。直接分配がゼロの場合を含む。
    pub distribution_ready: bool,
    /// 分配の代表床板（検定結果の帰属先。分配が無ければ `None`）。
    pub rep_slab_id: Option<SlabId>,
}

/// 逐次伝達の結果。
#[derive(Clone, Debug, Default)]
pub struct SecondaryTransfer {
    /// 鉛直材の端部負担率が未指定または不正な二次部材。
    pub invalid_end_shares: Vec<SecondaryKey>,
    /// 二次部材ごとの結果。
    pub members: HashMap<SecondaryKey, TransferredMember>,
    /// 端部の行き先が決まらなかった二次部材（どの主架構にも二次部材にも載らない）。
    pub unresolved: Vec<SecondaryKey>,
    /// 支持関係が循環している二次部材（互いに載せ合う）。荷重を流せない。
    pub cyclic: Vec<SecondaryKey>,
    /// どの二次部材にも載らなかった床板分配の辺荷重。呼び出し側はこれだけを主架構へ
    /// 解決する（二次部材が受け持ったぶんは反力として渡るため、そのまま載せると
    /// 二重計上になる）。
    pub leftover_region_loads: Vec<BeamLoad>,
    incomplete_dependencies: HashSet<SecondaryKey>,
    support_issues: SupportIssues,
    primary_receivers: HashMap<SecondaryKey, [Option<PrimaryReceiver>; 2]>,
}

#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub enum PrimaryReceiver {
    Node {
        node: NodeId,
        anchor_member: Option<sepika_core::ids::ElemId>,
    },
    Span {
        elem: sepika_core::ids::ElemId,
        a: f64,
        reference_node: Option<NodeId>,
    },
}

impl SecondaryTransfer {
    /// 各端が直接載る主架構の節点または材間位置。二次部材への伝達・自由端は None。
    pub fn primary_receivers(&self, key: SecondaryKey) -> [Option<PrimaryReceiver>; 2] {
        self.primary_receivers
            .get(&key)
            .copied()
            .unwrap_or_default()
    }

    /// 伝達先が未解決の非零反力・支持の循環・不正な端部負担率を報告する。
    pub fn validate_resolved_reactions(&self) -> Result<(), String> {
        if !self.cyclic.is_empty() {
            return Err(format!("二次部材の支持が循環しています: {:?}", self.cyclic));
        }
        if !self.invalid_end_shares.is_empty() {
            return Err(format!(
                "二次部材の端部負担率が未設定または不正です: {:?}",
                self.invalid_end_shares
            ));
        }
        if self.unresolved.is_empty() {
            return Ok(());
        }
        Err(format!(
            "二次部材 {:?}: 非零反力の伝達先が未解決です",
            self.unresolved.iter().map(|id| id.0).collect::<Vec<_>>()
        ))
    }

    /// 自身の支持が未解決か、自身または上流で循環・端部負担率不備により伝達を省いたか。
    pub fn has_incomplete_dependency(&self, member: SecondaryKey) -> bool {
        self.unresolved.contains(&member)
            || self.incomplete_dependencies.contains(&member)
            || self.support_issues.blocked.contains_key(&member)
    }

    /// 検定用の分配・支持の失敗理由。影響を受けない部材の検定は継続できる。
    pub fn support_errors(&self) -> &[String] {
        &self.support_issues.messages
    }

    /// 検定用の部材荷重または反力を確定できなかった理由。
    pub fn member_support_error(&self, key: SecondaryKey) -> Option<&str> {
        self.support_issues.blocked.get(&key).map(String::as_str)
    }

    /// 主架構へ渡す荷重（節点荷重と、大梁材軸へ載せる中間集中荷重）を返す。
    ///
    /// 検証済みの終端（[`SupportAt::Primary`]）だけを返す。材間では `t = [0, 1]`。
    pub fn primary_loads(&self, model: &Model) -> (Vec<(NodeId, f64)>, Vec<BeamLoad>) {
        self.primary_loads_at(model, false)
    }

    pub(crate) fn nodal_reaction_supports(
        &self,
    ) -> impl Iterator<Item = Result<sepika_core::ids::ElemId, String>> + '_ {
        self.primary_receivers
            .values()
            .flatten()
            .filter_map(|receiver| {
                let Some(PrimaryReceiver::Node {
                    node,
                    anchor_member,
                }) = receiver
                else {
                    return None;
                };
                Some(anchor_member.ok_or_else(|| {
                    format!(
                        "節点 {} へ伝達される小梁反力の支持部材を確定できません",
                        node.0
                    )
                }))
            })
    }

    pub(crate) fn primary_loads_at(
        &self,
        model: &Model,
        reference_nodes: bool,
    ) -> (Vec<(NodeId, f64)>, Vec<BeamLoad>) {
        let mut nodal = Vec::new();
        let mut member = Vec::new();
        for (key, ends) in &self.primary_receivers {
            for (receiver, p) in ends.iter().zip(self.members[key].reactions) {
                let (elem, a) = match *receiver {
                    Some(PrimaryReceiver::Node { node, .. }) => {
                        nodal.push((node, p));
                        continue;
                    }
                    Some(PrimaryReceiver::Span {
                        reference_node: Some(node),
                        ..
                    }) if reference_nodes => {
                        nodal.push((node, p));
                        continue;
                    }
                    Some(PrimaryReceiver::Span { elem, a, .. }) => (elem, a),
                    None => continue,
                };
                let Some(e) = model.element(elem) else {
                    continue;
                };
                if e.nodes.len() != 2 {
                    continue;
                }
                member.push(BeamLoad {
                    wall_arm_mm: [0.; 3],
                    elem,
                    target: LoadTarget::Span {
                        nodes: [e.nodes[0], e.nodes[1]],
                        t: [0.0, 1.0],
                    },
                    shape: LoadShape::Point { p, x: a },
                    cmq: Cmq {
                        c_i: 0.0,
                        c_j: 0.0,
                        q_i: p,
                        q_j: 0.0,
                    },
                });
            }
        }
        nodal.sort_by(|a, b| a.0 .0.cmp(&b.0 .0).then(a.1.total_cmp(&b.1)));
        member.sort_by(|a, b| {
            let position = |load: &BeamLoad| match load.shape {
                LoadShape::Point { x, .. } => x,
                _ => unreachable!("二次部材反力は集中荷重"),
            };
            a.elem
                .0
                .cmp(&b.elem.0)
                .then(a.cmq.q_i.total_cmp(&b.cmq.q_i))
                .then_with(|| position(a).total_cmp(&position(b)))
        });
        (nodal, member)
    }
}

fn primary_receiver(
    model: &Model,
    point: [f64; 3],
    connected: &[bool],
    candidates: &[crate::secondary::BeamSpanCandidate],
) -> Option<PrimaryReceiver> {
    let node = model
        .nodes
        .iter()
        .find(|n| same_member_endpoint(n.coord, point));
    if let Some(node) = node {
        if connected.get(node.id.index()).copied().unwrap_or(false) {
            return Some(PrimaryReceiver::Node {
                node: node.id,
                anchor_member: None,
            });
        }
    }
    crate::secondary::best_span_position(
        candidates,
        node.map_or(point, |n| n.coord),
        MEMBER_AXIS_TOL_MM,
    )
    .map(|(elem, a)| PrimaryReceiver::Span {
        elem,
        a,
        reference_node: node.map(|n| n.id),
    })
}

/// 二次部材の幾何（逐次伝達の作業用）。
struct Axis {
    key: SecondaryKey,
    a: [f64; 3],
    b: [f64; 3],
    len: f64,
    end_support: [EndSupport; 2],
}

/// 端部支持条件を返す（片持ちの自由端は常に端番号 1）。
fn end_support_of(sm: &SecondaryMember) -> [EndSupport; 2] {
    if sm.is_cantilever() {
        [EndSupport::Supported, EndSupport::Free]
    } else {
        [EndSupport::Supported; 2]
    }
}

/// 逐次伝達の対象となる二次部材の材軸を集める。
///
/// 退化（長さ 0）または材軸が引けないものは対象外。
fn axes(model: &Model) -> Vec<Axis> {
    let mut out: Vec<Axis> = model
        .secondary_beam_axes()
        .into_iter()
        .map(|ax| Axis {
            key: ax.member,
            a: ax.a,
            b: ax.b,
            len: ax.len,
            end_support: ax.end_support,
        })
        .collect();
    for sm in model.posts() {
        let Some((a, b)) = model.secondary_member_end_points(sm) else {
            continue;
        };
        let len = dist3(a, b);
        if len <= 1e-9 {
            continue;
        }
        out.push(Axis {
            key: sm.id,
            a,
            b,
            len,
            end_support: end_support_of(sm),
        });
    }
    out
}

/// 端部（座標 `p`）の支持相手を幾何から決める。
///
/// **主架構を優先する。** 端部が要素の接続する節点、または大梁のスパン上にあるなら、
/// その大梁が直接支持しているのだから、そこで終端する。10 mm 以内に並走する二次部材が
/// 大梁の荷重を奪わないようにするためでもある（`beam_design` の並走大梁優先と同じ考え）。
///
/// 主架構へ届かないときだけ、別の二次部材の**内部**に載っているかを見る。載っていれば
/// その二次部材が受け側である（§3.4 F4）。端点どうしが一致するだけの取り付き
/// （L 字・端部で集まる形）は、どちらも相手を支持しないため受け側にしない。
/// ただし相手の端が自由端（片持ちの自由端）の場合は、その自由端が受け側になる
/// （片持ち小梁の先端に載る先端リブなど）。
///
/// `self_end_is_free` が真なら、この端は自由端であり支持を探さない。
/// どちらでもなければ行き先無しとする。
fn support_of(
    self_key: SecondaryKey,
    p: [f64; 3],
    self_end_is_free: bool,
    axes: &[Axis],
    connected: &[bool],
    beams: &[crate::secondary::BeamSpanCandidate],
    model: &Model,
) -> SupportAt {
    if self_end_is_free {
        return SupportAt::Free;
    }
    let connected_at_p = model.nodes.iter().any(|n| {
        same_member_endpoint(n.coord, p) && connected.get(n.id.index()).copied().unwrap_or(false)
    });
    if connected_at_p
        || crate::secondary::best_span_position(beams, p, MEMBER_AXIS_TOL_MM).is_some()
    {
        return SupportAt::Primary;
    }
    let mut best: Option<(SecondaryKey, f64, f64)> = None;
    for other in axes {
        if other.key == self_key {
            continue;
        }
        if same_member_endpoint(other.a, p) || same_member_endpoint(other.b, p) {
            let end = if same_member_endpoint(other.a, p) {
                0
            } else {
                1
            };
            if other.end_support[end] == EndSupport::Free {
                let a = if end == 0 { 0.0 } else { other.len };
                return SupportAt::Secondary { key: other.key, a };
            }
            continue;
        }
        let Some(a) = project_on_segment(p, other.a, other.b, MEMBER_AXIS_TOL_MM) else {
            continue;
        };
        if a <= MEMBER_AXIS_TOL_MM || a >= other.len - MEMBER_AXIS_TOL_MM {
            continue;
        }
        let d = {
            let t = a / other.len;
            let proj = [
                other.a[0] + (other.b[0] - other.a[0]) * t,
                other.a[1] + (other.b[1] - other.a[1]) * t,
                other.a[2] + (other.b[2] - other.a[2]) * t,
            ];
            dist3(proj, p)
        };
        if best.map(|(_, _, bd)| d < bd).unwrap_or(true) {
            best = Some((other.key, a, d));
        }
    }
    match best {
        Some((key, a, _)) => SupportAt::Secondary { key, a },
        None => SupportAt::Unresolved,
    }
}

/// 節点を共有せず交差している二次部材の組を返す。
fn crossings(axes: &[Axis]) -> Vec<(SecondaryKey, SecondaryKey)> {
    let mut out = Vec::new();
    for (i, p) in axes.iter().enumerate() {
        for q in axes.iter().skip(i + 1) {
            if [p.a, p.b]
                .iter()
                .any(|np| same_member_endpoint(*np, q.a) || same_member_endpoint(*np, q.b))
            {
                continue;
            }
            let touches = [
                (p.a, q.a, q.b, q.len),
                (p.b, q.a, q.b, q.len),
                (q.a, p.a, p.b, p.len),
                (q.b, p.a, p.b, p.len),
            ]
            .iter()
            .any(|(pt, a, b, _)| project_on_segment(*pt, *a, *b, MEMBER_AXIS_TOL_MM).is_some());
            if touches {
                continue;
            }
            if segments_cross(p, q) {
                out.push((p.key, q.key));
            }
        }
    }
    out
}

/// 2 本の材軸が、どちらの端点でもない位置で交わるか（3 次元。ねじれの位置は交差としない）。
fn segments_cross(p: &Axis, q: &Axis) -> bool {
    let u = [
        (p.b[0] - p.a[0]) / p.len,
        (p.b[1] - p.a[1]) / p.len,
        (p.b[2] - p.a[2]) / p.len,
    ];
    let v = [
        (q.b[0] - q.a[0]) / q.len,
        (q.b[1] - q.a[1]) / q.len,
        (q.b[2] - q.a[2]) / q.len,
    ];
    let w = [q.a[0] - p.a[0], q.a[1] - p.a[1], q.a[2] - p.a[2]];
    let uv = u[0] * v[0] + u[1] * v[1] + u[2] * v[2];
    let den = 1.0 - uv * uv;
    if den.abs() < 1e-9 {
        return false;
    }
    let wu = w[0] * u[0] + w[1] * u[1] + w[2] * u[2];
    let wv = w[0] * v[0] + w[1] * v[1] + w[2] * v[2];
    let s = (wu - uv * wv) / den;
    let t = (uv * wu - wv) / den;
    let tol = MEMBER_AXIS_TOL_MM;
    if s <= tol || s >= p.len - tol || t <= tol || t >= q.len - tol {
        return false;
    }
    let cp = [p.a[0] + s * u[0], p.a[1] + s * u[1], p.a[2] + s * u[2]];
    let cq = [q.a[0] + t * v[0], q.a[1] + t * v[1], q.a[2] + t * v[2]];
    dist3(cp, cq) <= tol
}

/// 荷重 1 件の両端反力 [N]。鉛直材は指定した負担率、その他は単純梁の釣合いを使う。
fn reactions_of(
    load: &MemberLoadKind,
    span: f64,
    end_shares: Option<[f64; 2]>,
) -> Result<(f64, f64), &'static str> {
    let (r_i, r_j) = simple_reactions(load, span)?;
    Ok(match end_shares {
        Some(r) => ((r_i + r_j) * r[0], (r_i + r_j) * r[1]),
        None => (r_i, r_j),
    })
}

/// 二次部材の自重を設計重量で扱うか物理質量相当で扱うか。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SelfWeightBasis {
    /// 設計重量（DL・地震用重量）。鋼材は 78.5 kN/m³、鉄骨割増を掛ける。
    Design,
    /// 物理質量相当（質量行列・動的解析）。物理密度に鉄骨割増を掛ける。
    MassEquiv,
}

/// 二次部材の反力の逐次伝達を解く（設計重量基準）。
///
/// `w_of` は床板ごとの面荷重強度 [N/mm²]（DL・LL を分けるため床板単位で渡す）。
/// `include_self_weight` が真のとき、二次部材自身の自重を等分布として重ねる
/// （積載荷重のケースでは偽にする）。
pub fn solve(
    model: &Model,
    w_of: impl Fn(&Slab) -> f64,
    include_self_weight: bool,
) -> Result<SecondaryTransfer, crate::floor::FloorDistributionError> {
    solve_with_basis(model, w_of, include_self_weight, SelfWeightBasis::Design)
}

/// [`solve`] の自重基準（[`SelfWeightBasis`]）を選べる版。支持経路・端部負担率は
/// 基準によらず同じで、重ねる自重の値だけが変わる。
pub fn solve_with_basis(
    model: &Model,
    w_of: impl Fn(&Slab) -> f64,
    include_self_weight: bool,
    basis: SelfWeightBasis,
) -> Result<SecondaryTransfer, crate::floor::FloorDistributionError> {
    solve_transfer(
        model,
        w_of,
        include_self_weight,
        basis,
        HashMap::new(),
        SupportIssues::default(),
    )
}

/// 検定用の逐次伝達。支持不良とその影響先を記録し、確定できた部材荷重だけを残す。
/// 不完全な部材は `member_support_error` で識別する。解析用荷重の生成には使わない。
pub fn solve_for_design(
    model: &Model,
    w_of: impl Fn(&Slab) -> f64,
    include_self_weight: bool,
) -> Result<SecondaryTransfer, FloorDistributionError> {
    solve_transfer(
        model,
        w_of,
        include_self_weight,
        SelfWeightBasis::Design,
        HashMap::new(),
        SupportIssues {
            local: true,
            ..SupportIssues::default()
        },
    )
}

pub(crate) fn transfer_post_loads(
    model: &Model,
    posts: HashMap<SecondaryKey, crate::wall_plate_load::PostWallLoad>,
) -> Result<SecondaryTransfer, FloorDistributionError> {
    solve_transfer(
        model,
        |_| 0.,
        false,
        SelfWeightBasis::Design,
        posts,
        SupportIssues::default(),
    )
}

fn solve_transfer(
    model: &Model,
    w_of: impl Fn(&Slab) -> f64,
    include_self_weight: bool,
    basis: SelfWeightBasis,
    selected_posts: HashMap<SecondaryKey, crate::wall_plate_load::PostWallLoad>,
    mut issues: SupportIssues,
) -> Result<SecondaryTransfer, FloorDistributionError> {
    let mut weight_face_errors = HashMap::new();
    if include_self_weight {
        for sm in model.beams().chain(model.posts()) {
            if sm.kind != SecondaryMemberKind::Beam {
                continue;
            }
            crate::fireproof::secondary_line_weight(model, sm)
                .map_err(crate::floor::FloorDistributionError::SelfWeight)?;
            if sm.section.is_some() && !sm.is_detached() {
                if model.secondary_material(sm).is_none() {
                    return Err(crate::floor::FloorDistributionError::SelfWeight(format!(
                        "二次部材 {} の自重材料を解決できません",
                        sm.id.0
                    )));
                }
                if let Err(reason) =
                    sepika_core::face_distance::secondary_self_weight_interval_checked(model, sm)
                {
                    if !issues.local {
                        return Err(FloorDistributionError::SelfWeight(reason.to_string()));
                    }
                    weight_face_errors.insert(sm.id, reason);
                }
            }
        }
    }
    let self_weight_udl = |sm: &SecondaryMember| match basis {
        SelfWeightBasis::Design => beam_self_weight_udl(model, sm),
        SelfWeightBasis::MassEquiv => beam_mass_equiv_udl(model, sm),
    };
    let axes = axes(model);
    let (distribution, leftover_region_loads) =
        secondary_beam_distribution(model, w_of, &mut issues)?;
    if axes.is_empty() {
        return Ok(SecondaryTransfer {
            leftover_region_loads,
            support_issues: issues,
            ..SecondaryTransfer::default()
        });
    }
    let connected = crate::secondary::node_connected_flags(model);
    let beams = crate::secondary::beam_span_candidates(model);

    let by_key: HashMap<SecondaryKey, &SecondaryMember> = model
        .beams()
        .chain(model.posts())
        .map(|sm| (sm.id, sm))
        .collect();

    let mut invalid_end_shares = Vec::new();
    let mut end_shares_by_key = HashMap::new();
    for ax in &axes {
        let horizontal_mm = (ax.b[0] - ax.a[0]).hypot(ax.b[1] - ax.a[1]);
        if horizontal_mm <= MEMBER_AXIS_TOL_MM {
            if let Some(shares) = by_key
                .get(&ax.key)
                .and_then(|sm| sm.valid_gravity_end_shares())
            {
                end_shares_by_key.insert(ax.key, shares);
            } else {
                invalid_end_shares.push(ax.key);
            }
        }
    }
    let mut supports: HashMap<SecondaryKey, [SupportAt; 2]> = HashMap::new();
    for ax in &axes {
        let s0 = support_of(
            ax.key,
            ax.a,
            ax.end_support[0] == EndSupport::Free,
            &axes,
            &connected,
            &beams,
            model,
        );
        let s1 = support_of(
            ax.key,
            ax.b,
            ax.end_support[1] == EndSupport::Free,
            &axes,
            &connected,
            &beams,
            model,
        );
        let mut ends = [s0, s1];
        if let Some(r) = end_shares_by_key.get(&ax.key) {
            for k in 0..2 {
                if r[k] == 0.0 {
                    ends[k] = SupportAt::Unresolved;
                }
            }
        }
        supports.insert(ax.key, ends);
    }

    let wall_loads = if include_self_weight {
        let local = issues.local;
        crate::wall_plate_load::enclosed_wall_loads(model, basis, &mut issues)
            .map_err(|e| match e {
                FloorDistributionError::Support(reason) if !local => {
                    FloorDistributionError::SelfWeight(reason)
                }
                other => other,
            })?
            .posts
    } else {
        selected_posts
    };

    let mut ready: HashMap<SecondaryKey, (bool, Option<SlabId>)> = HashMap::new();
    let mut base: HashMap<SecondaryKey, Vec<MemberLoadKind>> = HashMap::new();
    let beam_weights = std::cell::LazyCell::new(|| crate::self_weight::BeamWeightIndex::new(model));
    for ax in &axes {
        let mut loads = Vec::new();
        if let Some(entry) = distribution.get(&ax.key) {
            loads.extend(entry.member_loads.iter().cloned());
            ready.insert(
                ax.key,
                (beam_distribution_is_ready(entry, ax.len), entry.rep_slab_id),
            );
        }
        if let Some(wall) = wall_loads.get(&ax.key) {
            loads.extend(wall.member_loads.iter().cloned());
        }
        if include_self_weight {
            if let Some(sm) = by_key
                .get(&ax.key)
                .filter(|sm| !issues.local || sm.section.is_some())
            {
                if let Some(error) = weight_face_errors.remove(&ax.key) {
                    use sepika_core::face_distance::SecondaryWeightFaceError;
                    let weight = self_weight_udl(sm).map_err(FloorDistributionError::SelfWeight)?;
                    let invalid = match &error {
                        SecondaryWeightFaceError::MissingSupportSection(reason) => {
                            Some(reason.clone())
                        }
                        SecondaryWeightFaceError::UnsupportedColumnFace { end, .. }
                            if (!loads.is_empty() || weight.is_some())
                                && supports[&ax.key][*end] == SupportAt::Primary =>
                        {
                            checked_primary_receiver(
                                model,
                                sm,
                                *end,
                                [ax.a, ax.b][*end],
                                &connected,
                                &beams,
                            )
                            .err()
                            .map(|reason| end_support_reason(ax.key, *end, &reason))
                        }
                        _ => None,
                    };
                    if let Some(reason) = invalid {
                        issues.report(&reason)?;
                        issues.block(ax.key, &reason);
                        continue;
                    }
                    return Err(FloorDistributionError::SelfWeight(error.to_string()));
                }
                for extra in model
                    .secondary_line_weights
                    .iter()
                    .filter(|w| w.member == sm.id)
                {
                    loads.push(
                        extra
                            .distributed(ax.len)
                            .map_err(FloorDistributionError::SelfWeight)?,
                    );
                }
                let upstand = crate::self_weight::indexed_upstand_segments(
                    &beam_weights,
                    sepika_core::model::SupportMemberId::Secondary(sm.id),
                )
                .map_err(crate::floor::FloorDistributionError::SelfWeight)?;
                loads.extend(
                    upstand
                        .into_iter()
                        .filter(|segment| match basis {
                            SelfWeightBasis::Design => segment.design_weight_n > 0.0,
                            SelfWeightBasis::MassEquiv => segment.mass_equivalent_weight_n > 0.0,
                        })
                        .map(|segment| match basis {
                            SelfWeightBasis::Design => segment.design_load,
                            SelfWeightBasis::MassEquiv => segment.mass_equivalent_load,
                        }),
                );
                if let Some(w) =
                    self_weight_udl(sm).map_err(crate::floor::FloorDistributionError::SelfWeight)?
                {
                    let [a, b] =
                        sepika_core::face_distance::secondary_self_weight_interval(model, sm)
                            .map_err(crate::floor::FloorDistributionError::SelfWeight)?;
                    match basis {
                        SelfWeightBasis::Design => loads.extend(
                            crate::self_weight::secondary_design_loads(
                                &beam_weights,
                                sm,
                                [a, b],
                                w,
                            )
                            .map_err(FloorDistributionError::SelfWeight)?,
                        ),
                        SelfWeightBasis::MassEquiv => {
                            loads.push(MemberLoadKind::Distributed { a, b, w1: w, w2: w })
                        }
                    }
                }
            }
        }
        if !issues.local && !loads.is_empty() {
            model
                .validate_secondary_primary_overlap(by_key[&ax.key])
                .map_err(crate::floor::FloorDistributionError::Support)?;
        }
        base.insert(ax.key, loads);
    }

    let (order, cyclic) = transfer_order(&axes, &supports);

    let mut members: HashMap<SecondaryKey, TransferredMember> = HashMap::new();
    let mut primary_receivers = HashMap::new();
    let index: HashMap<SecondaryKey, &Axis> = axes.iter().map(|a| (a.key, a)).collect();
    let mut extra: HashMap<SecondaryKey, Vec<MemberLoadKind>> = HashMap::new();

    for key in &order {
        let Some(ax) = index.get(key) else { continue };
        let mut loads = base.remove(key).unwrap_or_default();
        loads.extend(extra.remove(key).unwrap_or_default());
        let sup = supports[key];
        if let Some(reason) = issues.blocked.get(key).cloned() {
            block_secondary_receivers(&mut issues, sup, [true; 2], &reason);
            continue;
        }
        if invalid_end_shares.contains(key) {
            continue;
        }

        let end_shares = end_shares_by_key.get(key).copied();
        let reactions = loads.iter().try_fold([0.0; 2], |[left, right], load| {
            let (ri, rj) = reactions_of(load, ax.len, end_shares)?;
            Ok::<_, &'static str>([left + ri, right + rj])
        });
        let mut r = match reactions {
            Ok(r) => r,
            Err(reason) => {
                let reason = format!("二次部材 {} の反力を算定できません: {reason}", key.0);
                issues.report(&reason)?;
                issues.block(*key, &reason);
                block_secondary_receivers(&mut issues, sup, [true; 2], &reason);
                continue;
            }
        };
        match ax.end_support {
            [EndSupport::Free, EndSupport::Supported] => {
                r[1] += r[0];
                r[0] = 0.0;
            }
            [EndSupport::Supported, EndSupport::Free] => {
                r[0] += r[1];
                r[1] = 0.0;
            }
            _ => {}
        }

        if !loads.is_empty() {
            if let Err(reason) = model.validate_secondary_primary_overlap(by_key[key]) {
                issues.report(&reason)?;
                issues.block(*key, &reason);
                block_secondary_receivers(&mut issues, sup, r.map(|r| r.abs() > 1e-9), &reason);
                continue;
            }
        }

        let needed = r.map(|reaction| reaction.abs() > 1e-9);
        let mut receivers = [None; 2];
        let mut incomplete = false;
        for (k, (support, receiver)) in sup.into_iter().zip(&mut receivers).enumerate() {
            if !needed[k] {
                continue;
            }
            let point = [ax.a, ax.b][k];
            let checked = match support {
                SupportAt::Primary => {
                    checked_primary_receiver(model, by_key[key], k, point, &connected, &beams)
                        .map(|at| *receiver = Some(at))
                }
                SupportAt::Secondary { key: onto, .. } => {
                    let support = by_key[&onto];
                    support
                        .section
                        .and_then(|id| model.section(id))
                        .ok_or_else(|| {
                            format!("支持二次部材 {} の断面が未割当または参照切れです", onto.0)
                        })
                        .and_then(|section| {
                            Model::validate_secondary_section_use(support, section)
                                .map_err(|e| e.to_string())
                        })
                }
                SupportAt::Unresolved if issues.local => Err("非零反力の伝達先が未解決です".into()),
                _ => Ok(()),
            };
            if let Err(reason) = checked {
                let reason = end_support_reason(*key, k, &reason);
                issues.report(&reason)?;
                issues.block(*key, &reason);
                block_secondary_receivers(&mut issues, sup, needed, &reason);
                incomplete = true;
                break;
            }
        }
        if incomplete {
            continue;
        }
        for (support, (reaction, needed)) in sup.into_iter().zip(r.into_iter().zip(needed)) {
            if !needed {
                continue;
            }
            if let SupportAt::Secondary { key: onto, a } = support {
                extra
                    .entry(onto)
                    .or_default()
                    .push(MemberLoadKind::Point { a, p: reaction });
            }
        }
        if receivers.iter().any(Option::is_some) {
            primary_receivers.insert(*key, receivers);
        }

        let (distribution_ready, rep_slab_id) = ready.get(key).copied().unwrap_or((false, None));
        members.insert(
            *key,
            TransferredMember {
                member: *key,
                end_points: [ax.a, ax.b],
                span: ax.len,
                member_loads: loads,
                reactions: r,
                supports: sup,
                distribution_ready,
                rep_slab_id,
            },
        );
    }

    let mut unresolved: Vec<SecondaryKey> = members
        .values()
        .filter(|m| {
            (0..2).any(|k| m.supports[k] == SupportAt::Unresolved && m.reactions[k].abs() > 1e-9)
        })
        .map(|m| m.member)
        .collect();
    unresolved.sort();

    invalid_end_shares.sort();
    let mut pending: Vec<_> = cyclic.iter().chain(&invalid_end_shares).copied().collect();
    let mut incomplete_dependencies = HashSet::new();
    while let Some(key) = pending.pop() {
        if incomplete_dependencies.insert(key) {
            pending.extend(
                supports
                    .get(&key)
                    .into_iter()
                    .flatten()
                    .filter_map(|support| match support {
                        SupportAt::Secondary { key, .. } => Some(*key),
                        _ => None,
                    }),
            );
        }
    }
    Ok(SecondaryTransfer {
        invalid_end_shares,
        members,
        unresolved,
        cyclic,
        leftover_region_loads,
        incomplete_dependencies,
        support_issues: issues,
        primary_receivers,
    })
}

fn end_support_reason(key: SecondaryKey, end: usize, reason: &str) -> String {
    format!(
        "二次部材 {} の{}端: {reason}",
        key.0,
        if end == 0 { "始" } else { "終" }
    )
}

fn checked_primary_receiver(
    model: &Model,
    member: &SecondaryMember,
    end: usize,
    point: [f64; 3],
    connected: &[bool],
    beams: &[crate::secondary::BeamSpanCandidate],
) -> Result<PrimaryReceiver, String> {
    let at = primary_receiver(model, point, connected, beams)
        .ok_or("実際の主架構の荷重支持先が欠落しています")?;
    match at {
        PrimaryReceiver::Span { elem, .. } => {
            validate_span_receiver(model, member, end, elem)?;
            Ok(at)
        }
        PrimaryReceiver::Node { node, .. } => Ok(PrimaryReceiver::Node {
            node,
            anchor_member: validate_nodal_anchor(model, member, end, node)?,
        }),
    }
}

fn validate_nodal_anchor(
    model: &Model,
    member: &SecondaryMember,
    end: usize,
    node: NodeId,
) -> Result<Option<sepika_core::ids::ElemId>, String> {
    use sepika_core::model::SupportMemberId;
    if let Some(SupportMemberId::Primary(id)) = member.ends.anchors().get(end).map(|a| a.support) {
        if let Some(elem) = model.element(id).filter(|e| e.nodes.contains(&node)) {
            validate_explicit_primary_support(model, elem)?;
            return Ok(Some(id));
        }
    }
    Ok(None)
}

fn validate_span_receiver(
    model: &Model,
    member: &SecondaryMember,
    end: usize,
    id: sepika_core::ids::ElemId,
) -> Result<(), String> {
    use sepika_core::model::{FrameSectionUse, SupportMemberId};
    let support = SupportMemberId::Primary(id);
    if member
        .ends
        .anchors()
        .get(end)
        .is_some_and(|a| a.support == support)
    {
        if let Some(elem) = model.element(id) {
            let vertical_column = model
                .element_section(elem)
                .is_some_and(|s| s.frame_use == Some(FrameSectionUse::Column))
                && model
                    .support_member_axis(support)
                    .is_some_and(|(a, b)| a[..2] == b[..2] && a[2] != b[2]);
            if member.kind == SecondaryMemberKind::Post || vertical_column {
                return validate_explicit_primary_support(model, elem);
            }
        }
    }
    crate::secondary::validate_girder_receiver(model, id)
}

fn validate_explicit_primary_support(
    model: &Model,
    elem: &sepika_core::model::ElementData,
) -> Result<(), String> {
    let invalid = |reason| format!("支持部材 {}: {reason}", elem.id.0);
    if !elem.kind.is_primary_frame_support() {
        return Err(invalid("主架構の曲げ線材ではありません".into()));
    }
    let section = model
        .element_section(elem)
        .ok_or_else(|| invalid("断面が未割当です".into()))?;
    section.validate_element_use(elem.kind).map_err(invalid)
}

fn block_secondary_receivers(
    issues: &mut SupportIssues,
    supports: [SupportAt; 2],
    needed: [bool; 2],
    reason: &str,
) {
    for (support, needed) in supports.into_iter().zip(needed) {
        if let SupportAt::Secondary { key, .. } = support {
            if needed {
                issues.block(key, reason);
            }
        }
    }
}

/// 節点を共有せず交差している二次部材の組（診断専用。§3.4 F5）。
///
/// 荷重の同期では使わないため [`solve`] からは外してある。`solve` は荷重ケースごとに
/// 呼ばれる（DL・LL 架構用・LL 地震用）のに対し、この走査は二次部材の本数の 2 乗を
/// 要するため、診断が要るときだけ払う。
pub fn secondary_crossings(model: &Model) -> Vec<(SecondaryKey, SecondaryKey)> {
    crossings(&axes(model))
}

/// 逐次伝達の順序（架け側 → 受け側）と、循環に含まれる二次部材を返す。
///
/// 受け側は架け側の反力を受け取ってから解く必要があるため、支持グラフ
/// （架け側 → 受け側）のトポロジカル順に解く。循環（互いに載せ合う）は
/// 荷重を流せないため順序から外し、診断へ回す。
fn transfer_order(
    axes: &[Axis],
    supports: &HashMap<SecondaryKey, [SupportAt; 2]>,
) -> (Vec<SecondaryKey>, Vec<SecondaryKey>) {
    let mut pending: HashMap<SecondaryKey, usize> = axes.iter().map(|a| (a.key, 0)).collect();
    let mut onto: HashMap<SecondaryKey, Vec<SecondaryKey>> = HashMap::new();
    for ax in axes {
        let Some(s) = supports.get(&ax.key) else {
            continue;
        };
        for e in s {
            if let SupportAt::Secondary { key, .. } = e {
                if pending.contains_key(key) {
                    *pending.get_mut(key).expect("入次数") += 1;
                    onto.entry(ax.key).or_default().push(*key);
                }
            }
        }
    }
    let mut keys: Vec<SecondaryKey> = axes.iter().map(|a| a.key).collect();
    keys.sort();
    let mut ready: Vec<SecondaryKey> = keys
        .iter()
        .copied()
        .filter(|k| pending.get(k).copied().unwrap_or(0) == 0)
        .collect();
    let mut order = Vec::new();
    let mut done: HashSet<SecondaryKey> = HashSet::new();
    while let Some(k) = ready.pop() {
        if !done.insert(k) {
            continue;
        }
        order.push(k);
        let mut next: Vec<SecondaryKey> = Vec::new();
        for r in onto.get(&k).cloned().unwrap_or_default() {
            let slot = pending.get_mut(&r).expect("入次数");
            *slot -= 1;
            if *slot == 0 {
                next.push(r);
            }
        }
        next.sort();
        ready.extend(next);
    }
    let cyclic: Vec<SecondaryKey> = keys.into_iter().filter(|k| !done.contains(k)).collect();
    (order, cyclic)
}

/// 種別を問わず二次部材を数える（診断のメッセージ用）。
pub fn secondary_kind_of(model: &Model, key: SecondaryKey) -> Option<SecondaryMemberKind> {
    model.secondary_member(key).map(|sm| sm.kind)
}

#[cfg(test)]
mod tests;
