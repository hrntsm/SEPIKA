//! 鉄骨造の柱梁接合部と、補正後の柱による群判定。

use super::ds_group::{group_capacity_n, member_group, rank_index_for_group, GroupType};
use super::holding_capacity::{FrameType, MemberRank};
use super::member_rank::worst_rank;
use crate::{steel::is_steel_girder, MemberKind};
use sepika_core::{
    adjacency::NodeAdjacency,
    ids::{ElemId, NodeId},
    model::{ElementData, Model},
    structure_kind::member_structure_kind,
};
use std::collections::{BTreeMap, HashMap};

/// 採用したDs評価点での階別の確認。階は下から0始まり。
pub type SteelDsChecks = BTreeMap<usize, SteelStoryCheck>;

/// 未入力の条件は未確認。ヒンジ端は部材のi、j端順。
#[derive(Clone, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub struct SteelStoryCheck {
    pub mechanism_clear: Option<bool>,
    pub non_hinge_reviewed: bool,
    pub hinges: BTreeMap<ElemId, [bool; 2]>,
    pub brace_connections: Option<bool>,
    pub frame_connections: Option<bool>,
    pub lateral_bracing: Option<bool>,
    pub collapse_without_fd: Option<bool>,
    pub basis: String,
    #[serde(default)]
    pub bounds: super::steel_range::SteelReview,
}

pub fn steel_frame(frame: FrameType) -> bool {
    matches!(frame, FrameType::SteelFrame | FrameType::SteelBrace)
}

pub(super) fn reviewed(
    model: &Model,
    steel_checks: Option<&SteelDsChecks>,
    noncollapsed: &[super::holding_ds::NoncollapsedStoryDs],
) -> bool {
    let scopes = story_scopes(model);
    !scopes.is_empty()
        && scopes.iter().all(|(layer, scope)| {
            if let Some(range) = noncollapsed
                .iter()
                .find(|row| row.layer == *layer)
                .and_then(|row| row.steel_range.as_ref())
            {
                return range.holds.is_empty();
            }
            steel_checks
                .and_then(|checks| checks.get(layer))
                .is_some_and(|check| {
                    !check.pending(scope.braced)
                        && (check.mechanism_clear != Some(true)
                            || scope.members.keys().all(|id| check.hinges.contains_key(id)))
                })
        })
}

/// 異種別接合で判定対象になった部材による柱種別。
pub(super) fn mixed_joint_rank(ranks: &[MemberRank]) -> Option<MemberRank> {
    worst_rank(ranks).map(|rank| match rank {
        MemberRank::FA | MemberRank::FB => MemberRank::FB,
        MemberRank::FC => MemberRank::FC,
        MemberRank::FD => MemberRank::FD,
    })
}

#[derive(Default)]
pub struct SteelStoryScope {
    pub braced: bool,
    pub members: BTreeMap<ElemId, MemberKind>,
}

/// 各階の柱梁と、当該階の柱に接続する他階の柱梁。
pub fn story_scopes(model: &Model) -> BTreeMap<usize, SteelStoryScope> {
    let adjacency = NodeAdjacency::primary_frame(model);
    let mut scopes = BTreeMap::<usize, SteelStoryScope>::new();
    for (member, layer) in super::holding_members::holding_rank_members(model, &model.layers()) {
        if !member_structure_kind(model, member).is_steel_like() {
            continue;
        }
        let Ok(kind) = MemberKind::try_of_element(member, model) else {
            continue;
        };
        let scope = scopes.entry(layer).or_default();
        if kind == MemberKind::Brace {
            scope.braced = true;
            continue;
        }
        scope.members.insert(member.id, kind);
        if kind == MemberKind::Column {
            for &node in &member.nodes {
                for adjacent in joint_members(model, &adjacency, node) {
                    if member_structure_kind(model, adjacent).is_steel_like() {
                        scope
                            .members
                            .insert(adjacent.id, MemberKind::of_element(adjacent, model));
                    }
                }
            }
        }
    }
    scopes
}

fn joint_members<'a>(
    model: &'a Model,
    adjacency: &'a NodeAdjacency,
    node: NodeId,
) -> impl Iterator<Item = &'a ElementData> {
    adjacency.elements_at(model, node).filter(|e| {
        matches!(
            MemberKind::try_of_element(e, model),
            Ok(MemberKind::Girder | MemberKind::Column)
        )
    })
}

pub(super) struct SteelJoints<'a> {
    pub model: &'a Model,
    pub adjacency: &'a NodeAdjacency,
    pub ranks: &'a HashMap<ElemId, MemberRank>,
    pub rc_base: Option<&'a dyn Fn(ElemId) -> bool>,
    pub base_rank: Option<&'a dyn Fn(ElemId, NodeId) -> Option<MemberRank>>,
}

impl SteelJoints<'_> {
    fn at_node(&self, node: NodeId) -> impl Iterator<Item = &ElementData> {
        joint_members(self.model, self.adjacency, node)
    }

    fn raw(&self, member: &ElementData) -> Result<MemberRank, String> {
        if !member_structure_kind(self.model, member).is_steel_like() {
            return Err(format!(
                "接合部材 ID {} は鋼部材ではなく、S造への種別換算が未確認です",
                member.id.0
            ));
        }
        self.ranks.get(&member.id).copied().ok_or_else(|| {
            format!(
                "接合部材 ID {} の種別の確定評価データが不足しています",
                member.id.0
            )
        })
    }

    fn column_rank(
        &self,
        column: &ElementData,
        check: &SteelStoryCheck,
        uniform_joints: &mut bool,
        mixed_base: &mut bool,
    ) -> Result<MemberRank, String> {
        let original = self.raw(column)?;
        let clear = check.mechanism_clear == Some(true);
        let non_hinge = check.non_hinge(column.id);
        if clear && !check.hinges.contains_key(&column.id) {
            return Err(format!("柱 ID {} のヒンジ端が未確認です", column.id.0));
        }
        let mut ends = Vec::new();
        for &node in &column.nodes {
            let z = self.model.node(node).ok_or("柱端の節点がありません")?.coord[2];
            let lower_end = column
                .nodes
                .iter()
                .any(|&id| self.model.node(id).is_some_and(|n| n.coord[2] > z));
            let mut rc_base = false;
            if lower_end {
                for member in self
                    .at_node(node)
                    .filter(|m| !member_structure_kind(self.model, m).is_steel_like())
                {
                    if self.base_rank.and_then(|f| f(member.id, node)).is_some() {
                        *mixed_base = true;
                        continue;
                    }
                    if member
                        .nodes
                        .iter()
                        .any(|&id| self.model.node(id).is_none_or(|n| n.coord[2] > z))
                        || !self.rc_base.is_some_and(|verified| verified(member.id))
                    {
                        return Err(format!("S柱脚の接続部材 ID {} はRC側の降伏・脆性破壊または記録不足のため、種別の個別確認が必要です", member.id.0));
                    }
                    rc_base = true;
                    *mixed_base = true;
                }
            }
            if rc_base
                && !self.at_node(node).any(|m| {
                    is_steel_girder(self.model, m)
                        || self.base_rank.and_then(|f| f(m.id, node)).is_some()
                })
            {
                continue;
            }
            if !self.at_node(node).any(|e| {
                matches!(
                    MemberKind::try_of_element(e, self.model),
                    Ok(MemberKind::Girder)
                )
            }) {
                continue;
            }
            let mut connected = Vec::new();
            let mut selected = Vec::new();
            let mut beams = Vec::new();
            for member in self.at_node(node) {
                if let Some(rank) = self.base_rank.and_then(|f| f(member.id, node)) {
                    connected.push(rank);
                    selected.push(rank);
                    beams.push(rank);
                    *uniform_joints &= rank == original;
                    continue;
                }
                if rc_base && !member_structure_kind(self.model, member).is_steel_like() {
                    continue;
                }
                let is_beam = is_steel_girder(self.model, member);
                let active = check.hinges.get(&member.id);
                if clear && active.is_none() {
                    return Err(format!(
                        "節点 ID {} の部材 ID {} のヒンジ端が未確認です",
                        node.0, member.id.0
                    ));
                }
                let rank = self.raw(member)?;
                *uniform_joints &= rank == original;
                // 非ヒンジ柱自身の断面種別を、接続梁による置換後に再び混ぜない。
                if !is_beam && check.non_hinge(member.id) {
                    continue;
                }
                connected.push(rank);
                let end = usize::from(member.nodes[0] != node);
                if !clear || active.is_some_and(|ends| ends[end]) {
                    selected.push(rank);
                    if is_beam {
                        beams.push(rank);
                    }
                }
            }
            if selected.is_empty() || non_hinge && beams.is_empty() {
                continue;
            }
            let mixed = connected.iter().any(|r| *r != connected[0]);
            if mixed {
                ends.extend(mixed_joint_rank(&selected));
            } else if non_hinge {
                ends.extend(worst_rank(&beams));
            } else {
                ends.push(original);
            }
        }
        if let Some(rank) = worst_rank(&ends) {
            Ok(rank)
        } else if non_hinge {
            Err(format!(
                "非ヒンジ柱 ID {} の種別を決める接続梁がありません",
                column.id.0
            ))
        } else {
            Ok(original)
        }
    }
}

fn column_group(
    columns: &[(ElemId, MemberRank)],
    values: &HashMap<ElemId, Option<f64>>,
) -> Result<(GroupType, [f64; 3]), String> {
    let mut sums_n = [0.0; 3];
    for &(id, rank) in columns {
        if rank != MemberRank::FD {
            sums_n[rank_index_for_group(rank) as usize] += group_capacity_n(id, values)?;
        }
    }
    let [a, b, c] = sums_n;
    member_group(&[(0, a), (1, b), (2, c)])
        .map(|group| (group, sums_n))
        .ok_or_else(|| {
            "FDを除いた柱の水平耐力の和が正の有限値にならず、柱梁群を判定できません".into()
        })
}

impl SteelStoryCheck {
    fn non_hinge(&self, id: ElemId) -> bool {
        self.mechanism_clear.is_some() && self.hinges.get(&id) == Some(&[false; 2])
    }

    /// 同じ架構の別の評価点に、接合部・横補剛の既知の不適合だけを引き継ぐ。
    pub fn for_other_point(&self) -> Self {
        Self {
            brace_connections: self.brace_connections.filter(|ok| !ok),
            frame_connections: self.frame_connections.filter(|ok| !ok),
            lateral_bracing: self.lateral_bracing.filter(|ok| !ok),
            ..Self::default()
        }
    }

    pub fn pending(&self, braced: bool) -> bool {
        self.mechanism_clear.is_none()
            || self.mechanism_clear == Some(false) && !self.non_hinge_reviewed
            || self.frame_connections.is_none()
            || self.lateral_bracing.is_none()
            || braced && self.brace_connections.is_none()
            || self.basis.trim().is_empty()
    }

    pub(super) fn failed(&self, braced: bool) -> bool {
        self.frame_connections == Some(false)
            || self.lateral_bracing == Some(false)
            || braced && self.brace_connections == Some(false)
    }
}

pub(super) struct SteelGroup {
    pub group: GroupType,
    pub pending: bool,
    pub columns: Vec<(ElemId, MemberRank)>,
    pub uniform_joints: bool,
    pub has_fd: bool,
    pub mixed_base: bool,
    pub assigned_base: bool,
    pub details: Vec<String>,
}

impl SteelJoints<'_> {
    pub fn evaluate(
        &self,
        layer: usize,
        frame_ids: &[ElemId],
        braced: bool,
        values: &HashMap<ElemId, Option<f64>>,
        check: &SteelStoryCheck,
    ) -> Result<SteelGroup, String> {
        let mut columns = Vec::new();
        let mut fd = Vec::new();
        let mut details = Vec::new();
        let floor = layer + 1;
        let mut uniform_joints = true;
        let mut mixed_base = false;
        let mut assigned_base = false;
        for &id in frame_ids {
            let member = self.model.element(id).ok_or("柱梁部材がありません")?;
            let raw = self.raw(member)?;
            let rank = match MemberKind::try_of_element(member, self.model)? {
                MemberKind::Column => {
                    for &node in &member.nodes {
                        for b in self.at_node(node) {
                            if self.base_rank.and_then(|f| f(b.id, node)) == Some(MemberRank::FD)
                                && !fd.contains(&b.id.0)
                            {
                                fd.push(b.id.0)
                            }
                        }
                    }
                    assigned_base |= self.model.column_base(member).is_some();
                    let rank =
                        self.column_rank(member, check, &mut uniform_joints, &mut mixed_base)?;
                    let kind = if check.non_hinge(id) {
                        "非ヒンジ柱"
                    } else {
                        "柱"
                    };
                    details.push(format!(
                        "層{floor} {kind} ID {} 幅厚比種別 {raw:?}、柱種別 {rank:?}",
                        id.0
                    ));
                    columns.push((id, rank));
                    rank
                }
                MemberKind::Girder => raw,
                MemberKind::Brace => return Err("筋かいを柱梁群に含められません".into()),
            };
            if rank == MemberRank::FD {
                fd.push(id.0);
            }
        }
        if !fd.is_empty() {
            details.push(format!("層{floor} FD柱・梁 ID {fd:?}"));
        }
        let group = if check.failed(braced) {
            details.push(format!(
                "層{floor} 接合部又は横補剛の条件に不適合のため柱梁群D"
            ));
            GroupType::D
        } else {
            match (fd.is_empty(), check.collapse_without_fd) {
                (false, None) => {
                    return Err(format!(
                        "層{floor} FD柱・梁 ID {fd:?} を除く場合の局部崩壊が未確認です"
                    ))
                }
                (false, Some(true)) => {
                    details.push(format!("層{floor} FD柱・梁を除くと局部崩壊するため柱梁群D"));
                    GroupType::D
                }
                _ => {
                    let (group, sums_n) = column_group(&columns, values)?;
                    let total_n: f64 = sums_n.iter().sum();
                    if !fd.is_empty() {
                        details.push(format!("層{floor} FD柱・梁を除いても局部崩壊なし"));
                    }
                    details.push(format!(
                        "層{floor} 柱水平耐力 FA・FB・FC [N] {sums_n:?}、γA={:.6}、γC={:.6}",
                        sums_n[0] / total_n,
                        sums_n[2] / total_n
                    ));
                    group
                }
            }
        };
        let pending = check.pending(braced)
            || group != GroupType::D && !fd.is_empty() && check.collapse_without_fd.is_none();

        details.push(format!(
            "層{floor} 柱梁群候補 {group:?}、根拠 {}",
            check.basis
        ));
        Ok(SteelGroup {
            group,
            pending,
            columns,
            uniform_joints,
            mixed_base,
            assigned_base,
            has_fd: !fd.is_empty(),
            details,
        })
    }
}

#[cfg(test)]
#[path = "../../tests/fixtures/steel_column_k_model.rs"]
mod fixture;

#[cfg(test)]
mod tests {
    use super::*;
    use MemberRank::*;

    fn run(ranks: [MemberRank; 3], check: &SteelStoryCheck) -> Result<SteelGroup, String> {
        run_model(&fixture::portal(1.0), ranks, check, false)
    }

    fn run_model(
        model: &Model,
        ranks: [MemberRank; 3],
        check: &SteelStoryCheck,
        braced: bool,
    ) -> Result<SteelGroup, String> {
        let ids = [ElemId(0), ElemId(1), ElemId(2)];
        let joints = SteelJoints {
            model,
            adjacency: &NodeAdjacency::primary_frame(model),
            ranks: &ids.into_iter().zip(ranks).collect(),
            rc_base: None,
            base_rank: None,
        };
        joints.evaluate(
            0,
            &ids,
            braced,
            &HashMap::from([
                (ElemId(0), Some(100.)),
                (ElemId(1), Some(100.)),
                (ElemId(2), None),
            ]),
            check,
        )
    }

    #[test]
    fn 全柱梁が同種なら崩壊形を入力せずに群を判定し未指定の柱脚は仮定を残す() {
        use super::super::steel_range::SteelRange;
        let mut check = SteelStoryCheck {
            frame_connections: Some(true),
            lateral_bracing: Some(true),
            basis: "接合・補剛確認済み".into(),
            ..Default::default()
        };
        let judge = |check: &SteelStoryCheck| {
            let steel = run([FA; 3], check).unwrap();
            assert!(steel.uniform_joints);
            SteelRange::evaluate(&steel, &[], check, Err("筋かいなし".into()), 0.25).unwrap()
        };
        let result = judge(&check);
        assert_eq!(result.frames, [GroupType::A]);
        assert_eq!(result.table_ds, [0.25]);
        assert!(result.holds.is_empty());
        assert!(result.assumptions.iter().any(|r| r.contains("柱脚")));
        check.bounds.base = true;
        check.bounds.resistance = true;
        check.bounds.cold_formed = true;
        check.bounds.basis = "該当条件を別途照査済み".into();
        assert!(judge(&check).holds.is_empty());
        assert!(judge(&check).assumptions.is_empty());
        check.frame_connections = Some(false);
        assert_eq!(judge(&check).table_ds, [0.40]);
        assert!(!run([FA, FA, FB], &check).unwrap().uniform_joints);
    }

    #[test]
    fn 柱脚の登録のみなら仮定し標準または個別に割り当てた階は確認を要する() {
        use super::super::steel_range::SteelRange;
        use sepika_core::{
            ids::SectionId,
            model::{AnchorBolts, ColumnBaseKind, ColumnBaseSpec, MemberBase, SectionBase},
        };
        let mut model = fixture::portal(1.);
        model.column_bases.push(ColumnBaseSpec {
            mark: "B1".into(),
            kind: ColumnBaseKind::Exposed,
            product: None,
            plate_mm: None,
            anchors: Some(AnchorBolts {
                count: 4,
                diameter_mm: 24.,
                grade: "ABR400".into(),
            }),
            detail_mm: None,
            springs: None,
        });
        let judge = |model: &Model, check: &SteelStoryCheck| {
            let mut steel = run_model(model, [FA; 3], check, false).unwrap();
            steel.mixed_base = true;
            SteelRange::evaluate(&steel, &[], check, Err("筋かいなし".into()), 0.25).unwrap()
        };
        let mut check = SteelStoryCheck::default();
        let unassigned = judge(&model, &check);
        assert!(unassigned.holds.is_empty());
        for item in [
            "アンカーボルト",
            "RC側",
            "保有耐力接合",
            "横補剛",
            "冷間成形",
            "脆性破壊",
        ] {
            assert!(
                unassigned.assumptions.iter().any(|a| a.contains(item)),
                "{item}"
            );
        }
        assert!(!unassigned.assumptions.iter().any(|a| a.contains("筋かい")));
        model.section_bases.push(SectionBase {
            section: SectionId(0),
            mark: "B1".into(),
        });
        let assigned = judge(&model, &check);
        assert_eq!(assigned.holds.len(), 2);
        assert!(!assigned
            .assumptions
            .iter()
            .any(|a| a.contains("柱脚") || a.contains("RC側")));
        model.section_bases.clear();
        model.member_bases.push(MemberBase {
            elem: ElemId(0),
            mark: Some("B1".into()),
            apply_springs: false,
        });
        assert_eq!(judge(&model, &check).holds, assigned.holds);
        check.bounds.base = true;
        check.bounds.basis = "柱脚強度確認".into();
        assert_eq!(
            judge(&model, &check).holds,
            ["指定柱脚のRC側の定着・応力伝達を確認"]
        );
        check.bounds.transfer = true;
        assert!(judge(&model, &check).holds.is_empty());
    }

    #[test]
    fn 筋かいのある階は未指定の接合等を仮定するが不適合や異種別の未確認を上書きしない() {
        use super::super::steel_range::SteelRange;
        use sepika_solver::nonlinear::pushover::story_response::BraceBounds;
        let judge = |ranks, check: &SteelStoryCheck| {
            let steel = run_model(&fixture::portal(1.0), ranks, check, true).unwrap();
            SteelRange::evaluate(
                &steel,
                &[(2, 100.)],
                check,
                Ok(BraceBounds {
                    directional_n: 500.,
                    either_sign_n: 1000.,
                }),
                0.30,
            )
            .unwrap()
        };
        let check = SteelStoryCheck::default();
        let range = judge([FA; 3], &check);
        assert!(range.holds.is_empty());
        assert!(range.assumptions.iter().any(|a| a.contains("筋かい端部")));
        assert_eq!(range.selected(), Some(0.40));
        assert_eq!((range.beta_min, range.beta_max), (0., 1.));
        assert!(!judge([FA, FA, FB], &check).holds.is_empty());
        for failed in [
            SteelStoryCheck {
                brace_connections: Some(false),
                ..Default::default()
            },
            SteelStoryCheck {
                lateral_bracing: Some(false),
                ..Default::default()
            },
        ] {
            let result = judge([FA; 3], &failed);
            assert_eq!(result.frames, [GroupType::D]);
            assert_eq!(result.selected(), Some(0.50));
            assert!(result.holds.iter().any(|r| r.contains("不適合")));
            assert!(!result
                .assumptions
                .iter()
                .any(|a| a.contains("筋かい") || a.contains("横補剛")));
        }
    }

    #[test]
    fn 別の評価点に元の崩壊形や適合確認を引き継がず不適合は残す() {
        let mut old = SteelStoryCheck {
            mechanism_clear: Some(true),
            frame_connections: Some(true),
            lateral_bracing: Some(false),
            brace_connections: Some(true),
            basis: "元架構".into(),
            ..Default::default()
        };
        old.bounds.story_min_n = 2_000_000;
        let trial = old.for_other_point();
        assert!(trial.failed(true));
        assert!(trial.pending(true));
        assert_eq!(
            trial,
            SteelStoryCheck {
                lateral_bracing: Some(false),
                ..Default::default()
            }
        );
    }

    #[test]
    fn steel_ds_柱だけで耐力境界を判定しfdを分母に含めない() {
        let ranks = [
            (ElemId(0), FA),
            (ElemId(1), FB),
            (ElemId(2), FC),
            (ElemId(3), FD),
        ];
        for (weights, expected) in [
            ([50., 30., 20.], GroupType::A),
            ([49., 31., 20.], GroupType::B),
            ([50., 29., 21.], GroupType::B),
            ([40., 10., 50.], GroupType::C),
        ] {
            let values = HashMap::from([
                (ElemId(0), Some(weights[0])),
                (ElemId(1), Some(weights[1])),
                (ElemId(2), Some(weights[2])),
                (ElemId(3), Some(10000.)),
            ]);
            assert_eq!(column_group(&ranks, &values).unwrap(), (expected, weights));
        }
        assert!(column_group(&ranks[3..], &HashMap::new()).is_err());
        assert!(column_group(&ranks, &HashMap::new()).is_err());
    }

    #[test]
    fn steel_ds_非ヒンジ柱は接続梁に従い異種別では当該端だけを絞る() {
        let mut check = SteelStoryCheck {
            mechanism_clear: Some(false),
            ..Default::default()
        };
        assert_eq!(run([FA, FB, FC], &check).unwrap().group, GroupType::C);
        check.mechanism_clear = Some(true);
        assert!(run([FA, FB, FC], &check)
            .err()
            .unwrap()
            .contains("ヒンジ端"));
        check.hinges = BTreeMap::from([
            (ElemId(0), [false, true]),
            (ElemId(1), [false, false]),
            (ElemId(2), [false, true]),
        ]);
        let result = run([FA, FB, FC], &check).unwrap();
        assert_eq!(result.columns, [(ElemId(0), FB), (ElemId(1), FC)]);
        check.hinges.insert(ElemId(0), [false, false]);
        assert!(run([FD, FB, FA], &check).is_err());
        check.hinges.insert(ElemId(2), [true, true]);
        assert_eq!(run([FD, FB, FA], &check).unwrap().group, GroupType::A);
    }

    #[test]
    fn steel_ds_他階の柱も接合部に含め対象階の耐力だけを集計する() {
        let mut model = fixture::portal(1.0);
        let mut top = model.nodes[2].clone();
        top.id = NodeId(4);
        top.coord[2] = 6000.;
        model.nodes.push(top);
        let mut upper = model.elements[0].clone();
        upper.id = ElemId(3);
        upper.nodes[0] = NodeId(2);
        upper.nodes[1] = NodeId(4);
        model.elements.push(upper);
        let ranks = HashMap::from([
            (ElemId(0), FA),
            (ElemId(1), FA),
            (ElemId(2), FA),
            (ElemId(3), FC),
        ]);
        let joints = SteelJoints {
            model: &model,
            adjacency: &NodeAdjacency::primary_frame(&model),
            ranks: &ranks,
            rc_base: None,
            base_rank: None,
        };
        let ids = [ElemId(0), ElemId(1), ElemId(2)];
        let values = HashMap::from([(ElemId(0), Some(50.)), (ElemId(1), Some(50.))]);
        let mut check = SteelStoryCheck {
            mechanism_clear: Some(false),
            frame_connections: Some(true),
            lateral_bracing: Some(true),
            basis: "上下柱の仮定".into(),
            ..Default::default()
        };
        let result = joints.evaluate(0, &ids, false, &values, &check).unwrap();
        assert!(result.pending);
        assert_eq!(result.columns, [(ElemId(0), FC), (ElemId(1), FA)]);
        assert_eq!(result.group, GroupType::C);
        check.non_hinge_reviewed = true;
        assert!(
            !joints
                .evaluate(0, &ids, false, &values, &check)
                .unwrap()
                .pending
        );
        check.brace_connections = Some(false);
        let result = joints
            .evaluate(0, &ids, true, &HashMap::new(), &check)
            .unwrap();
        assert_eq!(result.group, GroupType::D);
    }

    #[test]
    fn steel_ds_fdの有無と局部崩壊の有無を分ける() {
        let mut check = SteelStoryCheck::default();
        assert!(run([FD, FA, FA], &check)
            .err()
            .unwrap()
            .contains("局部崩壊が未確認"));
        check.collapse_without_fd = Some(false);
        assert_eq!(run([FD, FA, FA], &check).unwrap().group, GroupType::A);
        assert!(run([FA, FA, FD], &check)
            .err()
            .unwrap()
            .contains("FDを除いた柱"));
        check.collapse_without_fd = Some(true);
        assert_eq!(run([FA, FA, FD], &check).unwrap().group, GroupType::D);
        assert_eq!(run([FA, FA, FA], &check).unwrap().group, GroupType::A);
        check.lateral_bracing = Some(false);
        assert_eq!(run([FA, FA, FA], &check).unwrap().group, GroupType::D);
        check.lateral_bracing = Some(true);
        check.brace_connections = Some(false);
        assert!(!check.failed(false));
        assert!(check.failed(true));
        check.frame_connections = Some(false);
        assert_eq!(run([FA, FA, FA], &check).unwrap().group, GroupType::D);
    }
}
