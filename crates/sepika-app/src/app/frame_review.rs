//! 建物入力を変更せずに実行する接続確認と区間解析の準備。
use super::App;
use sepika_core::{
    diagnostic::{DiagSeverity, DiagTarget, Diagnostic},
    dof::Dof6Mask,
    ids::{ElemId, NodeId, WallPlateId},
    model::{FrameConnection, FrameInspection, Model},
};
pub use sepika_job::segment_analysis::{
    LayerResponse, MpcSource, PreparedFrame, PreparedMpc, PreparedSegment, PreparedSeismic,
    PreparedWeights, SeismicFloor, StoryWeightBreakdown, WeightPair, WeightReceiver, WeightSource,
};
use std::collections::{BTreeMap, BTreeSet};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Stage {
    Input,
    Connection,
    Preparation,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Correction {
    Crossing,
    End(NodeId),
    Position(usize),
}
#[derive(Clone, Debug)]
pub struct Finding {
    pub severity: DiagSeverity,
    pub stage: Stage,
    pub message: String,
    pub members: Vec<ElemId>,
    pub node: Option<NodeId>,
    pub wall: Option<WallPlateId>,
    pub correction: Option<Correction>,
}
impl Finding {
    fn new(stage: Stage, severity: DiagSeverity, message: String) -> Self {
        Self {
            stage,
            severity,
            message,
            members: vec![],
            node: None,
            wall: None,
            correction: None,
        }
    }
    fn diagnostic(stage: Stage, d: Diagnostic, model: &Model) -> Self {
        let mut row = Self::new(stage, d.severity, format!("{}　{}", d.code, d.message));
        match d.target {
            Some(DiagTarget::Member(id)) if model.element(id).is_some() => row.members.push(id),
            Some(DiagTarget::Node(id)) if model.node(id).is_some() => row.node = Some(id),
            _ => (),
        }
        row
    }
}

#[derive(Clone, Copy, Debug)]
pub enum PreparedTarget {
    Member(ElemId),
    Segment(ElemId, usize),
    Wall(WallPlateId),
}

/// 最大層間変位を与える柱または壁端の表示名と、選択する元材。
pub fn drift_target(row: &LayerResponse) -> Option<(String, PreparedTarget)> {
    use sepika_design_jp::secondary::{
        stiffness_ratio::DriftTarget, story_metrics::drift_target_text,
    };
    let target = row.record.drift.as_ref().ok()?.as_ref()?.member.target;
    let source = match target {
        DriftTarget::Column(id) => PreparedTarget::Member(id),
        DriftTarget::WallEdge {
            plate: Some(id), ..
        } => PreparedTarget::Wall(id),
        DriftTarget::WallEdge {
            plate: None, wall, ..
        } => PreparedTarget::Member(wall),
    };
    Some((drift_target_text(&target), source))
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RelatedConstraint {
    Support(NodeId),
    Mpc(usize),
    Diaphragm {
        master: NodeId,
        node: NodeId,
        specified: Dof6Mask,
        adopted: Dof6Mask,
    },
    Link {
        master: NodeId,
        node: NodeId,
        specified: Dof6Mask,
        adopted: Dof6Mask,
    },
}

#[derive(Debug, Default)]
struct ConstraintIndex {
    rows: Vec<RelatedConstraint>,
    by_node: BTreeMap<NodeId, Vec<usize>>,
}

impl ConstraintIndex {
    fn new(frame: &PreparedFrame) -> Self {
        let mut index = Self::default();
        for (&id, support) in &frame.supports {
            let center = support
                .foundation
                .as_ref()
                .filter(|site| site.rigid())
                .map(|site| site.center);
            index.add(
                RelatedConstraint::Support(id),
                std::iter::once(id).chain(center),
            );
        }
        for (i, mpc) in frame.mpcs.iter().enumerate() {
            let nodes = std::iter::once(mpc.target)
                .chain(mpc.specified.iter().map(|t| t.0))
                .chain(mpc.reduced.iter().map(|t| t.0));
            index.add(RelatedConstraint::Mpc(i), nodes);
        }
        for d in &frame.diaphragms {
            for slave in &d.slaves {
                index.add(
                    RelatedConstraint::Diaphragm {
                        master: d.master,
                        node: slave.node,
                        specified: d.dofs,
                        adopted: slave.adopted,
                    },
                    [slave.node],
                );
            }
        }
        for link in &frame.links {
            for slave in &link.slaves {
                index.add(
                    RelatedConstraint::Link {
                        master: link.master,
                        node: slave.node,
                        specified: link.dofs,
                        adopted: slave.adopted,
                    },
                    [link.master, slave.node],
                );
            }
        }
        index
    }

    fn add(&mut self, row: RelatedConstraint, nodes: impl IntoIterator<Item = NodeId>) {
        for n in nodes {
            self.by_node.entry(n).or_default().push(self.rows.len());
        }
        self.rows.push(row);
    }

    fn related(&self, nodes: impl IntoIterator<Item = NodeId>) -> Vec<RelatedConstraint> {
        nodes
            .into_iter()
            .filter_map(|n| self.by_node.get(&n))
            .flatten()
            .collect::<BTreeSet<_>>()
            .into_iter()
            .map(|&i| self.rows[i])
            .collect()
    }
}

#[derive(Debug)]
pub struct FrameReview {
    pub findings: Vec<Finding>,
    pub search_mm: f64,
    pub nodes: usize,
    pub segments: usize,
    pub prepared: Option<Result<PreparedFrame, String>>,
    pub weights: Option<Result<PreparedWeights, String>>,
    pub seismic: Option<Result<PreparedSeismic, String>>,
    constraints: ConstraintIndex,
}
impl FrameReview {
    /// 準備後の節点に対応する拘束を重複なく返す。区間と多点拘束の番号は 0 始まり。
    pub fn related_constraints(&self, target: PreparedTarget) -> Vec<RelatedConstraint> {
        let Some(Ok(frame)) = &self.prepared else {
            return vec![];
        };
        match target {
            PreparedTarget::Wall(id) => frame
                .walls
                .get(&id)
                .map(|wall| self.constraints.related(wall.nodes)),
            PreparedTarget::Member(id) => frame.segments(id).map(|parts| {
                self.constraints
                    .related(parts.iter().flat_map(|p| p.segment.nodes))
            }),
            PreparedTarget::Segment(id, i) => frame
                .segments(id)
                .and_then(|parts| parts.get(i))
                .map(|p| self.constraints.related(p.segment.nodes)),
        }
        .unwrap_or_default()
    }

    pub fn counts(&self) -> [usize; 3] {
        [
            DiagSeverity::Error,
            DiagSeverity::Warning,
            DiagSeverity::Info,
        ]
        .map(|v| self.findings.iter().filter(|r| r.severity == v).count())
    }
    fn connections(
        &mut self,
        m: &Model,
        inspection: &FrameInspection<'_>,
        scope: Option<&BTreeSet<ElemId>>,
    ) -> Result<(), String> {
        use DiagSeverity::*;
        let parts = inspection.topology.as_ref().map_err(Clone::clone)?;
        self.nodes = parts.nodes_mm.len();
        self.segments = parts.segments.values().map(Vec::len).sum();
        let selected = |ids: &[ElemId]| scope.is_none_or(|s| ids.iter().any(|id| s.contains(id)));
        let mut related = BTreeMap::<NodeId, Vec<ElemId>>::new();
        for e in &m.elements {
            for &node in &e.nodes {
                related.entry(node).or_default().push(e.id);
            }
        }
        let mut positions = BTreeMap::new();
        for (index, c) in m.frame_connections.iter().enumerate() {
            if let FrameConnection::Attachment { host, node, .. } = c {
                positions.insert((*host, *node), index);
            } else if let FrameConnection::Crossing {
                members,
                transfer,
                buckling_restraint,
            } = c
            {
                if !selected(members) {
                    continue;
                }
                let mode = if *transfer { "接続" } else { "非接続" };
                let restraint = if *buckling_restraint {
                    "・座屈拘束あり"
                } else {
                    ""
                };
                let mut row = Finding::new(
                    Stage::Connection,
                    Info,
                    format!(
                        "#{}・#{} の交差部　{mode}{restraint}",
                        members[0].0, members[1].0
                    ),
                );
                row.members = members.to_vec();
                row.correction = Some(Correction::Crossing);
                self.findings.push(row);
            }
        }
        let conflicts = &inspection.conflicts;
        for conflict in conflicts {
            let mut row = Finding::new(Stage::Connection, Error, conflict.to_string());
            row.members.push(conflict.host);
            row.members.extend(&conflict.sources);
            row.node = Some(conflict.node);
            row.wall = Some(conflict.wall);
            row.correction = positions
                .get(&(conflict.host, conflict.node))
                .copied()
                .map(Correction::Position);
            if selected(&row.members) {
                self.findings.push(row);
            }
        }
        if scope.is_none() && conflicts.is_empty() {
            if let Err(reason) = inspection.linear_input() {
                self.findings
                    .push(Finding::new(Stage::Connection, Error, reason));
            }
        }
        let review = m.review_connections(parts, scope, self.search_mm)?;
        for pair in review.duplicates {
            let mut row = Finding::new(
                Stage::Connection,
                Warning,
                format!(
                    "#{}・#{} が両端節点を共有しています。重複配置を確認してください",
                    pair[0].0, pair[1].0
                ),
            );
            row.members = pair.to_vec();
            self.findings.push(row);
        }
        for pair in review.intersections {
            let mut row = Finding::new(
                Stage::Connection,
                Warning,
                format!(
                    "#{}・#{} が材内で交差。接続は未指定です",
                    pair[0].0, pair[1].0
                ),
            );
            row.members = pair.to_vec();
            row.correction = Some(Correction::Crossing);
            self.findings.push(row);
        }
        for end in review.ends {
            let distance_mm = sepika_core::geom::vec3::dist(end.old_mm, end.new_mm);
            let mut row = Finding::new(
                Stage::Connection,
                Warning,
                format!(
                    "#{} 節点 #{} → #{}　距離 {distance_mm:.3} mm　{}",
                    end.source.0,
                    end.node.0,
                    end.host.0,
                    end.exclusion.unwrap_or("未接続端の修正候補")
                ),
            );
            row.members = vec![end.source, end.host];
            row.node = Some(end.node);
            if end.exclusion.is_none() {
                row.correction = Some(Correction::End(end.node));
            }
            self.findings.push(row);
        }
        for (&host, segments) in &parts.segments {
            for part in segments.iter().take(segments.len().saturating_sub(1)) {
                related.entry(part.nodes[1]).or_default().push(host);
            }
        }
        for (&host, segments) in &parts.segments {
            for part in segments.iter().take(segments.len().saturating_sub(1)) {
                let node = part.nodes[1];
                let members = &related[&node];
                if !selected(members) {
                    continue;
                }
                let position = positions.get(&(host, node)).copied();
                let why = if position.is_some() {
                    "取付節点"
                } else if parts.brace_normals.contains_key(&node) {
                    "X形の力の伝達"
                } else if members.len() > 1 {
                    "材内交差"
                } else {
                    "分割壁の取付境界"
                };
                let mut row = Finding::new(
                    Stage::Connection,
                    Info,
                    format!(
                        "#{}　{why} #{}　i端から {:.2} mm・{} 区間",
                        host.0,
                        node.0,
                        part.range_mm[1],
                        segments.len()
                    ),
                );
                row.node = Some(node);
                row.members.push(host);
                row.members
                    .extend(members.iter().copied().filter(|&m| m != host));
                row.correction = position.map(Correction::Position);
                self.findings.push(row);
            }
        }
        Ok(())
    }
}
#[derive(Clone, Copy, PartialEq, Eq)]
pub enum ReviewMode {
    Inspect,
    Prepare,
    StoryResponse,
}

impl App {
    /// 入力の複製で診断する。選択範囲の確認では全体診断と準備計算を行わない。
    pub fn frame_review_task(
        &self,
        scope: Option<BTreeSet<ElemId>>,
        search_mm: f64,
        prepare: bool,
    ) -> impl FnOnce() -> FrameReview + Send + 'static {
        self.review_task(
            scope,
            search_mm,
            if prepare {
                ReviewMode::Prepare
            } else {
                ReviewMode::Inspect
            },
        )
    }

    /// 選択範囲があるときは接続だけを確認する。層応答は明示要求時のみ標準 EX・EY を解く。
    pub fn review_task(
        &self,
        scope: Option<BTreeSet<ElemId>>,
        search_mm: f64,
        mode: ReviewMode,
    ) -> impl FnOnce() -> FrameReview + Send + 'static {
        let m = self.core.model.clone();
        let cfg = self.core.analysis_cfg;
        move || {
            let mut result = FrameReview {
                findings: vec![],
                search_mm,
                nodes: 0,
                segments: 0,
                prepared: None,
                weights: None,
                seismic: None,
                constraints: ConstraintIndex::default(),
            };
            let valid = m
                .validate_reference_ids()
                .map_err(|e| e.to_string())
                .and_then(|_| m.validate_frame_node_counts().map_err(|e| e.to_string()));
            if let Err(reason) = valid {
                result.findings.push(Finding::new(
                    Stage::Input,
                    DiagSeverity::Error,
                    reason.clone(),
                ));
                if mode != ReviewMode::Inspect && scope.is_none() {
                    result.prepared = Some(Err(reason));
                }
                return result;
            }
            if scope.is_none() {
                result.findings.extend(
                    Self::diagnose_input(&m)
                        .into_iter()
                        .map(|d| Finding::diagnostic(Stage::Input, d, &m)),
                );
            }
            let inspection = m.inspect_frame();
            if let Err(message) = result.connections(&m, &inspection, scope.as_ref()) {
                result.findings.push(Finding::new(
                    Stage::Connection,
                    DiagSeverity::Error,
                    message,
                ));
            }
            if scope.is_none() && mode != ReviewMode::Inspect {
                let check = if mode == ReviewMode::StoryResponse {
                    sepika_job::segment_analysis::analyze_story_response
                } else {
                    sepika_job::segment_analysis::check_segments
                };
                result.prepared = Some(match check(&inspection, &cfg) {
                    Ok(checked) => {
                        let frame = checked.frame;
                        let notices = checked.notices;
                        result.weights = Some(checked.weights);
                        result.seismic = Some(checked.seismic);
                        result.findings.extend(
                            notices
                                .into_iter()
                                .map(|d| Finding::diagnostic(Stage::Preparation, d, &m)),
                        );
                        result.constraints = ConstraintIndex::new(&frame);
                        Ok(frame)
                    }
                    Err(e) => {
                        let message = e.to_string();
                        result.findings.push(Finding::new(
                            Stage::Preparation,
                            DiagSeverity::Error,
                            message.clone(),
                        ));
                        Err(message)
                    }
                });
            }
            result.findings.sort_by_key(|r| match r.severity {
                DiagSeverity::Error => 0,
                DiagSeverity::Warning => 1,
                DiagSeverity::Info => 2,
            });
            result
        }
    }
}
