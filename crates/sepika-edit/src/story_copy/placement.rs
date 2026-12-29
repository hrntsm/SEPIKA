use super::*;
use sepika_core::model::{
    AttachmentPosition as Position, ElementKind, FrameConnection as Connection, Node,
    PlateAssignment,
};

fn hold(r: &mut CopyStoryReport, to: StoryId, label: &str, source: String, reason: &str) {
    r.skipped += 1;
    r.detail(to, None, label, source, "保留".into(), reason)
        .notice = CopyNotice::Held;
}

pub(super) fn build(
    m: &mut Model,
    cmd: &StoryTransfer,
    r: &mut CopyStoryReport,
    held: &mut HashMap<StoryId, HashSet<ElemId>>,
) -> Result<(), String> {
    let ctx = Ctx::build(m);
    if ctx.spans.len() != m.stories.len() {
        return Err("上下階の SL を確認してください".into());
    }
    let original_count = m.elements.len();
    let mut grouped = HashMap::new();
    let mut attachments = HashMap::new();
    for c in &m.frame_connections {
        match c {
            Connection::Crossing { members, .. } | Connection::BracePair { members, .. } => {
                for id in members {
                    grouped.insert(*id, *members);
                }
            }
            Connection::Attachment {
                node,
                host,
                position,
                ..
            } => {
                attachments.insert(*node, (*host, position.clone()));
            }
            _ => (),
        }
    }
    let mut groups = [Vec::new(), Vec::new(), Vec::new()];
    let mut seen = HashSet::new();
    for e in &m.elements {
        if !cmd.placement
            || !e.is_member_load_target()
            || !cmd.includes(e.id)
            || m.input_member_story(e, &ctx.stories) != Some(cmd.from)
            || seen.contains(&e.id)
        {
            continue;
        }
        let ids = if let Some(run) = m.girder_run(e.id) {
            run.members.clone()
        } else {
            grouped
                .get(&e.id)
                .map_or_else(|| vec![e.id], |pair| pair.to_vec())
        };
        seen.extend(ids.iter().copied());
        let phase = if e.kind == ElementKind::Brace {
            2
        } else if m.post_restraints(e.id).is_some()
            || e.nodes.iter().any(|n| attachments.contains_key(n))
        {
            1
        } else {
            0
        };
        groups[phase].push(ids);
    }
    for groups in groups.iter().filter(|g| !g.is_empty()) {
        for &to in &cmd.to {
            let ctx = Ctx::build(m);
            let mut pass = Pass {
                from: cmd.from,
                to,
                ctx: &ctx,
                attachments: &attachments,
                source: members_by_plan(m, &ctx, cmd.from),
                target: members_by_plan(m, &ctx, to),
                hosts: Supports::build(m, &ctx, cmd.from, to),
                mapped: HashMap::new(),
                supports: m
                    .elements
                    .iter()
                    .filter(|e| e.kind == ElementKind::Beam)
                    .flat_map(|e| e.nodes.iter().copied())
                    .collect(),
            };
            let missing = super::relations::missing_directions(m, &pass.target, &ctx, cmd);
            for ids in groups {
                let result = if ids.iter().any(|&id| !cmd.includes(id)) {
                    Err("一本材または一組のブレースが選択範囲をまたぎます")
                } else if ids.iter().any(|id| missing.contains(id)) {
                    Err("平行・直交の基準材または対象材がありません")
                } else if m.girder_run(ids[0]).is_some()
                    && matches!(cmd.modes.sections, CopyMode::Off | CopyMode::Independent)
                    && ids.iter().any(|id| {
                        ctx.key(m, cmd.from, &m.elements[id.index()].nodes)
                            .and_then(|k| pass.target.get(&k))
                            .is_none_or(|id| !m.is_girder(*id))
                    })
                {
                    Err("一本材の新設には断面割当を選択してください")
                } else {
                    pass.place(m, ids, r)
                };
                if let Err(reason) = result {
                    held.entry(to).or_default().extend(ids.iter().copied());
                    hold(
                        r,
                        to,
                        "配置",
                        ids.iter()
                            .map(|id| format!("#{}", id.0))
                            .collect::<Vec<_>>()
                            .join("・"),
                        reason,
                    );
                }
            }
        }
    }
    if cmd.modes.secondary.once() {
        let ctx = Ctx::build(m);
        for &to in &cmd.to {
            let name = m.stories[to.index()].name.clone();
            let dz = ctx.spans[to.index()].1 - ctx.spans[cmd.from.index()].1;
            copy_secondary(m, &ctx, cmd, to, dz, &name, r);
        }
    }
    if r.members_created + r.secondary_created + r.secondary_deleted > 0 {
        use sepika_core::model::SupportMemberId;
        let new_support = |id| match id {
            SupportMemberId::Primary(id) => id.index() >= original_count,
            SupportMemberId::Secondary(_) => false,
        };
        if let Some(pair) = m
            .same_kind_support_overlaps()
            .into_iter()
            .find(|p| new_support(p.first) || new_support(p.second))
        {
            return Err(format!(
                "新設材が既存の柱・大梁と重なります。位置 {:?} mm を確認してください",
                pair.midpoint
            ));
        }
        m.rebuild_assignment_regions()?;
    }
    if cmd.placement && cmd.scope.as_ref().is_none_or(|s| !s.walls.is_empty()) {
        let ctx = Ctx::build(m);
        for &to in &cmd.to {
            walls(m, &ctx, cmd, to, r)?;
        }
    }
    Ok(())
}

struct Pass<'a> {
    from: StoryId,
    to: StoryId,
    ctx: &'a Ctx,
    attachments: &'a HashMap<NodeId, (ElemId, Position)>,
    source: PlanIndex<PlanKey, ElemId>,
    target: PlanIndex<PlanKey, ElemId>,
    hosts: Supports,
    mapped: HashMap<NodeId, NodeId>,
    supports: HashSet<NodeId>,
}

struct Endpoint {
    source: NodeId,
    coord: [f64; 3],
    existing: Option<NodeId>,
    attachment: Option<(ElemId, Position)>,
}

impl Pass<'_> {
    fn endpoint(
        &self,
        m: &Model,
        n: NodeId,
        needs_support: bool,
    ) -> Result<Endpoint, &'static str> {
        let ctx = self.ctx;
        let (bottom, top) = ctx.spans[self.from.index()];
        let (low, high) = ctx.spans[self.to.index()];
        let [x, y, z] = m.nodes[n.index()].coord;
        let plan = ctx.coords.plan(n).ok_or("平面位置が不明")?;
        if ctx.coords.at(plan, z) != Some(n) {
            return Err("元の節点が重複しています");
        }
        let mut attachment = None;
        let mut coord = if (z - top).abs() < 1e-6 {
            [x, y, high]
        } else if (z - bottom).abs() < 1e-6 && high > low {
            [x, y, low]
        } else {
            [x, y, f64::NAN]
        };
        if let Some(&(host, ref position)) = self.attachments.get(&n) {
            let &(dst, reversed) = self
                .hosts
                .pairs
                .get(&host)
                .ok_or("対応する柱・大梁がないか重複しています")?;
            let position = match position {
                Position::Level(_) => return Err("補助レベルを確認してください"),
                Position::FromI(mm) if reversed => Position::FromJ(*mm),
                Position::FromJ(mm) if reversed => Position::FromI(*mm),
                Position::Ratio(t) if reversed => Position::Ratio(1. - t),
                _ => position.clone(),
            };
            coord = m
                .attachment_point(dst, &position, coord)
                .map_err(|_| "取付基準・距離を確認してください")?;
            if (coord[0] - x).abs() > 1e-6 || (coord[1] - y).abs() > 1e-6 {
                return Err("取付位置が異なります");
            }
            attachment = Some((dst, position));
        }
        if !coord[2].is_finite() {
            return Err("中間高さ・勾配・上下階の SL を確認してください");
        }
        let existing = ctx.coords.at(plan, coord[2]);
        if ctx
            .coords
            .z
            .find(coord[2])
            .is_some_and(|k| ctx.coords.by_key.is_ambiguous(&(plan.0, plan.1, k)))
        {
            return Err("先の節点が重複しています");
        }
        if let Some(id) = existing {
            if (m.nodes[id.index()].coord[2] - coord[2]).abs() > 1e-6 {
                return Err("先の節点の高さが異なります");
            }
            if let Some(old) = self.attachments.get(&id) {
                if Some(old) != attachment.as_ref() {
                    return Err("既存の取付条件と異なります");
                }
                attachment = None;
            }
        }
        if needs_support
            && attachment.is_none()
            && !existing
                .is_some_and(|i| self.supports.contains(&i) || self.attachments.contains_key(&i))
        {
            return Err("柱・大梁の支持先がありません");
        }
        Ok(Endpoint {
            source: n,
            coord,
            existing,
            attachment,
        })
    }

    fn place(
        &mut self,
        m: &mut Model,
        ids: &[ElemId],
        r: &mut CopyStoryReport,
    ) -> Result<(), &'static str> {
        let mut queued = Vec::new();
        for &id in ids {
            let e = &m.elements[id.index()];
            let key = self.ctx.key(m, self.from, &e.nodes).ok_or("端点が不明")?;
            if self.source.get(&key) != Some(&id)
                || self.target.is_ambiguous(&key)
                || key[0] == key[1]
            {
                return Err("部材が重複または範囲外です");
            }
            if let Some(&dst) = self.target.get(&key) {
                if m.elements[dst.index()].kind != e.kind {
                    return Err("配置先に異種部材があります");
                }
                r.detail(
                    self.to,
                    Some(dst),
                    "配置",
                    format!("#{}", id.0),
                    "既存を維持".into(),
                    "配置済み",
                );
                continue;
            }
            let brace = e.kind == ElementKind::Brace;
            let post = m.post_restraints(id).is_some();
            let [a, b] = [e.nodes[0], e.nodes[1]];
            let column = self.ctx.coords.plan(a) == self.ctx.coords.plan(b);
            if !brace
                && !column
                && (m.nodes[a.index()].coord[2] - m.nodes[b.index()].coord[2]).abs() > 1e-6
            {
                return Err("勾配を確認してください");
            }
            let points = [
                self.endpoint(m, a, brace || post)?,
                self.endpoint(m, b, brace || post)?,
            ];
            if points[0].coord == points[1].coord {
                return Err("上下階 SL が一致します");
            }
            let name = if brace {
                "ブレース"
            } else if post {
                "間柱"
            } else if column {
                "柱"
            } else {
                "大梁"
            };
            queued.push((id, name, points));
        }
        if queued.is_empty() {
            return Ok(());
        }
        if queued.len() != ids.len() {
            return Err("一組の一部が配置済みです");
        }
        let mut new_ids = Vec::new();
        for (src, name, points) in queued {
            let mut e = m.elements[src.index()].clone();
            let id = ElemId(m.elements.len() as u32);
            e.id = id;
            e.section = None;
            for (node, p) in e.nodes.iter_mut().zip(points) {
                if let Some(&mapped) = self.mapped.get(&p.source) {
                    *node = mapped;
                    continue;
                }
                *node = p.existing.unwrap_or_else(|| {
                    let id = NodeId(m.nodes.len() as u32);
                    m.nodes.push(Node {
                        id,
                        coord: p.coord,
                        restraint: sepika_core::dof::Dof6Mask::FREE,
                        mass: None,
                        story: None,
                        support_spring: None,
                    });
                    for axis in m.axes.iter_mut().flat_map(|g| &mut g.axes) {
                        if axis.nodes.contains(&p.source) {
                            axis.nodes.push(id);
                        }
                    }
                    r.nodes_created += 1;
                    r.detail(
                        self.to,
                        None,
                        "建物節点",
                        format!("元 #{}", p.source.0),
                        format!("#{} {:?} mm", id.0, p.coord),
                        "新設・支点なし",
                    );
                    r.mark_new(vec![p.coord]);
                    id
                });
                self.mapped.insert(p.source, *node);
                if let Some((host, position)) = p.attachment {
                    m.frame_connections.push(Connection::Attachment {
                        host,
                        node: *node,
                        position,
                        generated: p.existing.is_none(),
                    });
                    r.detail(
                        self.to,
                        Some(id),
                        "取付位置",
                        "なし".into(),
                        format!("部材 #{}・節点 #{}", host.0, node.0),
                        "取付基準を継承",
                    );
                }
            }
            if let Some(restrained) = m.post_restraints(src) {
                m.frame_connections.push(Connection::Post {
                    member: id,
                    restrained,
                });
            }
            if let Some(mut joint) = m.brace_joints.iter().find(|j| j.elem == src).cloned() {
                joint.elem = id;
                m.brace_joints.push(joint);
            }
            new_ids.push(id);
            m.elements.push(e);
            r.members_created += 1;
            r.detail(
                self.to,
                Some(id),
                name,
                format!("元 #{}", src.0),
                format!("新設 #{}", id.0),
                "局所軸・偏心・基本材端・剛域を継承。断面・個別回転・荷重は項目別",
            );
            r.mark_new(
                m.elements[id.index()]
                    .nodes
                    .iter()
                    .map(|n| m.nodes[n.index()].coord)
                    .collect(),
            );
        }
        if let [a, b] = new_ids.as_slice() {
            let members = [*a, *b];
            let pair = m.frame_connections.iter().find_map(|c| match c {
                Connection::Crossing {
                    members: old,
                    transfer,
                    buckling_restraint,
                } if old == ids => Some(Connection::Crossing {
                    members,
                    transfer: *transfer,
                    buckling_restraint: *buckling_restraint,
                }),
                Connection::BracePair {
                    members: old,
                    shape,
                } if old == ids => Some(Connection::BracePair {
                    members,
                    shape: *shape,
                }),
                _ => None,
            });
            if let Some(pair) = pair {
                let label = match &pair {
                    Connection::Crossing {
                        transfer,
                        buckling_restraint,
                        ..
                    } => format!(
                        "X形　伝達{}・座屈拘束{}",
                        if *transfer { "あり" } else { "なし" },
                        if *buckling_restraint {
                            "あり"
                        } else {
                            "なし"
                        }
                    ),
                    Connection::BracePair { shape, .. } => shape.label().to_string(),
                    _ => unreachable!(),
                };
                r.detail(
                    self.to,
                    Some(*a),
                    "ブレースの組",
                    "なし".into(),
                    label,
                    "一組で新設",
                );
                m.frame_connections.push(pair);
            }
        }
        Ok(())
    }
}

fn walls(
    m: &mut Model,
    ctx: &Ctx,
    cmd: &StoryTransfer,
    to: StoryId,
    r: &mut CopyStoryReport,
) -> Result<(), String> {
    let from = cmd.from;
    let regions = |story| {
        PlanIndex::build(m.wall_assignment_regions.regions.iter().filter_map(|reg| {
            let nodes = m.wall_assignment_region_nodes(reg.id)?;
            if nodes.len() != 4
                || nodes.iter().filter_map(|id| ctx.stories[id.index()]).max() != Some(story)
            {
                return None;
            }
            Some((ctx.key(m, story, &nodes)?, reg.id))
        }))
    };
    let src = regions(from);
    let dst = regions(to);
    let mut mapped = HashMap::new();
    let name = m.stories[to.index()].name.clone();
    for reg in m.wall_assignment_regions.regions.clone() {
        let Some(old) = reg.assignment.plate() else {
            continue;
        };
        if cmd.scope.as_ref().is_some_and(|s| !s.walls.contains(&old)) {
            continue;
        }
        let Some(nodes) = m.wall_assignment_region_nodes(reg.id) else {
            if cmd.scope.is_some() {
                hold(
                    r,
                    to,
                    "壁版",
                    format!("壁版 #{}", old.0),
                    "支持四辺の節点を特定できません",
                );
            }
            continue;
        };
        let Some(key) = ctx.key(m, from, &nodes) else {
            continue;
        };
        if src.get(&key) != Some(&reg.id) {
            if cmd.scope.is_some() {
                hold(
                    r,
                    to,
                    "壁版",
                    format!("壁版 #{}", old.0),
                    "四隅の節点・重複を確認してください",
                );
            }
            continue;
        }
        let label = format!("壁版 #{}", old.0);
        let Some(&target) = dst.get(&key) else {
            hold(r, to, "壁版", label, "対応する四辺の支持先なし・重複");
            continue;
        };
        if !m
            .wall_assignment_region(target)
            .unwrap()
            .assignment
            .is_unset()
        {
            r.detail(to, None, "壁版", label, "維持".into(), "割当済み・版なし");
            continue;
        }
        let dest = m.wall_assignment_region_nodes(target).unwrap();
        let start = |ns: &[NodeId]| {
            let mut ids = ns.to_vec();
            ids.sort_by(|a, b| m.nodes[a.index()].coord[2].total_cmp(&m.nodes[b.index()].coord[2]));
            ctx.coords.plan(ids[0])
        };
        if start(&nodes) != start(&dest) {
            hold(
                r,
                to,
                "壁版",
                label,
                "始端が異なるため開口・偏心の向きを確認してください",
            );
            continue;
        }
        let edge = |story, ns: &[NodeId], i: usize| ctx.key(m, story, &[ns[i], ns[(i + 1) % 4]]);
        let mut plate = m.wall_plates[old.index()].clone();
        if !plate.self_weight_shares.is_empty() {
            let mut shares = Vec::new();
            for i in 0..4 {
                let j = (0..4)
                    .find(|&j| edge(from, &nodes, j) == edge(to, &dest, i))
                    .ok_or("壁の支持辺が一致しません")?;
                shares.push(
                    *plate
                        .self_weight_shares
                        .get(j)
                        .ok_or("壁の自重負担率を確認してください")?,
                );
            }
            plate.self_weight_shares = shares;
        }
        let id = WallPlateId(m.wall_plates.len() as u32);
        plate.id = id;
        plate.section = plate
            .section
            .map(|s| section_for_story(m, &mut mapped, s, &name, Some(FrameSectionUse::Wall), r))
            .transpose()?;
        let openings = plate.openings.len();
        m.wall_plates.push(plate);
        m.wall_assignment_regions
            .get_mut(target)
            .unwrap()
            .assignment = PlateAssignment::Plate(id);
        if let Some(mut layout) = m.wall_layout(old).cloned() {
            layout.id = id;
            m.put_wall_layout(layout);
        }
        m.wall_diagram(&m.wall_plates[id.index()])?;
        r.walls_created += 1;
        r.detail(
            to,
            None,
            "壁版",
            label,
            format!("#{}・開口 {} 箇所", id.0, openings),
            "壁断面・スリット・偏心・自重支持・壁面荷重を継承",
        );
        if let Some(points) = m.wall_assignment_region_coords(target) {
            r.mark_new(points);
        }
    }
    Ok(())
}

pub(super) struct Supports {
    pub(super) pairs: HashMap<ElemId, (ElemId, bool)>,
}

impl Supports {
    pub(super) fn build(m: &Model, ctx: &Ctx, from: StoryId, to: StoryId) -> Self {
        let mut pairs = HashMap::new();
        for offset in 0..=1 {
            let (Some(i), Some(j)) = (
                from.index().checked_sub(offset),
                to.index().checked_sub(offset),
            ) else {
                continue;
            };
            let (src, dst) = (m.stories[i].id, m.stories[j].id);
            let targets = members_by_plan(m, ctx, dst);
            for (key, id) in members_by_plan(m, ctx, src).map {
                let Some(&other) = targets.get(&key) else {
                    continue;
                };
                let (a, b) = (&m.elements[id.index()], &m.elements[other.index()]);
                if a.kind != ElementKind::Beam
                    || b.kind != ElementKind::Beam
                    || key.len() != 2
                    || key[0] == key[1]
                {
                    continue;
                }
                let reverse =
                    ctx.point_key(m, src, a.nodes[0]) != ctx.point_key(m, dst, b.nodes[0]);
                pairs.insert(id, (other, reverse));
            }
        }
        Self { pairs }
    }
    pub(super) fn ends(
        &self,
        mut ends: SecondaryMemberEnds,
        distances: &mut Option<[sepika_core::model::PostDistance; 2]>,
    ) -> Option<SecondaryMemberEnds> {
        use sepika_core::model::SupportMemberId;
        let refs = match &mut ends {
            SecondaryMemberEnds::Supported(pair) => pair.as_mut_slice(),
            SecondaryMemberEnds::Cantilever { support, .. } => std::slice::from_mut(support),
            SecondaryMemberEnds::Detached(_) => return None,
        };
        for (side, anchor) in refs.iter_mut().enumerate() {
            let SupportMemberId::Primary(host) = anchor.support else {
                return None;
            };
            let &(dst, reverse) = self.pairs.get(&host)?;
            anchor.support = SupportMemberId::Primary(dst);
            if reverse {
                anchor.position = 1. - anchor.position;
                if let Some(pair) = distances {
                    pair[side].from_j = !pair[side].from_j;
                }
            }
        }
        Some(ends)
    }
}
