use super::*;
use sepika_core::model::{ElementKind, StoryLink, StoryLinkItem as Item};
use std::collections::BTreeMap;

fn compatible(m: &Model, ctx: &Ctx, link: StoryLink, from: StoryId, to: StoryId) -> bool {
    let a = &m.elements[link.source.index()];
    let b = &m.elements[link.target.index()];
    if !a.is_member_load_target() || a.kind != b.kind || b.nodes.len() != 2 {
        return false;
    }
    match link.item {
        Item::Section => true,
        Item::Rotations => {
            a.kind == ElementKind::Beam
                && a.local_axis == b.local_axis
                && m.post_restraints(a.id).is_none()
                && m.post_restraints(b.id).is_none()
        }
        Item::MemberLoads => {
            a.local_axis == b.local_axis
                && ctx.point_key(m, from, a.nodes[0]) == ctx.point_key(m, to, b.nodes[0])
        }
    }
}

pub(super) fn configure(
    m: &mut Model,
    ctx: &Ctx,
    cmd: &StoryTransfer,
    to: StoryId,
    r: &mut CopyStoryReport,
) -> Result<(), String> {
    let modes = cmd.modes;
    let mut index = None;
    for (item, mode) in [
        (Item::Section, modes.sections),
        (Item::Rotations, modes.ends),
        (Item::MemberLoads, modes.loads),
    ] {
        if !matches!(mode, CopyMode::Link | CopyMode::Independent) {
            continue;
        }
        let active = mode == CopyMode::Link;
        let mut ids = Vec::new();
        let src = members_by_plan(m, ctx, cmd.from);
        let dst = members_by_plan(m, ctx, to);
        let by_target = index.get_or_insert_with(|| {
            m.story_links
                .iter()
                .enumerate()
                .map(|(i, l)| ((l.target, l.item), i))
                .collect::<HashMap<_, _>>()
        });
        for e in &m.elements {
            if !cmd.includes(e.id)
                || !e.is_member_load_target()
                || m.input_member_story(e, &ctx.stories) != Some(cmd.from)
            {
                continue;
            }
            let Some(key) = ctx.key(m, cmd.from, &e.nodes) else {
                continue;
            };
            let Some(&target) = dst.get(&key).filter(|_| !src.is_ambiguous(&key)) else {
                r.detail(
                    to,
                    None,
                    item.label(),
                    format!("#{}", e.id.0),
                    "保留".into(),
                    "連動先なし・重複",
                )
                .notice = CopyNotice::Held;
                r.skipped += 1;
                continue;
            };
            let link = StoryLink {
                source: e.id,
                target,
                item,
                active,
            };
            if active && !compatible(m, ctx, link, cmd.from, to) {
                r.detail(
                    to,
                    Some(target),
                    item.label(),
                    format!("#{}", e.id.0),
                    "保留".into(),
                    "種別・端順・局所軸・間柱拘束を確認",
                )
                .notice = CopyNotice::Held;
                r.skipped += 1;
                continue;
            }
            let previous = if let Some(&i) = by_target.get(&(target, item)) {
                let old = m.story_links[i];
                if old.source != e.id && old.active {
                    return Err(format!(
                        "部材 #{} の{}は別の基準階と連動中です。先に解除してください",
                        target.0,
                        item.label()
                    ));
                }
                if old == link || !active && old.source != e.id {
                    continue;
                }
                m.story_links[i] = link;
                if old.active {
                    "連動中"
                } else {
                    "個別"
                }
            } else if active {
                by_target.insert((target, item), m.story_links.len());
                m.story_links.push(link);
                "未連動"
            } else {
                continue;
            };
            if active {
                ids.push(e.id);
            }
            r.links_changed += 1;
            r.detail(
                to,
                Some(target),
                item.label(),
                previous.into(),
                if active {
                    format!("基準 #{} と連動", e.id.0)
                } else {
                    "個別".into()
                },
                if active {
                    "元に揃えて継続"
                } else {
                    "現在値を保持"
                },
            );
        }
        if !ids.is_empty() {
            mirror(m, ctx, cmd.from, to, item, ids, r)?;
        }
    }
    Ok(())
}

fn mirror(
    m: &mut Model,
    ctx: &Ctx,
    from: StoryId,
    to: StoryId,
    item: Item,
    ids: Vec<ElemId>,
    r: &mut CopyStoryReport,
) -> Result<(), String> {
    let mut modes = CopyModes::default();
    match item {
        Item::Section => modes.sections = CopyMode::Mirror,
        Item::Rotations => modes.ends = CopyMode::Mirror,
        Item::MemberLoads => modes.loads = CopyMode::Mirror,
    }
    let op = StoryTransfer::new(from, vec![to], modes).only_members(ids);
    let before = (r.sections_rejected, r.loads_unfit, r.skipped);
    copy_values(m, ctx, &op, to, r);
    if let Some(reason) = &r.rejection {
        return Err(reason.clone());
    }
    if (r.sections_rejected, r.loads_unfit, r.skipped) != before {
        return Err(format!(
            "{} へ{}を連動できません。断面の用途・載荷位置・材端を確認してください。{}",
            m.stories[to.index()].name,
            item.label(),
            r.summary()
        ));
    }
    Ok(())
}

fn manual(m: &Model) -> HashMap<ElemId, Vec<(usize, &sepika_core::model::MemberLoad)>> {
    let mut by_member = HashMap::<_, Vec<_>>::new();
    for (i, case) in m.load_cases.iter().enumerate() {
        for load in case.member.iter().filter(|l| !l.source.is_auto()) {
            by_member.entry(load.elem).or_default().push((i, load));
        }
    }
    by_member
}

pub(super) fn propagate(
    before: &Model,
    m: &mut Model,
    r: &mut CopyStoryReport,
    id_changes: &[IdChange],
) -> Result<Option<Model>, String> {
    if before.story_links.is_empty() || m.story_links.is_empty() {
        return Ok(None);
    }
    let prior: HashSet<_> = before
        .story_links
        .iter()
        .filter(|l| l.active)
        .map(|l| (l.source, l.target, l.item))
        .collect();
    let ctx = Ctx::build(m);
    let mut plans = HashMap::new();
    let loads = (manual(before), manual(m));
    let remap = |old: Option<SectionId>| {
        let mut id = old?;
        for change in id_changes {
            match *change {
                IdChange::SectionInserted(index) if index <= id => id.0 += 1,
                IdChange::SectionRemoved(index) if index < id => id.0 -= 1,
                IdChange::SectionRemoved(index) if index == id => return None,
                _ => (),
            }
        }
        Some(id)
    };
    let changed = |id: ElemId, item: Item| match item {
        Item::Section => {
            remap(before.elements[id.index()].section) != m.elements[id.index()].section
                || before.member_end_sections(id).map(remap) != m.member_end_sections(id)
        }
        Item::Rotations => before.elastic_member(id).rotations != m.elastic_member(id).rotations,
        Item::MemberLoads => loads.0.get(&id) != loads.1.get(&id),
    };
    let mut disable = Vec::new();
    let mut updates = BTreeMap::<_, Vec<_>>::new();
    for (i, &link) in m.story_links.iter().enumerate().filter(|(_, l)| l.active) {
        let StoryLink {
            source,
            target,
            item,
            ..
        } = link;
        let (Some(a), Some(b)) = (
            m.elements.get(source.index()),
            m.elements.get(target.index()),
        ) else {
            return Err("連動部材がありません".into());
        };
        let (Some(from), Some(to)) = (
            m.input_member_story(a, &ctx.stories),
            m.input_member_story(b, &ctx.stories),
        ) else {
            disable.push(i);
            continue;
        };
        let key = ctx.key(m, from, &a.nodes);
        let unique = |plans: &mut HashMap<_, _>, story, id| {
            let plan = plans
                .entry(story)
                .or_insert_with(|| members_by_plan(m, &ctx, story));
            key.as_ref().and_then(|k| plan.get(k)) == Some(&id)
        };
        if from == to
            || !unique(&mut plans, from, source)
            || !unique(&mut plans, to, target)
            || !compatible(m, &ctx, link, from, to)
        {
            disable.push(i);
            continue;
        }
        if !prior.contains(&(source, target, item)) || m.elements.len() < before.elements.len() {
            continue;
        }
        if changed(target, item) {
            disable.push(i);
        } else if changed(source, item) {
            updates.entry((from, to, item)).or_default().push(source);
        }
    }
    if disable.is_empty() && updates.is_empty() {
        return Ok(None);
    }
    let original = m.clone();
    for i in disable {
        m.story_links[i].active = false;
        let l = m.story_links[i];
        r.links_changed += 1;
        if let Some(to) = m.input_member_story(&m.elements[l.target.index()], &ctx.stories) {
            r.detail(
                to,
                Some(l.target),
                l.item.label(),
                "連動".into(),
                "個別".into(),
                "個別変更・位置関係の変更",
            );
        }
    }
    for ((from, to, item), ids) in updates {
        mirror(m, &ctx, from, to, item, ids, r)?;
    }
    Ok(Some(original))
}

pub(crate) fn follow_story_links(
    before: &Model,
    m: &mut Model,
    inverse: Box<dyn EditCommand>,
) -> Result<Box<dyn EditCommand>, String> {
    if !before.story_links.iter().any(|l| l.active) {
        return Ok(inverse);
    }
    let mut report = CopyStoryReport::default();
    let Some(original) = propagate(before, m, &mut report, &inverse.inverse_id_changes())? else {
        return Ok(inverse);
    };
    if !report.changed() {
        return Ok(inverse);
    }
    let changes = (original.sections.len()..m.sections.len())
        .map(|i| IdChange::SectionInserted(SectionId(i as u32)))
        .collect();
    let restore = RestoreModel { old: original };
    Ok(Box::new(CompositeCommand {
        label: inverse.label().into(),
        children: vec![with_id_changes(Box::new(restore), changes), inverse],
    }))
}
