//! 既存の割当を保ったまま、指定した入力項目を対応する部材・断面へ反映する。
use super::*;
use sepika_core::model::{RigidZone, SectionMaterialRole, ZoneSource};
use sepika_core::section_shape::SectionShape;

fn end_label(ends: [sepika_core::model::EndCondition; 2]) -> String {
    use sepika_core::model::EndCondition;
    ends.map(|end| match end {
        EndCondition::Fixed => "剛接".to_string(),
        EndCondition::Pinned => "ピン".to_string(),
        EndCondition::SemiRigid { k_theta } => format!("ばね {k_theta} N·mm/rad"),
    })
    .join("・")
}
fn zone_label(zone: RigidZone) -> String {
    let sources = zone.sources();
    let lengths = [[zone.length_i, zone.length_j], zone.local_z_lengths_mm()];
    [0, 1]
        .map(|axis| {
            let values = [0, 1].map(|i| match sources[axis][i] {
                ZoneSource::Manual => format!("{} mm", lengths[axis][i]),
                ZoneSource::Auto => "自動".into(),
                ZoneSource::RequiresManual => "要指定".into(),
            });
            format!("{} {}", ["y", "z"][axis], values.join("/"))
        })
        .join("・")
}
use std::collections::BTreeMap;

#[derive(Clone, Default)]
pub enum SharedSection {
    #[default]
    Hold,
    All,
    Separate(String),
}

#[derive(Clone, Default)]
pub struct StoryAttributes {
    pub dimensions: CopyMode,
    pub reinforcement: CopyMode,
    pub materials: CopyMode,
    pub conditions: CopyMode,
    pub zones: CopyMode,
    pub shared: SharedSection,
}

fn replace(mode: CopyMode, has_source: bool, has_target: bool) -> bool {
    match mode {
        CopyMode::Empty => has_source && !has_target,
        CopyMode::Update => has_source,
        CopyMode::Mirror => true,
        _ => false,
    }
}

fn zones(src: RigidZone, mut dst: RigidZone, mode: CopyMode, reverse: bool) -> RigidZone {
    let mut sources = dst.sources();
    let mut values = [[dst.length_i, dst.length_j], dst.local_z_lengths_mm()];
    let lengths = [[src.length_i, src.length_j], src.local_z_lengths_mm()];
    for axis in 0..2 {
        for side in 0..2 {
            let i = side ^ usize::from(reverse);
            let s = src.sources()[axis][i];
            if replace(
                mode,
                s == ZoneSource::Manual,
                sources[axis][side] == ZoneSource::Manual,
            ) {
                sources[axis][side] = if s == ZoneSource::Manual {
                    s
                } else {
                    ZoneSource::Auto
                };
                values[axis][side] = if s == ZoneSource::Manual {
                    lengths[axis][i]
                } else {
                    0.
                };
            }
        }
    }
    dst.set_sources(sources);
    [dst.length_i, dst.length_j] = values[0];
    dst.local_z_mm = (values[0] != values[1]).then_some(values[1]);
    dst
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum Use {
    Member(ElemId, Option<usize>),
    Secondary(SecondarySlot),
    Slab(SlabId),
    Wall(WallPlateId),
}
impl Use {
    fn member(self) -> Option<ElemId> {
        match self {
            Self::Member(id, _) => Some(id),
            _ => None,
        }
    }
    fn assign(self, m: &mut Model, id: SectionId) {
        match self {
            Self::Member(e, None) => m.elements[e.index()].section = Some(id),
            Self::Member(e, Some(i)) => {
                let mut ends = m.member_end_sections(e);
                ends[i] = Some(id);
                m.set_member_end_sections(e, ends);
            }
            Self::Secondary(slot) => secondary_at_mut(m, slot).unwrap().section = Some(id),
            Self::Slab(s) => m.slabs[s.index()].plate.section = Some(id),
            Self::Wall(w) => m.wall_plates[w.index()].section = Some(id),
        }
    }
    fn label(self, m: &Model) -> String {
        match self {
            Self::Member(id, end) => format!(
                "#{}{}",
                id.0,
                match end {
                    Some(0) => " i端",
                    Some(_) => " j端",
                    None => "",
                }
            ),
            Self::Secondary(slot) => format!("二次部材 #{}", secondary_at(m, slot).unwrap().id.0),
            Self::Slab(s) => format!("床板 #{}", s.0),
            Self::Wall(w) => format!("壁版 #{}", w.0),
        }
    }
}

fn uses(m: &Model) -> HashMap<SectionId, Vec<Use>> {
    let mut out = HashMap::<_, Vec<_>>::new();
    let mut add = |id: Option<SectionId>, u| {
        if let Some(id) = id {
            out.entry(id).or_default().push(u)
        }
    };
    for e in &m.elements {
        add(e.section, Use::Member(e.id, None));
        for (i, end) in m.member_end_sections(e.id).into_iter().enumerate() {
            add(end, Use::Member(e.id, Some(i)));
        }
    }
    for slot in all_secondary_slots(m) {
        add(secondary_at(m, slot).unwrap().section, Use::Secondary(slot));
    }
    for s in &m.slabs {
        add(s.section(), Use::Slab(s.id));
    }
    for w in &m.wall_plates {
        add(w.section, Use::Wall(w.id));
    }
    out
}

pub(super) fn copy(
    m: &mut Model,
    ctx: &Ctx,
    cmd: &StoryTransfer,
    to: StoryId,
    r: &mut CopyStoryReport,
) -> Result<(), String> {
    let a = &cmd.attributes;
    let sections = [a.dimensions, a.reinforcement, a.materials]
        .iter()
        .any(|v| v.once());
    if !sections && !a.conditions.once() && !a.zones.once() {
        return Ok(());
    }
    let src = members_by_plan(m, ctx, cmd.from);
    let dst = members_by_plan(m, ctx, to);
    let mut changes = BTreeMap::<SectionId, (SectionId, Vec<Use>)>::new();
    let mut register = |source: Option<SectionId>,
                        target: Option<SectionId>,
                        usage: Use|
     -> Result<(), String> {
        if let (Some(x), Some(y)) = (source, target) {
            if x == y {
                return Ok(());
            }
            let (old, list) = changes.entry(y).or_insert((x, Vec::new()));
            if *old != x {
                return Err("共有断面に異なる複製元の指定があります。対象を分けてください".into());
            }
            list.push(usage);
        }
        Ok(())
    };
    for index in 0..m.elements.len() {
        let e = &m.elements[index];
        if !cmd.includes(e.id)
            || !e.is_member_load_target()
            || m.input_member_story(e, &ctx.stories) != Some(cmd.from)
        {
            continue;
        }
        let Some(key) = ctx.key(m, cmd.from, &e.nodes) else {
            continue;
        };
        let Some(&id) = dst.get(&key).filter(|_| src.get(&key) == Some(&e.id)) else {
            r.skipped += 1;
            r.detail(
                to,
                None,
                "個別反映",
                format!("#{}", e.id.0),
                "保留".into(),
                "対応先なし・重複",
            )
            .notice = CopyNotice::Held;
            continue;
        };
        let target = &m.elements[id.index()];
        if e.kind != target.kind
            || key.len() != 2
            || key[0] == key[1]
            || e.local_axis != target.local_axis
        {
            r.skipped += 1;
            r.detail(
                to,
                Some(id),
                "個別反映",
                format!("#{}", e.id.0),
                "保留".into(),
                "部材種別・局所軸が不一致",
            )
            .notice = CopyNotice::Held;
            continue;
        }
        let reverse =
            ctx.point_key(m, cmd.from, e.nodes[0]) != ctx.point_key(m, to, target.nodes[0]);
        if sections {
            register(e.section, target.section, Use::Member(id, None))?;
            let mut ends = m.member_end_sections(e.id);
            if reverse {
                ends.reverse();
            }
            for (i, end) in m.member_end_sections(id).into_iter().enumerate() {
                register(ends[i], end, Use::Member(id, Some(i)))?;
            }
        }
        if m.post_restraints(e.id).is_some() || m.post_restraints(id).is_some() {
            continue;
        }
        let source_zone = e.rigid_zone;
        let mut conditions = e.end_cond;
        if reverse {
            conditions.reverse();
        }
        if replace(a.conditions, true, true) && conditions != target.end_cond {
            r.detail(
                to,
                Some(id),
                "基本材端",
                end_label(target.end_cond),
                end_label(conditions),
                "実端に対応",
            );
            m.elements[id.index()].end_cond = conditions;
            r.attributes_changed += 1;
        }
        let target = &m.elements[id.index()];
        if a.zones.once() {
            let z = zones(source_zone, target.rigid_zone, a.zones, reverse);
            if z != target.rigid_zone {
                z.validate_bending_arms(m.member_length(target), id)?;
                r.detail(
                    to,
                    Some(id),
                    "剛域",
                    zone_label(target.rigid_zone),
                    zone_label(z),
                    "自動値は複製先で再計算",
                );
                m.elements[id.index()].rigid_zone = z;
                r.attributes_changed += 1;
            }
        }
    }
    if !sections {
        return Ok(());
    }
    let targets = secondary_by_plan(m, ctx, to);
    for (key, slot) in secondary_by_plan(m, ctx, cmd.from).map {
        let source = secondary_at(m, slot).unwrap();
        if !cmd.includes_secondary(source.id) {
            continue;
        }
        if let Some(&dest) = targets.get(&key) {
            register(
                source.section,
                secondary_at(m, dest).unwrap().section,
                Use::Secondary(dest),
            )?;
        }
    }
    let targets = slabs_by_plan(m, ctx, to);
    for (key, id) in slabs_by_plan(m, ctx, cmd.from).map {
        if !cmd.includes_slab(m, id) {
            continue;
        }
        if let Some(&dest) = targets.get(&key) {
            if a.reinforcement.once() {
                regions::reinforcement(m, id, dest, a.reinforcement, to, r)?;
            }
            register(
                m.slabs[id.index()].section(),
                m.slabs[dest.index()].section(),
                Use::Slab(dest),
            )?;
        }
    }
    let wall_index = |story| {
        PlanIndex::build(m.wall_plates.iter().filter_map(|w| {
            let nodes = w.boundary_nodes(m)?;
            (nodes.iter().filter_map(|n| ctx.stories[n.index()]).max() == Some(story))
                .then_some((ctx.key(m, story, &nodes)?, w.id))
        }))
    };
    let targets = wall_index(to);
    for (key, id) in wall_index(cmd.from).map {
        if cmd.scope.as_ref().is_some_and(|s| !s.walls.contains(&id)) {
            continue;
        }
        if let Some(&dest) = targets.get(&key) {
            register(
                m.wall_plates[id.index()].section,
                m.wall_plates[dest.index()].section,
                Use::Wall(dest),
            )?;
        }
    }
    apply_sections(m, changes, a, to, r)
}

fn apply_sections(
    m: &mut Model,
    changes: BTreeMap<SectionId, (SectionId, Vec<Use>)>,
    a: &StoryAttributes,
    to: StoryId,
    r: &mut CopyStoryReport,
) -> Result<(), String> {
    let users = uses(m);
    for (target, (source, selected)) in changes {
        let all = &users[&target];
        let mut id = target;
        let old = m.sections[id.index()].clone();
        let src = m.sections[source.index()].clone();
        if src.frame_use != old.frame_use {
            return Err(format!(
                "{} と {} の断面用途が異なります",
                src.name, old.name
            ));
        }
        let links = |m: &Model, id| {
            SectionMaterialRole::ALL.map(|role| m.material_plan.link(id, role).map(|l| l.category))
        };
        let before_links = links(m, target);
        let before_label = description(m, &old);
        let shape = shape_for(&old, &src, a)?;
        let materials_changed = SectionMaterialRole::ALL.iter().any(|role| {
            let current = role.assigned(&old);
            let value = role.assigned(&src);
            if !replace(a.materials, value.is_some(), current.is_some()) {
                return false;
            }
            let from = m.material_plan.link(source, *role);
            let dest = m.material_plan.link(target, *role);
            from.map(|l| l.category) != dest.map(|l| l.category)
                || (from.is_none() && current != value)
        });
        if shape == old.shape && !materials_changed {
            continue;
        }
        let affected = all
            .iter()
            .map(|u| u.label(m))
            .collect::<Vec<_>>()
            .join("・");
        let elem = selected[0].member();
        let extra = m.edge_slabs.iter().any(|s| s.section == id)
            || m.floor_load_sets.values().any(|s| s.section == Some(id));
        if all.len() != selected.len() || extra {
            let reason = format!(
                "{} の使用箇所 {}{}",
                old.display_name(),
                affected,
                if extra {
                    "・張出し床板または床荷重の組合せ"
                } else {
                    ""
                }
            );
            match &a.shared {
                SharedSection::Hold => {
                    r.detail(
                        to,
                        elem,
                        "共有断面",
                        old.display_name(),
                        "保留".into(),
                        &reason,
                    )
                    .notice = CopyNotice::Held;
                    r.skipped += 1;
                    continue;
                }
                SharedSection::All => {
                    r.detail(
                        to,
                        elem,
                        "共有断面",
                        old.display_name(),
                        "全体変更".into(),
                        &reason,
                    );
                }
                SharedSection::Separate(symbol) => {
                    if symbol.trim().is_empty()
                        || m.sections
                            .iter()
                            .any(|s| s.name == *symbol && s.floor == old.floor)
                    {
                        return Err("別符号には同じ階で未使用の符号を入力してください".into());
                    }
                    id = SectionId(m.sections.len() as u32);
                    let new = Section {
                        id,
                        name: symbol.clone(),
                        ..old.clone()
                    };
                    m.material_plan.copy_links(target, id);
                    m.sections.push(new);
                    for u in &selected {
                        u.assign(m, id);
                    }
                    let profiles: Vec<_> = m
                        .girder_profiles
                        .iter()
                        .filter(|p| p.story == to && p.symbol == old.name)
                        .cloned()
                        .map(|mut p| {
                            p.symbol = symbol.clone();
                            p
                        })
                        .collect();
                    m.girder_profiles.extend(profiles);
                    r.sections_created += 1;
                    r.sections_assigned += selected.len();
                    r.detail(
                        to,
                        elem,
                        "共有断面",
                        old.display_name(),
                        symbol.clone(),
                        &reason,
                    );
                }
            }
        }
        modify(m, id, &src, a, shape)?;
        let dest = &m.sections[id.index()];
        if old != *dest || before_links != links(m, id) {
            r.attributes_changed += 1;
            r.detail(
                to,
                elem,
                &dest.display_name(),
                before_label,
                description(m, dest),
                "断面の個別反映",
            );
        }
    }
    m.material_plan.validate(m)?;
    m.validate_girder_runs()?;
    Ok(())
}

fn description(m: &Model, sec: &Section) -> String {
    let mut fields = vec![sec.shape.as_ref().map_or_else(
        || format!("{}×{} mm", sec.width, sec.depth),
        SectionShape::dimension_label,
    )];
    if let Some((main, shear)) = sec.shape.as_ref().and_then(SectionShape::rebar_sizes) {
        fields.push(format!("配筋 {main}/{shear}"));
    }
    if let Some(beam) = sec.shape.as_ref().and_then(SectionShape::beam_rebar) {
        fields.push(format!(
            "上 {:?}・下 {:?}・補強筋 {}本 @{} mm",
            beam.top, beam.bottom, beam.stirrup.legs, beam.stirrup.pitch
        ));
    }
    for role in SectionMaterialRole::ALL {
        if let Some(id) = role.assigned(sec) {
            let method = if m.material_plan.link(sec.id, role).is_some() {
                "標準"
            } else {
                "個別"
            };
            if let Some(v) = m.materials.get(id.index()) {
                fields.push(format!("{} {}（{}）", role.label(), v.name, method));
            }
        }
    }
    fields.join("・")
}

fn shape_for(
    old: &Section,
    source: &Section,
    a: &StoryAttributes,
) -> Result<Option<SectionShape>, String> {
    let mut shape = old.shape.clone();
    let dimensions = replace(a.dimensions, source.shape.is_some(), shape.is_some());
    let bars = replace(a.reinforcement, true, shape.is_some());
    if dimensions || bars {
        if let Some(src) = source.shape.as_ref() {
            let mut next = if dimensions {
                src.clone()
            } else {
                shape.clone().ok_or("先に断面寸法を指定してください")?
            };
            if dimensions != bars
                && !(src.is_steel() && shape.as_ref().is_none_or(SectionShape::is_steel))
            {
                let other = if bars {
                    src
                } else {
                    shape
                        .as_ref()
                        .ok_or("新規断面は断面割当で複製してください")?
                };
                match (&mut next, other) {
                    (
                        SectionShape::RcBeamRect { rebar: a, .. },
                        SectionShape::RcBeamRect { rebar: b, .. },
                    ) => *a = b.clone(),
                    (
                        SectionShape::RcColumnRect { rebar: a, .. },
                        SectionShape::RcColumnRect { rebar: b, .. },
                    ) => *a = b.clone(),
                    (
                        SectionShape::RcColumnCircle { rebar: a, .. },
                        SectionShape::RcColumnCircle { rebar: b, .. },
                    ) => *a = b.clone(),
                    (
                        SectionShape::RcWall { bars: a, .. },
                        SectionShape::RcWall { bars: b, .. },
                    ) => *a = *b,
                    (x, y) if std::mem::discriminant(x) == std::mem::discriminant(y) => {}
                    _ => return Err("異なる断面形式では配筋と寸法を分けて反映できません".into()),
                }
            }
            shape = Some(next);
        }
    }
    Ok(shape)
}

fn modify(
    m: &mut Model,
    id: SectionId,
    source: &Section,
    a: &StoryAttributes,
    shape: Option<SectionShape>,
) -> Result<(), String> {
    let old = &m.sections[id.index()];
    let frame_use = old.frame_use;
    if let Some(new_shape) = shape.filter(|s| Some(s) != old.shape.as_ref()) {
        let inverse = crate::EditSectionShape {
            section: id,
            new_shape,
            frame_use,
        }
        .apply(m);
        if let Some(reason) = inverse.rejection() {
            return Err(reason.to_string());
        }
        if inverse.is_noop() {
            return Err("断面形状を変更できません".into());
        }
    }
    let dest = &mut m.sections[id.index()];
    for role in SectionMaterialRole::ALL {
        let value = role.assigned(source);
        if replace(a.materials, value.is_some(), role.assigned(dest).is_some()) {
            m.material_plan
                .links
                .retain(|l| l.section != id || l.role != role);
            if let Some(mut link) = m.material_plan.link(source.id, role) {
                link.section = id;
                m.material_plan.links.push(link);
            }
            *role.slot(dest) = value;
        }
    }
    m.material_plan.refresh(dest)?;
    for role in SectionMaterialRole::ALL {
        if let Some(mid) = role.assigned(dest) {
            let mat = m
                .materials
                .get(mid.index())
                .ok_or("参照先の材料がありません")?;
            if !role.accepts(dest, mat.category) {
                return Err(format!(
                    "{} に {} を指定できません",
                    dest.display_name(),
                    mat.name
                ));
            }
        }
    }
    let section = &m.sections[id.index()];
    crate::section_material::validate_material_change(m, section)
}
