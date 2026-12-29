use crate::{secondary::*, EditCommand, Noop, RejectedEdit};
use sepika_core::{geom::polygon, ids::*, model::*};
use std::collections::HashSet;

mod inheritance;

type BeamId = SecondaryMemberId;

pub enum EditBeamLayout {
    Place {
        regions: Vec<FloorPlateAssignmentRegionId>,
        divisions: usize,
        direction: BeamDirection,
        section: Option<SectionId>,
    },
    Resize {
        member: BeamId,
        divisions: usize,
        direction: BeamDirection,
        section: Option<SectionId>,
    },
    Release {
        member: BeamId,
        all: bool,
        shift_mm: f64,
    },
}

pub(crate) fn release(m: &mut Model, id: BeamId, all: bool) {
    m.beam_layouts.retain_mut(|g| {
        if let Some(slot) = g.slots.iter_mut().find(|s| **s == Some(id)) {
            *slot = None;
            return !all && g.slots.iter().any(Option::is_some);
        }
        true
    });
}

struct FloorState {
    floors: Vec<FloorRegion>,
    free: Vec<SecondaryMember>,
    next: u32,
    layouts: Vec<BeamLayout>,
    regions: FloorPlateAssignmentRegions,
    slabs: Vec<Slab>,
}
impl FloorState {
    fn take(m: &mut Model) -> Self {
        Self {
            floors: std::mem::take(&mut m.floor_regions),
            free: std::mem::take(&mut m.unassigned_beams),
            next: m.next_secondary_member_id,
            layouts: std::mem::take(&mut m.beam_layouts),
            regions: std::mem::take(&mut m.floor_assignment_regions),
            slabs: std::mem::take(&mut m.slabs),
        }
    }
    fn replace(&self, m: &mut Model) -> Box<dyn EditCommand> {
        let old = Self::take(m);
        m.floor_regions = self.floors.clone();
        m.unassigned_beams = self.free.clone();
        m.next_secondary_member_id = self.next;
        m.beam_layouts = self.layouts.clone();
        m.floor_assignment_regions = self.regions.clone();
        m.slabs = self.slabs.clone();
        Box::new(old)
    }
}

impl EditCommand for FloorState {
    fn apply(&self, m: &mut Model) -> Box<dyn EditCommand> {
        self.replace(m)
    }
    fn label(&self) -> &str {
        "小梁と床板の復元"
    }
}

impl EditCommand for EditBeamLayout {
    fn apply(&self, m: &mut Model) -> Box<dyn EditCommand> {
        let mut next = m.clone();
        if let Err(reason) = self.update(m, &mut next) {
            return Box::new(RejectedEdit(reason));
        }
        if next.beam_layouts == m.beam_layouts
            && next.floor_regions == m.floor_regions
            && next.unassigned_beams == m.unassigned_beams
        {
            return Box::new(Noop);
        }
        FloorState::take(&mut next).replace(m)
    }
    fn affects_calculation(&self, _: &Model) -> bool {
        !matches!(self,Self::Release{shift_mm,..} if *shift_mm==0.)
    }
    fn label(&self) -> &str {
        "小梁の等分配置"
    }
}

fn line(
    boundary: &[SupportBoundary],
    m: &Model,
    dir: BeamDirection,
    fraction: f64,
    shift_mm: f64,
) -> Result<SecondaryMemberEnds, String> {
    use BeamDirection::*;
    let segments = m
        .support_boundary_segments(boundary)
        .ok_or("配置範囲の支持先を解決できません")?;
    let [x, y] = match dir {
        X => [1., 0.],
        Y => [0., 1.],
        Angle(deg) => [deg.to_radians().cos(), deg.to_radians().sin()],
        Free(v) => v,
        Parallel(s) | Perpendicular(s) => {
            let (a, b) = m.support_member_axis(s).ok_or("方向の基準材がありません")?;
            let [dx, dy] = [b[0] - a[0], b[1] - a[1]];
            if matches!(dir, Parallel(_)) {
                [dx, dy]
            } else {
                [-dy, dx]
            }
        }
    };
    let len = x.hypot(y);
    if !len.is_finite() || len < 1e-9 || !shift_mm.is_finite() || segments.len() < 3 {
        return Err("方向・移動量・配置範囲を確認してください".into());
    }
    let sign = if y.abs() > x.abs() {
        -y.signum()
    } else {
        x.signum()
    };
    let project = |p: [f64; 3]| sign * (x * p[1] - y * p[0]) / len;
    let mut lo = f64::INFINITY;
    let mut hi = f64::NEG_INFINITY;
    for (i, (a, b)) in segments.iter().enumerate() {
        if sepika_core::geom::vec3::dist(*b, segments[(i + 1) % segments.len()].0)
            > sepika_core::geom::MEMBER_AXIS_TOL_MM
        {
            return Err("配置範囲が閉じていません。支持位置を確認してください".into());
        }
        lo = lo.min(project(*a));
        hi = hi.max(project(*a));
    }
    let value = lo + (hi - lo) * fraction + shift_mm;
    let mut hits = vec![];
    for (edge, (a, b)) in boundary.iter().zip(segments) {
        let (u, v) = (project(a), project(b));
        if (value - u).abs() < 1e-6 {
            return Err(
                "等分点が境界の頂点に重なります。方向または等分数を変更してください".into(),
            );
        }
        if value > u.min(v) && value < u.max(v) {
            let (i, j) = m
                .support_member_axis(edge.support)
                .ok_or("支持先がありません")?;
            let position = (value - project(i)) / (project(j) - project(i));
            hits.push(SecondaryMemberAnchor {
                support: edge.support,
                position,
            });
        }
    }
    let [a, b] = hits[..] else {
        return Err("両端の支持先を一組に特定できません".into());
    };
    Ok(SecondaryMemberEnds::Supported([a, b]))
}

fn checked(m: &Model, parent: SecondaryParent, sm: &SecondaryMember) -> Result<(), String> {
    if !secondary_ends_ok(m, sm) || !support_ends_in_parent(m, parent, &sm.ends) {
        return Err(format!(
            "小梁 B{} の支持先または配置範囲が不正です",
            sm.id.0
        ));
    }
    if let Some(e) = duplicate_boundary_error(m, sm) {
        return Err(e.0);
    }
    if let Some(e) = crate::refs::rc_secondary_section_error(m, sm.kind, sm.section) {
        return Err(e);
    }
    Ok(())
}

fn protect(m: &Model, id: BeamId, delete: bool) -> Result<(), String> {
    let s = SupportMemberId::Secondary(id);
    if m.beams()
        .chain(m.posts())
        .any(|b| b.ends.anchors().iter().any(|a| a.support == s))
        || m.beam_layouts.iter().any(|g| g.supports().any(|x| x == s))
    {
        return Err(format!(
            "B{} に依存する取付材または配置規則を先に解除してください",
            id.0
        ));
    }
    if delete
        && (m.secondary_line_weights.iter().any(|w| w.member == id)
            || m.weight_settings
                .assignments
                .iter()
                .any(|w| w.scope.target() == Some(s)))
    {
        return Err(format!("B{} の付加重量を先に解除してください", id.0));
    }
    Ok(())
}

impl EditBeamLayout {
    /// 指定階で、元の領域の重心を平面内に含む一意な床板割当領域を返す。
    pub fn corresponding_region(
        m: &Model,
        source: FloorPlateAssignmentRegionId,
        story: StoryId,
    ) -> Option<FloorPlateAssignmentRegionId> {
        let coords = m.floor_assignment_region_coords(source)?;
        let xy = |p: &[[f64; 3]]| p.iter().map(|p| [p[0], p[1]]).collect::<Vec<_>>();
        let source = xy(&coords);
        let center = polygon::centroid(&source);
        if !polygon::contains_excluding_boundary(&source, center) {
            return None;
        }
        let spans = m.story_spans();
        let mut matches = m.floor_assignment_regions.regions.iter().filter_map(|r| {
            let p = m.floor_assignment_region_coords(r.id)?;
            (p.iter().all(|pt| m.story_at(&spans, pt[2]) == Some(story))
                && polygon::contains_excluding_boundary(&xy(&p), center))
            .then_some(r.id)
        });
        let id = matches.next()?;
        matches.next().is_none().then_some(id)
    }

    fn update(&self, original: &Model, m: &mut Model) -> Result<(), String> {
        let mut changed = HashSet::new();
        let group = |id: BeamId| {
            original
                .beam_layouts
                .iter()
                .find(|g| g.slots.contains(&Some(id)))
                .cloned()
                .ok_or("小梁の等分グループがありません")
        };
        match self {
            Self::Release {
                member,
                all,
                shift_mm,
            } => {
                let g = group(*member)?;
                release(m, *member, *all);
                if *shift_mm == 0. {
                    return Ok(());
                }
                protect(m, *member, false)?;
                let slot = g.slots.iter().position(|v| *v == Some(*member)).unwrap();
                let ends = line(
                    &g.boundary,
                    m,
                    g.direction,
                    (slot + 1) as f64 / (g.slots.len() + 1) as f64,
                    *shift_mm,
                )?;
                let parent = secondary_parent_of(m, *member);
                let sm = find_secondary_mut(m, *member).ok_or("小梁がありません")?;
                sm.ends = ends;
                checked(m, parent, m.secondary_member(*member).unwrap())?;
                changed.insert(*member);
            }
            Self::Place {
                regions,
                divisions,
                direction,
                section,
            } => {
                for &id in regions {
                    let boundary = original
                        .floor_assignment_region(id)
                        .ok_or("床板割当領域がありません")?
                        .boundary
                        .clone();
                    let g = BeamLayout {
                        boundary,
                        direction: *direction,
                        slots: vec![],
                    };
                    arrange(m, g, *divisions, *section, &mut changed)
                        .map_err(|e| format!("床板割当領域 {}　{e}", id.0))?;
                }
            }
            Self::Resize {
                member,
                divisions,
                direction,
                section,
            } => {
                let mut g = group(*member)?;
                release(m, *member, true);
                g.direction = *direction;
                arrange(m, g, *divisions, *section, &mut changed)?;
            }
        }
        if let Some(hit) = m.same_kind_support_overlaps().iter().find(|h| {
            [h.first, h.second]
                .iter()
                .any(|s| matches!(s,SupportMemberId::Secondary(id) if changed.contains(id)))
        }) {
            let [x, y, z] = hit.midpoint;
            return Err(format!(
                "小梁の重複　{:?}・{:?}　({x:.1}, {y:.1}, {z:.1}) mm",
                hit.first, hit.second
            ));
        }
        inheritance::rebuild(original, m, &changed)
    }
}

fn arrange(
    m: &mut Model,
    mut layout: BeamLayout,
    n: usize,
    section: Option<SectionId>,
    changed: &mut HashSet<BeamId>,
) -> Result<(), String> {
    if !(2..=12).contains(&n) {
        return Err("等分数は2〜12で指定してください".into());
    }
    let old: Vec<_> = layout.slots.iter().flatten().copied().collect();
    if layout
        .supports()
        .any(|s| matches!(s,SupportMemberId::Secondary(id) if old.contains(&id)))
    {
        return Err("同じグループの小梁を方向の基準材にできません".into());
    }
    let mut slots = vec![];
    for (i, &id) in old.iter().enumerate() {
        protect(m, id, i >= n - 1)?;
        if i >= n - 1 {
            for f in &mut m.floor_regions {
                f.secondary_beams.retain(|b| b.id != id)
            }
            m.unassigned_beams.retain(|b| b.id != id);
        }
    }
    for k in 1..n {
        let ends = line(
            &layout.boundary,
            m,
            layout.direction,
            k as f64 / n as f64,
            0.,
        )?;
        let [a, b] = ends.anchors() else {
            unreachable!()
        };
        let mid = sepika_core::geom::vec3::lerp(
            m.anchor_point(*a).ok_or("始端の支持が不正です")?,
            m.anchor_point(*b).ok_or("終端の支持が不正です")?,
            0.5,
        );
        let parent = m
            .floor_regions
            .iter()
            .map(|r| SecondaryParent::Floor(r.id))
            .find(|p| p.contains_point(m, mid))
            .unwrap_or(SecondaryParent::Unassigned);
        let id = if let Some(&id) = old.get(k - 1) {
            let sm = find_secondary_mut(m, id).ok_or("配置済み小梁がありません")?;
            sm.ends = ends;
            id
        } else {
            let id = m.alloc_secondary_member_id();
            let sm = SecondaryMember {
                id,
                section,
                ends,
                ..Default::default()
            };
            if let SecondaryParent::Floor(f) = parent {
                m.floor_regions[f.index()].secondary_beams.push(sm)
            } else {
                m.unassigned_beams.push(sm)
            }
            id
        };
        checked(
            m,
            parent,
            m.secondary_member(id).ok_or("小梁を配置できません")?,
        )?;
        changed.insert(id);
        slots.push(Some(id));
    }
    layout.slots = slots;
    m.beam_layouts.push(layout);
    Ok(())
}
