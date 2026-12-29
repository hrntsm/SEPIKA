use super::{destination, Point};
use crate::{
    grid_member::{beam_command, SnapPoint},
    EditCommand,
};
use sepika_core::{
    frame_gen::{generate_frame, space_grid, FrameSpec, GridLine, GRID_TOL_MM},
    ids::StoryId,
    model::{AxisGroup, FrameSectionUse},
};
use sepika_core::{
    ids::{NodeId, SectionId},
    model::{ElementKind, Model},
};
use std::collections::{BTreeMap, BTreeSet};

#[derive(Clone, Copy, PartialEq)]
pub enum PlacementDirection {
    Columns,
    X,
    Y,
    Both,
}

pub(super) fn range(
    m: &mut Model,
    [a, b]: [Point; 2],
    direction: PlacementDirection,
    section: Option<SectionId>,
) -> Result<(), String> {
    use PlacementDirection::*;
    let grid = space_grid(m);
    let between = |lines: &[GridLine], k: usize| -> Result<Vec<f64>, String> {
        let index = |v: f64| {
            lines
                .iter()
                .position(|l| (l.coord - v).abs() < 1e-6)
                .ok_or("範囲の端は通り芯の交点を選択してください")
        };
        let (i, j) = (index(a[k])?, index(b[k])?);
        Ok(lines[i.min(j)..=i.max(j)].iter().map(|l| l.coord).collect())
    };
    let xs = between(&grid.x_lines, 0)?;
    let ys = between(&grid.y_lines, 1)?;
    let level = |z: f64| {
        m.stories
            .iter()
            .position(|st| st.sl_mm().is_some_and(|v| (v - z).abs() < 1e-6))
            .ok_or("階のSLにある端点を指定してください")
    };
    let (lo, hi) = (level(a[2])?, level(b[2])?);
    let mut spans = Vec::new();
    for k in lo.min(hi)..=lo.max(hi) {
        let story = &m.stories[k];
        let z = story
            .sl_mm()
            .ok_or_else(|| format!("{} のSLが未設定です", story.name))?;
        if let Some(sec) = section.and_then(|id| m.section(id)) {
            let usage = if direction == Columns {
                FrameSectionUse::Column
            } else {
                FrameSectionUse::Girder
            };
            if sec.frame_use.is_some_and(|u| u != usage) {
                return Err(format!("{} の断面を選んでください", usage.label()));
            }
            if let Some(floor) = &sec.floor {
                if &story.name != floor {
                    return Err(format!(
                        "{} 専用の断面は {} に配置できません",
                        floor, story.name
                    ));
                }
            }
        }
        if direction == Columns {
            let below = k
                .checked_sub(1)
                .and_then(|n| m.stories[n].sl_mm())
                .ok_or("柱は下階のSLがある上端階を指定してください")?;
            for &x in &xs {
                for &y in &ys {
                    spans.push([[x, y, below], [x, y, z]])
                }
            }
        }
        if matches!(direction, X | Both) {
            for w in xs.windows(2) {
                for &y in &ys {
                    spans.push([[w[0], y, z], [w[1], y, z]])
                }
            }
        }
        if matches!(direction, Y | Both) {
            for w in ys.windows(2) {
                for &x in &xs {
                    spans.push([[x, w[0], z], [x, w[1], z]])
                }
            }
        }
    }
    if spans.is_empty() {
        return Err("指定方向のスパンを含む範囲を選んでください".into());
    }
    place(m, spans.into_iter().map(|pair| (pair, section)), false)
}

fn merge_axes(m: &mut Model, groups: Vec<AxisGroup>) -> Result<(), String> {
    let mut names = m
        .axes
        .iter()
        .flat_map(|g| &g.axes)
        .map(|a| a.name.clone())
        .collect::<BTreeSet<_>>();
    for mut group in groups {
        let direction = group.kind.plan_dir();
        let index = match m.axes.iter().position(|g| g.kind.plan_dir() == direction) {
            Some(i) => i,
            None => {
                if m.axes.iter().any(|g| g.name == group.name) {
                    return Err(format!("通り芯グループ {} の名前が重複します", group.name));
                }
                m.axes.push(AxisGroup {
                    name: group.name.clone(),
                    kind: group.kind,
                    axes: vec![],
                });
                m.axes.len() - 1
            }
        };
        let mut next = 1;
        for mut line in group.axes.drain(..) {
            let distance = line.distance.ok_or("追加する通り芯の位置が未設定です")?;
            let sepika_core::model::AxisGroupKind::Parallel { origin, .. } = group.kind else {
                return Err("直交架構を指定してください".into());
            };
            let off = group.kind.offset_dir().ok_or("通り方向が不明です")?;
            let [x, y] = std::array::from_fn(|i| origin[i] + off[i] * distance);
            let mut exists = false;
            for g in m.axes.iter().filter(|g| g.kind.plan_dir() == direction) {
                let d = g.kind.distance_of(x, y).ok_or("通り芯の位置が不明です")?;
                for axis in &g.axes {
                    let Some(v) = axis.distance else { continue };
                    if (v - d).abs() <= 1e-6 {
                        exists = true
                    } else if (v - d).abs() <= GRID_TOL_MM {
                        return Err(format!("追加する通り芯が {} に近接します", axis.name));
                    }
                }
            }
            if exists {
                continue;
            }
            let target = &mut m.axes[index];
            line.nodes.clear();
            line.distance = target.kind.distance_of(x, y);
            loop {
                line.name = format!("{}{next}", target.name);
                next += 1;
                if names.insert(line.name.clone()) {
                    break;
                }
            }
            target.axes.push(line);
        }
        m.axes[index].sort_axes();
    }
    Ok(())
}

fn extension_spec(
    m: &Model,
    origin: [f64; 2],
    xs: &[f64],
    ys: &[f64],
    levels: [StoryId; 2],
) -> Result<FrameSpec, String> {
    let [lo, hi] = levels.map(|s| s.index());
    let stories = m
        .stories
        .get(lo..=hi)
        .filter(|v| v.len() > 1)
        .ok_or("下階と上階を順に指定してください")?;
    let zs = stories
        .iter()
        .map(|s| {
            s.sl_mm()
                .ok_or_else(|| format!("{} のSLが未設定です", s.name))
        })
        .collect::<Result<Vec<_>, _>>()?;
    Ok(FrameSpec {
        origin,
        base_elevation: zs[0],
        x_spans: xs.to_vec(),
        y_spans: ys.to_vec(),
        story_heights: zs.windows(2).map(|p| p[1] - p[0]).collect(),
        sl_offsets_mm: vec![Some(0.); zs.len()],
        with_slabs: false,
        ..Default::default()
    })
}

impl super::EditFrameMembers {
    /// 既存階のSLを使う追加架構の編集と、既存材を除外する前の本数を返す。
    pub fn extension(
        m: &Model,
        origin_mm: [f64; 2],
        x_spans_mm: Vec<f64>,
        y_spans_mm: Vec<f64>,
        levels: [StoryId; 2],
        marks: [String; 2],
        keep_existing: bool,
    ) -> Result<(Self, usize), String> {
        let spec = extension_spec(m, origin_mm, &x_spans_mm, &y_spans_mm, levels)?;
        let counts = spec.counts();
        Ok((
            Self::Extend {
                origin_mm,
                x_spans_mm,
                y_spans_mm,
                levels,
                marks,
                keep_existing,
            },
            counts.girders + counts.columns,
        ))
    }
}

pub(super) fn extend(
    m: &mut Model,
    origin: [f64; 2],
    xs: &[f64],
    ys: &[f64],
    levels: [StoryId; 2],
    marks: &[String; 2],
    keep_existing: bool,
) -> Result<(), String> {
    let spec = extension_spec(m, origin, xs, ys, levels)?;
    let frame = generate_frame(&spec)?;
    let [lo, hi] = levels.map(|id| id.index());
    let stories = &m.stories[lo..=hi];
    let zs = spec.structural_levels()?;
    let mut spans = Vec::with_capacity(frame.elements.len());
    for elem in frame.elements {
        let a = frame.nodes[elem.nodes[0].index()].coord;
        let b = frame.nodes[elem.nodes[1].index()].coord;
        let (usage, mark) = if a[2] == b[2] {
            (FrameSectionUse::Girder, &marks[1])
        } else {
            (FrameSectionUse::Column, &marks[0])
        };
        let floor = &stories[zs
            .iter()
            .position(|&z| (b[2] - z).abs() < 1e-6)
            .ok_or("追加階の高さが一致しません")?]
        .name;
        let section = if mark == "-" {
            None
        } else {
            let sec = m
                .sections
                .iter()
                .filter(|s| {
                    s.frame_use == Some(usage)
                        && s.name == *mark
                        && s.floor.as_ref().is_none_or(|f| f == floor)
                })
                .min_by_key(|s| s.floor.is_none())
                .ok_or_else(|| format!("{floor} の{}符号 {mark} がありません", usage.label()))?;
            Some(sec.id)
        };
        spans.push(([a, b], section));
    }
    merge_axes(m, frame.axes)?;
    place(m, spans, keep_existing)
}

fn grid_node(m: &mut Model, coord: Point) -> Result<NodeId, String> {
    let len = m.nodes.len();
    let id = destination(m, coord)?;
    if id.index() < len {
        return Ok(id);
    }
    for group in &mut m.axes {
        if group.kind.plan_dir().is_none() {
            continue;
        }
        let Some(d) = group.kind.distance_of(coord[0], coord[1]) else {
            continue;
        };
        for axis in &mut group.axes {
            if axis.distance.is_some_and(|x| (x - d).abs() < 1e-6) && !axis.nodes.contains(&id) {
                axis.nodes.push(id);
            }
        }
    }
    Ok(id)
}

fn place(
    m: &mut Model,
    spans_mm: impl IntoIterator<Item = ([Point; 2], Option<SectionId>)>,
    keep_existing: bool,
) -> Result<(), String> {
    let mut occupied = BTreeMap::new();
    for e in &m.elements {
        if !matches!(e.kind, ElementKind::Beam | ElementKind::Brace) {
            continue;
        }
        if let [a, b] = e.nodes[..] {
            occupied.insert((a.min(b), a.max(b)), e.id);
        }
    }
    let start = m.elements.len();
    for ([a, b], section) in spans_mm {
        if section.is_some_and(|id| m.section(id).is_none()) {
            return Err("断面を選び直してください".into());
        }
        let i = grid_node(m, a)?;
        let j = grid_node(m, b)?;
        let key = (i.min(j), i.max(j));
        if let Some(id) = occupied.get(&key) {
            if keep_existing && m.elements[id.index()].kind == ElementKind::Beam {
                continue;
            }
            return Err(format!("部材 #{} と重複します", id.0));
        }
        let (cmd, id) = beam_command(m, SnapPoint::Node(i), SnapPoint::Node(j))
            .ok_or("範囲内に長さのない部材があります")?;
        let inverse = cmd.apply_candidate(m);
        if let Some(reason) = inverse.rejection() {
            return Err(reason.to_owned());
        }
        let e = m
            .elements
            .get_mut(id.index())
            .ok_or("部材を配置できません")?;
        e.section = section;
        occupied.insert(key, id);
    }
    if start == m.elements.len() {
        return Err("配置する部材がありません".into());
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::EditFrameMembers;
    use sepika_core::{frame_gen::frame_model, model::EndCondition};

    #[test]
    fn 追加境界で既存のピン条件と支点を変えず失敗した追加は通り芯も残さない() {
        let mut m = frame_model(&FrameSpec {
            x_spans: vec![4000.],
            y_spans: vec![3000.],
            story_heights: vec![3200.],
            sl_offsets_mm: vec![Some(0.); 2],
            with_slabs: false,
            ..Default::default()
        })
        .unwrap();
        let el = m
            .elements
            .iter_mut()
            .find(|e| e.nodes.iter().all(|n| m.nodes[n.index()].coord[0] == 4000.))
            .unwrap();
        el.end_cond[1] = EndCondition::Pinned;
        let nodes = m.nodes.clone();
        let elements = m.elements.clone();
        let add = |model: &Model, x: f64| {
            EditFrameMembers::extension(
                model,
                [x, 0.],
                vec![5000.],
                vec![3000.],
                [StoryId(0), StoryId(1)],
                ["-".into(), "-".into()],
                true,
            )
            .unwrap()
            .0
        };
        let rejected = add(&m, 2000.).apply(&mut m);
        assert!(rejected.rejection().unwrap().contains("重なり"));
        assert_eq!(space_grid(&m).x_lines.len(), 2);
        assert_eq!(m.nodes, nodes);
        assert_eq!(m.elements, elements);
        let undo = add(&m, 4000.).apply(&mut m);
        assert!(undo.rejection().is_none());
        assert_eq!(m.nodes[..nodes.len()], nodes);
        assert_eq!(m.elements[..elements.len()], elements);
        assert_eq!(space_grid(&m).x_lines.len(), 3);
        undo.apply(&mut m);
        assert_eq!(m.nodes, nodes);
        assert_eq!(m.elements, elements);
    }
}
