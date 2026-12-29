use super::*;
use crate::cad;
use sepika_app::geometry::vec3::sub;
use std::collections::BTreeSet;

pub fn retain_ends(
    s: &State,
    d: &mut Draft,
    ends: [Snap; 2],
    keep: [Option<bool>; 2],
    explicit: [bool; 2],
) -> Result<()> {
    let m = s.project.model();
    if keep == [None; 2] {
        return Ok(());
    }
    let trial = d.preview(&s.project)?;
    for ((q, choice), specified) in ends.into_iter().zip(keep).zip(explicit) {
        let Some(follow) = choice else { continue };
        if matches!(q.point, SnapPoint::Node(_)) {
            continue;
        }
        let node = trial.nodes[m.nodes.len()..]
            .iter()
            .find(|n| dist(q.mm, n.coord) < 1e-6)
            .ok_or_else(|| anyhow!("新設節点の位置を確認してください"))?
            .id;
        let edit =
            LayoutEdit::retain_end(&trial, node, follow, specified).map_err(anyhow::Error::msg)?;
        match &edit {
            LayoutEdit::Attachment { position, .. } => d.text.push_str(&format!(
                "　#{} {}",
                node.0,
                connections::position_name(position)
            )),
            LayoutEdit::Set { rule, .. } => d.text.push_str(&format!("　{}", describe(rule))),
            _ => unreachable!(),
        }
        d.ops.push(Box::new(EditFrameMembers::Layout(edit)));
    }
    d.preview(&s.project)?;
    Ok(())
}

#[cfg(test)]
mod tests;

#[derive(Default)]
pub struct Form {
    pub axis: usize,
    pub candidates: AxisFollowers,
    pub selected: BTreeSet<NodeId>,
    pub revision: u64,
    pub failure: String,
}

#[derive(Clone, Copy, PartialEq)]
pub enum Pick {
    Axis(usize),
    Members,
    All,
    None,
    Toggle(NodeId),
    Start(&'static str),
    End(&'static str),
    Edit(usize),
    Drop(usize),
    Regenerate,
}

pub fn describe(r: &LayoutRule) -> String {
    match r {
        LayoutRule::Absolute { node, .. } => format!("絶対座標 #{}", node.0),
        LayoutRule::Relative { node, base, .. } => format!("節点 #{} → #{}", base.0, node.0),
        LayoutRule::Axes { node, offsets_mm } => format!(
            "#{}　{}",
            node.0,
            offsets_mm
                .iter()
                .map(|(a, d)| format!("{a} {d:+.1}"))
                .collect::<Vec<_>>()
                .join(" / ")
        ),
        LayoutRule::Span {
            node,
            ends,
            position,
        } => format!(
            "#{}–#{} {} → #{}",
            ends[0].0,
            ends[1].0,
            connections::position_name(position),
            node.0
        ),
        LayoutRule::Direction {
            reference,
            target,
            move_i,
            normal,
            ..
        } => format!(
            "{} #{} → #{} {}端",
            if normal.is_some() { "直交" } else { "平行" },
            reference.0,
            target.0,
            if *move_i { "i" } else { "j" }
        ),
        LayoutRule::Equal { nodes } => format!("等間隔 {}", numbers(nodes)),
    }
}
fn numbers(nodes: &[NodeId]) -> String {
    nodes
        .iter()
        .map(|n| format!("#{}", n.0))
        .collect::<Vec<_>>()
        .join(" ")
}
fn expression(r: &LayoutRule) -> String {
    match r {
        LayoutRule::Absolute { node, .. } => format!("fixed {}", node.0),
        LayoutRule::Relative { node, base, .. } => format!("relative {} {}", node.0, base.0),
        LayoutRule::Axes { node, offsets_mm } => format!(
            "axis {} {}",
            node.0,
            offsets_mm
                .iter()
                .map(|(a, _)| a.as_str())
                .collect::<Vec<_>>()
                .join(" ")
        ),
        LayoutRule::Span {
            node,
            ends,
            position,
        } => {
            let value = match position {
                AttachmentPosition::Ratio(t) => format!("{t}/1"),
                AttachmentPosition::FromI(mm) => format!("i{mm}"),
                AttachmentPosition::FromJ(mm) => format!("j{mm}"),
                _ => String::new(),
            };
            format!("span {} {} {} {value}", node.0, ends[0].0, ends[1].0)
        }
        LayoutRule::Direction {
            reference,
            target,
            move_i,
            normal,
            signed_length_mm,
        } => format!(
            "{} {} {} {} {}",
            if normal.is_some() { "perp" } else { "parallel" },
            reference.0,
            target.0,
            if *move_i { "i" } else { "j" },
            if *signed_length_mm > 0. { "+" } else { "-" }
        ),
        LayoutRule::Equal { nodes } => format!("equal {}", numbers(nodes)),
    }
}
fn index(raw: &str) -> Result<usize> {
    raw.parse::<usize>()?
        .checked_sub(1)
        .ok_or_else(|| anyhow!("拘束番号は1から指定してください"))
}
fn node(raw: &str) -> Result<NodeId> {
    Ok(NodeId(raw.trim_start_matches('#').parse()?))
}
fn member(raw: &str) -> Result<ElemId> {
    Ok(ElemId(raw.trim_start_matches('#').parse()?))
}

fn rule(s: &State, words: &[&str]) -> Result<LayoutRule> {
    let m = s.project.model();
    let coord = |n| {
        m.node(n)
            .map(|v| v.coord)
            .ok_or_else(|| anyhow!("節点番号を確認してください"))
    };
    Ok(match words {
        ["fixed", id] => {
            let n = node(id)?;
            LayoutRule::Absolute {
                node: n,
                point_mm: coord(n)?,
            }
        }
        ["axis", id, names @ ..] if (1..=2).contains(&names.len()) => {
            let n = node(id)?;
            LayoutRule::hold_axes(m, n, names).map_err(anyhow::Error::msg)?
        }
        ["relative", id, p] => {
            let n = node(id)?;
            let base = node(p)?;
            LayoutRule::Relative {
                node: n,
                base,
                offset_mm: sub(coord(n)?, coord(base)?),
            }
        }
        ["span", id, a, b, pos] => LayoutRule::Span {
            node: node(id)?,
            ends: [node(a)?, node(b)?],
            position: connections::parse_position(pos)?,
        },
        ["equal", ids @ ..] => LayoutRule::Equal {
            nodes: ids.iter().map(|v| node(v)).collect::<Result<_>>()?,
        },
        [
            kind @ ("parallel" | "perp"),
            reference,
            target,
            end,
            sign @ ..,
        ] => {
            let positive = match sign {
                [] => None,
                ["+"] => Some(true),
                ["-"] => Some(false),
                _ => bail!("向きは + または - を指定してください"),
            };
            let normal = if *kind == "perp" {
                Some(cad::active(s, s.view)?.1.normal())
            } else {
                None
            };
            ensure!(matches!(*end, "i" | "j"), "移動端は i または j です");
            LayoutRule::direction(
                m,
                member(reference)?,
                member(target)?,
                *end == "i",
                normal,
                positive,
            )
            .map_err(anyhow::Error::msg)?
        }
        _ => bail!("操作と番号を確認してください。例　parallel #3 #5 j ／ equal #1 #2 #3"),
    })
}

impl Form {
    pub fn begin(s: &State, axis: usize) -> Self {
        let candidates =
            AxisFollowers::for_axis(s.project.model(), s.project.axis(axis)).unwrap_or_default();
        Self {
            axis,
            selected: candidates.members.clone(),
            candidates,
            revision: batch::revision(s),
            failure: String::new(),
        }
    }
    pub fn pick(&mut self, s: &State, p: Pick, input: &mut String) -> Result<()> {
        use Pick::*;
        self.failure.clear();
        match p {
            Axis(i) => {
                let words = input.split_whitespace().collect::<Vec<_>>();
                if matches!(
                    words.as_slice(),
                    ["axis", _]
                        | ["axis", _, _]
                        | ["edit", _, "axis", _]
                        | ["edit", _, "axis", _, _]
                        | ["attach", _]
                ) {
                    *input = format!("{} {}", input.trim_end(), s.project.axis(i));
                } else {
                    *self = Self::begin(s, i);
                    input.clear();
                }
            }
            Members => self.selected.clone_from(&self.candidates.members),
            All => {
                self.selected = self
                    .candidates
                    .members
                    .union(&self.candidates.candidates)
                    .copied()
                    .collect()
            }
            None => self.selected.clear(),
            Toggle(n) => {
                ensure!(
                    self.candidates.members.contains(&n) || self.candidates.candidates.contains(&n),
                    "取付位置・作図拘束から追従する点は基準を変更してください"
                );
                if !self.selected.remove(&n) {
                    self.selected.insert(n);
                }
            }
            Start(text) => *input = text.into(),
            End(end) => {
                let count = if input.starts_with("edit ") { 5 } else { 3 };
                let parts = input.split_whitespace().take(count).collect::<Vec<_>>();
                ensure!(parts.len() == count, "基準材と対象材を指定してください");
                *input = format!("{} {end}", parts.join(" "));
            }
            Edit(i) => {
                *input = format!(
                    "edit {} {}",
                    i + 1,
                    expression(
                        s.project
                            .model()
                            .layout_rules
                            .get(i)
                            .ok_or_else(|| anyhow!("拘束を選び直してください"))?
                    )
                )
            }
            Drop(i) => *input = format!("release {}", i + 1),
            Regenerate => *input = "regen".into(),
        }
        Ok(())
    }
    pub fn prepare(&self, s: &State, raw: &str) -> Result<Draft> {
        ensure!(
            self.revision == batch::revision(s),
            "モデルが変わりました。作図拘束を開き直してください"
        );
        let words = raw.split_whitespace().collect::<Vec<_>>();
        let m = s.project.model();
        let (change, label) = match words.as_slice() {
            ["shift", name, d] => {
                let selected = if *name == s.project.axis(self.axis) {
                    self.selected.clone()
                } else {
                    AxisFollowers::for_axis(m, name)
                        .map_err(anyhow::Error::msg)?
                        .members
                };
                (
                    LayoutEdit::Shift {
                        name: name.to_string(),
                        delta_mm: d.parse()?,
                        selected,
                    },
                    format!("通り {name}　{d} mm"),
                )
            }
            ["regen"] => (LayoutEdit::Regenerate, "拘束を再生成".into()),
            ["release", i] => (LayoutEdit::Release(index(i)?), format!("拘束 {i} を解除")),
            ["attach", n, pos] => {
                let n = node(n)?;
                let i = m
                    .frame_connections
                    .iter()
                    .position(|c| matches!(c,FrameConnection::Attachment{node,..} if *node==n))
                    .ok_or_else(|| anyhow!("取付節点を指定してください"))?;
                return connections::change_attachment(s, i, pos, *pos == "release");
            }
            [d] if d.parse::<f64>().is_ok() => {
                let name = s.project.axis(self.axis);
                (
                    LayoutEdit::Shift {
                        name: name.to_string(),
                        delta_mm: d.parse()?,
                        selected: self.selected.clone(),
                    },
                    format!("通り {name}　{d} mm"),
                )
            }
            words => {
                let (idx, expr) = match words {
                    ["edit", i, rest @ ..] => (Some(index(i)?), rest),
                    _ => (None, words),
                };
                let r = rule(s, expr)?;
                let label = describe(&r);
                (
                    LayoutEdit::Set {
                        index: idx,
                        rule: r,
                    },
                    label,
                )
            }
        };
        let mut d = Draft::default();
        let shifted = if let LayoutEdit::Shift { name, selected, .. } = &change {
            let c = AxisFollowers::for_axis(m, name).map_err(anyhow::Error::msg)?;
            let count = c.members.difference(selected).count();
            let added = selected.difference(&c.members).count();
            Some((name.clone(), count, added))
        } else {
            None
        };
        d.ops.push(Box::new(EditFrameMembers::Layout(change)));
        let after = d.preview(&s.project)?;
        let mut label = label;
        if let Some((name, removed, added)) = shifted {
            label.push_str(&format!("　所属から除外 {removed} 点・追加 {added} 点"));
            let (g, i) = after.layout_axis(&name).map_err(anyhow::Error::msg)?;
            let group = &after.axes[g];
            let [x, y] = group.kind.offset_dir().unwrap();
            let distance = group.axes[i].distance.unwrap();
            let z = after
                .stories
                .get(s.level)
                .and_then(|story| story.sl_mm())
                .unwrap_or(0.);
            let (lo, hi) = after
                .nodes
                .iter()
                .map(|n| x * n.coord[1] - y * n.coord[0])
                .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), t| {
                    (lo.min(t), hi.max(t))
                });
            if lo.is_finite() {
                d.lines.push(
                    [lo - 500., hi + 500.]
                        .map(|t| [x * distance - y * t, y * distance + x * t, z])
                        .to_vec(),
                );
            }
        }
        let moved: BTreeSet<_> = m
            .nodes
            .iter()
            .zip(&after.nodes)
            .filter_map(|(a, b)| (dist(a.coord, b.coord) > 1e-6).then_some(a.id))
            .collect();
        for n in &moved {
            d.lines
                .push(vec![m.nodes[n.index()].coord, after.nodes[n.index()].coord]);
            d.lines.push(vec![after.nodes[n.index()].coord]);
        }
        for e in &after.elements {
            if e.nodes.iter().any(|id| moved.contains(id)) {
                d.select.push(format!("#{}", e.id.0));
                d.lines.push(
                    e.nodes
                        .iter()
                        .map(|n| after.nodes[n.index()].coord)
                        .collect(),
                );
            }
        }
        d.text = format!(
            "{label}　移動 {} 点・接続部材 {} 本　{}",
            moved.len(),
            d.select.len(),
            d.select[..d.select.len().min(12)].join(" ")
        );
        if d.select.len() > 12 {
            d.text.push_str(&format!(" ほか{}本", d.select.len() - 12));
        }
        Ok(d)
    }
}
