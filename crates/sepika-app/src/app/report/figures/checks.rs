use super::frames::{center, Frame};
use super::*;
use crate::app::{
    references::DesignCheckKey,
    report::{
        coverage::CheckState,
        document::{duration_peak_label, inputs::load_label},
    },
};
use sepika_core::ids::{ElemId, NodeId, WallPlateId};
use sepika_design_jp::{design_load::LoadDuration, CheckAssessment};

enum Target {
    Position(ElemId, f64),
    Node(NodeId),
    Wall(Option<WallPlateId>, Option<ElemId>, Option<NodeId>),
}

impl Target {
    fn point(&self, view: &Frame<'_>) -> Option<Point> {
        match *self {
            Self::Position(id, xi) => {
                let p = view.members.get(&id)?;
                let [a, b] = p.as_slice() else { return None };
                if !xi.is_finite() || !(0.0..=1.0).contains(&xi) || a == b {
                    return None;
                }
                Some([a[0] + (b[0] - a[0]) * xi, a[1] + (b[1] - a[1]) * xi])
            }
            Self::Node(id) => view.nodes.get(&id).copied(),
            Self::Wall(plate, elem, node) => plate
                .and_then(|p| view.plates.get(&p))
                .or_else(|| elem.and_then(|e| view.members.get(&e)))
                .map(|pts| center(pts))
                .or_else(|| node.and_then(|id| view.nodes.get(&id).copied())),
        }
    }
}

struct Entry<'a> {
    target: Target,
    key: String,
    name: String,
    ratio: Option<f64>,
    status: CheckState,
    note: &'a str,
    incomplete: bool,
    components: Vec<String>,
}

impl Entry<'_> {
    fn add(&self, f: &mut Figure, point: Option<Point>) {
        if self.incomplete {
            f.gaps.push(format!("{}　未検定あり", self.name));
        }
        let (ink, symbol, state) = match self.status {
            CheckState::Verdict(Some(true)) => (Ink::Pass, "○", "基準内"),
            CheckState::Verdict(Some(false)) => (Ink::Fail, "×", "超過"),
            CheckState::Reference => (Ink::Reference, "参", "参考"),
            CheckState::Excluded => (Ink::Excluded, "―", "対象外"),
            CheckState::Verdict(None) => (Ink::Unknown, "？", "未検定"),
        };
        let value = self.ratio.map_or_else(|| "—".into(), display::ratio);
        let label = self.ratio.map_or_else(
            || state.to_owned(),
            |v| {
                let label = format!("{symbol} {v:.3}");
                if label.len() > 15 {
                    format!("{symbol} {v:.3e}")
                } else {
                    label
                }
            },
        );
        f.item(
            point,
            ink,
            label,
            format!("{}　{value}　{state}　{}", self.name, self.note),
            Some(self.key.clone()),
        );
    }
}

pub(super) fn draw(c: &mut Chapter, key: &str, model: &Model, report: &Report<'_>) {
    let checks = &report.checks;
    let (views, _) = frames::frames(model, checks.axes);
    let perspective = overview::perspective(model);
    let mut number = 0;
    for load in checks.loads.iter().map(Some).chain([None]) {
        let target = load.map(|l| &l.key);
        let mut entries = Vec::new();
        for p in checks.positions.iter().filter(|p| Some(&p.load) == target) {
            let mut name = format!("部材 #{}　ξ={}", p.member.0, display::position(p.xi));
            if let Some(peak) = p.duration_peak {
                let mark = duration_peak_label(peak);
                if let Some(v) = p.components.get(peak.component) {
                    name.push_str(&format!("　{mark} {}", v.kind.label()));
                    if v.ratio != p.ratio {
                        name.push_str(&format!(
                            "（成分 {}）",
                            v.ratio.map_or_else(|| "—".into(), display::ratio)
                        ));
                    }
                }
            }
            if p.ok == Some(false) && p.reason.is_some() {
                name.push_str("　未検定あり・既知の超過");
            }
            entries.push(Entry {
                target: Target::Position(p.member, p.xi),
                key: p.evidence_id.clone(),
                name,
                ratio: p.ratio,
                status: CheckState::Verdict(p.ok),
                note: p.reason.unwrap_or(""),
                components: p
                    .components
                    .iter()
                    .filter_map(|c| {
                        let kind = match c.kind {
                            sepika_design_jp::CheckKind::Bending => "M",
                            sepika_design_jp::CheckKind::AxialBending => "NM",
                            sepika_design_jp::CheckKind::Shear => "Q",
                            sepika_design_jp::CheckKind::Axial => "N",
                            _ => return None,
                        };
                        Some(format!(
                            "{kind} {}",
                            c.ratio.map_or_else(|| "—".into(), display::ratio)
                        ))
                    })
                    .collect(),
                incomplete: p.reason.is_some() || p.duration_peak.is_some_and(|v| v.incomplete),
            });
        }
        for (_, add) in checks
            .individual_additional()
            .filter(|(_, a)| a.record.load.as_ref() == target)
        {
            let a = add.record;
            let target = match &a.target {
                DesignCheckKey::Joint(node, _) => Target::Node(*node),
                DesignCheckKey::Wall {
                    plate, elem, node, ..
                } => Target::Wall(*plate, *elem, *node),
            };
            let (status, note) = match a.assessment {
                None => (CheckState::Excluded, ""),
                Some(CheckAssessment::Reference(_)) => (CheckState::Reference, ""),
                Some(CheckAssessment::Recommendation) => (CheckState::Reference, "推奨"),
                Some(CheckAssessment::KnownNg(_)) => {
                    (CheckState::Verdict(Some(false)), "未検定あり・既知の超過")
                }
                _ => (CheckState::Verdict(a.ok), ""),
            };
            let note = match add.outcome {
                sepika_design_jp::CheckOutcome::Skipped { reason } if note.is_empty() => {
                    reason.as_str()
                }
                _ => note,
            };
            entries.push(Entry {
                target,
                key: a.evidence_id.clone(),
                name: a.label.clone(),
                ratio: a.ratio,
                status,
                note,
                components: vec![],
                incomplete: matches!(a.assessment, Some(CheckAssessment::KnownNg(_))),
            });
        }
        for (i, r) in checks
            .reference_only
            .iter()
            .enumerate()
            .filter(|(_, r)| Some(&r.load) == target)
        {
            for (j, v) in r.check.components.iter().enumerate() {
                entries.push(Entry {
                    target: Target::Position(r.member, r.xi),
                    key: format!("reference-{i}-{j}"),
                    name: format!("部材 #{}　ξ={}　{}", r.member.0, r.xi, v.kind.label()),
                    ratio: Some(v.ratio),
                    status: CheckState::Reference,
                    note: "総合判定には使用しません",
                    components: vec![],
                    incomplete: false,
                });
            }
        }
        let title = load.map_or_else(
            || "荷重指定なし".to_owned(),
            |l| {
                let duration = match l.state.map(|s| s.duration) {
                    Some(LoadDuration::Long) => "長期",
                    Some(LoadDuration::Short) => "短期",
                    None => "期間未記録",
                };
                if duration == l.name {
                    format!("{duration}　{}", load_label(&l.key))
                } else {
                    format!("{duration}　{}　{}", load_label(&l.key), l.name)
                }
            },
        );
        let direction = target.and_then(|key| report.load_direction(key));
        let mut new_figure = |c: &Chapter, name: &str| {
            number += 1;
            let mut f=Figure::new("checks",number,c,format!("断面検定比　{title}　{name}"),key,"○ 基準内　× 超過　？ 未検定　参 参考　― 対象外　記号は記録済み判定。引出線を省略した値も下表に掲載。");
            f.sources.extend(checks.source_id.iter().cloned());
            f.sources.extend(load.and_then(|l| l.source_id.clone()));
            f
        };
        if !entries.is_empty() {
            let mut f = new_figure(c, &perspective.name);
            f.expanded = true;
            f.legend = "線 部材・点 位置　緑 0.8以下　黄 0.8超～1　赤 超過　灰 未検定・参考等　重複は詳細図を参照";
            overview::skeleton(&mut f, &perspective);
            let mut markers = Vec::new();
            let mut bands = std::collections::BTreeMap::new();
            for e in &entries {
                let Some(p) = e.target.point(&perspective) else {
                    f.gaps.push(format!("{}　パース配置外", e.name));
                    continue;
                };
                use crate::check_view::RatioBand;
                let (priority, ink) = match (e.status, e.ratio) {
                    (CheckState::Verdict(Some(false)), _) => (4, Ink::Excess),
                    (CheckState::Verdict(Some(true)), Some(r)) if !e.incomplete => {
                        match RatioBand::for_ratio(r) {
                            RatioBand::Good => (1, Ink::Good),
                            RatioBand::Caution => (2, Ink::Caution),
                            RatioBand::Exceeded => (4, Ink::Excess),
                        }
                    }
                    (CheckState::Reference | CheckState::Excluded, _) => (0, Ink::Reference),
                    _ => (3, Ink::Unrated),
                };
                if let Target::Position(id, _) = e.target {
                    let band = bands.entry(id).or_insert((priority, ink));
                    if priority > band.0 {
                        *band = (priority, ink);
                    }
                }
                markers.push((priority, p, ink));
            }
            for (id, (_, ink)) in bands {
                f.path(perspective.members[&id].clone(), ink);
            }
            markers.sort_by_key(|m| m.0);
            for (_, p, ink) in markers {
                f.shapes.push(Shape::Circle(p, 0., ink));
            }
            c.add_figure(f);
        }
        let mut placed = vec![false; entries.len()];
        let excluded = load.is_some_and(|l| l.status == "excluded");
        let mut states = Vec::new();
        for v in &views {
            states.clear();
            let mut f = new_figure(c, &v.name);
            for (i, entry) in entries.iter().enumerate() {
                if let Some(p) = entry.target.point(v) {
                    entry.add(&mut f, Some(p));
                    if let Target::Position(id, xi) = entry.target {
                        let pts = &v.members[&id];
                        let item = f.items.last_mut().unwrap();
                        let mut lines = vec![format!("#{} {}", id.0, item.label)];
                        lines.extend(entry.components.iter().cloned());
                        if !entry.components.is_empty() {
                            item.detail
                                .push_str(&format!("　{}", entry.components.join("　")));
                        }
                        f.caption(member_offset([pts[0], pts[1]], xi), lines);
                    } else {
                        let label = f.items.last().unwrap().label.clone();
                        f.caption([0., 18.], vec![label]);
                    }
                    states.push(entry.status);
                    placed[i] = true;
                }
            }
            if !states.is_empty() {
                f.legend = "○ 基準内　× 超過　？ 未検定　参 参考　#部材・位置別判定　M 曲げ　Q せん断　N 軸　NM 軸＋曲げ";
                v.draw(&mut f, model, false);
                c.list_checks(direction, &f, excluded, &states);
                c.add_figure(f);
            } else if load.is_some_and(|l| l.status != "excluded") && !v.members.is_empty() {
                c.listing(
                    "C32",
                    direction,
                    format!("{title}　{}", v.name),
                    "断面検定比図",
                    "図面未作成",
                    "この階・通りに配置できる検定結果なし",
                );
            }
        }
        if placed.contains(&false) || (entries.is_empty() && load.is_some()) {
            states.clear();
            let mut f = new_figure(c, "配置外・記録状況");
            if entries.is_empty() {
                f.gaps.push(
                    load.and_then(|l| l.reason.clone())
                        .unwrap_or_else(|| "検定位置の記録なし".into()),
                );
            } else {
                f.gaps.push(
                    "対象を特定できる階・通り・投影位置がないため、根拠別に表示します。".into(),
                );
                for (i, entry) in entries.iter().enumerate() {
                    if !placed[i] {
                        entry.add(&mut f, None);
                        states.push(entry.status);
                    }
                }
            }
            c.list_checks(direction, &f, excluded, &states);
            c.add_figure(f);
        }
    }
}
