use super::*;
use crate::app::{report::Source, ResultInputKey, StaticCaseKey};
use sepika_solver::statics::analysis::SeismicDir;

struct Level<'a> {
    value: Option<f64>,
    above: Option<bool>,
    ok: Option<bool>,
    id: &'a str,
    note: String,
}

fn profile<'a>(
    mut f: Figure,
    c: &mut Chapter,
    model: &Model,
    axis: HorizontalAxis,
    listing: (&'static str, SeismicDir, &'static str),
    mut level: impl FnMut(&sepika_core::model::Story, &sepika_core::model::Story) -> Option<Level<'a>>,
) {
    let drift = matches!(axis, HorizontalAxis::StoryDrift(_));
    f.axes(
        axis,
        if drift {
            "層間（下階 - 上階）"
        } else {
            "上端階 FL (mm)"
        },
    );
    let mut previous = None;
    for (index, pair) in model.stories.windows(2).enumerate() {
        let (lower, upper) = (&pair[0], &pair[1]);
        let name = if drift {
            format!("{}-{}", lower.name, upper.name)
        } else {
            lower.name.clone()
        };
        let y = if drift {
            Some((index + 1) as f64)
        } else {
            upper.fl_mm()
        };
        if let Some(y) = y {
            f.level(y);
        }
        let Some(row) = level(lower, upper) else {
            f.gaps.push(format!("{name}　層の記録なし"));
            if drift {
                f.plot.as_mut().unwrap().samples.push(Sample {
                    xy: None,
                    join: false,
                    marked: false,
                });
                f.item(None, Ink::Unknown, name, "記録なし".into(), None);
            }
            previous = None;
            continue;
        };
        let xy = row.value.zip(y).map(|(x, y)| [x, y]);
        let (ink, state) = match (row.above, row.ok) {
            (Some(false), _) => (Ink::Reference, "地下・参考"),
            (_, Some(false)) => (Ink::Fail, "× 基準外"),
            (_, Some(true)) => (Ink::Pass, "○ 基準内"),
            _ => (Ink::Unknown, "判定なし"),
        };
        let number = row.value.map_or_else(
            || "未算定".into(),
            |v| axis.format(v, |x| display::compact(x, 7)),
        );
        if upper.fl_mm().is_none() {
            f.gaps.push(format!("{}　FL未記録", upper.name));
        }
        let detail = format!("{state}　{}　{number}　{}", axis.label(), row.note);
        let join = previous.is_some() && previous == row.above && xy.is_some();
        f.sample(xy, join, row.ok == Some(false), ink, (name, detail), row.id);
        previous = xy.and(row.above);
    }
    if !f.items.is_empty() {
        c.listed_figure(listing.0, Some(listing.1), listing.2, &f);
        c.add_figure(f);
    }
}

impl Report<'_> {
    fn seismic_source(&self, dir: SeismicDir) -> Option<(&Source, &Model)> {
        let s = self
            .sources
            .iter()
            .find(|s| s.kind == ResultInputKey::Static(StaticCaseKey::Seismic(dir)))?;
        Some((s, &self.inputs.get(&s.snapshot_id)?.model))
    }

    pub(in crate::app::report) fn drift_drawings(&self, c: &mut Chapter) {
        for (n, dir) in [SeismicDir::X, SeismicDir::Y].into_iter().enumerate() {
            let Some((s, model)) = self.seismic_source(dir) else {
                continue;
            };
            let mut f = Figure::new(
                "drift",
                n + 1,
                c,
                format!("層間変形角の層別分布　{dir:?}方向"),
                &s.snapshot_id,
                "○ 基準内　× 基準外　灰 地下参考　右矢印は範囲外　欠測・範囲外・地上地下の境界は接続しない",
            );
            f.sources.push(s.id.clone());
            profile(
                f,
                c,
                model,
                HorizontalAxis::StoryDrift("層間変形角 (rad)"),
                ("D04", dir, "層間変形角分布図"),
                |lower, upper| {
                    let d = self.drift.iter().find(|d| {
                        d.source_id.as_deref() == Some(&s.id)
                            && d.bottom == lower.id
                            && d.top == upper.id
                    })?;
                    Some(Level {
                        value: d.angle,
                        above: d.above_ground,
                        ok: d.ok,
                        id: &d.evidence_id,
                        note: format!(
                            "{}　{}",
                            d.reason.as_deref().unwrap_or(""),
                            d.separate_checks.join("、")
                        ),
                    })
                },
            );
        }
    }

    pub(in crate::app::report) fn metric_drawings(&self, c: &mut Chapter) {
        let mut n = 0;
        for dir in [SeismicDir::X, SeismicDir::Y] {
            let Some((s, model)) = self.seismic_source(dir) else {
                continue;
            };
            if !self.metrics.sources.contains(&s.id) {
                continue;
            }
            let mut figure = |c: &Chapter, title: String, legend| {
                n += 1;
                let mut f = Figure::new(
                    "metrics",
                    n,
                    c,
                    format!("{title}　{dir:?}方向"),
                    &s.snapshot_id,
                    legend,
                );
                f.sources.clone_from(&self.metrics.sources);
                f
            };
            for (rs, axis) in [(true, "剛性率 Rs"), (false, "偏心率 Re")] {
                let f = figure(
                    c,
                    format!("{axis} の高さ方向分布"),
                    "○ 基準内　× 基準外　無視・考慮は雑壁の条件　参考Reは設計値と区別",
                );
                profile(
                    f,
                    c,
                    model,
                    HorizontalAxis::Number(axis),
                    (if rs { "R02" } else { "R04" }, dir, axis),
                    |lower, upper| {
                        let r = self.metrics.rows.iter().find(|r| {
                            r.direction == dir && r.bottom == lower.id && r.top == upper.id
                        })?;
                        let m = &r.metric;
                        let (v, ok) = if rs {
                            (&m.rs, m.rs_ok)
                        } else {
                            (&m.re, m.re_ok)
                        };
                        let mut note = v.as_ref().err().cloned().unwrap_or_default();
                        if rs {
                            if let Some([bare, added]) = m.rs_cases {
                                note += &format!("　無視 {bare:.4}　考慮 {added:.4}");
                            }
                        } else {
                            if let Some(re) = m.re_reference {
                                note += &format!("　参考Re {re:.4}");
                            }
                            if let Some(cases) = &m.rigidity_cases {
                                for (name, case) in [("無視", &cases.bare), ("考慮", &cases.added)]
                                {
                                    let e = &case.eccentricity;
                                    let re = if dir == SeismicDir::X {
                                        &e.re_x
                                    } else {
                                        &e.re_y
                                    };
                                    note += &format!(
                                        "　{name} {}",
                                        re.as_ref()
                                            .map(|v| display::compact(*v, 4))
                                            .unwrap_or_else(Clone::clone)
                                    );
                                }
                            }
                        }
                        if let Ok(fes) = m.fes {
                            note += &format!("　Fes {fes:.4}");
                        }
                        Some(Level {
                            value: v.as_ref().ok().copied(),
                            above: Some(m.above_ground),
                            ok,
                            id: &r.evidence_id,
                            note,
                        })
                    },
                );
            }
            let (views, _) = frames::frames(model, &[]);
            for row in self
                .metrics
                .rows
                .iter()
                .filter(|r| r.direction == dir && r.metric.above_ground)
            {
                let m = &row.metric;
                let mut f = figure(
                    c,
                    format!("重心・剛心位置図　{}　X → ／ Y ↑", m.name),
                    "G 重心　S 剛心　全体座標 (mm)　Kr ねじり剛性 (N·mm/rad)　距離・弾力半径 (mm)",
                );
                if let Some((_, view)) = model
                    .stories
                    .iter()
                    .zip(&views)
                    .find(|(l, _)| l.id == row.top)
                {
                    view.draw(&mut f, model, false);
                }
                let target = || Some(row.evidence_id.clone());
                let mut center = |name: &str, p: Point, ink, detail: String| {
                    f.shapes.push(Shape::Circle(p, 0., ink));
                    f.item(
                        Some(p),
                        ink,
                        name.into(),
                        format!("X {}　Y {}　{detail}", p[0], p[1]),
                        target(),
                    );
                };
                if let Some(cases) = &m.rigidity_cases {
                    center("G", cases.gravity_mm, Ink::Positive, String::new());
                    for (name, case, ink) in [
                        ("S 雑壁無視", &cases.bare, Ink::Brace),
                        ("S 雑壁考慮", &cases.added, Ink::Displaced),
                    ] {
                        let e = &case.eccentricity;
                        center(
                            name,
                            case.center_mm,
                            ink,
                            format!(
                                "ex {}　ey {}　rex {}　rey {}　Kr {}",
                                e.ex, e.ey, e.rex, e.rey, e.kr
                            ),
                        );
                    }
                } else if let Some(floor) = &m.rigid_floor {
                    center("G", floor.gravity_mm, Ink::Positive, String::new());
                    let e = &floor.eccentricity;
                    center(
                        if floor.reference {
                            "S 参考"
                        } else {
                            "S 剛床"
                        },
                        floor.center_mm,
                        if floor.reference {
                            Ink::Reference
                        } else {
                            Ink::Displaced
                        },
                        format!(
                            "ex {}　ey {}　rex {}　rey {}　Kr {}",
                            e.ex, e.ey, e.rex, e.rey, e.kr
                        ),
                    );
                } else {
                    c.listing(
                        "R03",
                        Some(dir),
                        &m.name,
                        "重心・剛心位置図",
                        "図面未作成",
                        "座標の記録なし",
                    )
                    .evidence_id = target();
                    c.note(format!("{} {dir:?}方向　重心・剛心座標の記録なし", m.name));
                    continue;
                }
                let d = c.listed_figure("R03", Some(dir), "重心・剛心位置図", &f);
                d.evidence_id = target();
                if m.rigidity_cases.is_none() {
                    d.status = "一部不足";
                    d.reason.push_str("　雑壁無視・考慮の算定記録なし");
                }
                c.add_figure(f);
            }
        }
    }
}
