use super::*;
use crate::app::report::figures::{HorizontalAxis, Item, Plot};

const QUN_DASH: &str = "15 5 3 5";

pub(super) fn story_legend(out: &mut String, plot: &Plot) -> usize {
    let Some(response) = &plot.absolute_response else {
        return 0;
    };
    let mut layers = std::collections::BTreeMap::new();
    for c in &plot.curves {
        layers.insert(c.layer, (c.name.as_str(), None));
    }
    for q in &response.qun {
        layers.insert(q.layer, (q.name.as_str(), Some(q.qun_kn)));
    }
    for (idx, (&layer, &(name, qun))) in layers.iter().enumerate() {
        let x = 145 + idx % 2 * 408;
        let y = 578 + idx / 2 * 30;
        let color = paint(Ink::Story(layer)).0;
        if !plot.curves.is_empty() {
            writeln!(
                out,
                r#"<path d="M{x} {y}h34" stroke="{color}" stroke-width="4"/>"#
            )
            .unwrap();
        }
        writeln!(
            out,
            r#"<text x="{}" y="{}" fill="{color}" font-weight="bold">{}</text>"#,
            x + 43,
            y + 5,
            escape(name)
        )
        .unwrap();
        if let Some(kn) = qun {
            writeln!(out,r#"<path d="M{} {y}h60" stroke="{color}" stroke-width="2.5" stroke-dasharray="{QUN_DASH}"/><text x="{}" y="{}" fill="{color}" font-weight="bold">Qun {} kN</text>"#,x+128,x+197,y+5,super::super::display::fixed(kn,2)).unwrap();
        }
    }
    layers.len().div_ceil(2) * 30
}

// 目盛りは0始まり。実際の最大応答・必要耐力を収める最小の区切りまで軸を延ばす。
fn response_axis(maximum: f64, intervals: usize) -> (f64, usize) {
    if maximum <= 0. {
        return (1., 5);
    }
    let raw = maximum / intervals as f64;
    let unit = 10_f64.powf(raw.log10().floor());
    let step = [1., 2., 2.5, 5., 10.]
        .into_iter()
        .map(|v| v * unit)
        .find(|&s| s >= raw && s > 0.)
        .unwrap_or(maximum);
    let count = (maximum / step).ceil() as usize;
    let end = step * count as f64;
    if end.is_finite() && end >= maximum {
        (end, count)
    } else {
        (maximum, intervals)
    }
}

fn draw_stories(
    out: &mut String,
    plot: &Plot,
    items: &[Item],
    links: Option<(&Index<'_>, &str)>,
    project: impl Fn(Point) -> Point,
) {
    for c in &plot.curves {
        let color = paint(Ink::Story(c.layer)).0;
        let dashed = c.qu_index.is_some() && c.ds_index.is_none();
        let mut path = String::new();
        for sample in &plot.samples[c.start..c.start + c.count] {
            if let Some([x, y]) = sample.xy.map(&project) {
                let cmd = if sample.join { 'L' } else { 'M' };
                write!(path, "{cmd}{x:.3} {y:.3}").unwrap();
            }
        }
        if path.is_empty() {
            continue;
        }
        let dash = if dashed { "9 6" } else { "none" };
        if dashed {
            writeln!(
                out,
                r#"<path d="{path}" stroke="white" stroke-width="5" fill="none"/>"#
            )
            .unwrap();
        }
        writeln!(out,r#"<path d="{path}" fill="none" stroke="{color}" stroke-width="3" stroke-dasharray="{dash}"><title>{}</title></path>"#,escape(&c.name)).unwrap();
    }
    for c in &plot.curves {
        let color = paint(Ink::Story(c.layer)).0;
        for j in 0..c.count {
            let i = c.start + j;
            let s = &plot.samples[i];
            let Some([x, y]) = s.xy.map(&project) else {
                continue;
            };
            if links.is_none() && !s.marked && s.join {
                continue;
            }
            let item = &items[i];
            if let Some((id, (index, base))) = item.target.as_ref().zip(links) {
                link(out, id, index, base);
            }
            writeln!(
                out,
                r#"<g stroke="{color}" fill="white" stroke-width="2.5"><title>{}　{}</title>"#,
                escape(&item.label),
                escape(&item.detail)
            )
            .unwrap();
            if c.qu_index == Some(j) {
                writeln!(
                    out,
                    r#"<rect x="{}" y="{}" width="16" height="16"/>"#,
                    x - 8.,
                    y - 8.
                )
                .unwrap();
            }
            if c.ds_index == Some(j) {
                writeln!(out, r#"<circle cx="{x}" cy="{y}" r="5" fill="{color}"/>"#).unwrap();
            }
            if !s.marked {
                let opacity = if !s.join && !plot.samples.get(i + 1).is_some_and(|next| next.join) {
                    1.
                } else {
                    0.
                };
                writeln!(
                    out,
                    r#"<circle cx="{x}" cy="{y}" r="4" opacity="{opacity}"/>"#
                )
                .unwrap();
            }
            out.push_str("</g>");
            if links.is_some() && item.target.is_some() {
                out.push_str("</a>");
            }
        }
    }
}

#[test]
fn 応答図は原点から端数のない目盛りで最大値を収める() {
    assert_eq!(response_axis(13.445, 8), (14., 7));
    assert_eq!(response_axis(29.373, 8), (30., 6));
    assert_eq!(response_axis(9143.44, 6), (10000., 5));
    assert_eq!(response_axis(0., 6), (1., 5));
    assert_eq!(response_axis(0.015625, 8), (0.016, 8));
}

fn tick(v: f64) -> String {
    if v == 0. {
        return "0".into();
    }
    if v.abs() < 0.01 || v.abs() >= 1e5 {
        return format!("{v:.3e}");
    }
    format!("{v:.4}")
        .trim_end_matches('0')
        .trim_end_matches('.')
        .into()
}

pub(super) fn draw(
    out: &mut String,
    plot: &Plot,
    items: &[Item],
    links: Option<(&Index<'_>, &str)>,
) {
    let coordinates = |p: Point| {
        if plot.absolute_response.is_some() {
            p.map(f64::abs)
        } else {
            p
        }
    };
    let mut lo = [0_f64; 2];
    let mut hi = [0_f64; 2];
    for p in plot.samples.iter().filter_map(|s| s.xy).map(coordinates) {
        for i in 0..2 {
            lo[i] = lo[i].min(p[i]);
            hi[i] = hi[i].max(p[i]);
        }
    }
    let drift = matches!(plot.x, HorizontalAxis::StoryDrift(_));
    if !drift && plot.samples.iter().all(|s| s.xy.is_none()) {
        out.push_str(r#"<text x="520" y="300" text-anchor="middle">図示できる記録なし　下の明細を参照</text>"#);
        return;
    }
    for &y in &plot.levels {
        lo[1] = lo[1].min(y);
        hi[1] = hi[1].max(y);
    }
    let mut intervals = [5; 2];
    if let Some(response) = &plot.absolute_response {
        for q in &response.qun {
            hi[1] = hi[1].max(q.qun_kn);
        }
        (hi[0], intervals[0]) = response_axis(hi[0], 8);
        (hi[1], intervals[1]) = response_axis(hi[1], 6);
    }
    for i in 0..2 {
        if hi[i] == lo[i] {
            hi[i] = 1.;
        }
    }
    let forces = matches!(plot.x, HorizontalAxis::Force(_));
    if drift {
        lo[0] = 0.;
        hi[0] = 1. / 200.;
    }
    if forces || drift {
        hi[1] += 0.5;
        lo[1] = 0.5;
    }
    let project = |p: Point| {
        let [x, y] = coordinates(p);
        [
            145. + 790. * ((x - lo[0]) / (hi[0] - lo[0])),
            490. - 355. * ((y - lo[1]) / (hi[1] - lo[1])),
        ]
    };
    writeln!(out,r##"<g fill="#315368"><text x="145" y="105">{}</text><text x="540" y="547" text-anchor="middle">{}</text>"##,escape(plot.y),escape(plot.x.label())).unwrap();
    let ticks = |axis: usize| {
        (0..=intervals[axis])
            .map(move |i| lo[axis] + (hi[axis] - lo[axis]) * (i as f64 / intervals[axis] as f64))
    };
    for (i, value) in ticks(0).enumerate() {
        let [x, _] = project([value, 0.]);
        let label = if drift {
            ["0", "1/1000", "1/500", "3/1000", "1/250", "1/200"][i].to_owned()
        } else if forces {
            super::super::display::fixed(value, 2)
        } else {
            plot.x.format(value, tick)
        };
        writeln!(out,r##"<path d="M{x} 135V490" stroke="#d1e1e7"/><text x="{x}" y="516" text-anchor="middle">{}</text>"##,label).unwrap();
    }
    let levels = if plot.levels.is_empty() && !forces {
        ticks(1).collect()
    } else {
        plot.levels.clone()
    };
    let mut previous = f64::INFINITY;
    for (i, value) in levels.into_iter().enumerate() {
        let [_, y] = project([0., value]);
        writeln!(out, r##"<path d="M145 {y}H935" stroke="#d1e1e7"/>"##).unwrap();
        if (y - previous).abs() >= 19. {
            writeln!(
                out,
                r#"<text x="130" y="{}" text-anchor="end">{}</text>"#,
                y + 5.,
                if drift {
                    escape(&items[i].label)
                } else {
                    tick(value)
                }
            )
            .unwrap();
            previous = y;
        }
    }
    let [x, y] = project([0., lo[1].max(0.)]);
    writeln!(out,r##"<path d="M{x} 135V490M145 {y}H935" stroke="#658796" stroke-width="1.5" fill="none"/></g>"##).unwrap();
    if let Some(response) = &plot.absolute_response {
        let mut labels = Vec::<f64>::new();
        for q in &response.qun {
            let [_, y] = project([0., q.qun_kn]);
            let color = paint(Ink::Story(q.layer)).0;
            let name = escape(&q.name);
            writeln!(out,r#"<path d="M145 {y}H935" stroke="{color}" stroke-width="2" stroke-dasharray="{QUN_DASH}"><title>{name} 必要保有水平耐力 Qun {} kN</title></path>"#,super::super::display::fixed(q.qun_kn,2)).unwrap();
            if labels.iter().all(|v| (v - y).abs() >= 20.) && name.chars().count() <= 5 {
                writeln!(
                    out,
                    r#"<text x="946" y="{}" fill="{color}" font-weight="bold">{name} Qun</text>"#,
                    y + 5.
                )
                .unwrap();
                labels.push(y);
            }
        }
    }
    if !plot.curves.is_empty() {
        draw_stories(out, plot, items, links, project);
        return;
    }
    let mut prev: Option<Point> = None;
    for s in &plot.samples {
        let point = s.xy.filter(|p| !drift || p[0] <= hi[0]).map(project);
        if let (true, Some([a, b]), Some([x, y])) = (s.join, prev, point) {
            writeln!(
                out,
                r##"<path d="M{a} {b}L{x} {y}" stroke="#31788c" stroke-width="2.5"/>"##
            )
            .unwrap();
        }
        prev = point;
    }
    for (i, (s, item)) in plot.samples.iter().zip(items).enumerate() {
        let Some(xy) = s.xy else {
            continue;
        };
        let outside = drift && xy[0] > hi[0];
        let [x, y] = project(if outside { [hi[0], xy[1]] } else { xy });
        if let Some((id, (index, base))) = item.target.as_ref().zip(links) {
            link(out, id, index, base);
        }
        let color = paint(item.ink).0;
        if forces {
            let zero = project([0., 0.])[0];
            let dx = x - zero;
            let head = dx.signum() * dx.abs().min(15.);
            let outside = if x > 780. { -1. } else { 1. };
            let anchor = if outside < 0. { "end" } else { "start" };
            let value = super::super::display::fixed(xy[0], 2);
            writeln!(
                out,
                r#"<g fill="{color}"><title>{}　{value} kN</title>
<path d="M{zero} {y}H{}" stroke="{color}" stroke-width="6"/>
<path d="M{x} {y}l{} -10v20Z"/></g>"#,
                escape(&item.label),
                x - head,
                -head
            )
            .unwrap();
            if i.is_multiple_of(plot.samples.len().div_ceil(10)) {
                writeln!(
                    out,
                    r#"<text x="130" y="{}" text-anchor="end">{}</text>
<text x="{}" y="{}" text-anchor="{anchor}" font-weight="bold" fill="{color}">{value} kN</text>"#,
                    y + 5.,
                    escape(&item.label),
                    x + outside * 8.,
                    y - 14.
                )
                .unwrap();
            }
        }
        if drift {
            if outside {
                writeln!(out, r#"<path d="M935 {y}h23m-10 -8l10 8 -10 8" fill="none" stroke="{color}" stroke-width="3"/>"#).unwrap();
            }
            let (offset, anchor) = if x > 740. {
                (-17., "end")
            } else {
                (17., "start")
            };
            let value = if outside {
                format!("範囲外 {} rad", xy[0])
            } else {
                super::super::display::drift(xy[0])
            };
            writeln!(out, r#"<text x="{}" y="{}" text-anchor="{anchor}" fill="{color}" font-weight="bold">{value}</text>"#, x+offset, y+5.).unwrap();
        }
        if s.marked && !outside {
            writeln!(out,r#"<circle cx="{x}" cy="{y}" r="10" fill="none" stroke="{color}" stroke-width="2"/>"#).unwrap();
        }
        if !outside && (!forces || xy[0] == 0.) {
            writeln!(out,r#"<circle cx="{x}" cy="{y}" r="5" fill="{color}" stroke="white"><title>{}　{}</title></circle>"#,escape(&item.label),escape(&item.detail)).unwrap();
        }
        if links.is_some() && item.target.is_some() {
            out.push_str("</a>");
        }
    }
}
