use super::*;
use crate::app::report::figures::{HorizontalAxis, Item, Plot};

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
    let mut lo = [0_f64; 2];
    let mut hi = [0_f64; 2];
    for p in plot.samples.iter().filter_map(|s| s.xy) {
        for i in 0..2 {
            lo[i] = lo[i].min(p[i]);
            hi[i] = hi[i].max(p[i]);
        }
    }
    if plot.samples.iter().all(|s| s.xy.is_none()) {
        out.push_str(r#"<text x="520" y="300" text-anchor="middle">図示できる記録なし　下の明細を参照</text>"#);
        return;
    }
    for &y in &plot.levels {
        lo[1] = lo[1].min(y);
        hi[1] = hi[1].max(y);
    }
    for i in 0..2 {
        if hi[i] == lo[i] {
            hi[i] = 1.;
        }
    }
    let forces = matches!(plot.x, HorizontalAxis::Force(_));
    if forces {
        hi[1] += 0.5;
        lo[1] = 0.5;
    }
    let project = |[x, y]: Point| {
        [
            145. + 790. * ((x - lo[0]) / (hi[0] - lo[0])),
            490. - 355. * ((y - lo[1]) / (hi[1] - lo[1])),
        ]
    };
    writeln!(out,r##"<g fill="#315368"><text x="145" y="105">{}</text><text x="540" y="547" text-anchor="middle">{}</text>"##,escape(plot.y),escape(plot.x.label())).unwrap();
    let ticks =
        |axis: usize| (0..=5).map(move |i| lo[axis] + (hi[axis] - lo[axis]) * (i as f64 / 5.));
    for value in ticks(0) {
        let [x, _] = project([value, 0.]);
        let label = if forces {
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
    for value in levels {
        let [_, y] = project([0., value]);
        writeln!(out, r##"<path d="M145 {y}H935" stroke="#d1e1e7"/>"##).unwrap();
        if (y - previous).abs() >= 19. {
            writeln!(
                out,
                r#"<text x="130" y="{}" text-anchor="end">{}</text>"#,
                y + 5.,
                tick(value)
            )
            .unwrap();
            previous = y;
        }
    }
    let [x, y] = project([0., lo[1].max(0.)]);
    writeln!(out,r##"<path d="M{x} 135V490M145 {y}H935" stroke="#658796" stroke-width="1.5" fill="none"/></g>"##).unwrap();
    let mut prev: Option<Point> = None;
    for s in &plot.samples {
        let point = s.xy.map(project);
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
        let [x, y] = project(xy);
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
        if s.marked {
            writeln!(out,r#"<circle cx="{x}" cy="{y}" r="10" fill="none" stroke="{color}" stroke-width="2"/>"#).unwrap();
        }
        if !forces || xy[0] == 0. {
            writeln!(out,r#"<circle cx="{x}" cy="{y}" r="5" fill="{color}" stroke="white"><title>{}　{}</title></circle>"#,escape(&item.label),escape(&item.detail)).unwrap();
        }
        if links.is_some() && item.target.is_some() {
            out.push_str("</a>");
        }
    }
}
