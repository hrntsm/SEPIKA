//! 配置済みの図形と注記をスタンドアロン・章内共通の SVG にする。
use super::{
    figures::{Figure, Ink, Point, Shape},
    links::Index,
    markup::escape,
};
use std::fmt::Write;

mod plot;

#[derive(Default)]
struct Styles(std::collections::BTreeMap<String, usize>);

impl Styles {
    fn class(&mut self, rule: String) -> usize {
        let next = self.0.len();
        *self.0.entry(rule).or_insert(next)
    }

    fn write(self, out: &mut String) {
        if !self.0.is_empty() {
            out.push_str("<style>");
            for (rule, n) in self.0 {
                write!(out, ".c{n}{{{rule}}}").unwrap();
            }
            out.push_str("</style>\n");
        }
    }
}

struct View {
    center: Point,
    scale: f64,
    tall: bool,
}

impl View {
    fn fit(f: &Figure) -> Self {
        let mut low = [f64::INFINITY; 2];
        let mut high = [f64::NEG_INFINITY; 2];
        let mut include = |axis: usize, value: f64| {
            low[axis] = low[axis].min(value);
            high[axis] = high[axis].max(value);
        };
        for s in &f.shapes {
            match s {
                Shape::Path(points, _, _) => {
                    for &[x, y] in points {
                        include(0, x);
                        include(1, y);
                    }
                }
                Shape::Circle([x, y], r, _) => {
                    include(0, x - r);
                    include(0, x + r);
                    include(1, y - r);
                    include(1, y + r);
                }
                Shape::Grid(axis, v, _) => include(*axis, *v),
                Shape::Dimension(..) | Shape::Ordinate(..) => {}
            }
        }
        let tall = f.items.iter().any(|i| i.caption.is_some());
        let mut center = [0.; 2];
        let mut scale = f64::INFINITY;
        for i in 0..2 {
            if low[i] <= high[i] {
                center[i] = low[i] * 0.5 + high[i] * 0.5;
                scale = scale.min([760., if tall { 620. } else { 355. }][i] / (high[i] - low[i]));
            }
        }
        Self {
            center,
            tall,
            scale: if scale.is_finite() { scale } else { 1. },
        }
    }
    fn coord(&self, i: usize, v: f64) -> f64 {
        [520., if self.tall { 458. } else { 309. }][i]
            + (v - self.center[i]) * self.scale * [1., -1.][i]
    }
    fn project(&self, [x, y]: Point) -> Point {
        [self.coord(0, x), self.coord(1, y)]
    }
}

fn paint(ink: Ink) -> (&'static str, &'static str, f64, &'static str) {
    use Ink::*;
    match ink {
        Skeleton => ("#516b80", "none", 2., "none"),
        MomentMinus => ("#c04c34", "none", 1.7, "none"),
        MomentPlus => ("#1764b4", "none", 1.7, "none"),
        Good => ("#148366", "none", 3., "none"),
        Caution => ("#b47609", "none", 3., "none"),
        Unrated => ("#788491", "none", 3., "4 3"),
        Excess => ("#c33c36", "none", 3., "none"),
        Slab => ("#498578", "#edf8f4", 1.5, "none"),
        Positive => ("#1259a2", "none", 2.5, "none"),
        Negative => ("#ad4331", "none", 2.5, "none"),
        Displaced => ("#00796b", "none", 3., "8 3"),
        Axis => ("#829ba8", "none", 1., "7 5"),
        Member => ("#21465e", "none", 5., "none"),
        Brace => ("#784c17", "none", 4., "10 4"),
        Wall => ("#497b85", "#dbe8eb", 4., "none"),
        Panel => ("#006961", "none", 2., "none"),
        Column => ("#21465e", "#21465e", 2., "none"),
        Node => ("#fff", "#15354d", 1., "none"),
        Support => ("#912d19", "#fff", 3., "none"),
        Steel => ("#17394d", "#537895", 2., "none"),
        Concrete => ("#233849", "#e5edf1", 2., "none"),
        OpeningPlan => ("#006aa6", "none", 9., "6 3"),
        Opening => ("#48697c", "#fff", 1.5, "none"),
        Rebar => ("#243d57", "#243d57", 1., "none"),
        Hoop => ("#00695c", "none", 3., "none"),
        Pass => ("#155885", "none", 2., "none"),
        Fail => ("#aa251d", "none", 3., "none"),
        Unknown => ("#915100", "none", 2., "5 3"),
        Reference | Excluded => ("#505f69", "none", 1.5, "2 3"),
        Story(group) => {
            let colors = [
                "#006c73", "#bc4b12", "#6042a4", "#2465aa", "#a22b62", "#42701b", "#8e5c00",
                "#314353",
            ];
            (colors[group % colors.len()], "none", 3., "none")
        }
        FloorLoad(group) => {
            let colors = [
                ("#00675d", "#bce8de"),
                ("#944209", "#ffe0ab"),
                ("#245796", "#c9def9"),
                ("#693c8c", "#e8d3f6"),
            ];
            let (line, fill) = colors[group % colors.len()];
            (line, fill, 1.6, "none")
        }
    }
}

fn draw(out: &mut String, v: &View, s: &Shape, styles: &mut Styles) {
    match s {
        Shape::Path(points, ink, _) => {
            let (stroke, fill, width, dash) = paint(*ink);
            let class = styles.class(format!(
                "stroke:{stroke};fill:{fill};stroke-width:{width};stroke-dasharray:{dash}"
            ));
            write!(out, r#"<polyline class="c{class}" points=""#).unwrap();
            for p in points {
                let [x, y] = v.project(*p);
                write!(out, "{x:.2},{y:.2} ").unwrap();
            }
            out.push_str("\"/>\n");
        }
        Shape::Ordinate(p, [dx, dy], ink) => {
            let [x, y] = v.project(*p);
            let (stroke, _, width, _) = paint(*ink);
            let class = styles.class(format!("stroke:{stroke};stroke-width:{width}"));
            writeln!(
                out,
                r#"<path d="M{x:.2} {y:.2}l{:.2} {:.2}" class="c{class}"/>"#,
                dx * 34.,
                -dy * 34.
            )
            .unwrap();
        }
        Shape::Circle(p, r, ink) => {
            let (stroke, fill, width, _) = paint(*ink);
            let [x, y] = v.project(*p);
            if matches!(
                ink,
                Ink::Good | Ink::Caution | Ink::Excess | Ink::Unrated | Ink::Reference
            ) {
                writeln!(out,r#"<circle cx="{x:.2}" cy="{y:.2}" r="5" fill="{stroke}" stroke="white" stroke-width="1"/>"#).unwrap();
                return;
            }
            if matches!(ink, Ink::Panel | Ink::Column) {
                let size = if matches!(ink, Ink::Panel) { 21. } else { 13. };
                writeln!(out,r#"<rect x="{}" y="{}" width="{size}" height="{size}" stroke="{stroke}" fill="{fill}" stroke-width="{width}"/>"#,x-size/2.,y-size/2.).unwrap();
                return;
            }
            let radius = if *r == 0. {
                if matches!(ink, Ink::Support) {
                    9.
                } else {
                    4.
                }
            } else {
                r * v.scale
            };
            writeln!(out,r#"<circle cx="{x:.2}" cy="{y:.2}" r="{radius:.2}" fill="{fill}" stroke="{stroke}" stroke-width="{width}"/>"#).unwrap();
        }
        Shape::Grid(i, t, label) => {
            let x = v.coord(*i, *t);
            let bottom = if v.tall { 795 } else { 505 };
            let (line, a, b) = if *i == 0 {
                (format!("M{x} 105V{bottom}"), x, 98.)
            } else {
                (format!("M111 {x}H920"), 70., x + 5.)
            };
            let label = escape(label);
            writeln!(out,r##"<path d="{line}" stroke="#98aeb8" stroke-dasharray="7 5"/><text x="{a}" y="{b}" text-anchor="middle">{label}</text>"##).unwrap();
        }
        Shape::Dimension(i, lo, hi) => {
            if v.tall {
                return;
            }
            let a = v.coord(*i, *lo);
            let b = v.coord(*i, *hi);
            let c = (a + b) / 2.;
            let (line, x, y, angle) = if *i == 0 {
                (format!("M{a} 519V533M{a} 526H{b}M{b} 519V533"), c, 548., 0)
            } else {
                (
                    format!("M937 {a}H951M944 {a}V{b}M937 {b}H951"),
                    963.,
                    c,
                    -90,
                )
            };
            let length = hi - lo;
            writeln!(out,r##"<path d="{line}" fill="none" stroke="#587381"><title>{length} mm</title></path>"##).unwrap();
            if (b - a).abs() > 55. {
                writeln!(out,r#"<text transform="translate({x} {y}) rotate({angle})" text-anchor="middle">{length}</text>"#).unwrap();
            }
        }
    }
}

fn wrap(s: &str, limit: usize) -> Vec<String> {
    let mut lines = Vec::new();
    let mut line = String::new();
    let mut width = 0;
    for c in s.chars() {
        let n = if c.is_ascii() { 1 } else { 2 };
        if width + n > limit {
            lines.push(std::mem::take(&mut line));
            width = 0;
        }
        width += n;
        line.push(c);
    }
    lines.push(line);
    lines
}

fn link(out: &mut String, id: &str, index: &Index<'_>, load_label: &str) {
    let loc = &index.locations[id];
    let label = loc
        .label
        .strip_prefix(load_label)
        .and_then(|rest| rest.strip_prefix(' '))
        .unwrap_or(loc.label);
    write!(
        out,
        r#"<a href="../../{}#{id}" target="_parent"><title>{}</title>"#,
        loc.html,
        escape(label)
    )
    .unwrap();
}

pub(super) fn render(f: &Figure, index: &Index<'_>) -> String {
    sheet(f, &format!("計算書 {}", index.report_id), Some(index))
}

pub(super) fn sheet(f: &Figure, source: &str, links: Option<&Index<'_>>) -> String {
    let mut body = String::new();
    let title = escape(&f.title);
    let id = escape(source);
    writeln!(
        body,
        r##"<title>{title}</title><rect width="1040" height="100%" fill="white"/>
<path stroke="#006961" stroke-width="6" d="M32 27V64"/>
<text x="50" y="36" font-weight="bold" fill="#006961">SEPIKA　／　{}　・　{}</text>
<text x="50" y="62" font-size="20" font-weight="bold">{}</text>"##,
        f.id,
        if f.plot.is_some() { "記録値" } else { "mm" },
        escape(&wrap(&f.title, 83)[0])
    )
    .unwrap();
    let mut styles = Styles::default();
    let (top, omitted) = graphic(&mut body, f, links, &mut styles);
    writeln!(body,r##"<rect x="32" y="{top}" width="976" height="38" rx="4" fill="#e4f1ef"/><text x="48" y="{}" fill="#14564e">{}</text>"##,top+24,escape(f.legend)).unwrap();
    let mut y = top + 65;
    if omitted > 0 {
        writeln!(body,r##"<text x="40" y="{y}" fill="#83400a">図中に配置できない記号 {omitted} 件。下の明細を参照してください。</text>"##).unwrap();
        y += 26;
    }
    for item in f.drawing_items() {
        if matches!(item.ink, Ink::FloorLoad(_)) && item.point_mm.is_some() {
            continue;
        }
        let (color, _, _, dash) = paint(item.ink);
        if let (Some(key), Some(index)) = (&item.target, links) {
            link(&mut body, key, index, &f.load_label);
        }
        let line = styles.class(format!(
            "stroke:{color};stroke-width:4;stroke-dasharray:{dash}"
        ));
        let label = styles.class(format!("fill:{color};font-weight:bold"));
        writeln!(body,r#"<path d="M35 {y}h10" class="c{line}"/><text x="55" y="{y}" class="c{label}">{}</text>"#,escape(&item.label)).unwrap();
        for line in wrap(&item.detail, 94) {
            writeln!(body, r#"<text x="209" y="{y}">{}</text>"#, escape(&line)).unwrap();
            y += 22;
        }
        if item.target.is_some() && links.is_some() {
            body.push_str("</a>");
        }
        writeln!(body, r##"<path d="M32 {y}H1008" stroke="#dae5ea"/>"##).unwrap();
        y += 24;
    }
    for gap in &f.gaps {
        for line in wrap(gap, 110) {
            writeln!(
                body,
                r##"<text x="40" y="{y}" fill="#83400a">{}</text>"##,
                escape(&line)
            )
            .unwrap();
            y += 22;
        }
    }
    writeln!(
        body,
        r##"<text x="34" y="{y}" fill="#526578" font-size="13">{id}　／　略図・縮尺任意</text>"##
    )
    .unwrap();
    let h = y + 26;
    styles.write(&mut body);
    format!(
        r##"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 1040 {h}" width="1040" height="{h}" font-family="sans-serif" font-size="15" fill="#17364d">{body}</svg>
"##
    )
}

#[cfg(not(target_arch = "wasm32"))]
pub(super) fn print_graphic(f: &Figure) -> (String, usize) {
    let mut body = String::new();
    let mut styles = Styles::default();
    let (top, omitted) = graphic(&mut body, f, None, &mut styles);
    if body.is_empty() {
        return (body, omitted);
    }
    styles.write(&mut body);
    let height = top - 80;
    let svg = format!(
        r##"<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 80 1040 {height}" width="1040" height="{height}" font-family="BIZ UDPGothic" font-size="17" fill="#17364d">{body}</svg>"##
    );
    (svg, omitted)
}

fn graphic(
    body: &mut String,
    f: &Figure,
    links: Option<&Index<'_>>,
    styles: &mut Styles,
) -> (usize, usize) {
    let print = links.is_none();
    let mut omitted = 0;
    let v = View::fit(f);
    let mut top = 80;
    if let Some(plot) = &f.plot {
        plot::draw(body, plot, &f.items, links);
        top = 565 + plot::story_legend(body, plot);
    }
    if !f.shapes.is_empty() {
        for s in &f.shapes {
            let target = match s {
                Shape::Path(_, _, Some(i)) => {
                    f.items.get(*i).and_then(|item| item.target.as_deref())
                }
                _ => None,
            };
            if let Some((id, index)) = target.zip(links) {
                link(body, id, index, &f.load_label);
            }
            draw(body, &v, s, styles);
            if links.is_some() && target.is_some() {
                body.push_str("</a>");
            }
        }
        top = if v.tall { 834 } else { 565 };
    }
    if v.tall {
        omitted = captions(body, &v, f, links);
    }
    let mut badges = String::new();
    let mut taken: Vec<(Point, f64)> = Vec::new();
    for (i, item) in f.items.iter().enumerate() {
        if item.caption.is_some() {
            continue;
        }
        let Some(p) = item.point_mm else { continue };
        let [x, y] = v.project(p);
        let (color, _, width, dash) = paint(item.ink);
        let width = width.min(2.5);
        let label = escape(&item.label);
        let floor = matches!(item.ink, Ink::FloorLoad(_));
        let w = if floor {
            18. + 10. * item.label.len() as f64
        } else if print {
            let width = 20.
                + item
                    .label
                    .chars()
                    .map(|ch| if ch.is_ascii_digit() { 12. } else { 18. })
                    .sum::<f64>();
            if width > 220. {
                omitted += 1;
                continue;
            }
            width.max(46.)
        } else {
            (20. + item
                .label
                .chars()
                .map(|ch| if ch.is_ascii() { 9. } else { 16. })
                .sum::<f64>())
            .clamp(46., 180.)
        };
        let margin = if print { 112. + w / 2. } else { 105. };
        let Some([a, b]) = (0..16)
            .flat_map(|n| {
                [1., -1.].map(move |sign| {
                    [
                        x.clamp(margin, 1040. - margin),
                        y + sign * (if floor { 0. } else { 22. } + n as f64 * 28.),
                    ]
                })
            })
            .find(|[a, b]| {
                (115.0..505.0).contains(b)
                    && taken.iter().all(|([u, t], other)| {
                        (a - u).abs() > (w + other) / 2. + 5. || (b - t).abs() > 27.
                    })
            })
        else {
            omitted += 1;
            continue;
        };
        taken.push(([a, b], w));
        if let Some((key, index)) = item.target.as_ref().zip(links) {
            link(&mut badges, key, index, &f.load_label);
        }
        writeln!(body,r##"<path stroke="{color}" d="M{x} {y}L{a} {b}"/><circle cx="{x}" cy="{y}" r="3" fill="{color}"/>"##).unwrap();
        let frame = styles.class(format!(
            "stroke:{color};stroke-dasharray:{dash};stroke-width:{width};fill:white"
        ));
        let text = styles.class(format!("fill:{color};font-weight:bold"));
        writeln!(badges,r##"<g transform="translate({a} {b})"><rect x="{}" y="-12" width="{w}" height="24" rx="5" class="c{frame}"/><text text-anchor="middle" y="5" class="c{text}">{label}</text><title>{}　{}</title></g>"##,-w/2.,i+1,escape(&item.detail)).unwrap();
        if links.is_some() && item.target.is_some() {
            badges.push_str("</a>");
        }
    }
    body.push_str(&badges);
    (top, omitted)
}

fn captions(out: &mut String, v: &View, f: &Figure, links: Option<&Index<'_>>) -> usize {
    let mut taken = Vec::<(Point, f64, f64)>::new();
    let mut labels = String::new();
    let mut omitted = 0;
    for item in &f.items {
        let (Some(point), Some(caption)) = (item.point_mm, &item.caption) else {
            continue;
        };
        let [x, y] = v.project(point);
        let [dx, dy] = caption.offset;
        let (color, _, _, _) = paint(item.ink);
        let w = caption
            .lines
            .iter()
            .map(|s| {
                s.chars()
                    .map(|c| if c.is_ascii() { 9.5 } else { 15. })
                    .sum::<f64>()
            })
            .fold(0., f64::max)
            + 7.;
        let h = caption.lines.len() as f64 * 17. + 3.;
        let candidate = (0..=8)
            .flat_map(|i| {
                (-i..=i).flat_map(move |j| [i, -i].into_iter().flat_map(move |k| [[j, k], [k, j]]))
            })
            .map(|[i, j]| [x + dx + 18. * f64::from(i), y + dy + 18. * f64::from(j)])
            .find(|&[a, b]| {
                a - w / 2. >= 12.
                    && a + w / 2. <= 1028.
                    && b - h / 2. >= 108.
                    && b + h / 2. <= 824.
                    && taken.iter().all(|([u, t], width, height)| {
                        (a - u).abs() > (w + width) / 2. + 2.
                            || (b - t).abs() > (h + height) / 2. + 2.
                    })
            });
        let Some([a, b]) = candidate else {
            omitted += 1;
            continue;
        };
        taken.push(([a, b], w, h));
        if let Some((id, index)) = item.target.as_ref().zip(links) {
            link(&mut labels, id, index, &f.load_label);
        }
        writeln!(out,r#"<path d="M{x:.2} {y:.2}L{a:.2} {b:.2}" stroke="{color}" stroke-width="1.2"/><circle cx="{x:.2}" cy="{y:.2}" r="3" fill="{color}"/>"#).unwrap();
        writeln!(labels,r#"<g transform="translate({a:.2} {b:.2})" font-size="15" fill="{color}" text-anchor="middle"><title>{}</title><rect x="{}" y="{}" width="{w}" height="{h}" rx="2" fill="white" fill-opacity="0.96"/>"#,escape(&item.detail),-w/2.,-h/2.).unwrap();
        for (i, line) in caption.lines.iter().enumerate() {
            writeln!(
                labels,
                r#"<text y="{}">{}</text>"#,
                15. + 17. * i as f64 - h / 2.,
                escape(line)
            )
            .unwrap();
        }
        labels.push_str("</g>");
        if links.is_some() && item.target.is_some() {
            labels.push_str("</a>");
        }
    }
    out.push_str(&labels);
    omitted
}
