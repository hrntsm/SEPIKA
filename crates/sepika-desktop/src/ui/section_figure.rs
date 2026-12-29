use super::*;
use gpui::{Bounds, Window, canvas, fill, point, size};
use sepika_app::model::{SectionGeometry, SectionPrimitive as P, SectionShape};

pub(super) struct Cut {
    pub width_mm: f64,
    pub depth_mm: f64,
    center_mm: [f64; 2],
    geometry: SectionGeometry,
    bars: Vec<P>,
}
impl Cut {
    pub fn new(sh: &SectionShape) -> Option<Self> {
        use SectionShape::*;
        let geometry = SectionGeometry::of(sh).ok()?;
        let [bottom, top] = geometry.projected_range([1., 0.]).ok()?;
        let [left, right] = geometry.projected_range([0., 1.]).ok()?;
        let mut bars = vec![];
        if let Some((main, _)) = sh.rebar_sizes() {
            let positions = match sh {
                RcBeamRect { b, d, rebar } => rebar.bar_positions(*b, *d),
                RcColumnRect { b, d, rebar } => rebar.bar_positions(*b, *d),
                RcColumnCircle { d, rebar } => rebar.bar_positions(*d),
                _ => return None,
            }
            .ok()?;
            bars = positions
                .into_iter()
                .map(|p| P::Circle {
                    center: [p.y, p.x],
                    radius: main.outer_diameter_mm() / 2.,
                })
                .collect();
        }
        Some(Self {
            width_mm: right - left,
            depth_mm: top - bottom,
            center_mm: [(left + right) * 0.5, (bottom + top) * 0.5],
            geometry,
            bars,
        })
    }
    pub fn paint(&self, window: &mut Window, mid: [f64; 2], scale: f64, c: Colors, ink: u32) {
        let mut part = |primitive: P, color| {
            let (x, y, w, h, r) = match primitive {
                P::Rectangle { y, z } => (z[0], y[1], z[1] - z[0], y[1] - y[0], 0.),
                P::Circle {
                    center: [y, x],
                    radius: r,
                } => (x - r, y + r, 2. * r, 2. * r, r),
            };
            if w <= 0. || h <= 0. {
                return;
            }
            let x = mid[0] + (x - self.center_mm[0]) * scale;
            let y = mid[1] - (y - self.center_mm[1]) * scale;
            let bounds = Bounds::new(
                point(px(x as f32), px(y as f32)),
                size(px((w * scale) as f32), px((h * scale) as f32)),
            );
            window.paint_quad(fill(bounds, rgb(color)).corner_radii(px((r * scale) as f32)));
        };
        for &(p, m) in &self.geometry.parts {
            part(
                p,
                if m.is_none() {
                    c.paper
                } else if self.bars.is_empty() {
                    ink
                } else {
                    c.line
                },
            );
        }
        for &p in &self.bars {
            part(p, c.accent);
        }
    }
}
pub(super) fn figure(sh: &SectionShape, c: Colors) -> Div {
    let Some(cut) = Cut::new(sh) else {
        return div();
    };
    let n = cut.bars.len();
    let plot = canvas(
        |_, _, _| (),
        move |bounds, _, window, _| {
            let [x, y] = xy(bounds.origin);
            let w = f32::from(bounds.size.width) as f64;
            let h = f32::from(bounds.size.height) as f64;
            let scale = (w / cut.width_mm).min(h / cut.depth_mm) * 0.9;
            cut.paint(
                window,
                [x as f64 + w / 2., y as f64 + h / 2.],
                scale,
                c,
                c.beam,
            );
        },
    )
    .w_full()
    .h(px(160.));
    div()
        .bg(rgb(c.paper))
        .rounded(px(8.))
        .child(plot)
        .when(sh.rebar_sizes().is_some(), |d| {
            d.child(format!("主筋 {n} 本　補強筋は図示省略"))
        })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::editing::sections::Kind;
    #[test]
    fn 断面図の主筋は梁の各段と矩形柱の隅筋と円形柱の総数に一致する() {
        for (kind, input, n) in [
            (Kind::Beam, "500 700 D19 4,2 4 40 D13 100 2", 10),
            (Kind::Column, "800 800 D25 5 5 40 D13 100 2 2", 16),
            (Kind::Circle, "800 19 12 40 D13 100 溶接閉鎖型", 12),
        ] {
            let values = input
                .split_whitespace()
                .map(str::to_owned)
                .collect::<Vec<_>>();
            let shape = kind.parse(&values).unwrap();
            let cut = Cut::new(&shape).unwrap();
            assert_eq!(cut.bars.len(), n);
            if kind == Kind::Beam {
                assert_eq!((cut.width_mm, cut.depth_mm), (500., 700.));
                assert_eq!(
                    cut.bars
                        .iter()
                        .filter(|p| matches!(p,P::Circle{center:[y,_],..} if *y>0.))
                        .count(),
                    6
                );
            }
        }
    }
}
