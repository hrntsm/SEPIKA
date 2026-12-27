//! 部材の断面表示と架構パースに使う輪郭。
use sepika_core::{
    model::Section,
    section_shape::{face_geometry::SectionGeometry, SectionShape},
};

pub mod perspective;

const CIRCLE_SEGMENTS: usize = 20;

/// 中心 (0,0)・全せい `d`（y 方向）× 全幅 `b`（z 方向）の矩形輪郭。
fn rect_outline(d: f64, b: f64) -> Vec<[f64; 2]> {
    let hy = d * 0.5;
    let hz = b * 0.5;
    vec![[hy, -hz], [hy, hz], [-hy, hz], [-hy, -hz]]
}

/// 直径 `dia` の円形輪郭（多角形近似）。
fn circle_outline(dia: f64) -> Vec<[f64; 2]> {
    let r = dia * 0.5;
    (0..CIRCLE_SEGMENTS)
        .map(|i| {
            let t = i as f64 / CIRCLE_SEGMENTS as f64 * std::f64::consts::TAU;
            [r * t.cos(), r * t.sin()]
        })
        .collect()
}

/// 局所 (y, z) [mm] の外形。形状未指定時はせい・幅の矩形を用い、寸法不明なら None。
pub fn section_outline(sec: &Section) -> Option<Vec<[f64; 2]>> {
    let Some(shape) = &sec.shape else {
        return (sec.depth > 0.0 && sec.width > 0.0).then(|| rect_outline(sec.depth, sec.width));
    };
    let mut outline = match shape {
        SectionShape::SteelH {
            height,
            width,
            web_thick,
            flange_thick,
            ..
        } => {
            let (h, b, tw, tf) = (height * 0.5, width * 0.5, web_thick * 0.5, *flange_thick);
            vec![
                [h, -b],
                [h, b],
                [h - tf, b],
                [h - tf, tw],
                [-h + tf, tw],
                [-h + tf, b],
                [-h, b],
                [-h, -b],
                [-h + tf, -b],
                [-h + tf, -tw],
                [h - tf, -tw],
                [h - tf, -b],
            ]
        }
        SectionShape::SteelBox { height, width, .. } => rect_outline(*height, *width),
        SectionShape::SteelAngle {
            leg_a,
            leg_b,
            thick,
        } => {
            let (a, b, t) = (*leg_a, *leg_b, *thick);
            let (cy, cz) = (a * 0.5, b * 0.5);
            vec![
                [-cy, -cz],
                [-cy, b - cz],
                [t - cy, b - cz],
                [t - cy, t - cz],
                [a - cy, t - cz],
                [a - cy, -cz],
            ]
        }
        SectionShape::SteelChannel {
            height,
            width,
            web_thick,
            flange_thick,
        } => {
            let (h, b, tw, tf) = (height * 0.5, width * 0.5, *web_thick, *flange_thick);
            vec![
                [h, -b],
                [h, b],
                [h - tf, b],
                [h - tf, -b + tw],
                [-h + tf, -b + tw],
                [-h + tf, b],
                [-h, b],
                [-h, -b],
            ]
        }
        SectionShape::SteelTee {
            height,
            width,
            web_thick,
            flange_thick,
        } => {
            let (h, b, tw, tf) = (height * 0.5, width * 0.5, web_thick * 0.5, *flange_thick);
            vec![
                [h, -b],
                [h, b],
                [h - tf, b],
                [h - tf, tw],
                [-h, tw],
                [-h, -tw],
                [h - tf, -tw],
                [h - tf, -b],
            ]
        }
        SectionShape::SteelPipe { outer_dia, .. } => circle_outline(*outer_dia),
        SectionShape::SteelFlatBar { width, thick } => rect_outline(*thick, *width),
        SectionShape::SteelRoundBar { dia } => circle_outline(*dia),
        SectionShape::RcBeamRect { b, d, .. } | SectionShape::RcColumnRect { b, d, .. } => {
            rect_outline(*d, *b)
        }
        SectionShape::RcColumnCircle { d, .. } => circle_outline(*d),
        SectionShape::RcWall { .. } | SectionShape::RcSlab { .. } => return None,
    };
    if matches!(
        shape,
        SectionShape::SteelAngle { .. }
            | SectionShape::SteelChannel { .. }
            | SectionShape::SteelTee { .. }
    ) {
        let geometry = SectionGeometry::of(shape).ok()?;
        for (dimension, direction) in [(0, [1.0, 0.0]), (1, [0.0, 1.0])] {
            let actual_min = geometry.projected_range(direction).ok()?[0];
            let outline_min = outline
                .iter()
                .map(|p| p[dimension])
                .fold(f64::INFINITY, f64::min);
            for p in &mut outline {
                p[dimension] += actual_min - outline_min;
            }
        }
    }
    Some(outline)
}

/// 中空断面の内側輪郭 [mm]。中実または内寸が正でない場合は None。
pub fn section_inner_outline(sec: &Section) -> Option<Vec<[f64; 2]>> {
    let shape = sec.shape.as_ref()?;
    match shape {
        SectionShape::SteelBox {
            height,
            width,
            thick,
            ..
        } => {
            let (_, t2) = shape.box_thicknesses()?;
            let (hi, wi) = (height - 2.0 * t2, width - 2.0 * thick);
            (hi > 0.0 && wi > 0.0).then(|| rect_outline(hi, wi))
        }
        SectionShape::SteelPipe { outer_dia, thick } => {
            let di = outer_dia - 2.0 * thick;
            (di > 0.0).then(|| circle_outline(di))
        }
        _ => None,
    }
}
