//! 鋼断面の代表最大幅厚比の算定（形状寸法からの簡易法）。

use sepika_core::section_shape::SectionShape;

pub(super) fn h_ratios(height_mm: f64, width_mm: f64, web_mm: f64, flange_mm: f64) -> (f64, f64) {
    (
        width_mm / 2.0 / flange_mm,
        (height_mm - 2.0 * flange_mm) / web_mm,
    )
}

/// 断面の幅厚比の最大値または円形鋼管の径厚比を返す。
/// RC断面、対象外の形状、不正な寸法は未算定とする。
pub fn max_width_thickness(shape: &SectionShape) -> Option<f64> {
    /// 板厚が正で内法寸法が非負なら比を返す。不正な寸法は None。
    fn ratio(clear: f64, thick: f64) -> Option<f64> {
        if thick <= 0.0 || clear < 0.0 {
            None
        } else {
            Some(clear / thick)
        }
    }

    shape.validate_surface_radius().ok()?;
    match *shape {
        SectionShape::SteelH {
            height,
            width,
            web_thick,
            flange_thick,
            ..
        } => {
            let (flange, web) = h_ratios(height, width, web_thick, flange_thick);
            Some(flange.max(web))
        }
        SectionShape::SteelBox {
            height,
            width,
            thick,
            horizontal_thick,
            ..
        } => Some((height / thick).max(width / horizontal_thick)),
        SectionShape::SteelChannel {
            height,
            width,
            web_thick,
            flange_thick,
        } => {
            let flange = ratio(width, flange_thick)?;
            let web = ratio(height - 2.0 * flange_thick, web_thick)?;
            Some(flange.max(web))
        }
        SectionShape::SteelTee {
            height,
            width,
            web_thick,
            flange_thick,
        } => {
            let flange = ratio(width, flange_thick)?;
            let web = ratio(height - flange_thick, web_thick)?;
            Some(flange.max(web))
        }
        SectionShape::SteelAngle {
            leg_a,
            leg_b,
            thick,
        } => ratio(leg_a.max(leg_b), thick),
        SectionShape::SteelPipe { outer_dia, thick } => {
            (outer_dia.is_finite() && thick > 0.0 && outer_dia > 2.0 * thick)
                .then_some(outer_dia / thick)
        }
        SectionShape::SteelFlatBar { .. }
        | SectionShape::SteelRoundBar { .. }
        | SectionShape::RcBeamRect { .. }
        | SectionShape::RcColumnRect { .. }
        | SectionShape::RcColumnCircle { .. }
        | SectionShape::RcWall { .. }
        | SectionShape::RcSlab { .. } => None,
    }
}
