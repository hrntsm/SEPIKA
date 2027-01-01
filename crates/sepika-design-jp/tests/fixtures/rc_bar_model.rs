use crate::rc_rebar_model::{beam_rebar, circle_rebar, rect_column_rebar};
use sepika_core::section_shape::SectionShape;

pub(crate) fn beam_shape(top: Vec<u32>, bottom: Vec<u32>) -> SectionShape {
    SectionShape::RcBeamRect {
        b: 400.0,
        d: 600.0,
        rebar: beam_rebar(top, bottom),
    }
}

pub(crate) fn column_rect_shape(x: Vec<u32>, y: Vec<u32>) -> SectionShape {
    rectangular_column(600., 700., 3, x, y)
}

pub(crate) fn rectangular_column(
    b_mm: f64,
    d_mm: f64,
    legs_y: u32,
    x: Vec<u32>,
    y: Vec<u32>,
) -> SectionShape {
    SectionShape::RcColumnRect {
        b: b_mm,
        d: d_mm,
        rebar: rect_column_rebar(x, y, legs_y),
    }
}

pub(crate) fn column_circle_shape(count: u32, pitch_mm: f64) -> SectionShape {
    SectionShape::RcColumnCircle {
        d: 600.0,
        rebar: circle_rebar(count, pitch_mm),
    }
}
