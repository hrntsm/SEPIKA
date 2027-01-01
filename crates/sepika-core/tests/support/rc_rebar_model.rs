use sepika_core::section_shape::{
    BeamStirrup, CircleColumnHoop, CircleColumnHoopKind, RcBeamRebar, RcCircleColumnRebar,
    RcRectColumnRebar, RebarSize, RectColumnHoop,
};

pub(crate) fn beam_rebar(top: Vec<u32>, bottom: Vec<u32>) -> RcBeamRebar {
    RcBeamRebar {
        main_dia: RebarSize::DiameterMm(22.0),
        top,
        bottom,
        cover: 40.0,
        stirrup: BeamStirrup {
            dia: RebarSize::DiameterMm(10.0),
            pitch: 100.0,
            legs: 2,
        },
    }
}

pub(crate) fn rect_column_rebar(x: Vec<u32>, y: Vec<u32>, legs_y: u32) -> RcRectColumnRebar {
    RcRectColumnRebar {
        main_dia: RebarSize::DiameterMm(22.0),
        x,
        y,
        cover: 40.0,
        hoop: RectColumnHoop {
            dia: RebarSize::DiameterMm(10.0),
            pitch: 100.0,
            legs_x: 2,
            legs_y,
        },
    }
}

#[allow(dead_code, reason = "側柱付き壁の試験は矩形柱と梁の配筋だけを使う")]
pub(crate) fn circle_rebar(count: u32, pitch_mm: f64) -> RcCircleColumnRebar {
    RcCircleColumnRebar {
        main_dia: RebarSize::DiameterMm(22.0),
        count,
        cover: 40.0,
        hoop: CircleColumnHoop {
            kind: CircleColumnHoopKind::Other,
            dia: RebarSize::DiameterMm(10.0),
            pitch: pitch_mm,
        },
    }
}
