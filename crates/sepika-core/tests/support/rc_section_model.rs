use sepika_core::section_shape::{
    BeamStirrup, CircleColumnHoop, CircleColumnHoopKind, RcBeamRebar, RcCircleColumnRebar,
    RcRectColumnRebar, RebarSize, RectColumnHoop, SectionShape,
};

#[derive(Clone, Copy)]
pub(crate) enum RcKind {
    Beam,
    RectColumn,
    CircleColumn,
}

impl RcKind {
    pub(crate) fn shape(self, extra_depth_mm: f64) -> SectionShape {
        match self {
            Self::Beam => SectionShape::RcBeamRect {
                b: 300.0,
                d: 500.0 + extra_depth_mm,
                rebar: RcBeamRebar {
                    main_dia: RebarSize::DiameterMm(22.0),
                    top: vec![3],
                    bottom: vec![4],
                    cover: 40.0,
                    stirrup: BeamStirrup {
                        dia: RebarSize::DiameterMm(10.0),
                        pitch: 150.0,
                        legs: 2,
                    },
                },
            },
            Self::RectColumn => SectionShape::RcColumnRect {
                b: 600.0,
                d: 600.0 + extra_depth_mm,
                rebar: RcRectColumnRebar {
                    main_dia: RebarSize::DiameterMm(19.0),
                    x: vec![4],
                    y: vec![4],
                    cover: 40.0,
                    hoop: RectColumnHoop {
                        dia: RebarSize::DiameterMm(10.0),
                        pitch: 150.0,
                        legs_x: 2,
                        legs_y: 2,
                    },
                },
            },
            Self::CircleColumn => SectionShape::RcColumnCircle {
                d: 600.0 + extra_depth_mm,
                rebar: RcCircleColumnRebar {
                    main_dia: RebarSize::DiameterMm(19.0),
                    count: 12,
                    cover: 40.0,
                    hoop: CircleColumnHoop {
                        kind: CircleColumnHoopKind::Other,
                        dia: RebarSize::DiameterMm(10.0),
                        pitch: 150.0,
                    },
                },
            },
        }
    }
}
