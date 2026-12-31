use super::*;

#[test]
fn steel_shear_area_input_scope_and_shape_values() {
    let box_shape = |horizontal_thick, corner_r| SectionShape::SteelBox {
        height: 400.0,
        width: 300.0,
        thick: 12.0,
        horizontal_thick,
        corner_r,
    };
    for corner_r in [None, Some(5.0), Some(12.0)] {
        assert_eq!(
            box_shape(12.0, corner_r).steel_shear_areas_mm2(),
            Some((6624.0, 9024.0))
        );
    }
    for shape in [
        box_shape(16.0, Some(0.0)),
        SectionShape::SteelPipe {
            outer_dia: 100.0,
            thick: 6.0,
        },
        SectionShape::SteelChannel {
            height: 400.0,
            width: 200.0,
            web_thick: 9.0,
            flange_thick: 12.0,
        },
    ] {
        assert!(!shape.supports_steel_shear_area_input());
        assert_eq!(shape.steel_shear_areas_mm2(), None);
    }
}

#[test]
fn rc_beam_shape_has_section_properties() {
    let shape = SectionShape::RcBeamRect {
        b: 300.0,
        d: 500.0,
        rebar: RcBeamRebar {
            main_dia: crate::section_shape::RebarSize::DiameterMm(22.0),
            top: vec![3],
            bottom: vec![4],
            cover: 40.0,
            stirrup: BeamStirrup {
                dia: crate::section_shape::RebarSize::DiameterMm(10.0),
                pitch: 150.0,
                legs: 2,
            },
        },
    };
    assert_eq!(shape.calc_area(), 150_000.0);
    let section = shape.to_section(crate::ids::SectionId(0), "RCB".into());
    assert!(section.area > 0.0);
    assert_eq!(section.frame_use, None);
}

#[test]
fn rc_column_shapes_are_concrete_like() {
    let shape = SectionShape::RcColumnCircle {
        d: 600.0,
        rebar: RcCircleColumnRebar {
            main_dia: crate::section_shape::RebarSize::DiameterMm(19.0),
            count: 12,
            cover: 40.0,
            hoop: CircleColumnHoop {
                kind: crate::section_shape::CircleColumnHoopKind::Other,
                dia: crate::section_shape::RebarSize::DiameterMm(10.0),
                pitch: 150.0,
            },
        },
    };
    assert!(shape.is_concrete_like());
    assert!(shape.validate_rebar().is_ok());
}
