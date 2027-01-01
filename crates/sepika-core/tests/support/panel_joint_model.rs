use crate::frame_members::{beam, node};
use sepika_core::ids::SectionId;
use sepika_core::model::{ElementData, Model};
use sepika_core::section_shape::SectionShape;

pub(crate) fn member(id: u32, i: u32, j: u32, section: u32) -> ElementData {
    let mut element = beam(id, i, j);
    element.section = Some(SectionId(section));
    if section == 1 {
        element.local_axis.ref_vector = [1.0, 0.0, 0.0];
    }
    element
}

pub(crate) fn l_frame_geometry() -> Model {
    Model {
        nodes: vec![
            node(0, [0.0, 0.0, 3000.0]),
            node(1, [6000.0, 0.0, 3000.0]),
            node(2, [0.0; 3]),
        ],
        elements: vec![member(0, 0, 1, 0), member(1, 2, 0, 1)],
        ..Default::default()
    }
}

pub(crate) fn h_col() -> SectionShape {
    SectionShape::SteelH {
        root_r: Some(0.0),
        height: 400.0,
        width: 400.0,
        web_thick: 13.0,
        flange_thick: 21.0,
    }
}

pub(crate) fn h_beam() -> SectionShape {
    SectionShape::SteelH {
        root_r: Some(0.0),
        height: 600.0,
        width: 200.0,
        web_thick: 11.0,
        flange_thick: 17.0,
    }
}

pub(crate) fn rc_rect_shape(width_mm: f64, depth_mm: f64) -> SectionShape {
    use sepika_core::section_shape::{RcRectColumnRebar, RectColumnHoop};
    SectionShape::RcColumnRect {
        b: width_mm,
        d: depth_mm,
        rebar: RcRectColumnRebar {
            main_dia: sepika_core::section_shape::RebarSize::DiameterMm(25.0),
            x: vec![4],
            y: vec![4],
            cover: 40.0,
            hoop: RectColumnHoop {
                dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                pitch: 100.0,
                legs_x: 2,
                legs_y: 2,
            },
        },
    }
}
