use sepika_core::model::Model;
use sepika_core::section_shape::{RebarSize, SectionShape, StandardRebar};

pub fn model() -> Model {
    let mut model = super::rc_beam::model(false);
    let Some(SectionShape::RcBeamRect { rebar, .. }) = &mut model.sections[0].shape else {
        unreachable!()
    };
    rebar.main_dia = RebarSize::Standard(StandardRebar::D19);
    rebar.stirrup.dia = RebarSize::Standard(StandardRebar::D10);
    model
}
