use sepika_core::{
    ids::ElemId,
    model::{Model, Section},
};
use sepika_design_jp::design_position::{CheckPosition, CheckPositions};

pub struct CheckPositionLabels<'a>(CheckPositions<'a>);

impl<'a> CheckPositionLabels<'a> {
    pub fn new(model: &'a Model) -> Self {
        Self(CheckPositions::new(model))
    }

    /// 検定位置 ξ に対応する断面を返す。一般RC大梁は内法の四分点で区分する。
    pub fn section_at(&self, id: ElemId, xi: f64) -> Option<&'a Section> {
        self.0.section_at(id, xi)
    }

    pub fn name(&self, id: ElemId, xi: f64) -> Option<&'static str> {
        Some(match self.0.classify(id, xi)? {
            CheckPosition::IEnd => "i端",
            CheckPosition::Center => "中央",
            CheckPosition::JEnd => "j端",
        })
    }

    pub fn display(&self, id: ElemId, xi: f64) -> String {
        self.name(id, xi)
            .map_or_else(|| format!("ξ={xi:.3}"), |name| name.to_owned())
    }

    pub fn detail(&self, id: ElemId, xi: f64) -> String {
        self.name(id, xi).map_or_else(
            || format!("ξ={xi:.3}"),
            |name| format!("{name} (ξ={xi:.3})"),
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn girder_names_ordinary_faces_and_center() {
        let mut model: Model = serde_json::from_str(include_str!(
            "../../tests/fixtures/member_load_direction_rc.json"
        ))
        .unwrap();
        let elem = &mut model.elements[0];
        let id = elem.id;
        elem.rigid_zone.face_i = Some(600.0);
        elem.rigid_zone.face_j = Some(1200.0);
        let labels = CheckPositionLabels::new(&model);
        for (xi, name) in [
            (0.1, Some("i端")),
            (0.5, Some("中央")),
            (0.8, Some("j端")),
            (0.0, None),
            (0.45, None),
        ] {
            assert_eq!(labels.name(id, xi), name, "{xi}");
        }
    }

    #[test]
    fn girder_uses_end_labels_for_faces_at_or_beyond_midspan() {
        let mut model: Model = serde_json::from_str(include_str!(
            "../../tests/fixtures/member_load_direction_rc.json"
        ))
        .unwrap();
        let id = model.elements[0].id;
        model.elements[0].rigid_zone.face_i = Some(0.0);
        model.elements[0].rigid_zone.face_j = Some(4000.0);
        let labels = CheckPositionLabels::new(&model);
        assert_eq!(labels.name(id, 1.0 / 3.0), Some("j端"));
        assert_eq!(labels.name(id, 0.5), Some("中央"));

        model.elements[0].rigid_zone.face_j = Some(3000.0);
        let labels = CheckPositionLabels::new(&model);
        assert_eq!(labels.name(id, 0.5), Some("j端"));
    }
}
