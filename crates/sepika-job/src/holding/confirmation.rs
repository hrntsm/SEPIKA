use std::collections::BTreeMap;

use sepika_core::ids::ElemId;
use sepika_core::material_grade::{
    material_strength_factor_main_rebar, rc_standard_deformed_rebar_fy,
    rebar_material_strength_issue,
};
use sepika_core::rc_rebar_geom::RectEdge;
use sepika_design_jp::secondary::rc_column_ds_bond::{RcColumnDsBondLayer, RcColumnDsBondSection};
use sepika_design_jp::ultimate::{
    RcUltimateBondAxis, RcUltimateBondBar, RcUltimateBondConfinement, RcUltimateBondInput,
    RcUltimateBondPlacement, RcUltimateBondTransverseRebar, RcUltimateThroughBarYield,
};

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub enum RcColumnHinges {
    #[default]
    Unconfirmed,
    BothEnds,
    OneEndWithOtherElastic,
    NeitherEnd,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RcColumnLocalDirection {
    Y,
    Z,
}

impl RcColumnLocalDirection {
    pub fn index(self) -> usize {
        match self {
            Self::Y => 0,
            Self::Z => 1,
        }
    }
}

#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct ConfirmedCheck {
    pub finding: CheckFinding,
    pub basis: String,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum CheckFinding {
    #[default]
    Unconfirmed,
    FailurePrevented,
    BrittleFailure,
}

#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct BondLayerInput {
    pub confirmed: bool,
    pub clear_spacing_mm: f64,
    pub minimum_cover_mm: f64,
    pub splitting_plane_bar_count: u32,
    pub transverse_area_mm2: f64,
    pub transverse_spacing_mm: f64,
}

impl BondLayerInput {
    fn checked_confinement(&self) -> Option<RcUltimateBondConfinement> {
        let positive = |value: f64| value.is_finite() && value > 0.0;
        if !self.confirmed
            || !positive(self.clear_spacing_mm)
            || !positive(self.minimum_cover_mm)
            || self.splitting_plane_bar_count == 0
        {
            return None;
        }
        let transverse_rebar =
            if self.transverse_area_mm2 == 0.0 && self.transverse_spacing_mm == 0.0 {
                None
            } else if positive(self.transverse_area_mm2) && positive(self.transverse_spacing_mm) {
                Some(RcUltimateBondTransverseRebar {
                    area_mm2: self.transverse_area_mm2,
                    spacing_mm: self.transverse_spacing_mm,
                })
            } else {
                return None;
            };
        Some(RcUltimateBondConfinement {
            clear_spacing_mm: self.clear_spacing_mm,
            minimum_cover_mm: self.minimum_cover_mm,
            splitting_plane_bar_count: self.splitting_plane_bar_count,
            transverse_rebar,
        })
    }
}

impl ConfirmedCheck {
    pub fn basis_for(&self, finding: CheckFinding) -> Option<&str> {
        let basis = self.basis.trim();
        (self.finding == finding && !basis.is_empty()).then_some(basis)
    }
}

#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct RcColumnConfirmation {
    pub through_main_bars: bool,
    pub spiral_anchorage: bool,
    pub hinges: RcColumnHinges,
    pub hinge_basis: String,
    pub compression: ConfirmedCheck,
    pub detailed_bond: ConfirmedCheck,
    pub bond_layer_inputs: [Vec<BondLayerInput>; 2],
}

impl RcColumnConfirmation {
    pub fn bond_conditions(&self) -> Option<impl serde::Serialize + '_> {
        let hinges = self.confirmed_hinges();
        let layers = self
            .detailed_bond_yielding()
            .map(|_| &self.bond_layer_inputs);
        (self.through_main_bars || hinges != RcColumnHinges::Unconfirmed).then_some((
            self.through_main_bars,
            hinges,
            layers,
        ))
    }

    pub fn through_main_bars_confirmed(&self) -> bool {
        self.through_main_bars
    }

    pub fn spiral_anchorage_confirmed(&self) -> bool {
        self.spiral_anchorage
    }

    pub fn confirmed_hinges(&self) -> RcColumnHinges {
        if self.hinge_basis.trim().is_empty() {
            RcColumnHinges::Unconfirmed
        } else {
            self.hinges
        }
    }

    pub fn hinge_basis(&self) -> Option<&str> {
        (self.confirmed_hinges() != RcColumnHinges::Unconfirmed).then(|| self.hinge_basis.trim())
    }

    pub fn compression_basis(&self) -> Option<&str> {
        self.compression.basis_for(CheckFinding::FailurePrevented)
    }

    pub fn detailed_bond_basis(&self) -> Option<&str> {
        self.detailed_bond.basis_for(CheckFinding::FailurePrevented)
    }

    pub fn compression_failure_basis(&self) -> Option<&str> {
        self.compression.basis_for(CheckFinding::BrittleFailure)
    }

    pub fn detailed_bond_failure_basis(&self) -> Option<&str> {
        self.detailed_bond.basis_for(CheckFinding::BrittleFailure)
    }

    pub fn compression_confirmed(&self) -> bool {
        self.compression_basis().is_some()
    }

    pub fn detailed_bond_confirmed(&self) -> bool {
        self.detailed_bond_basis().is_some()
    }

    pub fn detailed_bond_yielding(&self) -> Option<RcUltimateThroughBarYield> {
        if !self.through_main_bars_confirmed() {
            return None;
        }
        match self.confirmed_hinges() {
            RcColumnHinges::BothEnds => Some(RcUltimateThroughBarYield::BothEnds),
            RcColumnHinges::OneEndWithOtherElastic => {
                Some(RcUltimateThroughBarYield::OneEndWithOtherElastic)
            }
            RcColumnHinges::NeitherEnd | RcColumnHinges::Unconfirmed => None,
        }
    }

    pub fn detailed_bond_layers(
        &self,
        section: RcColumnDsBondSection<'_>,
    ) -> Vec<RcColumnDsBondLayer> {
        let Some(yielding) = self.detailed_bond_yielding() else {
            return Vec::new();
        };
        let design_yield_stress_mpa = section.main_rebar_material.and_then(|material| {
            let fy = rc_standard_deformed_rebar_fy(material, section.rebar.main_dia)?;
            rebar_material_strength_issue(material)
                .is_none()
                .then(|| fy * material_strength_factor_main_rebar(material))
        });
        let (edges, counts) = match section.axis {
            RcUltimateBondAxis::Strong => ([RectEdge::Top, RectEdge::Bottom], &section.rebar.x),
            RcUltimateBondAxis::Weak => ([RectEdge::Left, RectEdge::Right], &section.rebar.y),
        };
        let mut layers = Vec::new();
        for (edge, layer_inputs) in edges.into_iter().zip(&self.bond_layer_inputs) {
            let effective_depth_mm = section
                .rebar
                .edge_steel_all_layers(edge, section.width_mm, section.depth_mm)
                .effective_depth_mm;
            for (layer_index, (layer, &bar_count)) in layer_inputs.iter().zip(counts).enumerate() {
                let Some(confinement) = layer.checked_confinement() else {
                    continue;
                };
                let input = RcUltimateBondInput {
                    bar: RcUltimateBondBar::Through {
                        clear_span_mm: section.clear_span_mm,
                        cutoff_unnecessary_distance_mm: None,
                        yielding,
                    },
                    axis: section.axis,
                    bar_designation_mm: section.rebar.main_dia.designation_or_diameter_mm(),
                    effective_depth_mm,
                    design_yield_stress_mpa,
                    placement: RcUltimateBondPlacement::Other,
                    confinement: Some(confinement),
                };
                layers.push(RcColumnDsBondLayer {
                    edge,
                    layer_index,
                    bar_count,
                    input,
                });
            }
        }
        layers
    }
}

pub type ColumnInputs = BTreeMap<ElemId, [RcColumnConfirmation; 2]>;

pub fn confirmation(
    columns: &ColumnInputs,
    elem: ElemId,
    direction: RcColumnLocalDirection,
) -> Option<&RcColumnConfirmation> {
    columns
        .get(&elem)
        .map(|directions| &directions[direction.index()])
        .filter(|confirmation| **confirmation != RcColumnConfirmation::default())
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn rc_column_detailed_bond_uses_confirmed_yielding_and_section_geometry() {
        use sepika_core::ids::MaterialId;
        use sepika_core::model::{Material, MaterialCategory};
        use sepika_core::section_shape::{
            RcRectColumnRebar, RebarSize, RectColumnHoop, StandardRebar,
        };
        use sepika_core::units::ConcreteClass;

        let rebar = RcRectColumnRebar {
            main_dia: RebarSize::Standard(StandardRebar::D19),
            x: vec![2, 2],
            y: vec![4],
            cover: 40.0,
            hoop: RectColumnHoop {
                dia: RebarSize::Standard(StandardRebar::D10),
                pitch: 100.0,
                legs_x: 2,
                legs_y: 2,
            },
        };
        let material = Material {
            id: MaterialId(0),
            name: "SD345".into(),
            category: MaterialCategory::Rebar,
            young: 205_000.0,
            poisson: 0.3,
            density: 0.0,
            shear: None,
            fc: None,
            fy: Some(345.0),
            concrete_class: ConcreteClass::Normal,
            strength_factor: None,
        };
        let section = RcColumnDsBondSection {
            clear_span_mm: 3_000.0,
            rebar: &rebar,
            width_mm: 500.0,
            depth_mm: 600.0,
            axis: RcUltimateBondAxis::Strong,
            fc_mpa: 30.0,
            concrete_class: ConcreteClass::Normal,
            main_rebar_material: Some(&material),
        };
        let mut confirmation = RcColumnConfirmation {
            through_main_bars: true,
            hinges: RcColumnHinges::OneEndWithOtherElastic,
            bond_layer_inputs: std::array::from_fn(|_| {
                vec![
                    BondLayerInput {
                        confirmed: true,
                        clear_spacing_mm: 60.0,
                        minimum_cover_mm: 40.0,
                        splitting_plane_bar_count: 2,
                        ..Default::default()
                    };
                    2
                ]
            }),
            ..Default::default()
        };
        assert!(confirmation.detailed_bond_layers(section).is_empty());
        confirmation.hinge_basis = "柱脚の曲げ降伏と柱頭の弾性の確認".into();
        let layers = confirmation.detailed_bond_layers(section);
        assert_eq!(layers.len(), 4);
        assert!(layers.iter().all(|layer| {
            (layer.input.effective_depth_mm - 516.75).abs() < 1e-9
                && (layer.input.design_yield_stress_mpa.unwrap() - 379.5).abs() < 1e-9
                && matches!(
                    layer.input.bar,
                    RcUltimateBondBar::Through {
                        yielding: RcUltimateThroughBarYield::OneEndWithOtherElastic,
                        ..
                    }
                )
        }));

        let single_layer_section = RcColumnDsBondSection {
            axis: RcUltimateBondAxis::Weak,
            ..section
        };
        let layers = confirmation.detailed_bond_layers(single_layer_section);
        assert_eq!(layers.len(), 2);
        assert!(layers.iter().all(|layer| {
            layer.layer_index == 0 && (layer.input.effective_depth_mm - 440.5).abs() < 1e-9
        }));
    }
}
