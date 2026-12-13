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

use super::HoldingEvaluationInput;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Default, serde::Serialize, serde::Deserialize)]
pub(crate) enum RcColumnHinges {
    #[default]
    Unconfirmed,
    BothEnds,
    OneEndWithOtherElastic,
    NeitherEnd,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum RcColumnLocalDirection {
    Y,
    Z,
}

impl RcColumnLocalDirection {
    fn index(self) -> usize {
        match self {
            Self::Y => 0,
            Self::Z => 1,
        }
    }
}

#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
struct ConfirmedCheck {
    finding: CheckFinding,
    basis: String,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
enum CheckFinding {
    #[default]
    Unconfirmed,
    FailurePrevented,
    BrittleFailure,
}

#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
struct BondLayerInput {
    confirmed: bool,
    clear_spacing_mm: f64,
    minimum_cover_mm: f64,
    splitting_plane_bar_count: u32,
    transverse_area_mm2: f64,
    transverse_spacing_mm: f64,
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
    fn basis_for(&self, finding: CheckFinding) -> Option<&str> {
        let basis = self.basis.trim();
        (self.finding == finding && !basis.is_empty()).then_some(basis)
    }
}

#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub(crate) struct RcColumnConfirmation {
    through_main_bars: bool,
    spiral_anchorage: bool,
    hinges: RcColumnHinges,
    hinge_basis: String,
    compression: ConfirmedCheck,
    detailed_bond: ConfirmedCheck,
    bond_layer_inputs: [Vec<BondLayerInput>; 2],
}

impl RcColumnConfirmation {
    pub(super) fn bond_conditions(&self) -> Option<impl serde::Serialize + '_> {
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

    pub(crate) fn through_main_bars_confirmed(&self) -> bool {
        self.through_main_bars
    }

    pub(crate) fn spiral_anchorage_confirmed(&self) -> bool {
        self.spiral_anchorage
    }

    pub(crate) fn confirmed_hinges(&self) -> RcColumnHinges {
        if self.hinge_basis.trim().is_empty() {
            RcColumnHinges::Unconfirmed
        } else {
            self.hinges
        }
    }

    pub(crate) fn hinge_basis(&self) -> Option<&str> {
        (self.confirmed_hinges() != RcColumnHinges::Unconfirmed).then(|| self.hinge_basis.trim())
    }

    pub(crate) fn compression_basis(&self) -> Option<&str> {
        self.compression.basis_for(CheckFinding::FailurePrevented)
    }

    pub(crate) fn detailed_bond_basis(&self) -> Option<&str> {
        self.detailed_bond.basis_for(CheckFinding::FailurePrevented)
    }

    pub(crate) fn compression_failure_basis(&self) -> Option<&str> {
        self.compression.basis_for(CheckFinding::BrittleFailure)
    }

    pub(crate) fn detailed_bond_failure_basis(&self) -> Option<&str> {
        self.detailed_bond.basis_for(CheckFinding::BrittleFailure)
    }

    pub(crate) fn compression_confirmed(&self) -> bool {
        self.compression_basis().is_some()
    }

    pub(crate) fn detailed_bond_confirmed(&self) -> bool {
        self.detailed_bond_basis().is_some()
    }

    fn detailed_bond_yielding(&self) -> Option<RcUltimateThroughBarYield> {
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

    pub(crate) fn detailed_bond_layers(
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

type ColumnInputs = BTreeMap<ElemId, [RcColumnConfirmation; 2]>;

#[derive(Clone, Debug, Default, serde::Serialize, serde::Deserialize)]
pub(super) struct RcColumnConfirmations(BTreeMap<u32, ColumnInputs>);

impl RcColumnConfirmations {
    pub(super) fn retain_bond_inputs(&mut self, step: u32) {
        let Some(columns) = self.0.get_mut(&step) else {
            return;
        };
        columns.retain(|_, directions| {
            for input in directions.iter_mut() {
                input.compression = Default::default();
                input.spiral_anchorage = false;
                if input.detailed_bond_failure_basis().is_none() {
                    input.detailed_bond = Default::default();
                }
            }
            *directions != <[RcColumnConfirmation; 2]>::default()
        });
        if columns.is_empty() {
            self.0.remove(&step);
        }
    }
}

impl HoldingEvaluationInput {
    pub(super) fn column_step(&self) -> u32 {
        self.other_collapse
            .as_ref()
            .map_or(self.point.step, |other| {
                self.point.step.min(other.point.step)
            })
    }

    #[cfg(test)]
    fn test_columns_mut(&mut self) -> &mut ColumnInputs {
        let step = self.column_step();
        self.rc_column_confirmations.0.entry(step).or_default()
    }

    /// 採用点に保存した、当該柱・局所方向の設計者確認を返す。
    pub(crate) fn rc_column_confirmation(
        &self,
        elem: ElemId,
        direction: RcColumnLocalDirection,
    ) -> Option<&RcColumnConfirmation> {
        self.rc_column_confirmations
            .0
            .get(&self.column_step())?
            .get(&elem)
            .map(|directions| &directions[direction.index()])
            .filter(|confirmation| **confirmation != RcColumnConfirmation::default())
    }

    #[cfg(test)]
    pub(crate) fn test_column_bond_failure(&mut self, elem: ElemId) {
        let directions = self.test_columns_mut().entry(elem).or_default();
        directions[RcColumnLocalDirection::Y.index()].detailed_bond = ConfirmedCheck {
            finding: CheckFinding::BrittleFailure,
            basis: "付着割裂の別途照査表 A-6 不適合".into(),
        };
    }

    #[cfg(test)]
    pub(crate) fn test_column_bond_layers(
        &mut self,
        elem: ElemId,
        direction: RcColumnLocalDirection,
        hinges: RcColumnHinges,
        spacing_mm: f64,
    ) {
        let inputs = self.test_columns_mut().entry(elem).or_default();
        inputs[direction.index()] = RcColumnConfirmation {
            through_main_bars: true,
            hinges,
            hinge_basis: "採用点の曲げ降伏確認表".into(),
            bond_layer_inputs: std::array::from_fn(|_| {
                vec![BondLayerInput {
                    confirmed: true,
                    clear_spacing_mm: spacing_mm,
                    minimum_cover_mm: 40.0,
                    splitting_plane_bar_count: 2,
                    ..Default::default()
                }]
            }),
            ..Default::default()
        };
    }

    #[cfg(test)]
    pub(crate) fn test_confirm_through_main_bars(
        &mut self,
        elem: ElemId,
        direction: RcColumnLocalDirection,
    ) {
        let directions = self.test_columns_mut().entry(elem).or_default();
        directions[direction.index()].through_main_bars = true;
    }
}

#[cfg(feature = "gui")]
mod gui;

#[cfg(test)]
mod tests {
    use super::*;
    use sepika_core::result_contract::{ANALYSIS_CONTRACT_VERSION, DESIGN_CONTRACT_VERSION};
    use sepika_solver::nonlinear::pushover::story_response::EvaluationPurpose;
    use sepika_solver::statics::analysis::SeismicDir;

    #[test]
    fn unrelated_checks_and_edited_descriptions_do_not_remove_a_bond_failure() {
        use crate::app::rc_wall_side_column_tests::{fixture::input_model, wall_app};
        use sepika_design_jp::ultimate::RcBondAdoption;
        use sepika_solver::nonlinear::pushover::PushoverSign;
        let mut app = wall_app(input_model());
        app.run_seismic(SeismicDir::X);
        app.run_pushover();
        crate::app::tests::select_holding_points(&mut app);
        app.adopt_holding_evaluation(EvaluationPurpose::Ds).unwrap();
        let elem = ElemId(0);
        let confirmations = app
            .core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .holding_evaluations[0]
            .test_columns_mut();
        let local = &mut confirmations.entry(elem).or_default()[0];
        local.hinges = RcColumnHinges::NeitherEnd;
        local.hinge_basis = "塑性ヒンジの確認表 A-1".into();
        app.fail_test_rc_bond(elem);
        let saved = &mut app
            .core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .holding_evaluations[0];
        let local = &mut saved.test_columns_mut().entry(elem).or_default()[0];
        local.hinge_basis.push_str("（追記）");
        local.compression = ConfirmedCheck {
            finding: CheckFinding::FailurePrevented,
            basis: "圧縮破壊の照査表 B-3".into(),
        };
        local.detailed_bond = ConfirmedCheck {
            finding: CheckFinding::FailurePrevented,
            basis: "付着の照査表 A-7".into(),
        };
        saved.point.selection_reason.push_str("（追記）");
        saved.point.member_capacities_n.clear();
        app.confirm_test_rc_bonds();
        assert!(matches!(
            app.rc_bond_adoptions(SeismicDir::X, PushoverSign::Positive)
                .for_member(elem),
            RcBondAdoption::Failed(_)
        ));
    }

    #[test]
    fn rc_column_confirmation_is_saved_for_only_its_adopted_point_member_and_local_direction() {
        let mut app = super::super::tests::ready();
        let ds = EvaluationPurpose::Ds;
        let capacity = EvaluationPurpose::HoldingCapacity;
        app.adopt_holding_evaluation(ds).unwrap();
        app.adopt_holding_evaluation(capacity).unwrap();
        let elem = ElemId(0);
        let input = app
            .core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .holding_evaluations
            .iter_mut()
            .find(|input| input.point.purpose == ds)
            .unwrap();
        let adopted_step = input.point.step;
        input.test_confirm_through_main_bars(elem, RcColumnLocalDirection::Y);
        let confirmation = &mut input.test_columns_mut().entry(elem).or_default()[0];
        confirmation.hinges = RcColumnHinges::BothEnds;
        confirmation.detailed_bond.basis = "付着照査表 A-6".into();
        assert_eq!(confirmation.confirmed_hinges(), RcColumnHinges::Unconfirmed);
        assert!(!confirmation.detailed_bond_confirmed());
        assert!(confirmation.detailed_bond_failure_basis().is_none());
        confirmation.compression.finding = CheckFinding::BrittleFailure;
        confirmation.compression.basis = " \t ".into();
        assert!(confirmation.compression_failure_basis().is_none());
        confirmation.hinge_basis = "両柱端の曲げ降伏照査表 A-2".into();
        confirmation.detailed_bond.finding = CheckFinding::FailurePrevented;
        confirmation.compression.basis = "圧縮破壊の照査表 A-7".into();
        app.adopt_holding_evaluation(ds).unwrap();

        let (restored, path) = crate::app::result_contract_tests::restore(
            &app,
            Some(ANALYSIS_CONTRACT_VERSION),
            Some(DESIGN_CONTRACT_VERSION),
            "rc-column-confirmation",
        );
        std::fs::remove_file(path).unwrap();
        for input in &restored.core.scoped.results.unwrap().holding_evaluations {
            let confirmed = input.rc_column_confirmation(elem, RcColumnLocalDirection::Y);
            if input.point.purpose == ds {
                let confirmed = confirmed.unwrap();
                assert_eq!(input.point.step, adopted_step);
                assert!(confirmed.through_main_bars_confirmed());
                assert_eq!(confirmed.hinge_basis(), Some("両柱端の曲げ降伏照査表 A-2"));
                assert_eq!(confirmed.confirmed_hinges(), RcColumnHinges::BothEnds);
                assert_eq!(confirmed.detailed_bond_basis(), Some("付着照査表 A-6"));
                assert_eq!(
                    confirmed.compression_failure_basis(),
                    Some("圧縮破壊の照査表 A-7")
                );
                assert!(confirmed.compression_basis().is_none());
                assert!(confirmed.detailed_bond_failure_basis().is_none());
            } else {
                assert!(confirmed.is_none());
            }
            assert!(input
                .rc_column_confirmation(elem, RcColumnLocalDirection::Z)
                .is_none());
            assert!(input
                .rc_column_confirmation(ElemId(1), RcColumnLocalDirection::Y)
                .is_none());
        }

        let run = app
            .core
            .scoped
            .results
            .as_mut()
            .unwrap()
            .pushover_x
            .as_mut()
            .unwrap();
        let other_step = run
            .capacity_curve
            .iter()
            .find(|point| point.step != adopted_step)
            .unwrap()
            .step;
        let original = run.ds_evaluation.clone();
        run.ds_evaluation = Some(
            run.evaluation_point(ds, SeismicDir::X, other_step, "別の設計評価点".into())
                .unwrap(),
        );
        app.adopt_holding_evaluation(ds).unwrap();
        let bundle = app.core.scoped.results.as_mut().unwrap();
        assert!(bundle.holding_evaluations.iter().all(|input| input
            .rc_column_confirmation(elem, RcColumnLocalDirection::Y)
            .is_none()));
        bundle.pushover_x.as_mut().unwrap().ds_evaluation = original;
        app.adopt_holding_evaluation(ds).unwrap();
        let bundle = app.core.scoped.results.as_ref().unwrap();
        let restored = bundle
            .holding_evaluations
            .iter()
            .find(|input| input.point.purpose == ds)
            .unwrap()
            .rc_column_confirmation(elem, RcColumnLocalDirection::Y)
            .unwrap();
        assert!(restored.through_main_bars_confirmed());
        assert_eq!(restored.confirmed_hinges(), RcColumnHinges::BothEnds);
        assert!(restored.compression_failure_basis().is_none());
        assert!(restored.detailed_bond_basis().is_none());
    }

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
