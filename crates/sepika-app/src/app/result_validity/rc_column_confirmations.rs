use super::HoldingEvaluationInput;
use sepika_core::ids::ElemId;
use sepika_job::holding::confirmation::{confirmation, ColumnInputs};
#[cfg(test)]
use sepika_job::holding::confirmation::{
    BondLayerInput, CheckFinding, ConfirmedCheck, RcColumnHinges,
};
pub(crate) use sepika_job::holding::confirmation::{RcColumnConfirmation, RcColumnLocalDirection};
use std::collections::BTreeMap;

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
                input.slit_wing_anchorage = false;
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
    pub fn rc_column_confirmation(
        &self,
        elem: ElemId,
        direction: RcColumnLocalDirection,
    ) -> Option<&RcColumnConfirmation> {
        confirmation(self.column_inputs()?, elem, direction)
    }

    pub(crate) fn column_inputs(&self) -> Option<&ColumnInputs> {
        self.rc_column_confirmations.0.get(&self.column_step())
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

use crate::app::App;
use sepika_core::model::Model;
use sepika_core::section_shape::SectionShape;
use sepika_design_jp::MemberKind;
use sepika_solver::nonlinear::pushover::story_response::{EvaluationPoint, EvaluationPurpose};

impl App {
    pub(crate) fn rc_column_points(
        &self,
        dir: sepika_solver::statics::analysis::SeismicDir,
    ) -> Vec<(usize, EvaluationPoint)> {
        let Some(bundle) = self.core.scoped.results.as_ref() else {
            return Vec::new();
        };
        bundle
            .holding_evaluations
            .iter()
            .enumerate()
            .filter(|(_, input)| input.point.direction == dir)
            .filter(|(_, input)| self.holding_evaluation_is_current(input))
            .filter(|(_, input)| {
                sepika_job::holding::points::rc_wall_shear_limit_reason(&input.run).is_none()
            })
            .map(|(index, input)| {
                let point = self
                    .earlier_other_collapse_for_run(&input.run)
                    .ok()
                    .flatten()
                    .filter(|_| input.point.purpose == EvaluationPurpose::Ds)
                    .map_or_else(|| input.point.clone(), |other| other.point.clone());
                (index, point)
            })
            .collect()
    }
}

impl HoldingEvaluationInput {
    pub(crate) fn rc_columns<'a>(
        &self,
        model: &'a Model,
        point: &EvaluationPoint,
    ) -> Vec<(ElemId, &'a str, &'a SectionShape)> {
        let Ok(record) = sepika_design_jp::secondary::holding_capacity::confirmed_response(
            &self.run,
            point,
            self.point.purpose,
        ) else {
            return Vec::new();
        };
        record
            .members
            .iter()
            .filter_map(|member| {
                rc_column_section(model, member.elem)
                    .map(|(name, shape)| (member.elem, name, shape))
            })
            .collect()
    }

    /// 同一評価点の確定済み付着不適合を保護し、変更した場合に true を返す。
    pub(crate) fn update_rc_column(
        &mut self,
        step: u32,
        elem: ElemId,
        directions: [RcColumnConfirmation; 2],
    ) -> bool {
        let existing = self
            .rc_column_confirmations
            .0
            .get(&step)
            .and_then(|columns| columns.get(&elem));
        let default = <[RcColumnConfirmation; 2]>::default();
        let previous = existing.unwrap_or(&default);
        if previous == &directions
            || previous.iter().zip(&directions).any(|(old, new)| {
                old.detailed_bond_failure_basis().is_some()
                    && old.detailed_bond != new.detailed_bond
            })
        {
            return false;
        }
        let columns = self.rc_column_confirmations.0.entry(step).or_default();
        if directions == default {
            columns.remove(&elem);
        } else {
            columns.insert(elem, directions);
        }
        true
    }
}

fn rc_column_section(model: &Model, elem_id: ElemId) -> Option<(&str, &SectionShape)> {
    let elem = model.element(elem_id)?;
    if MemberKind::try_of_element(elem, model).ok()? != MemberKind::Column {
        return None;
    }
    let section = model.section(elem.section?)?;
    match section.shape.as_ref()? {
        shape @ (SectionShape::RcColumnRect { .. } | SectionShape::RcColumnCircle { .. }) => {
            Some((&section.name, shape))
        }
        _ => None,
    }
}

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
}
