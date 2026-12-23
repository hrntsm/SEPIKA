//! **終局検定（保有水平耐力計算における部材の終局強度検定）**。
//!
//! 矩形RC梁・柱では、確定総応答による終局せん断と、大地震時の付着応力度・
//! カットオフ筋の必要延長を照査する。円形RC柱は軸・曲げの終局耐力を扱う。
//!
//! 柱梁接合部の終局耐力は [`crate::ultimate::joint`] を参照。

#[cfg(test)]
use crate::MemberKind;
#[cfg(test)]
use sepika_core::model::Model;

pub mod beam_bond_input;
mod brittle;
pub use brittle::brittle_shear_ratios;
pub mod joint;
pub mod rc_axial;
mod rc_bond;

mod demand_diagnostic;
mod options;
mod pushover;
pub use pushover::member_demand_from_pushover;
mod rc_beam_bond_groups;
mod rc_beam_bond_layers;
mod rc_beam_bond_stresses;
mod rc_beam_cutoff;
mod rc_beam_hinge_shear;
mod rc_check;
#[allow(dead_code)]
pub(crate) mod rc_props;
mod rc_strength;

pub use joint::{
    joint_fj, joint_kappa, rc_joint_ultimate, RcJointUltimateInput, RcJointUltimateResult,
};
pub use options::{
    MemberDemand, StaticBeamBending, StaticBeamHingeMechanism, UltimateDemandMode,
    UltimateShearOptions,
};
pub use rc_axial::{
    rc_axial_margin, rc_column_axial_ultimate, RcAxialUltimate, RcColumnAxialCheck,
};
pub use rc_beam_bond_groups::*;
pub use rc_beam_bond_layers::{
    RcUltimateBeamBondLayer, RcUltimateBeamBondLayerCheck, RcUltimateBeamThroughBond,
    RcUltimateBeamThroughBondCheck,
};
pub use rc_beam_bond_stresses::{rc_beam_bond_stresses, RcBeamBondBarStress, RcBeamBondStation};
pub use rc_beam_cutoff::*;
pub use rc_beam_hinge_shear::{
    RcUltimateBeamHingeShear, RcUltimateBeamHingeShearChecks, RcUltimateBeamHingeShearDemand,
    RcUltimateBeamHingeShearDirectionDemand,
};
pub use rc_bond::{
    RcUltimateBeamBondChecks, RcUltimateBeamBondDemand, RcUltimateBeamBondDirectionCheck,
    RcUltimateBeamBondDirectionDemand, RcUltimateBeamBondSection, RcUltimateBeamBondTensionSide,
    RcUltimateBondAxis, RcUltimateBondBar, RcUltimateBondConfinement, RcUltimateBondDemand,
    RcUltimateBondElasticStress, RcUltimateBondInput, RcUltimateBondMomentDistribution,
    RcUltimateBondPlacement, RcUltimateBondRow, RcUltimateBondStress,
    RcUltimateBondTransverseRebar, RcUltimateCutoffBarStress, RcUltimateThroughBarYield,
};
pub use rc_check::{
    collect_rc_ultimate_checks, collect_rc_ultimate_checks_with_cutoffs, rc_ultimate_kind,
    BondFinding, RcBondAdoption, RcUltimateSectionCheck, UltimateCheck,
};
pub use rc_strength::biaxial_margin;

#[cfg(test)]
mod tests;

#[cfg(test)]
mod gravity_demand_contract_tests;
