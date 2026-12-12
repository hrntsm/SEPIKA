use serde::{Deserialize, Serialize};

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub(crate) struct RcBeamConfirmation {
    q0_kn: [String; 2],
    envelope: bool,
    by_axis: [[Direction; 2]; 2],
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
struct Direction {
    input: DirectionInput,
    confirmed: Option<String>,
}

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
struct DirectionInput {
    step: u32,
    i_top: Option<bool>,
    bounds_kn_m: [String; 2],
    bars_and_anchorage: bool,
    support_transfer: bool,
    mechanism: bool,
    reference: String,
}

#[cfg(any(feature = "gui", test))]
mod check;
