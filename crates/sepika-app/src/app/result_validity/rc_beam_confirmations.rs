use serde::{Deserialize, Serialize};

#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct RcBeamConfirmation {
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
pub struct DirectionInput {
    pub step: u32,
    pub i_top: Option<bool>,
    pub bounds_kn_m: [String; 2],
    pub bars_and_anchorage: bool,
    pub support_transfer: bool,
    pub mechanism: bool,
    pub reference: String,
}

mod check;
pub use check::{beam_faces, beam_shear_diagnostics, face_positions, BeamFaces, Evidence};

#[cfg(any(test, feature = "test-support"))]
pub use check::fixture;
