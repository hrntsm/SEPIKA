use crate::{MemberForcesAt, QdMethod};
use serde::{Deserialize, Serialize};

/// 材軸に沿った切断側。連続断面では両側が一致する。
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum CutSide {
    I,
    J,
    Continuous,
}

impl CutSide {
    pub(crate) fn label(self) -> &'static str {
        match self {
            Self::I => "集中荷重の左側",
            Self::J => "集中荷重の右側",
            Self::Continuous => "連続断面",
        }
    }
}

/// 指定断面の存在応力。成分は N, Qy, Qz \[N\], Mx, My, Mz [N·mm] の順。
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct SectionCheck {
    pub forces: [Option<f64>; 6],
    /// S造ルート2で割増し・軸力伝達を反映した局所断面力。成分と単位は forces と同じ。
    pub amplified_forces: Option<[Option<f64>; 6]>,
    pub side: CutSide,
    pub comparison: SectionComparison,
    /// 検定時に許容値を使用しなかった理由。旧記録の欠落と区別する。
    #[serde(default)]
    pub unused_limit: Option<UnusedLimit>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub enum UnusedLimit {
    SteelInteraction {
        compression: bool,
        strong_bending: bool,
    },
    BeamZeroMoment,
    BondZeroMoment,
    BondZeroMomentAndShear,
}

/// 検定式に使用した数値。応力度は N/mm²、せん断は局所 y, z 順。未算定の値は None。
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum SectionComparison {
    RcBeamBending {
        demand_nmm: f64,
        allowable_nmm: Option<f64>,
        /// 壁を含める前の梁の参考値。総合判定には使わない。
        reference_nmm: Option<f64>,
        lever_arm: Option<bool>,
    },
    RcShear {
        demand_n: [Option<f64>; 2],
        allowable_n: [Option<f64>; 2],
        method: [Option<QdMethod>; 2],
        gravity_n: [Option<f64>; 2],
    },
    RcBond {
        demand_mpa: f64,
        allowable_mpa: Option<f64>,
        long_term: bool,
    },
    RcAxial {
        compression_n: f64,
        allowable_n: f64,
        factor: f64,
    },
    RcBiaxial {
        concrete_mpa: f64,
        concrete_limit_mpa: f64,
        steel_compression_mpa: f64,
        steel_tension_mpa: f64,
        steel_limit_mpa: f64,
        wall_ratio: f64,
        factor: f64,
    },
    RcMomentBounds {
        limits_nmm: [f64; 2],
    },
    SteelInteraction {
        axial_mpa: f64,
        strong_mpa: f64,
        weak_mpa: f64,
        compression_limit_mpa: Option<f64>,
        tension_limit_mpa: f64,
        strong_limit_mpa: Option<f64>,
        weak_limit_mpa: f64,
        effective_edges_mpa: Option<[f64; 2]>,
    },
    SteelSlenderness {
        lambda: f64,
        limit: f64,
        lower_bound: bool,
    },
    SteelStress {
        demand_mpa: f64,
        allowable_mpa: f64,
    },
    SteelCombinedShear {
        normal_mpa: f64,
        shear_mpa: f64,
        normal_limit_mpa: f64,
        shear_limit_mpa: f64,
    },
}

impl SectionCheck {
    pub(crate) fn at(forces: &MemberForcesAt, comparison: SectionComparison) -> Option<Box<Self>> {
        let unused_limit = match &comparison {
            SectionComparison::SteelInteraction {
                compression_limit_mpa,
                strong_limit_mpa,
                ..
            } if compression_limit_mpa.is_none() || strong_limit_mpa.is_none() => {
                Some(UnusedLimit::SteelInteraction {
                    compression: compression_limit_mpa.is_none(),
                    strong_bending: strong_limit_mpa.is_none(),
                })
            }
            SectionComparison::RcBeamBending {
                demand_nmm: 0.0,
                allowable_nmm: None,
                ..
            } => Some(UnusedLimit::BeamZeroMoment),
            _ => None,
        };
        Some(Box::new(Self {
            unused_limit,
            forces: forces.components(),
            amplified_forces: None,
            side: match forces.pos {
                0.0 => CutSide::J,
                1.0 => CutSide::I,
                _ => CutSide::Continuous,
            },
            comparison,
        }))
    }

    pub(crate) fn zero_bond(
        forces: &MemberForcesAt,
        long_term: bool,
        reason: UnusedLimit,
    ) -> Option<Box<Self>> {
        let mut section = Self::at(
            forces,
            SectionComparison::RcBond {
                demand_mpa: 0.,
                allowable_mpa: None,
                long_term,
            },
        )?;
        section.unused_limit = Some(reason);
        Some(section)
    }

    pub(crate) fn rc_shear(
        forces: &MemberForcesAt,
        qd: Option<&crate::SeismicQd>,
        demand_n: [Option<f64>; 2],
        allowable_n: [Option<f64>; 2],
        method: [Option<QdMethod>; 2],
    ) -> Option<Box<Self>> {
        let gravity_n = [1, 2]
            .map(|index| qd.and_then(|qd| crate::rc::gravity_component(qd, forces.pos, index)));
        Self::at(
            forces,
            SectionComparison::RcShear {
                demand_n,
                allowable_n,
                method,
                gravity_n,
            },
        )
    }
}
impl crate::CheckResult {
    pub(crate) fn uses_qd1(&self) -> bool {
        self.components
            .iter()
            .filter_map(|c| c.section.as_ref())
            .any(|s| {
                let SectionComparison::RcShear {
                    demand_n, method, ..
                } = &s.comparison
                else {
                    return false;
                };
                demand_n
                    .iter()
                    .zip(method)
                    .any(|(q, m)| q.is_some() && matches!(m, Some(QdMethod::Qd1 | QdMethod::Min)))
            })
    }

    pub(crate) fn set_cut_side(&mut self, side: CutSide) {
        for check in self
            .components
            .iter_mut()
            .filter_map(|c| c.section.as_mut())
        {
            check.side = side;
        }
    }
}
