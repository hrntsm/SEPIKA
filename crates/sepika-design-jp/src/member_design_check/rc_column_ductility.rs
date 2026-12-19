use std::collections::HashMap;

use sepika_core::face_distance::RcColumnGirderFaces;
use sepika_core::ids::ElemId;
use sepika_core::model::Model;
use sepika_core::section_shape::SectionShape;
use sepika_element::frame::beam::MemberForces;
use sepika_solver::statics::linear::RcColumnFaceEnds;
use serde::{Deserialize, Serialize};

use super::{is_rc_column_target, rc_column_faces};
use crate::design_position::{design_positions, prepared_end_positions};

/// RC柱の短期圧縮靱性推奨に対する設計者の適用判断。
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum RcColumnDuctilityApplicability {
    /// 未指定。標準値との参考比較は適否を示さない。
    #[default]
    Undetermined,
    /// 地震時に特に曲げ増大のおそれがあり、標準推奨値を用いる。
    Applicable,
    /// 設計者の判断により標準推奨の対象としない。
    NotApplicable,
    /// 実験根拠に基づく個別の上限を製品外で確認する。
    ExperimentalException,
}

/// RC柱1本の短期圧縮靱性推奨の付記。許容応力度の検定比・合否には影響しない。
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct RcColumnDuctilityAdvisory {
    pub elem: ElemId,
    pub applicability: RcColumnDuctilityApplicability,
    /// 無次元の危険断面位置（昇順）と比較結果。内力はその座標に完全一致する一意の行だけを使う。
    /// 非対象・実験根拠による例外では空。
    pub positions: Vec<(f64, RcColumnDuctilityComparison)>,
}

impl RcColumnDuctilityAdvisory {
    pub fn unavailable_count(&self) -> usize {
        self.positions
            .iter()
            .filter(|(_, result)| *result == RcColumnDuctilityComparison::Unavailable)
            .count()
    }

    /// 標準値超過と比較不能箇所を含む柱の本数。同じ柱が両方に含まれる場合がある。
    pub fn counts(advisories: &[Self]) -> (usize, usize) {
        let exceeds = advisories.iter().filter(|a| a.exceeds_standard()).count();
        let unavailable = advisories
            .iter()
            .filter(|a| a.unavailable_count() != 0)
            .count();
        (exceeds, unavailable)
    }

    /// 比較できた最大圧縮位置 ξ、応力度と標準値 [N/mm²]、標準値超過の有無。
    pub fn maximum_compression(&self) -> Option<(f64, f64, f64, bool)> {
        use RcColumnDuctilityComparison::Compared;
        self.positions
            .iter()
            .filter_map(|&(xi, result)| match result {
                Compared {
                    compression_n_per_mm2,
                    standard_n_per_mm2,
                    exceeds_standard,
                } => Some((
                    xi,
                    compression_n_per_mm2,
                    standard_n_per_mm2,
                    exceeds_standard,
                )),
                _ => None,
            })
            .max_by(|a, b| a.1.total_cmp(&b.1))
    }

    pub fn exceeds_standard(&self) -> bool {
        self.positions.iter().any(|(_, result)| {
            matches!(
                result,
                RcColumnDuctilityComparison::Compared {
                    exceeds_standard: true,
                    ..
                }
            )
        })
    }
}

/// 1危険断面位置の平均圧縮軸応力度と標準推奨値の比較。
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub enum RcColumnDuctilityComparison {
    /// 有限の軸力がゼロまたは引張。圧縮の推奨値とは比較しない。
    NoCompression,
    /// 軸力または比較に必要な量を確認できない。
    Unavailable,
    Compared {
        /// 短期圧縮軸力をコンクリート全断面積で除した応力度 [N/mm²]。
        compression_n_per_mm2: f64,
        /// 靱性のための標準推奨値 [N/mm²]。材料の許容圧縮応力度とは異なる。
        standard_n_per_mm2: f64,
        /// 丸め誤差の範囲を除いて標準推奨値を超過した場合に true。
        exceeds_standard: bool,
    },
}

pub(super) fn collect(
    model: &Model,
    member_forces: &[(ElemId, MemberForces)],
    applicability: Option<&HashMap<ElemId, RcColumnDuctilityApplicability>>,
    geometries: &HashMap<ElemId, RcColumnGirderFaces>,
    face_responses: &HashMap<ElemId, Option<&RcColumnFaceEnds>>,
) -> Vec<RcColumnDuctilityAdvisory> {
    let mut by_elem = HashMap::with_capacity(member_forces.len());
    for (id, forces) in member_forces {
        by_elem
            .entry(*id)
            .and_modify(|sample| *sample = None)
            .or_insert(Some(forces));
    }

    model
        .elements
        .iter()
        .filter(|elem| is_rc_column_target(model, elem))
        .map(|elem| {
            let state = applicability
                .and_then(|map| map.get(&elem.id))
                .copied()
                .unwrap_or_default();
            let positions = match state {
                RcColumnDuctilityApplicability::NotApplicable
                | RcColumnDuctilityApplicability::ExperimentalException => Vec::new(),
                _ => {
                    let length_mm = model.member_length(elem);
                    let forces = by_elem.get(&elem.id).copied().flatten();
                    let geometry = geometries.get(&elem.id);
                    let positions = match geometry {
                        Some(geometry) => {
                            rc_column_faces::regular_positions(geometry, elem, length_mm)
                        }
                        None => design_positions(elem, length_mm),
                    };
                    let mut demands = positions
                        .into_iter()
                        .map(|xi| {
                            let axial_n = forces.and_then(|forces| {
                                let mut samples = forces.at.iter().filter(|(pos, _)| *pos == xi);
                                let (_, local) = samples.next()?;
                                samples.next().is_none().then_some(-local[0])
                            });
                            (xi, axial_n)
                        })
                        .collect::<Vec<_>>();
                    if let Some(geometry) = geometry {
                        let prepared = prepared_end_positions(elem, length_mm);
                        for (side, end) in geometry.ends.iter().enumerate() {
                            match end {
                                Some(Ok(face)) => {
                                    let xi = face.position_mm / face.length_mm;
                                    let axial_n = rc_column_faces::response(
                                        face_responses,
                                        elem.id,
                                        side,
                                        *face,
                                    )
                                    .ok()
                                    .and_then(|forces| forces[0].as_ref().ok())
                                    .map(|n| -*n);
                                    demands.push((xi, axial_n));
                                }
                                Some(Err(_)) => {
                                    demands.push((prepared[side], None));
                                }
                                None => {}
                            }
                        }
                        demands.sort_by(|(a, _), (b, _)| a.total_cmp(b));
                    }
                    let check_positions = crate::design_position::CheckPositions::new(model);
                    demands
                        .into_iter()
                        .map(|(xi, axial_n)| {
                            let section = check_positions.section_at(elem.id, xi);
                            let area_mm2 = section
                                .and_then(|s| s.shape.as_ref())
                                .and_then(gross_concrete_area_mm2);
                            let standard_n_per_mm2 = section
                                .and_then(|s| s.material)
                                .and_then(|id| model.materials.get(id.index()))
                                .and_then(|mat| mat.fc)
                                .map(|fc| fc / 3.0)
                                .filter(|&standard| positive_finite(standard));
                            (xi, compare(axial_n, area_mm2, standard_n_per_mm2))
                        })
                        .collect()
                }
            };
            RcColumnDuctilityAdvisory {
                elem: elem.id,
                applicability: state,
                positions,
            }
        })
        .collect()
}

fn positive_finite(value: f64) -> bool {
    value.is_finite() && value > 0.0
}

fn gross_concrete_area_mm2(shape: &SectionShape) -> Option<f64> {
    let area_mm2 = match *shape {
        SectionShape::RcColumnRect { b, d, .. } if positive_finite(b) && positive_finite(d) => {
            b * d
        }
        SectionShape::RcColumnCircle { d, .. } if positive_finite(d) => {
            let radius_mm = d / 2.0;
            std::f64::consts::PI * radius_mm * radius_mm
        }
        _ => return None,
    };
    positive_finite(area_mm2).then_some(area_mm2)
}

fn compare(
    axial_n: Option<f64>,
    area_mm2: Option<f64>,
    standard_n_per_mm2: Option<f64>,
) -> RcColumnDuctilityComparison {
    use RcColumnDuctilityComparison::*;
    let Some(axial_n) = axial_n.filter(|n| n.is_finite()) else {
        return Unavailable;
    };
    if axial_n <= 0.0 {
        return NoCompression;
    }
    let (Some(area_mm2), Some(standard_n_per_mm2)) = (area_mm2, standard_n_per_mm2) else {
        return Unavailable;
    };
    let compression_n_per_mm2 = axial_n / area_mm2;
    if !positive_finite(compression_n_per_mm2) {
        return Unavailable;
    }
    let roundoff = (8.0 * f64::EPSILON) * compression_n_per_mm2.max(standard_n_per_mm2);
    Compared {
        compression_n_per_mm2,
        standard_n_per_mm2,
        exceeds_standard: compression_n_per_mm2 - standard_n_per_mm2 > roundoff,
    }
}
