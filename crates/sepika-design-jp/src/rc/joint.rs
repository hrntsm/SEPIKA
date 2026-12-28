//! RC柱梁接合部の面内せん断の算定。

use sepika_core::units::ConcreteClass;

/// 梁・柱の連続性に基づく柱梁接合部の形状区分。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum JointShape {
    /// 十字形。
    Cross,
    /// T形。
    Tee,
    /// ト形。
    Knee,
    /// L形。
    Corner,
}

impl JointShape {
    pub(crate) fn label(self) -> &'static str {
        match self {
            Self::Cross => "十字形",
            Self::Tee => "T形",
            Self::Knee => "ト形",
            Self::Corner => "L形",
        }
    }

    pub(crate) fn factor(self) -> f64 {
        match self {
            Self::Cross => 10.0,
            Self::Tee => 7.0,
            Self::Knee => 5.0,
            Self::Corner => 3.0,
        }
    }
}

pub(crate) struct YieldingBeamEnd {
    pub tension_n: f64,
    pub lever_arm_mm: f64,
    pub center_span_mm: f64,
    pub clear_span_mm: Option<f64>,
}

pub(crate) struct JointShearDemand {
    pub shear_n: f64,
    pub formula: &'static str,
    pub coefficients: Vec<f64>,
}

pub(crate) fn pinned_base_demand(
    ends: &[YieldingBeamEnd],
) -> Result<JointShearDemand, &'static str> {
    let shear_n = ends.iter().map(|e| e.tension_n).sum::<f64>();
    if !shear_n.is_finite() || shear_n <= 0.0 {
        return Err("基礎梁の降伏引張力の和が有限な正値になりません");
    }
    Ok(JointShearDemand {
        shear_n,
        formula: "基礎梁の降伏引張力の和（柱せん断力の控除なし）",
        coefficients: vec![0.0; ends.len()],
    })
}

pub(crate) fn joint_shear_demand(
    ends: &[YieldingBeamEnd],
    column_height_mm: f64,
    column_depth_mm: f64,
    use_individual_coefficients: bool,
) -> Result<JointShearDemand, &'static str> {
    let valid_coefficient = |value: f64| value.is_finite() && 0.0 < value && value < 1.0;
    let ordinary_exterior = ends.len() == 1 && !use_individual_coefficients;
    let mut coefficients: Vec<_> = if ordinary_exterior {
        Vec::new()
    } else {
        ends.iter()
            .map(|end| {
                let clear_span_mm = end
                    .clear_span_mm
                    .ok_or("式（解15.32）に必要な梁の内法長さを確認できません")?;
                Ok(end.lever_arm_mm * (end.center_span_mm / clear_span_mm) / column_height_mm)
            })
            .collect::<Result<_, &str>>()?
    };
    let count = ends.len() as f64;
    let j_mm = ends.iter().map(|end| end.lever_arm_mm).sum::<f64>() / count;
    let span_mm = ends.iter().map(|end| end.center_span_mm).sum::<f64>() / count;
    let common = j_mm / (column_height_mm * (1.0 - column_depth_mm / span_mm));
    let use_common = !use_individual_coefficients
        && (ordinary_exterior
            || (valid_coefficient(common)
                && coefficients
                    .iter()
                    .all(|coefficient| roundoff_equal(common, *coefficient))));
    let (shear_n, formula) = if use_common {
        if !valid_coefficient(common) {
            return Err("式（15.11）の補正係数が有限な0超1未満の値になりません");
        }
        coefficients = vec![common; ends.len()];
        let sum_tension_n: f64 = ends.iter().map(|end| end.tension_n).sum();
        (sum_tension_n * (1.0 - common), "式（15.11）")
    } else {
        if !coefficients.iter().copied().all(valid_coefficient) {
            return Err("式（解15.32）の補正係数が有限な0超1未満の値になりません");
        }
        (
            ends.iter()
                .zip(&coefficients)
                .map(|(end, coefficient)| end.tension_n * (1.0 - coefficient))
                .sum(),
            "式（解15.32）",
        )
    };
    if !shear_n.is_finite() || shear_n <= 0.0 {
        return Err("降伏曲げに基づく設計用せん断力が有限な正値になりません");
    }
    Ok(JointShearDemand {
        shear_n,
        formula,
        coefficients,
    })
}

pub(crate) fn effective_joint_width(
    beam_edges_mm: [f64; 2],
    column_edges_mm: [f64; 2],
    column_depth_mm: f64,
) -> Option<f64> {
    let margins_mm = [
        beam_edges_mm[0] - column_edges_mm[0],
        column_edges_mm[1] - beam_edges_mm[1],
    ];
    if margins_mm
        .into_iter()
        .any(|margin| margin < 0.0 && !roundoff_equal(margin, 0.0))
    {
        return None;
    }
    let extra_width_mm: f64 = margins_mm
        .into_iter()
        .map(|margin| (margin.max(0.0) / 2.0).min(column_depth_mm / 4.0))
        .sum();
    Some(beam_edges_mm[1] - beam_edges_mm[0] + extra_width_mm)
}

pub(crate) fn joint_allowable_shear(
    shape: JointShape,
    fc_n_mm2: f64,
    concrete_class: ConcreteClass,
    effective_width_mm: f64,
    column_depth_mm: f64,
) -> Option<(f64, f64)> {
    let fs_n_mm2 = crate::rc::concrete_allowable_shear_class(fc_n_mm2, concrete_class, false);
    let allowable_n = shape.factor() * (fs_n_mm2 - 0.5) * effective_width_mm * column_depth_mm;
    (allowable_n.is_finite() && allowable_n > 0.0).then_some((allowable_n, fs_n_mm2))
}

pub(crate) fn roundoff_equal(a: f64, b: f64) -> bool {
    (a - b).abs() <= 32.0 * f64::EPSILON * a.abs().max(b.abs()).max(1.0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn asymmetric_beam_ends_use_their_own_center_and_clear_span() {
        let ends = [
            YieldingBeamEnd {
                tension_n: 2_253_420.0,
                lever_arm_mm: 721.0,
                center_span_mm: 8665.0,
                clear_span_mm: Some(7815.0),
            },
            YieldingBeamEnd {
                tension_n: 1_001_520.0,
                lever_arm_mm: 446.0,
                center_span_mm: 5090.0,
                clear_span_mm: Some(4265.0),
            },
        ];
        let demand = joint_shear_demand(&ends, 3900.0, 850.0, false).unwrap();
        assert_eq!(demand.formula, "式（解15.32）");
        assert!((demand.shear_n - 2_656_347.85).abs() < 0.1);
        let (allowable_n, _) =
            joint_allowable_shear(JointShape::Cross, 30.0, ConcreteClass::Normal, 850.0, 850.0)
                .unwrap();
        assert!((allowable_n - 4_949_125.0).abs() < 1e-6);
    }

    #[test]
    fn equal_corrections_use_equation_15_11_even_with_different_lever_arms() {
        let ends = [
            YieldingBeamEnd {
                tension_n: 100_000.0,
                lever_arm_mm: 440.0,
                center_span_mm: 6000.0,
                clear_span_mm: Some(5280.0),
            },
            YieldingBeamEnd {
                tension_n: 200_000.0,
                lever_arm_mm: 460.0,
                center_span_mm: 6000.0,
                clear_span_mm: Some(5520.0),
            },
        ];
        let demand = joint_shear_demand(&ends, 4000.0, 600.0, false).unwrap();
        assert_eq!(demand.formula, "式（15.11）");
        assert!((demand.shear_n - 262_500.0).abs() < 1e-8);
    }

    #[test]
    fn ordinary_exterior_beam_uses_equation_15_11_without_the_individual_correction() {
        let end = YieldingBeamEnd {
            tension_n: 1_000_000.0,
            lever_arm_mm: 500.0,
            center_span_mm: 6000.0,
            clear_span_mm: None,
        };
        let demand = joint_shear_demand(&[end], 3000.0, 600.0, false).unwrap();
        assert_eq!(demand.formula, "式（15.11）");
        assert!((demand.shear_n - 814_814.814_815).abs() < 1e-6);
    }

    #[test]
    fn eccentric_face_margins_are_individually_limited() {
        assert_eq!(
            effective_joint_width([-390.0, -90.0], [-400.0, 400.0], 600.0),
            Some(455.0)
        );
        assert_eq!(
            effective_joint_width([-390.0, 10.0], [-400.0, 0.0], 600.0),
            None
        );
    }
}
