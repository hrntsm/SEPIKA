//! コンクリートの許容応力度・材料定数（許容圧縮・許容せん断・ヤング係数・
//! ヤング係数比 n・付着）。

use sepika_core::units::ConcreteClass;

/// コンクリートの許容圧縮応力度 fc [N/mm²]。
///
/// `長期 = Fc/3`、`短期 = 長期 × 2`（令91条）。
pub fn concrete_allowable_compression(fc: f64, long_term: bool) -> f64 {
    let long = fc / 3.0;
    if long_term {
        long
    } else {
        long * 2.0
    }
}

/// コンクリートの許容せん断応力度 fs [N/mm²]。
///
/// 長期は令91条・告1450第2の値、短期は長期の1.5倍を用いる。
pub fn concrete_allowable_shear(fc: f64, long_term: bool) -> f64 {
    let long = if fc <= 21.0 {
        fc / 30.0
    } else {
        0.49 + fc / 100.0
    };
    if long_term {
        long
    } else {
        long * 1.5
    }
}

/// コンクリート種類による許容せん断応力度の低減係数。
///
/// 軽量コンクリート1種・2種の許容せん断応力度は普通コンクリートの `0.9 倍`。
fn concrete_class_factor(class: ConcreteClass) -> f64 {
    match class {
        ConcreteClass::Normal | ConcreteClass::UserDefined => 1.0,
        ConcreteClass::Lightweight1 | ConcreteClass::Lightweight2 => 0.9,
    }
}

/// コンクリートの許容せん断応力度 fs [N/mm²]（コンクリート種類対応版）。
///
/// `fs = concrete_allowable_shear × concrete_class_factor`。
pub fn concrete_allowable_shear_class(fc: f64, class: ConcreteClass, long_term: bool) -> f64 {
    concrete_allowable_shear(fc, long_term) * concrete_class_factor(class)
}

/// RC規準12条(3)による断面設計用ヤング係数比 n（無次元）。
/// コンクリートの設計基準強度 `fc`（N/mm²）が有限で `0 < fc <= 60` のときに値を返し、範囲外では `None`。
pub fn young_ratio_n(fc: f64) -> Option<f64> {
    if !(0.0 < fc && fc <= 60.0) {
        return None;
    }

    let ratio = if fc <= 27.0 {
        15.0
    } else if fc <= 36.0 {
        13.0
    } else if fc <= 48.0 {
        11.0
    } else {
        9.0
    };
    Some(ratio)
}

/// コンクリートのヤング係数 Ec [N/mm²]。
///
/// `Ec = 3.35×10⁴・(γ/24)²・(Fc/60)^(1/3)`、γ は単位容積重量 [kN/m³]
/// （`None` なら 23）。
pub fn concrete_young_modulus(fc: f64, gamma_kn_m3: Option<f64>) -> f64 {
    match gamma_kn_m3 {
        Some(gamma) => sepika_core::section_shape::concrete_young_modulus_gamma(fc, gamma),
        None => sepika_core::section_shape::concrete_young_modulus(fc),
    }
}

/// コンクリートの付着許容応力度 fa [N/mm²]（異形鉄筋のみ）。
///
/// 表6.3のかぶり低減前の値。普通コンクリートの設計基準強度は18〜60 N/mm²。
pub fn concrete_allowable_bond(fc: f64, top_bar: bool, long_term: bool) -> f64 {
    let long = if top_bar {
        (fc / 15.0).min(0.9 + 2.0 / 75.0 * fc)
    } else {
        (fc / 10.0).min(1.35 + fc / 25.0)
    };
    if long_term {
        long
    } else {
        long * 1.5
    }
}

pub(crate) fn is_top_cast(casting_depth_mm: f64) -> bool {
    casting_depth_mm >= 300.0
}

pub(crate) fn covered_allowable_bond(
    fc_mpa: f64,
    top_bar: bool,
    long_term: bool,
    cover_mm: f64,
    diameter_mm: f64,
) -> f64 {
    concrete_allowable_bond(fc_mpa, top_bar, long_term) * (cover_mm / (1.5 * diameter_mm)).min(1.0)
}

pub(crate) fn bond_confinement_coefficient(
    clear_spacing_mm: f64,
    cover_mm: f64,
    diameter_mm: f64,
    w_ratio: f64,
) -> f64 {
    let c_ratio = (clear_spacing_mm / diameter_mm)
        .min(3.0 * cover_mm / diameter_mm)
        .min(5.0);
    (0.3 * (c_ratio + w_ratio) + 0.4).min(2.5)
}

#[test]
fn bond_limits_at_top_cast_cover_and_spacing_boundaries() {
    assert!(!is_top_cast(299.999));
    assert!(is_top_cast(300.0));
    let full = concrete_allowable_bond(24.0, true, true);
    for (cover, factor) in [(15.0, 0.5), (30.0, 1.0), (31.0, 1.0)] {
        assert_eq!(
            covered_allowable_bond(24.0, true, true, cover, 20.0),
            factor * full
        );
    }
    assert!((bond_confinement_coefficient(60.0, 40.0, 20.0, 0.0) - 1.3).abs() < 1e-10);
    assert_eq!(bond_confinement_coefficient(125.0, 40.0, 20.0, 2.5), 2.5);
}
