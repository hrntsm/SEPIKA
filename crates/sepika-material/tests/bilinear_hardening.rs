use approx::assert_relative_eq;
use sepika_material::{Bilinear, UniaxialMaterial};
use std::panic::{catch_unwind, AssertUnwindSafe};

#[test]
fn 初期剛性と塑性係数の積があふれても降伏後接線は有限となる() {
    for (hardening, stress, tangent) in [(0., 1e7, 0.), (0.01, 1.09e7, 1e198)] {
        let mut material = Bilinear::new(1e200, 1e7, hardening);
        let response = material.probe(1e-192);
        assert_relative_eq!(response.0, stress, max_relative = 1e-14);
        assert_relative_eq!(response.1, tangent);
        assert_eq!(material.trial(1e-192), response);
    }
}

#[test]
fn 非有限の降伏値や試行応力には有限の接線を返さない() {
    let mut material = Bilinear::new(1e308, 1e7, 0.75);
    for strain in [f64::INFINITY, 4.] {
        let (stress, tangent) = material.trial(strain);
        assert!(!stress.is_finite() && !tangent.is_finite());
    }
    for fy in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        material.set_yield(fy);
        let (stress, tangent) = material.probe(0.);
        assert!(!stress.is_finite() && !tangent.is_finite());
    }
}

#[test]
fn 塑性係数または初期剛性との和があふれても保存後に除荷と再載荷ができる() {
    for (hardening, peak, tangent, reload) in
        [(0.5, 5.5e7, 5e307, 6.5e7), (0.75, 7.75e7, 7.5e307, 9.25e7)]
    {
        let mut material = Bilinear::new(1e308, 1e7, hardening);
        let response = material.trial(1e-300);
        assert_relative_eq!(response.0, peak, max_relative = 1e-14);
        assert_relative_eq!(response.1, tangent);
        material.commit();
        let saved = material.serialize_state();
        let mut restored = Bilinear::new(1e308, 1e7, hardening);
        restored.deserialize_state(&saved).unwrap();
        assert_eq!(restored.trial_loading_sign(8.5e-301), -1.);
        restored.trial(-1e-300);
        restored.revert();
        assert_eq!(restored.serialize_state(), saved);
        let unloading = restored.trial(9.5e-301);
        assert_relative_eq!(unloading.0, peak - 5e6, max_relative = 1e-14);
        assert_eq!(unloading.1, 1e308);
        restored.commit();
        let reloading = restored.trial(1.2e-300);
        assert_relative_eq!(reloading.0, reload, max_relative = 1e-14);
        assert_relative_eq!(reloading.1, tangent);
    }
}

#[test]
fn invalid_hardening_is_rejected_at_construction_and_after_parameter_changes() {
    for hardening in [-0.01, 1.0, 1.01, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
        assert!(catch_unwind(|| Bilinear::new(205000.0, 235.0, hardening)).is_err());
        let mut material = Bilinear::new(205000.0, 235.0, 0.01);
        material.hardening = hardening;
        let before = material.serialize_state();
        assert!(catch_unwind(|| material.probe(0.0)).is_err());
        assert!(catch_unwind(AssertUnwindSafe(|| material.trial(0.0))).is_err());
        assert_eq!(material.serialize_state(), before);
    }
}

#[test]
fn zero_and_near_one_hardening_keep_finite_monotonic_and_reversal_response() {
    for hardening in [0.0, 0.01, f64::from_bits(1.0_f64.to_bits() - 1)] {
        let mut material = Bilinear::new(205000.0, 235.0, hardening);
        assert_eq!(material.trial(0.0), (0.0, 205000.0));
        for strain in [0.001, 0.01, 0.005, -0.01, -0.005, 0.02] {
            let response = material.trial(strain);
            assert!(response.0.is_finite() && response.1.is_finite());
            material.commit();
        }
    }
}
