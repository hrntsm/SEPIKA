use sepika_design_jp::{material_strength, rc};

#[test]
fn public_design_young_ratio_includes_the_upper_end_of_each_range() {
    for (fc, expected) in [
        (0.0_f64.next_up(), 15.0),
        (27.0, 15.0),
        (27.0_f64.next_up(), 13.0),
        (36.0, 13.0),
        (36.0_f64.next_up(), 11.0),
        (48.0, 11.0),
        (48.0_f64.next_up(), 9.0),
        (60.0, 9.0),
    ] {
        assert_eq!(
            material_strength::young_ratio_n(fc),
            Some(expected),
            "Fc={fc}"
        );
        assert_eq!(rc::young_ratio_n(fc), Some(expected), "Fc={fc}");
    }
}

#[test]
fn public_design_young_ratio_reports_out_of_range_strength_as_absent() {
    for fc in [
        -1.0,
        -0.0,
        0.0,
        60.0_f64.next_up(),
        80.0,
        f64::NEG_INFINITY,
        f64::INFINITY,
        f64::NAN,
    ] {
        assert_eq!(material_strength::young_ratio_n(fc), None, "Fc={fc}");
        assert_eq!(rc::young_ratio_n(fc), None, "Fc={fc}");
    }
}
