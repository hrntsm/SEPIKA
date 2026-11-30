use sepika_core::section_shape::SectionShape;
use sepika_section::mn_surface::{plastic_fibers, FiberRegion, StrengthParams};

#[test]
fn built_box_fibers_preserve_exact_steel_area_and_void() {
    for (t2, area) in [(6.0, 7584.0), (12.0, 9768.0)] {
        {
            let shape = {
                SectionShape::SteelBox {
                    height: 300.0,
                    width: 200.0,
                    thick: 9.0,
                    horizontal_thick: t2,
                    corner_r: Some(0.0),
                }
            };
            let fibers = plastic_fibers(&shape, &StrengthParams::default()).unwrap();
            let steel: f64 = fibers
                .iter()
                .filter(|f| f.region == FiberRegion::Steel)
                .map(|f| f.area)
                .sum();
            let core: f64 = fibers
                .iter()
                .filter(|f| f.region == FiberRegion::Concrete)
                .map(|f| f.area)
                .sum();
            assert!((steel - area).abs() < 1e-7);
            assert_eq!(core, 0.0);
        }
    }
}
