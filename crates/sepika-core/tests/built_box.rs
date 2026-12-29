use sepika_core::ids::{MaterialId, SectionId};
use sepika_core::model::{Material, MaterialCategory, PropertyBasis, SectionMassProperties};
use sepika_core::panel_zone::PanelGeometry;
use sepika_core::section_shape::SectionShape;

fn shape(t2: f64) -> SectionShape {
    {
        SectionShape::SteelBox {
            height: 300.0,
            width: 200.0,
            thick: 9.0,
            horizontal_thick: t2,
            corner_r: Some(0.0),
        }
    }
}

fn material(category: MaterialCategory, density: f64, fc: Option<f64>) -> Material {
    Material {
        id: MaterialId(0),
        name: "材料".into(),
        category,
        young: 205000.0,
        poisson: 0.3,
        density,
        shear: None,
        fc,
        fy: Some(235.0),
        approved_rebar: Default::default(),
        strength_factor: None,
        concrete_class: Default::default(),
    }
}

#[test]
fn built_box_geometry_matches_independent_outer_minus_inner_rectangles() {
    for (t2, area, iy, iz, zp) in [
        (6.0, 7584.0, 87700608.0, 55314368.0, 726048.0),
        (9.0, 8676.0, 109875852.0, 58328652.0, 881658.0),
        (12.0, 9768.0, 131127264.0, 61342936.0, 1033992.0),
    ] {
        {
            let shape = shape(t2);
            let section = shape.input_section(SectionId(0), "BOX".into()).unwrap();
            assert_eq!(shape.box_thicknesses(), Some((9.0, t2)));
            assert_eq!((section.area, section.iy, section.iz), (area, iy, iz));
            assert_eq!(section.iy / (section.depth / 2.0), iy / 150.0);
            assert_eq!(section.iz / (section.width / 2.0), iz / 100.0);
            {
                assert_eq!(shape.try_plastic_modulus_strong().unwrap(), Some(zp));
            }
            if t2 != 9.0 {
                assert_eq!(section.property_basis.j, PropertyBasis::PendingShape);
                assert_eq!(section.property_basis.as_y, PropertyBasis::PendingShape);
                assert_eq!(section.property_basis.as_z, PropertyBasis::PendingShape);
                assert!(section
                    .resolved_j()
                    .unwrap_err()
                    .contains("採用式・適用条件が未確認"));
                assert!(section
                    .ensure_properties_resolved()
                    .unwrap_err()
                    .contains("せん断性能"));
                assert!(shape.try_to_section(SectionId(0), "BOX".into()).is_err());
                let mut supplied = section.clone();
                supplied.property_basis.j = PropertyBasis::Supplied;
                supplied.j = 1.0;
                assert!(supplied.resolved_j().is_err());
                supplied.property_basis.as_y = PropertyBasis::Supplied;
                supplied.property_basis.as_z = PropertyBasis::Supplied;
                assert!(supplied.ensure_properties_resolved().is_err());
            } else {
                assert!(section.ensure_properties_resolved().is_ok());
            }
        }
    }
}

#[test]
fn built_box_mass_uses_steel_area_without_requiring_torsion_or_shear() {
    let steel = material(MaterialCategory::Steel, 7.85e-9, None);
    for (t2, area) in [(6.0, 7584.0), (9.0, 8676.0), (12.0, 9768.0)] {
        let s = shape(t2)
            .input_section(SectionId(0), "鋼BOX".into())
            .unwrap();
        let p = SectionMassProperties::try_from_section(&s, Some(&steel), None, None).unwrap();
        assert!((p.mass_per_length - area * 7.85e-9).abs() < 1e-15);
    }
}

#[test]
fn built_box_panel_geometry_uses_directional_resisting_plate_thickness() {
    {
        let s = shape(12.0)
            .input_section(SectionId(0), "BOX".into())
            .unwrap();
        let axes = PanelGeometry::from_column_axes(&s).unwrap();
        assert_eq!((axes[0].tp, axes[0].dc), (9.0, 288.0));
        assert_eq!((axes[1].tp, axes[1].dc), (12.0, 191.0));
    }
}

#[test]
fn built_box_rejects_invalid_inner_dimensions_nonfinite_thickness_and_rounded_corners() {
    for t2 in [0.0, -1.0, 150.0, 151.0, f64::NAN, f64::INFINITY] {
        {
            assert!(shape(t2)
                .input_section(SectionId(0), "不正".into())
                .is_err());
        }
    }
    let mut s = shape(12.0);
    if let SectionShape::SteelBox { corner_r, .. } = &mut s {
        *corner_r = Some(10.0);
    }
    assert!(s
        .input_section(SectionId(0), "丸角".into())
        .unwrap_err()
        .contains("鋭角"));
    assert_ne!(shape(6.0), shape(12.0));
}
