#[path = "fixtures/steel_slab_model.rs"]
mod fixture;
use sepika_core::{ids::*, model::*};
use sepika_job::{auto_loads, prepare::prepare_model, weight_preparation::weights_are_current};

fn physical_weight(model: &Model) -> f64 {
    model
        .stories
        .iter()
        .filter_map(|s| s.dynamic_mass)
        .map(|m| m.mass_equiv_weight_n)
        .sum()
}
fn close(actual: f64, expected: f64) {
    assert!(
        (actual - expected).abs() < 1e-7,
        "actual={actual}, expected={expected}"
    );
}
fn load_total(loads: &[sepika_load::floor::BeamLoad]) -> f64 {
    loads.iter().map(|l| l.cmq.q_i + l.cmq.q_j).sum()
}

#[test]
fn one_cubic_metre_slab_replaces_design_weight_once_for_both_mass_methods() {
    for mass_method in [MassMethod::CorrectedLumped, MassMethod::LumpedOnly] {
        let mut model = fixture::one_cubic_metre();
        let settings = sepika_job::settings::AnalysisSettings {
            mass_method,
            ..Default::default()
        };
        close(
            load_total(&auto_loads::compute_dl_beam_loads(&model).unwrap()),
            78500.0,
        );
        close(
            load_total(&sepika_load::slab_load::physical_self_weight_loads(&model).unwrap()),
            76982.2025,
        );
        for _ in 0..2 {
            prepare_model(&mut model, &settings, None, true).unwrap();
            close(
                model.stories.iter().filter_map(|s| s.seismic_weight).sum(),
                78500.0,
            );
            close(physical_weight(&model), 76982.2025);
            close(
                model
                    .layers()
                    .iter()
                    .filter_map(|l| l.dynamic_mass)
                    .map(|m| m.mass_equiv_weight_n / 9806.65)
                    .sum(),
                7.85,
            );
            assert!(weights_are_current(&model, mass_method));
            println!(
                "method={mass_method:?}, physical={} N, mass={} t",
                physical_weight(&model),
                physical_weight(&model) / 9806.65
            );
        }
        let cases = sepika_job::gravity_case_ids_for_seismic_weight(&model);
        let mut repeated_cases = cases.clone();
        repeated_cases.extend(&cases);
        let repeated = sepika_load::story_gen::generate_stories_with_synced_self_weight(
            &model,
            &repeated_cases,
            mass_method,
        )
        .unwrap();
        close(
            repeated
                .stories
                .iter()
                .filter_map(|s| s.dynamic_mass)
                .map(|m| m.mass_equiv_weight_n)
                .sum(),
            76982.2025,
        );
        let cases_only =
            sepika_load::story_gen::generate_stories_with_opts(&model, &cases, false, mass_method)
                .unwrap();
        close(
            cases_only
                .stories
                .iter()
                .filter_map(|s| s.dynamic_mass)
                .map(|m| m.mass_equiv_weight_n)
                .sum(),
            78500.0,
        );
    }
}

#[test]
fn density_derived_physical_distribution_is_independent_of_design_adoption() {
    let mut model = fixture::one_cubic_metre();
    model.materials[1].density = 85e-6 / 9806.65;
    close(
        load_total(&sepika_load::slab_load::physical_self_weight_loads(&model).unwrap()),
        85000.0,
    );
    assert!(prepare_model(&mut model, &Default::default(), None, true)
        .err()
        .unwrap()
        .to_string()
        .contains("過小評価"));
    for density in [-1.0, f64::NAN, f64::INFINITY] {
        model.materials[1].density = density;
        assert!(sepika_load::slab_load::physical_self_weight_loads(&model).is_err());
    }
}

#[test]
fn assigned_slab_material_density_and_thickness_are_validated_for_physical_mass() {
    let mut model = fixture::one_cubic_metre();
    model.materials[1].density = f64::NAN;
    let mut concrete = model.materials[0].clone();
    concrete.id = MaterialId(model.materials.len() as u32);
    concrete.name = "Fc24".into();
    concrete.category = MaterialCategory::Concrete;
    concrete.fc = Some(24.0);
    concrete.density = 2.4e-9;
    model.sections[2].material = Some(concrete.id);
    model.materials.push(concrete);
    let resolved = model.slab_plate_material(&model.slabs[0]).unwrap().id;
    let density = model.materials[resolved.index()].density;
    prepare_model(&mut model, &Default::default(), None, true).unwrap();
    close(physical_weight(&model), density * 1e9 * 9806.65);
    model.materials[resolved.index()].density = -1e-9;
    assert!(sepika_load::slab_load::physical_self_weight_loads(&model).is_err());
    model.materials[resolved.index()].density = density;
    model.sections[2].thickness = Some(f64::INFINITY);
    assert!(sepika_load::slab_load::physical_self_weight_loads(&model).is_err());
    model.sections[2].thickness = Some(100.0);
    model.sections[2].material = None;
    assert!(sepika_load::slab_load::physical_self_weight_loads(&model).is_err());
}

#[test]
fn generated_slab_mass_reaches_existing_planar_dynamic_model() {
    use sepika_job::lumped_mass::{build_lumped_mass, LumpedMassBuildInput};
    use sepika_solver::dynamic::lumped_mass::{LumpedStiffnessSource, StickDim};
    use sepika_solver::statics::{analysis::SeismicDir, linear::linear_static_once};
    let mut model = fixture::one_cubic_metre();
    prepare_model(&mut model, &Default::default(), None, true).unwrap();
    let ex = model
        .load_cases
        .iter()
        .find(|c| c.name == EX_CASE_NAME)
        .unwrap()
        .id;
    let response = linear_static_once(&model, ex).unwrap();
    let result = build_lumped_mass(LumpedMassBuildInput {
        model_type: sepika_solver::dynamic::lumped_mass::LumpedMassType::EquivalentShear,
        model: &model,
        dim: StickDim::Planar,
        source: LumpedStiffnessSource::StoryQd,
        dir: SeismicDir::X,
        nonlinear: false,
        secant_ratio: 0.75,
        target_drift_angle: 1.0 / 200.0,
        res_x: Some(&response),
        res_y: None,
        po_x: None,
        po_y: None,
    })
    .unwrap();
    close(result.stories.iter().map(|s| s.mass).sum(), 7.85);
}

#[test]
fn 梁嵩上げの設計重量と物理質量を両質量方式の層と動的モデルへ一度だけ渡す() {
    use sepika_job::lumped_mass::{build_lumped_mass, LumpedMassBuildInput};
    use sepika_solver::dynamic::lumped_mass::{LumpedStiffnessSource, StickDim};
    use sepika_solver::statics::{analysis::SeismicDir, linear::linear_static_once};
    for mass_method in [MassMethod::CorrectedLumped, MassMethod::LumpedOnly] {
        let mut model = fixture::one_cubic_metre();
        for node in &mut model.nodes {
            if node.coord[0] > 0. {
                node.coord[0] = 6000.;
            }
        }
        model.sections[1] = sepika_core::section_shape::SectionShape::SteelH {
            height: 400.,
            width: 400.,
            web_thick: 10.,
            flange_thick: 15.,
            root_r: Some(0.),
        }
        .to_section(SectionId(1), "嵩上げ梁".into());
        model.sections[1].frame_use = Some(FrameSectionUse::Girder);
        model.sections[1].material = Some(MaterialId(0));
        model.elements[2].end_offsets_mm = [[0.0, 0.0, -400.]; 2];
        let settings = sepika_job::settings::AnalysisSettings {
            mass_method,
            ..Default::default()
        };
        prepare_model(&mut model, &settings, None, true).unwrap();
        close(
            model.stories.iter().filter_map(|s| s.seismic_weight).sum(),
            113040.,
        );
        close(physical_weight(&model), 110854.3716);
        close(
            model
                .layers()
                .iter()
                .filter_map(|l| l.dynamic_mass)
                .map(|m| m.mass_equiv_weight_n / 9806.65)
                .sum(),
            11.304,
        );
        let ex = model
            .load_cases
            .iter()
            .find(|c| c.name == EX_CASE_NAME)
            .unwrap()
            .id;
        let response = linear_static_once(&model, ex).unwrap();
        let result = build_lumped_mass(LumpedMassBuildInput {
            model_type: sepika_solver::dynamic::lumped_mass::LumpedMassType::EquivalentShear,
            model: &model,
            dim: StickDim::Planar,
            source: LumpedStiffnessSource::StoryQd,
            dir: SeismicDir::X,
            nonlinear: false,
            secant_ratio: 0.75,
            target_drift_angle: 1.0 / 200.0,
            res_x: Some(&response),
            res_y: None,
            po_x: None,
            po_y: None,
        })
        .unwrap();
        close(result.stories.iter().map(|s| s.mass).sum(), 11.304);
    }
}
