use anyhow::{ensure, Context};
use std::fs;
use std::path::Path;
use syn::{Item, UseTree, Visibility};

pub(super) fn check(dir: &Path) -> anyhow::Result<()> {
    for entry in fs::read_dir(dir)? {
        let entry = entry?;
        let path = entry.path();
        if entry.file_type()?.is_dir() {
            check(&path)?;
        } else if path.extension().is_some_and(|ext| ext == "rs") {
            check_source(&fs::read_to_string(&path)?)
                .with_context(|| format!("公開範囲の検査に失敗しました: {}", path.display()))?;
        }
    }
    Ok(())
}

fn check_source(source: &str) -> anyhow::Result<()> {
    check_items(&syn::parse_file(source)?.items)
}

fn check_items(items: &[Item]) -> anyhow::Result<()> {
    for item in items {
        match item {
            Item::Use(import) if matches!(import.vis, Visibility::Public(_)) => {
                check_use(&import.tree, "")?;
            }
            Item::ExternCrate(krate) => ensure!(
                !matches!(krate.vis, Visibility::Public(_)),
                "sepika-app はクレート全体を再公開できません: {}",
                krate.ident
            ),
            Item::Struct(app) if app.ident == "App" => {
                for field in &app.fields {
                    ensure!(
                        !matches!(field.vis, Visibility::Public(_))
                            || field.attrs.iter().any(test_support_only),
                        "App のフィールド公開は test-support 専用です"
                    );
                }
            }
            Item::Mod(module) => {
                if let Some((_, items)) = &module.content {
                    check_items(items)?;
                }
            }
            _ => {}
        }
    }
    Ok(())
}

fn test_support_only(attr: &syn::Attribute) -> bool {
    attr.path().is_ident("cfg")
        && attr.parse_args::<syn::MetaNameValue>().is_ok_and(|meta| {
            meta.path.is_ident("feature")
                && matches!(meta.value, syn::Expr::Lit(syn::ExprLit {
                    lit: syn::Lit::Str(value), ..
                }) if value.value() == "test-support")
        })
}

fn check_use(tree: &UseTree, prefix: &str) -> anyhow::Result<()> {
    let name = match tree {
        UseTree::Path(path) => return check_use(&path.tree, &format!("{prefix}{}::", path.ident)),
        UseTree::Group(group) => {
            return group
                .items
                .iter()
                .try_for_each(|item| check_use(item, prefix));
        }
        UseTree::Glob(_) => anyhow::bail!("一括再公開はできません: {prefix}*"),
        UseTree::Name(name) => name.ident.to_string(),
        UseTree::Rename(name) => name.ident.to_string(),
    };
    ensure!(
        !prefix.is_empty()
            && (name.starts_with(char::is_uppercase)
                || allowed_export(prefix.trim_end_matches("::"), &name)),
        "sepika-app で許可されていない再公開: {prefix}{name}"
    );
    Ok(())
}

// 公開する関数とモジュールは構文だけでは区別できないため、別名を付ける前のパスで照合する。
fn allowed_export(module: &str, name: &str) -> bool {
    match module {
        "sepika_core::face_distance" => name == "girder_column_faces",
        "sepika_core::frame" => name == "build_frame",
        "sepika_core::frame_gen" => matches!(name, "frame_model" | "space_grid"),
        "sepika_core::geom::polygon" => matches!(
            name,
            "area" | "bounding_box" | "centroid" | "triangulate_simple"
        ),
        "sepika_core::geom::vec3" => matches!(
            name,
            "add"
                | "cross"
                | "dist"
                | "dot"
                | "lerp"
                | "midpoint"
                | "scale"
                | "sub"
                | "unit"
                | "unit_from"
        ),
        "sepika_core::panel_zone" => {
            matches!(name, "panel_beam_half_extent" | "panel_face_distances_at")
        }
        "sepika_core::structure_kind" => name == "member_structure_kind",
        "sepika_core::wall_expand" => matches!(name, "with_wall_elements" | "with_wall_index"),
        "sepika_core::dof" => name == "structural_nodes",
        "sepika_core::material_grade" => matches!(
            name,
            "material_presets" | "material_strength_factor_steel" | "steel_grade_base"
        ),
        "sepika_core::model" => matches!(
            name,
            "default_story_name"
                | "perimeter_slabs"
                | "section_key_taken"
                | "standard_seismic_case_axis"
        ),
        "sepika_core::units::to_display" => matches!(
            name,
            "area_cm2"
                | "area_load_kn_per_m2"
                | "area_load_n_per_m2"
                | "area_m2"
                | "force_kn"
                | "inertia_cm4"
                | "length_m"
                | "mass_density_t_per_m3"
                | "moment_kn_m"
                | "moment_kn_m_per_m"
                | "percent"
                | "rotation_mrad"
                | "stiffness_kn_per_mm"
                | "unit_weight_kn_per_m3"
                | "viscous_c0_kn"
                | "volume_m3"
        ),
        "sepika_core::units::to_internal" => matches!(
            name,
            "area_load_kn_per_m2"
                | "area_load_n_per_m2"
                | "force_kn"
                | "length_m"
                | "mass_density_g_per_cm3"
                | "percent"
                | "stiffness_kn_per_mm"
                | "viscous_c0_kn"
        ),
        "sepika_design_jp::secondary::holding_capacity" => name == "design_unavailable_at",
        "sepika_design_jp::design_batch" => matches!(
            name,
            "batch_summary"
                | "compare_positions"
                | "envelope"
                | "frames"
                | "governing_column_assumption"
                | "group_member_checks"
        ),
        "sepika_design_jp::secondary::story_metrics" => name == "opening_piers",
        "sepika_design_jp::steel" => matches!(name, "is_steel_girder" | "is_symmetric_h_column"),
        "sepika_edit::grid_member" => name == "beam_command",
        "sepika_element::frame::beam" => name == "is_elastic_wall_girder",
        "sepika_job::prepare::modeling" => matches!(
            name,
            "adopted_hysteresis"
                | "element_class"
                | "flexible_span"
                | "wall_model"
                | "wall_plate_classes"
        ),
        "sepika_section::catalog" => matches!(name, "entries_in" | "families" | "to_section"),
        "sepika_solver::dynamic::timehistory" => name == "member_axis_endpoints",
        "sepika_solver::nonlinear::pushover" => name == "brittle_index",
        "api" => matches!(
            name,
            "analysis" | "catalog" | "design" | "edit" | "geometry" | "ids" | "model" | "units"
        ),
        "check" => matches!(
            name,
            "beam_faces" | "beam_shear_diagnostics" | "face_positions" | "fixture"
        ),
        "combination" => name == "combination_label",
        "input_records" => name == "same_loaded_shape",
        "preparation" => matches!(
            name,
            "ai_mode_label"
                | "load_case_kind_label"
                | "member_kind_label"
                | "member_rank_label"
                | "soil_class_label"
                | "steel_member_use_label"
                | "story_level_kind_label"
                | "story_structure_label"
                | "zone_source_label"
        ),
        "rc_joint_ds" => name == "point_label",
        "result_validity" => matches!(name, "rc_beam_confirmations" | "rc_bond"),
        _ => false,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn app_fields_are_private_outside_test_support() {
        check_source(
            r#"pub struct App {
                #[cfg(not(feature = "test-support"))] pub(crate) core: AppCore,
                #[cfg(feature = "test-support")] #[doc(hidden)] pub core: AppCore,
            }"#,
        )
        .unwrap();
        for source in [
            "pub struct App { pub core: AppCore }",
            r#"pub struct App { #[cfg(not(feature = "test-support"))] pub core: AppCore }"#,
            r#"pub struct App { #[cfg(feature = "other")] pub model: Model }"#,
        ] {
            assert!(check_source(source).is_err(), "{source}");
        }
    }

    #[test]
    fn app_can_export_selected_items_and_import_privately() {
        check_source(
            "use sepika_solver::*;
             pub(crate) use sepika_core::model::*;
             pub use sepika_core::{ids::NodeId, model::Model as InputModel};
             pub use sepika_core::{face_distance::girder_column_faces, geom::vec3::{lerp, unit}};
             pub use sepika_design_jp::secondary::story_metrics::opening_piers;
             pub use sepika_solver::dynamic::timehistory::member_axis_endpoints as endpoints;
             pub use api::{geometry, model};",
        )
        .unwrap();
    }

    #[test]
    fn app_rejects_modules_and_unapproved_functions_before_renaming() {
        for source in [
            "pub use sepika_solver::statics::linear;",
            "pub use sepika_solver::statics::linear as Analysis;",
            "pub use sepika_solver::{statics::{linear as area, analysis::AiMode}};",
        ] {
            let error = check_source(source).unwrap_err();
            assert!(error.to_string().contains("sepika_solver::statics::linear"));
        }
        assert!(check_source("pub use sepika_solver::statics::area;").is_err());
        assert!(
            check_source("pub use sepika_core::face_distance::vertical_panel_girder_faces;")
                .is_err()
        );
        assert!(check_source(
            "pub use sepika_design_jp::secondary::story_metrics::compute_story_metrics;"
        )
        .is_err());
        assert!(check_source("pub use sepika_io::save as Save;").is_err());
    }

    #[test]
    fn app_cannot_reexport_entire_crates_or_wildcards() {
        for source in [
            "pub extern crate sepika_solver as analysis;",
            "pub use sepika_solver;",
            "pub use {sepika_solver as analysis};",
            "pub use sepika_solver::{self as analysis, statics::SeismicDir};",
            "pub mod data { pub use ::sepika_io::*; }",
            "pub use sepika_core::{ids::*, model::Model};",
        ] {
            assert!(check_source(source).is_err(), "{source}");
        }
    }
}
