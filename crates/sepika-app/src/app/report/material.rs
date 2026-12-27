use sepika_core::material_grade::{
    material_strength_factor_main_rebar, material_strength_factor_rebar,
    material_strength_factor_steel, steel_grade_base,
};
use sepika_core::model::{Material, MaterialCategory};
use serde::Serialize;

#[derive(Serialize)]
pub(super) struct ReportMaterial<'a> {
    #[serde(flatten)]
    input: &'a Material,
    pub incremental_strength_factors: IncrementalStrengthFactors,
}

#[derive(Serialize)]
#[serde(tag = "category", rename_all = "snake_case")]
pub(super) enum IncrementalStrengthFactors {
    Concrete,
    Steel {
        factor: f64,
        nominal_fy: bool,
    },
    Rebar {
        main: f64,
        wall_vertical: f64,
        shear: f64,
    },
}

impl<'a> From<&'a Material> for ReportMaterial<'a> {
    fn from(input: &'a Material) -> Self {
        let incremental_strength_factors = match input.category {
            MaterialCategory::Concrete => IncrementalStrengthFactors::Concrete,
            MaterialCategory::Steel => IncrementalStrengthFactors::Steel {
                factor: material_strength_factor_steel(input),
                nominal_fy: steel_grade_base(&input.name).is_none(),
            },
            MaterialCategory::Rebar => IncrementalStrengthFactors::Rebar {
                main: material_strength_factor_main_rebar(input),
                wall_vertical: material_strength_factor_rebar(input),
                shear: 1.0,
            },
        };
        Self {
            input,
            incremental_strength_factors,
        }
    }
}

impl IncrementalStrengthFactors {
    pub fn label(&self) -> String {
        let multiplier = |factor: f64| {
            if factor == 1.0 {
                "×1.0".to_owned()
            } else {
                format!("×{factor}")
            }
        };
        match *self {
            Self::Concrete => "割増なし".into(),
            Self::Steel { factor, nominal_fy } => {
                let basis = if nominal_fy { "公称fy" } else { "F" };
                format!("{basis} {}", multiplier(factor))
            }
            Self::Rebar {
                main,
                wall_vertical,
                shear,
            } => {
                let axial = if main == wall_vertical {
                    format!("主筋・壁縦筋 {}", multiplier(main))
                } else {
                    format!(
                        "主筋 {}、壁縦筋 {}",
                        multiplier(main),
                        multiplier(wall_vertical)
                    )
                };
                format!("{axial}、補強筋・壁横筋 {}", multiplier(shear))
            }
        }
    }
}
