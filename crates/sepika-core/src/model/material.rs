//! 材料の型。

use super::*;

/// 材料の区分。
///
/// 部材が S 造か RC 造かは、断面形状ではなくこの区分で判定する。
#[derive(Clone, Copy, Debug, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum MaterialCategory {
    /// 構造用鋼材。
    Steel,
    /// 鉄筋。RC 部材の主筋・せん断補強筋に用いる。
    Rebar,
    /// コンクリート。
    Concrete,
}

impl MaterialCategory {
    /// UI 表示名。
    pub fn label(&self) -> &'static str {
        match self {
            MaterialCategory::Steel => "鋼材",
            MaterialCategory::Rebar => "鉄筋",
            MaterialCategory::Concrete => "コンクリート",
        }
    }
}

/// 梁・柱主筋の大臣指定の基準強度 [N/mm²]。未指定の期間は `None`。
#[derive(Clone, Copy, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
#[serde(default)]
pub struct ApprovedRebarStrengths {
    pub long_term_n_mm2: Option<f64>,
    pub short_term_n_mm2: Option<f64>,
}

impl ApprovedRebarStrengths {
    pub fn is_empty(&self) -> bool {
        self.long_term_n_mm2.is_none() && self.short_term_n_mm2.is_none()
    }
}

#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Material {
    pub id: MaterialId,
    pub name: String,
    /// 材料の区分。
    pub category: MaterialCategory,
    pub young: f64,
    pub poisson: f64,
    pub density: f64,
    #[serde(default)]
    pub shear: Option<f64>,
    /// コンクリート設計基準強度 Fc [N/mm²]。鋼材では `None`。
    #[serde(default)]
    pub fc: Option<f64>,
    /// 降伏応力 fy [N/mm²]。
    /// `None` の場合、ファイバ材料は弾性（降伏しない）として扱う。
    #[serde(default)]
    pub fy: Option<f64>,
    /// コンクリートの種類（普通/軽量1種/軽量2種）。鋼材では意味を持たない（既定 Normal）。
    #[serde(default)]
    pub concrete_class: crate::units::ConcreteClass,
    /// 保有水平耐力計算用の材料強度割増係数の直接入力。
    /// `None`（既定）の場合は自動判定。
    #[serde(default)]
    pub strength_factor: Option<f64>,
    /// 主筋許容応力度の算定に用いる指定値。既定は長期・短期とも未指定。
    #[serde(default, skip_serializing_if = "ApprovedRebarStrengths::is_empty")]
    pub approved_rebar: ApprovedRebarStrengths,
}

impl Material {
    /// 梁・柱主筋の指定書の基準強度を入力できる材料か。
    pub fn supports_approved_rebar_input(&self) -> bool {
        self.category == MaterialCategory::Rebar
            && crate::material_grade::main_rebar_grade_requiring_approval(&self.name).is_some()
    }

    /// 標準生成経路のコンクリートで、ヤング係数を標準式から得る材料か。
    pub fn is_standard_concrete(&self) -> bool {
        self.category == MaterialCategory::Concrete
            && self.concrete_class == crate::units::ConcreteClass::Normal
    }

    /// 採用せん断弾性係数 [N/mm²]。明示値を優先し、標準弾性定数の鋼材は 79,000 を用いる。
    pub fn shear_modulus(&self) -> f64 {
        self.shear.unwrap_or_else(|| {
            if self.category == MaterialCategory::Steel
                && self.young == crate::section_shape::E_STEEL
                && self.poisson == 0.3
            {
                79_000.0
            } else {
                self.young / (2.0 * (1.0 + self.poisson))
            }
        })
    }

    /// 固定荷重（DL・地震用重量）算定に用いる単位体積重量 [N/mm³]。
    /// 鋼材は密度 > 0 なら基準資料の 78.5 kN/m³ 固定（保存された密度に依存しない）。
    /// 質量密度 0 の材料は自重 0。その他は質量密度×g（内部単位 N-mm-s）。
    ///
    /// 鉄筋は鋼材に含めない。RC の主材料はコンクリートであり、鉄筋の自重は
    /// コンクリートの単位体積重量（γRC）に内包されるため別加算しない。
    pub fn design_unit_weight_n_per_mm3(&self) -> f64 {
        if self.category == MaterialCategory::Steel {
            if self.density > 0.0 {
                crate::units::to_internal::unit_weight_kn_per_m3(
                    crate::units::STEEL_UNIT_WEIGHT_KN_M3,
                )
            } else {
                0.0
            }
        } else {
            crate::units::to_internal::mass_to_weight_n(self.density)
        }
    }

    /// 参照された鋼材の設計自重を検査する。参照部材と計算目的を診断に含める。
    /// 非有限・負の密度、または物理重量が固定設計重量を超える場合はエラー。
    pub fn validate_design_self_weight(&self, member: &str, purpose: &str) -> Result<(), String> {
        if self.category != MaterialCategory::Steel {
            return Ok(());
        }
        let context = format!(
            "材料 {}、{member}、{purpose}: 入力ρ={} t/mm³",
            self.id.0, self.density
        );
        if !self.density.is_finite() {
            return Err(format!("{context}: 物理密度が非有限です"));
        }
        if self.density < 0.0 {
            return Err(format!("{context}: 物理密度が負です"));
        }
        let physical_n_per_mm3 = crate::units::to_internal::mass_to_weight_n(self.density);
        let design_n_per_mm3 =
            crate::units::to_internal::unit_weight_kn_per_m3(crate::units::STEEL_UNIT_WEIGHT_KN_M3);
        if physical_n_per_mm3 > design_n_per_mm3 {
            return Err(format!("{context}: ρg={physical_n_per_mm3} N/mm³ が固定設計単位重量 {design_n_per_mm3} N/mm³（78.5 kN/m³）を超え、設計自重を過小評価するため計算できません"));
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use approx::assert_relative_eq;

    fn steel(density: f64) -> Material {
        Material {
            id: MaterialId(0),
            name: "steel".into(),
            category: MaterialCategory::Steel,
            young: 205_000.0,
            poisson: 0.3,
            density,
            shear: None,
            fc: None,
            fy: None,
            concrete_class: Default::default(),
            approved_rebar: Default::default(),
            strength_factor: None,
        }
    }

    #[test]
    fn 指定値がない材料を読み込んでも名称や降伏強度から補わない() {
        let mut rebar = steel(7.85e-9);
        rebar.category = MaterialCategory::Rebar;
        rebar.name = "USD685".into();
        rebar.fy = Some(685.0);
        let data = serde_json::to_value(&rebar).unwrap();
        assert!(data.get("approved_rebar").is_none());
        let loaded: Material = serde_json::from_value(data).unwrap();
        assert!(loaded.supports_approved_rebar_input());
        assert_eq!(loaded.approved_rebar, ApprovedRebarStrengths::default());
        assert_eq!(loaded.fy, Some(685.0));
        for (long, short) in [
            (None, None),
            (Some(292.5), None),
            (None, Some(590.0)),
            (Some(292.5), Some(590.0)),
        ] {
            rebar.approved_rebar.long_term_n_mm2 = long;
            rebar.approved_rebar.short_term_n_mm2 = short;
            let named = rmp_serde::to_vec_named(&rebar).unwrap();
            let compact = rmp_serde::to_vec(&rebar).unwrap();
            if long.is_none() && short.is_none() {
                let original = rmp_serde::to_vec(&(
                    rebar.id,
                    &rebar.name,
                    rebar.category,
                    rebar.young,
                    rebar.poisson,
                    rebar.density,
                    rebar.shear,
                    rebar.fc,
                    rebar.fy,
                    rebar.concrete_class,
                    rebar.strength_factor,
                ))
                .unwrap();
                assert_eq!(compact, original);
            }
            for bytes in [named, compact] {
                let restored: Material = rmp_serde::from_slice(&bytes).unwrap();
                assert_eq!(restored, rebar);
            }
        }
    }

    #[test]
    fn test_steel_design_unit_weight_is_fixed_regardless_of_density() {
        for density in [crate::units::STEEL_MASS_DENSITY_TON_MM3, 5.0e-9, 12.0e-9] {
            assert_relative_eq!(
                steel(density).design_unit_weight_n_per_mm3(),
                78.5e-6,
                max_relative = 1e-12
            );
        }

        assert_eq!(steel(0.0).design_unit_weight_n_per_mm3(), 0.0);
        assert_eq!(steel(-1.0e-9).design_unit_weight_n_per_mm3(), 0.0);
    }

    #[test]
    fn test_concrete_design_unit_weight_scales_with_density() {
        let mut concrete = steel(2.4e-9);
        concrete.category = MaterialCategory::Concrete;
        assert_relative_eq!(
            concrete.design_unit_weight_n_per_mm3(),
            2.4e-9 * crate::units::GRAVITY_MM_S2,
            max_relative = 1e-12
        );
    }
    #[test]
    fn design_density_guard_uses_unrounded_boundary_and_separate_invalid_diagnostics() {
        let boundary = 78.5e-6 / 9806.65;
        for density in [0.0, 7.85e-9, boundary * (1.0 - 1e-8), boundary] {
            assert!(steel(density)
                .validate_design_self_weight("要素 12", "DL")
                .is_ok());
        }
        for density in [boundary * (1.0 + 1e-8), 85e-6 / 9806.65] {
            let error = steel(density)
                .validate_design_self_weight("要素 12", "DL")
                .unwrap_err();
            for token in [
                "材料 0",
                "要素 12",
                "入力ρ=",
                "ρg=",
                "78.5",
                "DL",
                "過小評価",
            ] {
                assert!(error.contains(token), "{error}");
            }
        }
        for density in [f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
            let error = steel(density)
                .validate_design_self_weight("要素 12", "DL")
                .unwrap_err();
            assert!(error.contains("非有限") && !error.contains("過小評価"));
        }
        assert!(steel(-1e-9)
            .validate_design_self_weight("要素 12", "DL")
            .unwrap_err()
            .contains("負"));
        for category in [MaterialCategory::Concrete, MaterialCategory::Rebar] {
            let mut material = steel(85e-6 / 9806.65);
            material.category = category;
            assert!(material
                .validate_design_self_weight("要素 12", "DL")
                .is_ok());
        }
        assert_relative_eq!(
            steel(7.85e-9).density * 9806.65 * 1e9 / 1000.0,
            76.9822025,
            epsilon = 1e-10
        );
        assert_relative_eq!(
            steel(85e-6 / 9806.65).density * 9806.65 * 1e9 / 1000.0 - 78.5,
            6.5,
            epsilon = 1e-10
        );
    }
}
