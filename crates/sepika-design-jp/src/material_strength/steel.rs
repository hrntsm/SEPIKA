//! 鋼材の許容応力度（鋼構造許容応力度設計規準・構造規定。板厚 [mm] 区分対応の F 値）。
//! F 値対応表は `sepika_core::material_grade` に一本化する。

use crate::{LoadTerm, SteelCompressionMethod};
use sepika_core::model::{Material, Section};
use sepika_core::section_shape::SectionShape;

/// 分類名と板厚（mm）から鋼材の基準強度 F（N/mm²）を求める。分類名は完全一致。
pub use sepika_core::material_grade::steel_f_value;

/// 対応する種別記号付きの名称も受け付け、板厚（mm）に応じた基準強度 F（N/mm²）を返す。
/// 前後の空白を除き、大文字・小文字を区別する。未知の名称は `None`。
pub use sepika_core::material_grade::steel_f_value_prefix;

/// 通常鋼部材・鋼小梁の製品板厚ごとに基準強度を求め、最小の F（N/mm²）を返す。
/// 形状から板厚を得られない場合は断面の明示値を使う。算定できない場合は理由を返す。
pub fn section_steel_f(sec: &Section, mat: Option<&Material>) -> Result<f64, String> {
    if let Some(shape) = &sec.shape {
        shape
            .validate_surface_radius()
            .map_err(|reason| format!("断面「{}」: {reason}", sec.name))?;
        let (dimensions_mm, inner_dimensions_valid) = match *shape {
            SectionShape::SteelBox {
                height,
                width,
                thick,
                horizontal_thick,
                ..
            } => (
                vec![height, width],
                height > 2.0 * horizontal_thick && width > 2.0 * thick,
            ),
            SectionShape::SteelChannel {
                height,
                width,
                web_thick,
                flange_thick,
            } => (
                vec![height, width],
                height > 2.0 * flange_thick && width >= web_thick,
            ),
            SectionShape::SteelTee {
                height,
                width,
                web_thick,
                flange_thick,
            } => (
                vec![height, width],
                height > flange_thick && width >= web_thick,
            ),
            SectionShape::SteelPipe { outer_dia, thick } => {
                (vec![outer_dia], outer_dia > 2.0 * thick)
            }
            SectionShape::SteelFlatBar { width, .. } => (vec![width], true),
            _ => (Vec::new(), true),
        };
        if !inner_dimensions_valid || dimensions_mm.iter().any(|v| !v.is_finite() || *v <= 0.0) {
            return Err(format!("断面「{}」の実形状寸法が不正です。寸法は正の有限値 [mm] とし、内法が成立する値を入力してください", sec.name));
        }
    }
    sepika_core::material_grade::resolve_steel_section_f(sec, mat)
}

/// 断面の製品板厚の最大値（mm）。丸鋼では直径を使う。
/// 形状から取得できない場合は断面の明示値、明示値もなければ 40 を返す。
pub fn plate_thickness(sec: &Section) -> f64 {
    sepika_core::material_grade::steel_product_thicknesses(sec)
        .into_iter()
        .flatten()
        .reduce(f64::max)
        .unwrap_or(40.0)
}

/// 長期・短期許容引張／曲げ（座屈無視）応力度 ft [N/mm²]。
///
/// `長期 = F/1.5`、`短期 = F`。
pub fn steel_ft(f: f64, term: LoadTerm) -> f64 {
    match term {
        LoadTerm::Long => f / 1.5,
        LoadTerm::Short => f,
    }
}

/// 長期・短期許容せん断応力度 fs [N/mm²]。
///
/// `長期 = F/(1.5·√3)`、`短期 = F/√3`。
pub fn steel_fs(f: f64, term: LoadTerm) -> f64 {
    match term {
        LoadTerm::Long => f / (1.5 * 3.0_f64.sqrt()),
        LoadTerm::Short => f / 3.0_f64.sqrt(),
    }
}

/// 限界細長比 `Λ = √(π²E/(0.6F))`。`e` はヤング係数 [N/mm²]、`f` は基準強度 F [N/mm²]。
pub fn big_lambda(f: f64, e: f64) -> f64 {
    (std::f64::consts::PI.powi(2) * e / (0.6 * f)).sqrt()
}

const STEEL_FC_ELASTIC_COEFFICIENT: f64 = 0.277;

pub(crate) struct SteelCompressionCurve {
    pub(crate) transition: f64,
    elastic_coefficient: f64,
    strength_mpa: f64,
}

impl SteelCompressionCurve {
    pub(crate) fn allowable(&self, lambda: f64, term: LoadTerm) -> f64 {
        let r = if self.transition > 1e-9 {
            lambda / self.transition
        } else {
            0.0
        };
        let fc_long = if lambda <= self.transition {
            let nu = 1.5 + (2.0 / 3.0) * r * r;
            self.strength_mpa * (1.0 - 0.4 * r * r) / nu
        } else {
            self.elastic_coefficient * self.strength_mpa / (r * r)
        };
        match term {
            LoadTerm::Long => fc_long,
            LoadTerm::Short => fc_long * 1.5,
        }
    }

    pub(crate) fn elastic_upper_bound(&self, term: LoadTerm) -> f64 {
        let limit = self.elastic_coefficient * self.strength_mpa;
        match term {
            LoadTerm::Long => limit,
            LoadTerm::Short => limit * 1.5,
        }
    }
}

pub(crate) fn steel_compression_curve(
    method: SteelCompressionMethod,
    strength_mpa: f64,
    material: &Material,
    section: &Section,
) -> Result<SteelCompressionCurve, String> {
    let (transition, elastic_coefficient) = match method {
        SteelCompressionMethod::Aij => (
            big_lambda(strength_mpa, material.young),
            STEEL_FC_ELASTIC_COEFFICIENT,
        ),
        SteelCompressionMethod::Notice1024 => {
            let grade = sepika_core::material_grade::steel_grade_base(&material.name);
            let carbon_steel = matches!(
                grade,
                Some(
                    "SS400"
                        | "SS490"
                        | "SM400"
                        | "SM490"
                        | "SM520"
                        | "SN400"
                        | "SN490"
                        | "STK400"
                        | "STK490"
                        | "STKN400"
                        | "STKN490"
                        | "STKR400"
                        | "STKR490"
                        | "SNR400"
                        | "SNR490"
                        | "SSC400"
                        | "SWH400"
                )
            );
            let high_strength_plate = matches!(grade, Some("SA440" | "TMCP440"))
                && matches!(section.shape, Some(SectionShape::SteelFlatBar { thick, .. })
                    if (19.0..=100.0).contains(&thick));
            if !carbon_steel && !high_strength_plate {
                return Err(format!(
                    "鋼材「{}」、断面「{}」は告示第1024号の炭素鋼の表1で照査する対象を確認できないため、圧縮検定は未算定です",
                    material.name, section.name,
                ));
            }
            (1500.0 / (strength_mpa / 1.5).sqrt(), 18.0 / 65.0)
        }
    };
    if !transition.is_finite() || transition <= 1e-9 {
        return Err(format!(
            "{}の許容圧縮応力度に必要なFまたはヤング係数を確認できません",
            method.label()
        ));
    }
    Ok(SteelCompressionCurve {
        transition,
        elastic_coefficient,
        strength_mpa,
    })
}

/// 長期・短期許容圧縮応力度 fc [N/mm²]（座屈考慮、鋼構造許容応力度設計規準）。
/// `λ = lk/i`、`Λ = √(π²E/(0.6F))` で 2 分岐（`λ ≤ Λ` と `λ > Λ`）。短期は長期の 1.5 倍。
/// `e` は材料のヤング係数 [N/mm²]。
pub fn steel_fc(f: f64, e: f64, lambda: f64, term: LoadTerm) -> f64 {
    SteelCompressionCurve {
        transition: big_lambda(f, e),
        elastic_coefficient: STEEL_FC_ELASTIC_COEFFICIENT,
        strength_mpa: f,
    }
    .allowable(lambda, term)
}
