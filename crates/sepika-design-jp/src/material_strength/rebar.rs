//! 鉄筋の許容応力度・降伏点。

use sepika_core::material_grade::main_rebar_grade_requiring_approval;
use sepika_core::model::{Material, MaterialCategory};

pub(crate) fn main_rebar_category_issue(material: Option<&Material>) -> Option<String> {
    let material = material.filter(|material| material.category != MaterialCategory::Rebar)?;
    Some(format!(
        "主筋材料「{}」の材料区分は「{}」です。断面の主筋に「鉄筋」区分の材料を割り当ててください",
        material.name,
        material.category.label()
    ))
}

pub(crate) fn shear_rebar_category_issue(
    sec: &sepika_core::model::Section,
    material: Option<&Material>,
) -> Option<String> {
    use sepika_core::section_shape::SectionShape;
    let member = match sec.shape.as_ref()? {
        SectionShape::RcBeamRect { .. } => "RC梁",
        SectionShape::RcColumnRect { .. } | SectionShape::RcColumnCircle { .. } => "RC柱",
        _ => return None,
    };
    let material = material.filter(|material| material.category != MaterialCategory::Rebar)?;
    Some(format!(
        "{member}検定: 断面「{}」のせん断補強筋材料「{}」の材料区分は「{}」です。断面のせん断補強筋に「鉄筋」区分の材料を割り当ててください",
        sec.name,
        material.name,
        material.category.label()
    ))
}

/// 鉄筋の許容引張・圧縮応力度 ft [N/mm²]。
///
/// `dia` は正の有限な径 `[mm]`。SD345・SD390・SD490 は長期に径28 mm超で低減する。
/// 丸鋼・USD590系・USD685系は None。その他の表にない材種は SD295 相当値を返す。
pub fn rebar_allowable_tension(grade: &str, dia: f64, long_term: bool) -> Option<f64> {
    if sepika_core::material_grade::is_round_rebar(grade)
        || main_rebar_grade_requiring_approval(grade).is_some()
    {
        return None;
    }
    let (long, short) =
        sepika_core::material_grade::rebar_tension_limits(grade, dia).unwrap_or((195.0, 295.0));
    Some(if long_term { long } else { short })
}

fn approved_limit(material: &Material, long_term: bool) -> Option<(f64, f64)> {
    let input = material.approved_rebar;
    let f_n_mm2 = if long_term {
        input.long_term_n_mm2?
    } else {
        input.short_term_n_mm2?
    };
    let ft_n_mm2 = if long_term { f_n_mm2 / 1.5 } else { f_n_mm2 };
    (ft_n_mm2.is_finite() && ft_n_mm2 > 0.0).then_some((f_n_mm2, ft_n_mm2))
}

/// USD590系・USD685系の主筋の許容引張・圧縮応力度 [N/mm²]。該当期間の基準強度が未指定・無効なら None。
pub fn approved_main_rebar_allowable(material: &Material, long_term: bool) -> Option<f64> {
    if !material.supports_approved_rebar_input() {
        return None;
    }
    approved_limit(material, long_term).map(|(_, ft)| ft)
}

pub(crate) fn main_rebar_allowable_tension(
    material: Option<&Material>,
    dia_mm: f64,
    long_term: bool,
) -> Option<f64> {
    let material = material.filter(|m| m.category == MaterialCategory::Rebar)?;
    rebar_allowable_tension(material.name.trim(), dia_mm, long_term)
        .or_else(|| approved_main_rebar_allowable(material, long_term))
}

pub(crate) fn main_rebar_allowable_issue(
    material: Option<&Material>,
    long_term: bool,
) -> Option<String> {
    let material = material?;
    let family = main_rebar_grade_requiring_approval(&material.name)?;
    let term = if long_term { "長期" } else { "短期" };
    approved_limit(material, long_term).is_none().then(|| format!(
        "{family}系主筋の認定に基づく許容応力度を確認できません。指定書の{term}用基準強度に正の有限値を入力してください"
    ))
}

pub(crate) fn registered_main_rebar_fy(material: &Material) -> Option<f64> {
    material.fy.filter(|v| v.is_finite() && *v > 0.0)
}

pub(crate) fn approved_main_rebar_fy_missing(material: &Material) -> bool {
    material.supports_approved_rebar_input() && registered_main_rebar_fy(material).is_none()
}

pub(crate) fn approved_rebar_warning(
    material: Option<&Material>,
    section: &str,
    term: Option<crate::LoadTerm>,
) -> Option<sepika_core::diagnostic::Diagnostic> {
    let material = material.filter(|m| m.supports_approved_rebar_input())?;
    let value = match term {
        Some(term) => {
            let long = term == crate::LoadTerm::Long;
            let (f, ft) = approved_limit(material, long)?;
            let term = if long { "長期" } else { "短期" };
            format!("{term}用基準強度 F={f} N/mm²、許容引張・圧縮応力度 {ft} N/mm²")
        }
        None => {
            let fy = registered_main_rebar_fy(material)?;
            format!("QD1の降伏強度 Fy={fy} N/mm²")
        }
    };
    Some(sepika_core::diagnostic::Diagnostic::warning(
        "D07048",
        format!("断面「{section}」の主筋「{}」に{value}を使用します。設計者は大臣認定書・指定書の強度、使用部位、径、継手、定着などの適用条件を別途確認してください", material.name),
    ))
}

/// せん断補強筋の許容引張応力度 w_ft [N/mm²]。
///
/// せん断補強筋として対象外の材種では None。
pub fn rebar_allowable_shear(grade: &str, long_term: bool) -> Option<f64> {
    let fy = sepika_core::material_grade::standard_deformed_rebar_strength(grade)?;
    Some(if long_term { 195.0 } else { fy })
}

/// 主筋のグレード名。断面の主筋材料（`Section::rebar_material`）の名前を返す。
/// 材料が未割当のときは空文字列を返す。
pub fn main_rebar_grade(rebar_mat: Option<&Material>) -> &str {
    rebar_mat
        .map(|m| m.name.trim())
        .filter(|g| !g.is_empty())
        .unwrap_or("")
}

/// せん断補強筋のグレード名。断面のせん断補強筋材料
/// （`Section::shear_rebar_material`）の名前を返す。未割当時の扱いは
/// [`main_rebar_grade`] と同じ。
pub fn shear_rebar_grade(shear_mat: Option<&Material>) -> &str {
    shear_mat
        .map(|m| m.name.trim())
        .filter(|g| !g.is_empty())
        .unwrap_or("")
}

/// 主筋の降伏点 σy [N/mm²]（終局曲げ ΣMy 算定用）。断面の主筋材料の `fy` を用いる。
/// 未割当・未設定時は 0 を返す。
pub fn rebar_sigma_y_of(rebar_mat: Option<&Material>) -> f64 {
    sepika_core::material_grade::rebar_yield_strength(rebar_mat).unwrap_or(0.0)
}
