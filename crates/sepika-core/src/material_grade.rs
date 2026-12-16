//! 材料グレード名（`SS400`・`SD345`・`Fc21` 等）から規格値を解決する対応表。
//!
//! 鋼材の基準強度 F・鉄筋の基準強度・コンクリート設計基準強度 Fc を扱う。
//!
//! - [`steel_f_value`] — 鋼材の基準強度 F（完全一致、板厚区分対応）
//! - [`steel_f_value_prefix`] — 同（対応する種別記号付き名称。`SN490B` → `SN490` 等）
//! - [`resolve_steel_f`] — 割当鋼材と製品実板厚からの基準強度解決
//! - [`rebar_f_value`] — 鉄筋の基準強度（`SD345` → 345 等）
//! - [`rebar_grade_f_value`] — 同（高強度鉄筋の製品名を含む。`KH785` → 785 等）
//! - [`rebar_yield_strength`] / [`shear_rebar_yield_strength`] — 配筋の材質からの σy・σwy 解決
//! - [`is_supported_shear_rebar_grade`] — せん断補強筋として対応するグレードかどうかの判定
//! - [`shear_rebar_material_issue`] — 未対応グレード・`fy` 未設定をまとめた材料不備の判定
//! - [`parse_concrete_fc`] — コンクリート `FcXX` 名称の解釈
//! - [`material_presets`] — 標準材料プリセット一覧

use crate::model::{Material, MaterialCategory, Section};
use crate::section_shape::{concrete_young_modulus_gamma, SectionShape, E_STEEL};
use crate::units::{
    concrete_unit_weight_kn_m3, to_internal::mass_density_from_unit_weight_kn_m3, ConcreteClass,
    ConcreteComposition, STEEL_MASS_DENSITY_TON_MM3,
};

/// 板厚 2 区分（`t<=40` / `40<t<=100`）の F 値を返す。
/// 100mm 超は規定がないため最終区分値をそのまま用いる（非保守的になり得る）。
fn bucket2(t: f64, le40: f64, gt40: f64) -> f64 {
    if t <= 40.0 {
        le40
    } else {
        gt40
    }
}

/// 鋼材の基準強度表で扱う分類名一覧。種別記号付きの対応名は別途解決する。
pub const STEEL_GRADES: &[&str] = &[
    "SS400", "SS490", "SM400", "SM490", "SM520", "SN400", "SN490", "STK400", "STK490", "STKN400",
    "STKN490", "STKR400", "STKR490", "SNR400", "SNR490", "SSC400", "SWH400", "BCR295", "BCP235",
    "BCP325", "TMCP325", "TMCP355", "TMCP385", "TMCP440", "SA440", "LY100", "LY225",
];

/// 鋼材の基準強度 F [N/mm²]。板厚は mm で指定する。
/// SM520 は有効厚さ 100 mm 以下の 3 区分を返し、範囲外は `None`。
/// その他の対応鋼種・認定品の板厚区分は鋼種ごとに適用する。
pub fn steel_f_value(grade: &str, thickness: f64) -> Option<f64> {
    match grade {
        "SS400" | "SM400" | "SN400" | "STK400" | "STKN400" | "STKR400" | "SNR400" | "SSC400"
        | "SWH400" => Some(bucket2(thickness, 235.0, 215.0)),
        "SS490" => Some(bucket2(thickness, 275.0, 255.0)),
        "SM490" | "SN490" | "STK490" | "STKN490" | "STKR490" | "SNR490" => {
            Some(bucket2(thickness, 325.0, 295.0))
        }
        "SM520" if thickness.is_finite() && thickness > 0.0 && thickness <= 100.0 => {
            Some(if thickness <= 40.0 {
                355.0
            } else if thickness <= 75.0 {
                335.0
            } else {
                325.0
            })
        }
        "SM520" => None,
        "BCR295" => Some(295.0),
        "BCP235" => Some(235.0),
        "BCP325" => Some(325.0),
        "TMCP325" => Some(325.0),
        "TMCP355" => Some(355.0),
        "TMCP385" => Some(385.0),
        "TMCP440" => Some(440.0),
        "SA440" => Some(440.0),
        "LY100" => Some(80.0),
        "LY225" => Some(205.0),
        _ => None,
    }
}

/// 対応する鋼材名から基準強度表の分類名を返す。前後空白は除き、大小文字は区別する。
pub fn steel_grade_base(name: &str) -> Option<&'static str> {
    let name = name.trim();
    if name == "JBCR295" {
        return Some("BCR295");
    }
    STEEL_GRADES.iter().copied().find(|base| {
        name == *base
            || name.strip_prefix(base).is_some_and(|suffix| match *base {
                "SN400" | "SM400" => matches!(suffix, "A" | "B" | "C"),
                "SN490" => matches!(suffix, "B" | "C"),
                "SM490" => matches!(suffix, "A" | "B" | "C" | "YA" | "YB"),
                "SM520" => matches!(suffix, "B" | "C"),
                "STKN400" => matches!(suffix, "B" | "W"),
                "STKN490" => suffix == "B",
                "SNR400" => matches!(suffix, "A" | "B"),
                "SNR490" => suffix == "B",
                _ => false,
            })
    })
}

/// 鋼材の基準強度 F [N/mm²]（板厚 `[mm]` 区分対応）。
/// 対応済みの分類名・種別記号付き名称のみ解決し、任意の前方一致は行わない。
/// 前後空白は除き、大小文字は区別する。未知の名称は `None`。
pub fn steel_f_value_prefix(name: &str, thickness: f64) -> Option<f64> {
    steel_grade_base(name).and_then(|grade| steel_f_value(grade, thickness))
}

/// 材種または製品板厚が基準強度 F の適用外の場合に、未算定理由を返す。
pub fn steel_f_value_issue(name: &str, thickness: f64) -> Option<String> {
    listed_steel_f(name, Some(thickness), true).err()
}

/// 割当鋼材と製品板厚 [mm] から基準強度 F [N/mm²] を求める。材種または板厚が適用外の場合は理由を返す。
pub fn resolve_steel_f(mat: Option<&Material>, thickness_mm: Option<f64>) -> Result<f64, String> {
    let mat = assigned_steel_material(mat)?;
    listed_steel_f(&mat.name, thickness_mm, true)
}

/// 公称値を使う解析の鋼材強度 [N/mm²]。対応名の表値または登録済みの公称値を使う。
pub fn resolve_nominal_steel_f(mat: Option<&Material>, thickness_mm: f64) -> Result<f64, String> {
    let mat = assigned_steel_material(mat)?;
    if steel_grade_base(&mat.name).is_some() {
        return listed_steel_f(&mat.name, Some(thickness_mm), false);
    }
    nominal_steel_yield_mpa(mat)
}

fn nominal_steel_yield_mpa(mat: &Material) -> Result<f64, String> {
    mat.fy
        .filter(|fy| fy.is_finite() && *fy > 0.0)
        .ok_or_else(|| {
            format!(
                "鋼材「{}」の公称降伏応力度 fy は有限の正値が必要です",
                mat.name
            )
        })
}

fn assigned_steel_material(mat: Option<&Material>) -> Result<&Material, String> {
    let mat = mat.ok_or("鋼材が未割当、または参照先が不明です")?;
    if mat.category != MaterialCategory::Steel {
        return Err(format!("材料「{}」は鋼材ではありません", mat.name));
    }
    Ok(mat)
}

fn listed_steel_f(
    name: &str,
    thickness_mm: Option<f64>,
    check_certified_range: bool,
) -> Result<f64, String> {
    let grade = steel_grade_base(name).ok_or_else(|| {
        format!(
            "鋼材「{}」は基準強度 F の対応リストにありません",
            name.trim()
        )
    })?;
    let thickness_mm = thickness_mm.filter(|t| t.is_finite() && *t > 0.0).ok_or_else(|| {
        format!("鋼材「{name}」の基準強度 F に必要な実板厚が未入力または適用範囲外です。正の有限値 [mm] を入力してください")
    })?;
    if check_certified_range {
        if let Some(reason) = certified_steel_thickness_issue(name, grade, thickness_mm) {
            return Err(reason);
        }
    }
    if thickness_mm > 100.0
        && matches!(
            grade,
            "SS400"
                | "SM400"
                | "SN400"
                | "STK400"
                | "STKN400"
                | "STKR400"
                | "SNR400"
                | "SSC400"
                | "SWH400"
                | "SS490"
                | "SM490"
                | "SN490"
                | "STK490"
                | "STKN490"
                | "STKR490"
                | "SNR490"
                | "SM520"
        )
    {
        return Err(format!("鋼材「{name}」の実板厚 {thickness_mm} mm は基準強度 F の適用範囲（0 < t ≤ 100 mm）外です"));
    }
    steel_f_value(grade, thickness_mm).ok_or_else(|| {
        format!("鋼材「{name}」の実板厚 {thickness_mm} mm に対する基準強度 F が未定義です")
    })
}

fn certified_steel_thickness_issue(name: &str, grade: &str, thickness_mm: f64) -> Option<String> {
    let (within_range, range) = match grade {
        "BCR295" => Some(((6.0..=28.0).contains(&thickness_mm), "6 ≤ t ≤ 28 mm")),
        "BCP235" | "BCP325" => Some(((12.0..=40.0).contains(&thickness_mm), "12 ≤ t ≤ 40 mm")),
        "TMCP325" | "TMCP355" => Some((
            (40.0..=100.0).contains(&thickness_mm) && thickness_mm > 40.0,
            "40 < t ≤ 100 mm",
        )),
        "TMCP385" => Some(((12.0..=100.0).contains(&thickness_mm), "12 ≤ t ≤ 100 mm")),
        "SA440" | "TMCP440" => Some(((19.0..=100.0).contains(&thickness_mm), "19 ≤ t ≤ 100 mm")),
        "LY100" | "LY225" => Some(((6.0..=40.0).contains(&thickness_mm), "6 ≤ t ≤ 40 mm")),
        _ => None,
    }?;
    (!within_range).then(|| {
        format!("鋼材「{name}」の実板厚 {thickness_mm} mm は {grade} の適用範囲（{range}）外です")
    })
}

/// 認定鋼材の断面形状が設計で採用できる製品の範囲外なら理由を返す。
pub fn steel_product_shape_issue(name: &str, shape: Option<&SectionShape>) -> Option<String> {
    let grade = steel_grade_base(name)?;
    match grade {
        "BCR295" | "BCP235" | "BCP325" if !matches!(shape, Some(SectionShape::SteelBox { .. })) => {
            Some(format!(
                "鋼材「{name}」は設計上、角形鋼管の製品を対象とします"
            ))
        }
        "LY100" | "LY225" if matches!(shape, None | Some(SectionShape::SteelPipe { .. })) => Some(
            format!("鋼材「{name}」は設計上、断面形状を確認できる鋼板製品を対象とします"),
        ),
        "SA440" | "TMCP325" | "TMCP355" | "TMCP385" | "TMCP440"
            if matches!(shape, Some(SectionShape::SteelPipe { .. })) =>
        {
            Some(format!(
                "鋼材「{name}」の円形鋼管は設計の対応製品に含まれません"
            ))
        }
        _ => None,
    }
}

/// 材種・製品の適用範囲外を示す。材料割当や板厚そのものの不正は個別の入力検証で扱う。
pub fn steel_design_scope_issue(sec: &Section, mat: &Material) -> Option<String> {
    if mat.category != MaterialCategory::Steel {
        return None;
    }
    let Some(grade) = steel_grade_base(&mat.name) else {
        return Some(format!(
            "鋼材「{}」は基準強度 F の対応リストにありません",
            mat.name.trim()
        ));
    };
    steel_product_shape_issue(&mat.name, sec.shape.as_ref()).or_else(|| {
        steel_product_thicknesses(sec)
            .into_iter()
            .flatten()
            .filter(|t| t.is_finite() && *t > 0.0)
            .find_map(|t| certified_steel_thickness_issue(&mat.name, grade, t))
    })
}

/// 断面形状の製品板厚 [mm]。形状から確認できない場合は断面に明示された板厚を使う。
pub fn steel_product_thicknesses(sec: &Section) -> [Option<f64>; 2] {
    match sec.shape.as_ref() {
        Some(SectionShape::SteelBox {
            thick,
            horizontal_thick,
            ..
        }) => [Some(*thick), Some(*horizontal_thick)],
        Some(
            SectionShape::SteelH {
                web_thick,
                flange_thick,
                ..
            }
            | SectionShape::SteelChannel {
                web_thick,
                flange_thick,
                ..
            }
            | SectionShape::SteelTee {
                web_thick,
                flange_thick,
                ..
            },
        ) => [Some(*web_thick), Some(*flange_thick)],
        Some(
            SectionShape::SteelAngle { thick, .. }
            | SectionShape::SteelPipe { thick, .. }
            | SectionShape::SteelFlatBar { thick, .. },
        ) => [Some(*thick), None],
        Some(SectionShape::SteelRoundBar { dia }) => [Some(*dia), None],
        _ => [sec.thickness, None],
    }
}

/// 断面を一つの基準強度で評価する場合の F [N/mm²]。実板厚のうち最小の F を用いる。
pub fn resolve_steel_section_f(sec: &Section, mat: Option<&Material>) -> Result<f64, String> {
    if let Some(reason) =
        mat.and_then(|mat| steel_product_shape_issue(&mat.name, sec.shape.as_ref()))
    {
        return Err(format!("断面「{}」: {reason}", sec.name));
    }
    let thicknesses = steel_product_thicknesses(sec);
    thicknesses
        .into_iter()
        .flatten()
        .try_fold(f64::INFINITY, |minimum, thickness| {
            resolve_steel_f(mat, Some(thickness)).map(|f| minimum.min(f))
        })
        .and_then(|f| {
            if f.is_finite() {
                Ok(f)
            } else {
                resolve_steel_f(mat, None)
            }
        })
        .map_err(|reason| format!("断面「{}」: {reason}", sec.name))
}

/// 既知の鋼管専用材種なら真。未知名は鋼管専用とみなさない。
pub fn is_tube_steel_grade(name: &str) -> bool {
    matches!(
        steel_grade_base(name),
        Some(
            "STK400"
                | "STK490"
                | "STKR400"
                | "STKR490"
                | "STKN400"
                | "STKN490"
                | "BCR295"
                | "BCP235"
                | "BCP325"
        )
    )
}

/// 保有水平耐力計算（プッシュオーバー）用の材料強度割増係数。
///
/// 材料強度の基準強度は表の数値の 1.1 倍以下（JIS 規格品・大臣認定品）、
/// ただし 590N 級（SA440・TMCP440。HBL®440/G440 等の認定条件）は 1.05 倍以下と
/// できる規定（H12 建告第2464号の運用・各認定条件）に基づく。
/// 対応済み名称のみ解決し、前後空白は除き、大小文字は区別する。
/// 名称から鋼材グレードを解決できない材料（直接入力材料）は割増しない（1.0）。
///
/// 本係数は保有水平耐力計算（プッシュオーバー）の部材耐力算定にのみ用い、
/// 許容応力度計算（一次設計）には適用しない。
pub fn steel_material_strength_factor(name: &str) -> f64 {
    match steel_grade_base(name) {
        Some("SA440" | "TMCP440") => 1.05,
        Some(_) => 1.1,
        None => 1.0,
    }
}

/// 保有水平耐力計算に用いる鋼材の材料強度割増係数。
/// 材種の適用と基準強度 F は断面と実板厚から別途確認する。
pub fn material_strength_factor_steel(mat: &crate::model::Material) -> f64 {
    steel_material_strength_factor(&mat.name)
}

/// 製品板厚 [mm] に対応する保有水平耐力計算用の鋼材強度 [N/mm²]。
pub fn resolve_steel_material_strength(mat: &Material, thickness_mm: f64) -> Result<f64, String> {
    resolve_steel_f(Some(mat), Some(thickness_mm)).map(|f| f * material_strength_factor_steel(mat))
}

/// 断面を一つの材料強度で評価する場合の保有水平耐力計算用の鋼材強度 [N/mm²]。
pub fn resolve_steel_section_material_strength(
    sec: &Section,
    mat: &Material,
) -> Result<f64, String> {
    resolve_steel_section_f(sec, Some(mat)).map(|f| f * material_strength_factor_steel(mat))
}

/// 増分解析の鋼材強度 [N/mm²]。対応材種は設計用の材料強度、対応外は公称値を使う。
pub fn resolve_incremental_steel_strength(sec: &Section, mat: &Material) -> Result<f64, String> {
    if steel_grade_base(&mat.name).is_some() {
        resolve_steel_section_material_strength(sec, mat)
    } else {
        nominal_steel_yield_mpa(assigned_steel_material(Some(mat))?)
    }
}

/// 保有水平耐力の判定に必要な鋼部材の材料強度を確認できない場合に、対象と理由を返す。
pub fn steel_holding_material_issue(model: &crate::model::Model) -> Option<String> {
    use crate::model::ElementKind;
    use crate::structure_kind::{member_structure_kind, StructureKind};

    model.elements.iter().find_map(|elem| {
        if !matches!(elem.kind, ElementKind::Beam | ElementKind::Brace { .. })
            || member_structure_kind(model, elem) != StructureKind::S
        {
            return None;
        }
        let strength = model.element_section(elem).ok_or_else(|| "断面が未割当です".to_owned())
            .and_then(|section| resolve_steel_section_f(section, model.element_material(elem)));
        strength.err().map(|reason| format!(
            "部材 ID {} の鋼材強度: {reason}。この増分解析を保有水平耐力・保証設計に採用できません", elem.id.0
        ))
    })
}

const ORDINARY_JIS_REBAR_MAX_STRENGTH_FACTOR: f64 = 1.1;

/// 保有水平耐力計算の壁縦筋に用いる無次元の材料強度割増係数。
/// SD490 は 1.0。他の材種は直接指定値を優先し、空欄は 1.1。
/// JIS材の入力は [`rebar_material_strength_issue`] で検証する。せん断補強筋には適用しない。
pub fn material_strength_factor_rebar(mat: &crate::model::Material) -> f64 {
    if main_rebar_grade(mat) == Some("SD490") {
        1.0
    } else {
        mat.strength_factor.unwrap_or(1.1)
    }
}

/// 保有水平耐力計算とRC柱の軸終局照査の主筋割増係数。
/// 対応済みJIS材種以外は、入力係数を使い、空欄は 1.0 とする。
pub fn material_strength_factor_main_rebar(mat: &crate::model::Material) -> f64 {
    if has_jis_rebar_strength_limit(mat) {
        material_strength_factor_rebar(mat)
    } else {
        mat.strength_factor.unwrap_or(1.0)
    }
}

fn main_rebar_grade(mat: &crate::model::Material) -> Option<&str> {
    (mat.category == crate::model::MaterialCategory::Rebar).then(|| mat.name.trim())
}

/// 対応材種の主筋許容引張・圧縮応力度 `[N/mm²]` を長期、短期の順で返す。径は呼び名または `[mm]`。
/// 名称だけで許容値を確定できないUSD590系・USD685系などは None。
pub fn rebar_tension_limits(grade: &str, diameter: f64) -> Option<(f64, f64)> {
    let fy = standard_deformed_rebar_strength(grade)?;
    let long = if fy == 295.0 || diameter > 28.0 {
        195.0
    } else {
        215.0
    };
    Some((long, fy))
}

/// 標準異形鉄筋の基準強度 [N/mm²]。未対応の材種名は None。
pub fn standard_deformed_rebar_strength(grade: &str) -> Option<f64> {
    match grade.trim() {
        "SD295" | "SD295A" | "SD295B" => Some(295.0),
        "SD345" => Some(345.0),
        "SD390" => Some(390.0),
        "SD490" => Some(490.0),
        _ => None,
    }
}

fn ordinary_jis_rebar_fy(grade: &str) -> Option<f64> {
    match grade {
        "SDR235" => Some(235.0),
        "SD490" => None,
        _ => standard_deformed_rebar_strength(grade),
    }
}

/// 保有水平耐力計算で基準強度と割増を検証する JIS 主筋・壁縦筋の材種かを返す。
/// 鉄筋材料名の前後の空白は除く。
pub fn has_jis_rebar_strength_limit(mat: &crate::model::Material) -> bool {
    main_rebar_grade(mat)
        .is_some_and(|grade| grade == "SD490" || ordinary_jis_rebar_fy(grade).is_some())
}

/// D41以下のRC規準4条の異形鉄筋で、材種と入力が一致する降伏強度 [N/mm²]。
pub fn rc_standard_deformed_rebar_fy(
    mat: &crate::model::Material,
    size: crate::section_shape::RebarSize,
) -> Option<f64> {
    let grade = main_rebar_grade(mat)?;
    if !matches!(size, crate::section_shape::RebarSize::Standard(_)) {
        return None;
    }
    let fy = standard_deformed_rebar_strength(grade)?;
    (mat.fy == Some(fy)).then_some(fy)
}

/// 梁・柱の主筋で、適用条件の確認に基づく材料強度の直接入力が必要かを返す。
/// 既知の高強度鉄筋名と、対応済みJIS材種以外の490 N/mm²を超えるFyを対象とする。
pub fn requires_direct_high_strength_main_rebar(mat: &crate::model::Material) -> bool {
    let grade = mat.name.trim();
    matches!(
        grade,
        "USD590" | "USD590A" | "USD590B" | "USD685" | "USD685A" | "USD685B"
    ) || (!has_jis_rebar_strength_limit(mat) && mat.fy.is_some_and(|fy| fy > 490.0))
}

/// 保有水平耐力計算で梁・柱の主筋に使う鉄筋区分の材料について、強度の入力不備を返す。
/// 高強度鉄筋の直接入力では Fy [N/mm²]、割増係数、その積が正の有限値であることを求める。
pub fn main_rebar_material_strength_issue(mat: &crate::model::Material) -> Option<String> {
    if is_round_rebar(&mat.name) || !requires_direct_high_strength_main_rebar(mat) {
        return rebar_material_strength_issue(mat);
    }
    let fy = mat.fy.filter(|fy| fy.is_finite() && *fy > 0.0);
    let factor = material_strength_factor_main_rebar(mat);
    let reason = match fy {
        None => "Fy には正の有限値 [N/mm²] が必要です",
        Some(_) if !factor.is_finite() || factor <= 0.0 => "割増には正の有限値が必要です",
        Some(fy) => {
            let strength = fy * factor;
            if strength.is_finite() && strength > 0.0 {
                return None;
            }
            "割増後の材料強度には正の有限値が必要です"
        }
    };
    Some(format!(
        "材料 ID {}「{}」の保有水平耐力計算用の入力を確認してください。{reason}。設計者が認定・指定書等の適用条件を確認し、採用する Fy [N/mm²] と必要に応じて割増を入力してください",
        mat.id.0, mat.name
    ))
}

/// 保有水平耐力計算で JIS 主筋・壁縦筋に使う材料の入力不備を返す。
/// Fy [N/mm²] は材種の基準強度、割増は空欄または材種ごとの許容範囲が必要。
pub fn rebar_material_strength_issue(mat: &crate::model::Material) -> Option<String> {
    let grade = main_rebar_grade(mat)?;
    if is_round_rebar(grade) {
        return Some(format!("丸鋼材種 {grade} はRC鉄筋の対象外です"));
    }
    if grade == "SD490" {
        return (mat.fy != Some(490.0) || mat.strength_factor.is_some_and(|factor| factor != 1.0))
            .then(|| {
                format!(
                    "材料 ID {}「{}」（材種 SD490）は保有水平耐力計算で Fy = 490 N/mm²、割増は空欄または 1.0 が必要です",
                    mat.id.0, mat.name
                )
            });
    }
    let fy = ordinary_jis_rebar_fy(grade)?;
    let allowed_factors = 1.0..=ORDINARY_JIS_REBAR_MAX_STRENGTH_FACTOR;
    let invalid_factor = mat
        .strength_factor
        .is_some_and(|factor| !allowed_factors.contains(&factor));
    (mat.fy != Some(fy) || invalid_factor).then(|| {
        format!(
            "材料 ID {}「{}」（材種 {grade}）は保有水平耐力計算で Fy = {fy} N/mm²、割増は空欄または 1.0～{ORDINARY_JIS_REBAR_MAX_STRENGTH_FACTOR} が必要です",
            mat.id.0, mat.name
        )
    })
}

/// 鉄筋の基準強度 [N/mm²]（H12 建告第2464号）。
///
/// RC鉄筋の対象外とする丸鋼材種。
pub fn is_round_rebar(name: &str) -> bool {
    name.trim().strip_prefix("SR").is_some_and(|suffix| {
        suffix
            .trim_start_matches('R')
            .starts_with(|c: char| c.is_ascii_digit())
    })
}

/// SD材種の数値部分による基準強度 [N/mm²]。名称を解決できなければ None。
pub fn rebar_f_value(name: &str) -> Option<f64> {
    let rest = name.strip_prefix("SD")?;
    let digits: String = rest.chars().take_while(|c| c.is_ascii_digit()).collect();
    digits.parse::<f64>().ok().filter(|v| *v > 0.0)
}

/// 鉄筋のグレード名から降伏点（基準強度）[N/mm²] を解決する。
///
/// 規格名・既知の製品名から基準強度を解決する。
///
/// [`rebar_f_value`]（異形鉄筋 `SD` の接頭辞規則）で解けない名称は、
/// 大臣認定品の高強度鉄筋として**名称末尾の数値**を強度とみなす
/// （`USD685` → 685、`KH785`（スーパーフープ）→ 785、`SBPD1275` → 1275 等。
/// いずれも製品名の数値が降伏点 [N/mm²] を表す命名規則）。
/// 数値を含まない名称は `None`。
pub fn rebar_grade_f_value(name: &str) -> Option<f64> {
    let name = name.trim();
    if is_round_rebar(name) {
        return None;
    }
    if let Some(v) = rebar_f_value(name) {
        return Some(v);
    }
    let digits: String = name
        .chars()
        .rev()
        .take_while(|c| c.is_ascii_digit())
        .collect::<Vec<_>>()
        .into_iter()
        .rev()
        .collect();
    digits.parse::<f64>().ok().filter(|v| *v > 0.0)
}

/// RC 主筋の降伏点 σy [N/mm²] を解決する。
///
/// 断面の主筋材料（[`crate::model::Section::rebar_material`]）の `fy` を用いる。
/// 未割当・`fy` 未設定は `None` を返し、**既定値で埋めない**（未入力のまま既定
/// 345 N/mm² を用いると、SD295 の部材で耐力を過大評価する＝危険側になるため。
/// 非線形解析は `None` を入力不備として停止する）。
///
/// グレード名から強度を推定するのは**取り込みの境界だけ**の役目とし
/// （[`rebar_grade_f_value`]）、内部では材料テーブルの値だけを見る。名称の
/// 打ち間違いがそのまま強度として通ることを構造的に防ぐためである。
pub fn rebar_yield_strength(rebar_mat: Option<&crate::model::Material>) -> Option<f64> {
    rebar_mat
        .filter(|m| !is_round_rebar(&m.name))
        .and_then(|m| m.fy)
        .filter(|v| *v > 0.0)
}

/// せん断補強筋の降伏点 σwy [N/mm²] を解決する。
///
/// 断面のせん断補強筋材料（[`crate::model::Section::shear_rebar_material`]）の
/// `fy` を用いる。材料未割当（`None`）は `None` を返し、呼び出し側が
/// [`SHEAR_REBAR_DEFAULT_FY`]（材料未割当時に用いる SD295 相当の代表値）を既定とする。
/// 材料を割り当てているのに `fy` が未設定の場合は [`shear_rebar_material_issue`] が
/// 不備として扱う（無言で既定値を用いない）。
pub fn shear_rebar_yield_strength(mat: Option<&crate::model::Material>) -> Option<f64> {
    rebar_yield_strength(mat)
}

/// せん断補強筋の材料が未割当（`None`）のときに用いる降伏点 σwy [N/mm²]。
/// SD295 相当の代表値。材料を割り当てている場合には用いない
/// （`fy` 未設定は [`shear_rebar_material_issue`] が不備とする）。
pub const SHEAR_REBAR_DEFAULT_FY: f64 = 295.0;

/// せん断補強筋として対応するグレードかどうかを判定する。
///
/// 対応グレードは `SD295` ・`SD295A`・`SD295B`・`SD345`・`SD390`・
/// `SD490`（名称の明示一致）。名称は trim のみを行い、許容応力度表の行選択にのみ
/// 用いる（材料の降伏強度は `Material.fy` から解決する）。
pub fn is_supported_shear_rebar_grade(name: &str) -> bool {
    standard_deformed_rebar_strength(name).is_some()
}

/// 矩形RC梁・柱の荒川mean式に用いる補強筋強度 [N/mm²]。材種と入力強度の一致を要する。
pub fn arakawa_shear_rebar_strength_mpa(mat: &crate::model::Material) -> Result<f64, &'static str> {
    let nominal = main_rebar_grade(mat)
        .and_then(standard_deformed_rebar_strength)
        .ok_or("荒川mean式に必要なせん断補強筋の材種を確認できません")?;
    let fy = shear_rebar_yield_strength(Some(mat))
        .filter(|fy| fy.is_finite())
        .ok_or("せん断補強筋の降伏強度を確認できません")?;
    if fy > 490.0 {
        return Err("荒川mean式のせん断補強筋の強度上限（異形490 N/mm²）を超えています");
    }
    if fy > nominal {
        return Err("荒川mean式に用いるせん断補強筋の降伏強度が材種の基準強度を超えています");
    }
    if fy < nominal {
        return Err("荒川mean式に用いるせん断補強筋の降伏強度が材種の基準強度を下回っています");
    }
    Ok(nominal)
}

/// 未対応のせん断補強筋グレードに対するエラー文言を組み立てる。
/// 材料名と対応グレードの一覧を示す。
pub fn unsupported_shear_rebar_message(name: &str) -> String {
    format!(
        "せん断補強筋グレード『{}』は未対応です。対応グレードは SD295・SD345・SD390・SD490 です。",
        name.trim()
    )
}

/// せん断補強筋材料の不備（未対応グレード・`fy` 未設定）をまとめて判定する。
///
/// 材料未割当（`None`）は不備なし（`None`）。未対応グレードは
/// [`unsupported_shear_rebar_message`]、対応グレードで `fy` が未設定または 0 以下なら
/// 材料名を含む是正文言を返す。
pub fn shear_rebar_material_issue(mat: Option<&crate::model::Material>) -> Option<String> {
    let mat = mat?;
    if !is_supported_shear_rebar_grade(&mat.name) {
        return Some(unsupported_shear_rebar_message(&mat.name));
    }
    if !mat.fy.is_some_and(|fy| fy > 0.0) {
        return Some(format!(
            "せん断補強筋材料「{}」に降伏強度 fy が設定されていません。fy を設定してください。",
            mat.name.trim()
        ));
    }
    None
}

/// 対応材種のせん断補強筋に入力した Fy [N/mm²] が正の有限値でなければ、是正文言を返す。
pub fn shear_rebar_fy_issue(mat: &crate::model::Material) -> Option<String> {
    (is_supported_shear_rebar_grade(&mat.name)
        && mat.fy.is_some_and(|fy| !fy.is_finite() || fy <= 0.0))
    .then(|| {
        format!(
            "せん断補強筋材料「{}」の降伏強度 Fy が不正です。Fy に正の有限値 [N/mm²] を設定してください。",
            mat.name.trim()
        )
    })
}

/// コンクリートのグレード名 `FcXX` から設計基準強度 Fc [N/mm²] を取り出す。
/// 大文字小文字を問わず `Fc` で始まり、続く数値を Fc とする（`Fc21`→21）。
pub fn parse_concrete_fc(name: &str) -> Option<f64> {
    let rest = name
        .strip_prefix("Fc")
        .or_else(|| name.strip_prefix("FC"))
        .or_else(|| name.strip_prefix("fc"))?;
    let digits: String = rest
        .trim()
        .chars()
        .take_while(|c| c.is_ascii_digit() || *c == '.')
        .collect();
    digits.parse::<f64>().ok().filter(|v| *v > 0.0)
}

/// 標準材料プリセット（内部単位系 N-mm-s。密度は ton/mm³）。
#[derive(Clone, Debug, PartialEq)]
pub struct MaterialPreset {
    pub name: &'static str,
    pub category: MaterialCategory,
    /// ヤング係数 E [N/mm²]
    pub young: f64,
    /// ポアソン比 ν
    pub poisson: f64,
    /// 質量密度 [ton/mm³]
    pub density: f64,
    /// コンクリート設計基準強度 Fc [N/mm²]（鋼材・鉄筋は None）
    pub fc: Option<f64>,
    /// 公称降伏応力度 [N/mm²]（コンクリートは None）。
    pub fy: Option<f64>,
}

/// 標準材料の鉄筋グレード（表示順）。
const PRESET_REBAR: &[&str] = &["SD295", "SD345", "SD390"];

/// 標準材料のコンクリート強度（表示順）。
const PRESET_CONCRETE_FC: &[f64] = &[
    18.0, 21.0, 24.0, 27.0, 30.0, 33.0, 36.0, 40.0, 42.0, 45.0, 50.0, 55.0, 60.0,
];

/// プリセットのコンクリート名（`Fc18`〜`Fc60`）。`PRESET_CONCRETE_FC` と同順。
const PRESET_CONCRETE_NAMES: &[&str] = &[
    "Fc18", "Fc21", "Fc24", "Fc27", "Fc30", "Fc33", "Fc36", "Fc40", "Fc42", "Fc45", "Fc50", "Fc55",
    "Fc60",
];

/// 標準材料プリセット一覧を生成する。
///
/// - 鋼材・鉄筋: E=205000、ν=0.3、質量密度 7.85 t/m³（物理質量。設計用単位体積重量
///   78.5 kN/m³ とは別で、固定荷重側は材料区分から解決する）。
///   鋼材の設計用 F は材種と実板厚から別途決める。
/// - コンクリート: ν=0.2。E は Ec=3.35·10⁴·(γC/24)²·(Fc/60)^(1/3)
///   （γC = γRC - 1.0）。密度は単位体積重量表の γRC（鉄筋込み）から導出する。
pub fn material_presets() -> Vec<MaterialPreset> {
    let steel_density = STEEL_MASS_DENSITY_TON_MM3;
    let mut out = Vec::new();
    for &name in STEEL_GRADES {
        out.push(MaterialPreset {
            name,
            category: MaterialCategory::Steel,
            young: E_STEEL,
            poisson: 0.3,
            density: steel_density,
            fc: None,
            fy: steel_f_value(name, 40.0),
        });
    }
    for &name in PRESET_REBAR {
        out.push(MaterialPreset {
            name,
            category: MaterialCategory::Rebar,
            young: E_STEEL,
            poisson: 0.3,
            density: steel_density,
            fc: None,
            fy: rebar_f_value(name),
        });
    }
    for (&fc, &name) in PRESET_CONCRETE_FC.iter().zip(PRESET_CONCRETE_NAMES) {
        let gamma_rc =
            concrete_unit_weight_kn_m3(fc, ConcreteClass::Normal, ConcreteComposition::Rc);
        let gamma_c = gamma_rc - 1.0;
        out.push(MaterialPreset {
            name,
            category: MaterialCategory::Concrete,
            young: concrete_young_modulus_gamma(fc, gamma_c),
            poisson: 0.2,
            density: mass_density_from_unit_weight_kn_m3(gamma_rc),
            fc: Some(fc),
            fy: None,
        });
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn usd_grade_designations_do_not_supply_main_bar_allowables() {
        for grade in [
            "USD590",
            "USD590A",
            " USD590B ",
            "USD685",
            "USD685A",
            " USD685B ",
        ] {
            for diameter_mm in [19.0, 28.6, 41.0] {
                assert_eq!(rebar_tension_limits(grade, diameter_mm), None);
            }
        }
        assert_eq!(rebar_tension_limits("SD345", 28.0), Some((215.0, 345.0)));
        assert_eq!(rebar_tension_limits("SD345", 28.6), Some((195.0, 345.0)));
        assert_eq!(rebar_tension_limits("UNKNOWN", 19.0), None);
    }

    /// H12 建告第2464号の基準強度表と一致することを確認する（板厚 40mm 以下）。
    #[test]
    fn test_steel_f_value_le40() {
        for (g, f) in [
            ("SS400", 235.0),
            ("SN400", 235.0),
            ("SM400", 235.0),
            ("SM490", 325.0),
            ("SN490", 325.0),
            ("SM520", 355.0),
            ("SS490", 275.0),
            ("BCR295", 295.0),
            ("BCP235", 235.0),
            ("BCP325", 325.0),
            ("TMCP325", 325.0),
            ("TMCP355", 355.0),
            ("TMCP385", 385.0),
            ("TMCP440", 440.0),
            ("SA440", 440.0),
            ("LY100", 80.0),
            ("LY225", 205.0),
        ] {
            assert_eq!(steel_f_value(g, 40.0), Some(f), "{g}");
        }
    }

    /// 板厚 40mm 超の低減（JIS 規格品）と、TMCP・SA440・LY・BCR/BCP が
    /// 板厚によらず一定であることを確認する。SM520 は 75mm 超で 325 へ低減する。
    #[test]
    fn test_steel_f_value_gt40() {
        assert_eq!(steel_f_value("SS400", 41.0), Some(215.0));
        assert_eq!(steel_f_value("SM490", 41.0), Some(295.0));
        assert_eq!(steel_f_value("SN490", 41.0), Some(295.0));
        assert_eq!(steel_f_value("SM520", 41.0), Some(335.0));
        assert_eq!(steel_f_value("SM520", 75.0), Some(335.0));
        assert_eq!(steel_f_value("SM520", 76.0), Some(325.0));
        assert_eq!(steel_f_value("SM520", 100.0), Some(325.0));
        for g in [
            "TMCP325", "TMCP355", "TMCP385", "TMCP440", "SA440", "BCR295", "LY225",
        ] {
            assert_eq!(steel_f_value(g, 41.0), steel_f_value(g, 40.0), "{g}");
        }
    }

    #[test]
    fn supported_steel_names_restore_stock_properties_and_f_values() {
        use crate::standard_material::standard_material_properties;
        for (name, le40, gt40) in [
            ("SS400", 235., 215.),
            ("SS490", 275., 255.),
            ("SM400", 235., 215.),
            ("SM400A", 235., 215.),
            ("SM400B", 235., 215.),
            ("SM400C", 235., 215.),
            ("SM490", 325., 295.),
            ("SM490A", 325., 295.),
            ("SM490B", 325., 295.),
            ("SM490C", 325., 295.),
            ("SM490YA", 325., 295.),
            ("SM490YB", 325., 295.),
            ("SM520", 355., 335.),
            ("SM520B", 355., 335.),
            ("SM520C", 355., 335.),
            ("SN400", 235., 215.),
            ("SN400A", 235., 215.),
            ("SN400B", 235., 215.),
            ("SN400C", 235., 215.),
            ("SN490", 325., 295.),
            ("SN490B", 325., 295.),
            ("SN490C", 325., 295.),
            ("STK400", 235., 215.),
            ("STK490", 325., 295.),
            ("STKN400", 235., 215.),
            ("STKN400B", 235., 215.),
            ("STKN400W", 235., 215.),
            ("STKN490", 325., 295.),
            ("STKN490B", 325., 295.),
            ("STKR400", 235., 215.),
            ("STKR490", 325., 295.),
            ("SNR400", 235., 215.),
            ("SNR400A", 235., 215.),
            ("SNR400B", 235., 215.),
            ("SNR490", 325., 295.),
            ("SNR490B", 325., 295.),
            ("SSC400", 235., 215.),
            ("SWH400", 235., 215.),
            ("BCR295", 295., 295.),
            ("JBCR295", 295., 295.),
            ("BCP235", 235., 235.),
            ("BCP325", 325., 325.),
            ("TMCP325", 325., 325.),
            ("TMCP355", 355., 355.),
            ("TMCP385", 385., 385.),
            ("TMCP440", 440., 440.),
            ("SA440", 440., 440.),
            ("LY100", 80., 80.),
            ("LY225", 205., 205.),
        ] {
            for input in [name.to_owned(), format!(" \t{name}\n ")] {
                let properties = standard_material_properties(&input).unwrap();
                assert_eq!(properties.young, 205000., "{input:?}");
                assert_eq!(properties.poisson, 0.3, "{input:?}");
                assert_eq!(properties.density, 7.85e-9, "{input:?}");
                assert_eq!(properties.fc, None, "{input:?}");
                assert_eq!(properties.fy, Some(le40), "{input:?}");
                assert_eq!(steel_f_value_prefix(&input, 40.), Some(le40), "{input:?}");
                let expected_factor = if matches!(name, "SA440" | "TMCP440") {
                    1.05
                } else {
                    1.1
                };
                assert_eq!(
                    steel_material_strength_factor(&input),
                    expected_factor,
                    "{input:?}"
                );
                assert_eq!(
                    steel_f_value_prefix(&input, 40.001),
                    Some(gt40),
                    "{input:?}"
                );
            }
        }
    }

    #[test]
    fn unsupported_steel_names_do_not_restore_stock_properties_or_f_values() {
        for name in [
            "SN400-custom",
            "sn400b",
            "SM400YA",
            "SM400YB",
            "SM400XYZ",
            "SN400XYZ",
            "SM490XYZ",
            "SM490Y",
            "SN490A",
            "SM520A",
            "STKN400A",
            "STKN490C",
            "STKN490W",
            "SNR400C",
            "SNR490A",
            "SS400A",
            "STK400B",
            "STKR490B",
            "BCR295X",
            "BCR235",
            "TMCP325X",
            "LY100X",
            "SM400AA",
            "SM400A-extra",
            "SM490YAextra",
            "SM400 A",
            "SM 400A",
            "sm400a",
            "Sm400A",
            "SM400a",
            "sn490b",
            "",
            " \t\n",
            "未知",
        ] {
            assert!(
                crate::standard_material::standard_material_properties(name).is_none(),
                "{name:?}"
            );
            assert_eq!(steel_material_strength_factor(name), 1.0, "{name:?}");
            for thickness in [40., 40.001] {
                assert_eq!(steel_f_value_prefix(name, thickness), None, "{name:?}");
            }
        }
    }

    #[test]
    fn test_material_strength_factor_by_context() {
        let mk = |name: &str, factor: Option<f64>| crate::model::Material {
            id: crate::ids::MaterialId(0),
            name: name.to_string(),
            category: MaterialCategory::Steel,
            young: 205000.0,
            poisson: 0.3,
            density: 7.85e-9,
            shear: None,
            fc: None,
            fy: None,
            concrete_class: Default::default(),
            strength_factor: factor,
        };
        for name in [
            "SN400B",
            " SN400B ",
            "SA440",
            " SA440 ",
            "TMCP440",
            " TMCP440 ",
            "SN400-custom",
            "SM400YA",
            "sn400b",
            "未知鋼材",
        ] {
            let mut mat = mk(name, Some(1.07));
            mat.fy = Some(200.0);
            assert_eq!(
                material_strength_factor_steel(&mat),
                steel_material_strength_factor(name),
                "{name:?}"
            );
        }
        assert_eq!(material_strength_factor_steel(&mk("SS400", None)), 1.1);
        assert_eq!(material_strength_factor_steel(&mk("SA440", None)), 1.05);
        assert_eq!(material_strength_factor_steel(&mk("カスタム", None)), 1.0);
        assert_eq!(material_strength_factor_rebar(&mk("Fc24", None)), 1.1);
        assert_eq!(material_strength_factor_rebar(&mk("SD345", None)), 1.1);
        assert_eq!(
            material_strength_factor_steel(&mk("カスタム", Some(1.2))),
            1.0
        );
        assert_eq!(material_strength_factor_rebar(&mk("Fc24", Some(1.0))), 1.0);
        let mut conflict = mk("SD490", Some(1.2));
        conflict.category = MaterialCategory::Concrete;
        assert_eq!(material_strength_factor_rebar(&conflict), 1.2);
        assert!(rebar_material_strength_issue(&conflict).is_none());
    }

    #[test]
    fn test_rebar_f_value() {
        assert_eq!(rebar_f_value("SD295A"), Some(295.0));
        assert_eq!(rebar_f_value("SD345"), Some(345.0));
        assert_eq!(rebar_f_value("SD390"), Some(390.0));
        assert_eq!(rebar_f_value("SR235"), None);
        assert_eq!(rebar_f_value("SS400"), None);
    }

    #[test]
    fn standard_deformed_rebar_strength_is_limited_to_supported_designations() {
        for grade in ["SD295", "SD295A", "SD295B"] {
            assert_eq!(standard_deformed_rebar_strength(grade), Some(295.));
        }
        assert_eq!(standard_deformed_rebar_strength("SD490"), Some(490.));
        for grade in ["SD295X", "SD400", "SDR235", "USD685"] {
            assert_eq!(standard_deformed_rebar_strength(grade), None);
        }
    }

    #[test]
    fn jis_main_rebar_strength_limits_use_the_grade_reference_strength() {
        for (grade, fy) in [
            ("SDR235", 235.0),
            ("SD295", 295.0),
            ("SD295A", 295.0),
            ("SD295B", 295.0),
            ("SD345", 345.0),
            ("SD390", 390.0),
        ] {
            let mut mat = rebar_mat(grade, Some(fy));
            mat.strength_factor = Some(1.1);
            assert!(rebar_material_strength_issue(&mat).is_none(), "{grade}");
            mat.strength_factor = Some(1.2);
            assert!(rebar_material_strength_issue(&mat).is_some(), "{grade}");
            mat.strength_factor = Some(1.0);
            mat.fy = Some(fy + 1.0);
            assert!(rebar_material_strength_issue(&mat).is_some(), "{grade}");
        }

        for name in ["sd345", "SD345-別材料", "USD685"] {
            let mut mat = rebar_mat(name, Some(400.0));
            mat.strength_factor = Some(1.2);
            assert!(rebar_material_strength_issue(&mat).is_none(), "{name}");
        }
    }

    /// 高強度鉄筋の製品名は末尾の数値を降伏点とみなす。
    #[test]
    fn test_rebar_grade_f_value_high_strength() {
        assert_eq!(rebar_grade_f_value("SD345"), Some(345.0));
        assert_eq!(rebar_grade_f_value("USD685"), Some(685.0));
        assert_eq!(rebar_grade_f_value("KH785"), Some(785.0));
        assert_eq!(rebar_grade_f_value("UB785"), Some(785.0));
        assert_eq!(rebar_grade_f_value("SBPD1275"), Some(1275.0));
        assert_eq!(rebar_grade_f_value("不明"), None);
    }

    /// 鉄筋材料の見本（`fy` を指定して作る）。
    fn rebar_mat(name: &str, fy: Option<f64>) -> crate::model::Material {
        crate::model::Material {
            strength_factor: None,
            concrete_class: Default::default(),
            id: crate::ids::MaterialId(0),
            name: name.into(),
            category: MaterialCategory::Rebar,
            young: 205000.0,
            poisson: 0.3,
            density: 0.0,
            shear: None,
            fc: None,
            fy,
        }
    }

    /// 主筋 σy は断面の主筋材料の `fy` だけから決まる。材料が未割当のとき、
    /// および `fy` が未設定・非正値のときは None（既定値で埋めない）。
    #[test]
    fn test_rebar_yield_strength_resolution_order() {
        let mut mat = rebar_mat("SD295A", Some(295.0));
        assert_eq!(rebar_yield_strength(Some(&mat)), Some(295.0));
        mat.fy = None;
        assert_eq!(rebar_yield_strength(Some(&mat)), None);
        mat.fy = Some(0.0);
        assert_eq!(rebar_yield_strength(Some(&mat)), None);
        assert_eq!(rebar_yield_strength(None), None);
    }

    /// せん断補強筋 σwy も材料の `fy` から解決し、未設定は None（既定 295 は呼び出し側）。
    #[test]
    fn test_shear_rebar_yield_strength() {
        let mat = rebar_mat("SD345", Some(345.0));
        assert_eq!(shear_rebar_yield_strength(Some(&mat)), Some(345.0));
        assert_eq!(shear_rebar_yield_strength(None), None);
        assert_eq!(SHEAR_REBAR_DEFAULT_FY, 295.0);
    }

    /// せん断補強筋として対応するグレードの判定。対応は SD295 系・
    /// SD345・SD390・SD490 の明示一致のみで、高強度製品名・`SD295` の未知名は未対応とする。
    #[test]
    fn test_is_supported_shear_rebar_grade() {
        for name in [
            "SD295",
            "SD295A",
            "SD295B",
            "SD345",
            "SD390",
            "SD490",
            "  SD345  ",
        ] {
            assert!(is_supported_shear_rebar_grade(name), "{name} は対応");
        }
        for name in [
            "KH785",
            "UB785",
            "SBPD1275",
            "USD685",
            "",
            "S",
            "SS400",
            "SD295X",
            "SD295Z",
            "SD295-FOO",
        ] {
            assert!(!is_supported_shear_rebar_grade(name), "{name} は未対応");
        }
    }

    /// 未対応グレードのエラー文言に材料名と対応グレードの一覧が含まれる。
    #[test]
    fn test_unsupported_shear_rebar_message() {
        let msg = unsupported_shear_rebar_message("KH785");
        assert!(msg.contains("KH785"), "{msg}");
        assert!(msg.contains("SD295・SD345・SD390・SD490"), "{msg}");
    }

    /// せん断補強筋材料の不備判定: 未割当は不備なし、未対応グレードと
    /// 対応グレードの `fy` 未設定（0 以下を含む）は不備とする。
    #[test]
    fn arakawa_requires_matching_deformed_bar_strength() {
        for grade in ["SR235", "SR295", "SRR235"] {
            assert_eq!(rebar_grade_f_value(grade), None);
            assert!(!is_supported_shear_rebar_grade(grade));
            assert!(arakawa_shear_rebar_strength_mpa(&rebar_mat(grade, Some(235.0))).is_err());
        }
        assert_eq!(
            arakawa_shear_rebar_strength_mpa(&rebar_mat("SD490", Some(490.0))),
            Ok(490.0)
        );
        for fy in [294.0, 296.0, f64::NAN] {
            assert!(arakawa_shear_rebar_strength_mpa(&rebar_mat("SD295", Some(fy))).is_err());
        }
    }

    #[test]
    fn test_shear_rebar_material_issue() {
        assert_eq!(shear_rebar_material_issue(None), None);
        assert_eq!(
            shear_rebar_material_issue(Some(&rebar_mat("SD295", Some(295.0)))),
            None
        );
        let msg = shear_rebar_material_issue(Some(&rebar_mat("KH785", Some(785.0)))).unwrap();
        assert!(msg.contains("KH785"), "{msg}");
        for fy in [None, Some(0.0)] {
            let msg = shear_rebar_material_issue(Some(&rebar_mat("SD295", fy))).unwrap();
            assert!(msg.contains("SD295") && msg.contains("fy"), "{msg}");
        }
        for name in ["SD295X", "SD295Z", "SD295-FOO"] {
            let msg = shear_rebar_material_issue(Some(&rebar_mat(name, Some(295.0)))).unwrap();
            assert!(msg.contains(name), "{msg}");
            assert!(msg.contains("未対応"), "{msg}");
        }
    }

    #[test]
    fn test_parse_concrete_fc() {
        assert_eq!(parse_concrete_fc("Fc21"), Some(21.0));
        assert_eq!(parse_concrete_fc("FC36"), Some(36.0));
        assert_eq!(parse_concrete_fc("fc60"), Some(60.0));
        assert_eq!(parse_concrete_fc("SD345"), None);
    }

    /// プリセット一覧: 件数・代表値・コンクリートの γ 帯依存を確認する。
    #[test]
    fn test_material_presets() {
        let presets = material_presets();
        assert_eq!(presets.len(), STEEL_GRADES.len() + 3 + 13);
        let steel_names: Vec<_> = presets
            .iter()
            .filter(|preset| preset.category == MaterialCategory::Steel)
            .map(|preset| preset.name)
            .collect();
        assert_eq!(steel_names, STEEL_GRADES);
        let find = |name: &str| {
            presets
                .iter()
                .find(|p| p.name == name)
                .unwrap_or_else(|| panic!("preset {name} not found"))
        };

        let ss400 = find("SS400");
        assert_eq!(ss400.category, MaterialCategory::Steel);
        assert_eq!(ss400.young, 205000.0);
        assert_eq!(ss400.fy, Some(235.0));

        let ly100 = find("LY100");
        assert_eq!(ly100.fy, Some(80.0));

        let sd345 = find("SD345");
        assert_eq!(sd345.category, MaterialCategory::Rebar);
        assert_eq!(sd345.fy, Some(345.0));

        // コンクリート: Fc≤36 は γ=23、36<Fc≤48 は γ=23.5、48<Fc は γ=24 で Ec を算定。
        let fc24 = find("Fc24");
        assert_eq!(fc24.category, MaterialCategory::Concrete);
        assert_eq!(fc24.fc, Some(24.0));
        let ec24 = 3.35e4 * (23.0f64 / 24.0).powi(2) * (24.0f64 / 60.0).powf(1.0 / 3.0);
        assert!((fc24.young - ec24).abs() < 1e-9);
        let fc42 = find("Fc42");
        let ec42 = 3.35e4 * (23.5f64 / 24.0).powi(2) * (42.0f64 / 60.0).powf(1.0 / 3.0);
        assert!((fc42.young - ec42).abs() < 1e-9);
        let fc60 = find("Fc60");
        let ec60 = 3.35e4 * (60.0f64 / 60.0).powf(1.0 / 3.0);
        assert!((fc60.young - ec60).abs() < 1e-9);

        // 密度: 鋼・鉄筋は物理質量密度 7.85 t/m³（= 7.85e-9 t/mm³）、
        // コンクリートは γRC（Fc≤36 の全プリセットで 24.0 kN/m³）。
        assert_eq!(ss400.density, 7.85e-9);
        assert_eq!(sd345.density, 7.85e-9);
        let rho_rc = mass_density_from_unit_weight_kn_m3(24.0);
        for name in ["Fc18", "Fc21", "Fc24", "Fc27", "Fc30", "Fc33", "Fc36"] {
            let p = find(name);
            assert_eq!(p.category, MaterialCategory::Concrete);
            assert!((p.density - rho_rc).abs() < 1e-18, "{name}");
        }
    }
}

#[cfg(test)]
mod steel_f_resolution_tests {
    use super::*;

    fn steel(name: &str, fy: Option<f64>) -> Material {
        Material {
            id: crate::ids::MaterialId(0),
            name: name.into(),
            category: MaterialCategory::Steel,
            young: 205_000.0,
            poisson: 0.3,
            density: 7.85e-9,
            shear: None,
            fc: None,
            fy,
            concrete_class: Default::default(),
            strength_factor: None,
        }
    }

    #[test]
    fn known_steel_uses_the_product_thickness_table_independently_of_explicit_fy() {
        for fy in [None, Some(235.0), Some(999.0)] {
            let material = steel("SS400", fy);
            for (thickness, expected) in [(40.0, 235.0), (40.001, 215.0), (50.0, 215.0)] {
                assert_eq!(
                    resolve_steel_f(Some(&material), Some(thickness)),
                    Ok(expected)
                );
            }
        }
    }

    #[test]
    fn unknown_steel_is_outside_design_scope_even_with_finite_yield_strength() {
        for fy in [None, Some(287.0)] {
            let material = steel("直接入力", fy);
            for thickness_mm in [None, Some(20.0)] {
                let error = resolve_steel_f(Some(&material), thickness_mm).unwrap_err();
                assert!(error.contains("直接入力"));
                assert!(error.contains("対応リスト"));
            }
        }
    }

    #[test]
    fn material_strength_uses_thickness_and_certified_steel_factor() {
        for (name, thickness_mm, expected) in [
            ("SS400", 40.0, 258.5),
            ("SS400", 50.0, 236.5),
            ("SM520B", 75.0, 368.5),
            ("SM520B", 75.001, 357.5),
            ("BCR295", 6.0, 324.5),
            ("JBCR295", 28.0, 324.5),
            ("SA440", 50.0, 462.0),
            ("TMCP440", 50.0, 462.0),
        ] {
            let mut material = steel(name, Some(999.0));
            material.strength_factor = Some(1.5);
            let actual = resolve_steel_material_strength(&material, thickness_mm).unwrap();
            assert!((actual - expected).abs() < 1e-10, "{name}: {actual}");
        }
        let material = steel("BCR295", Some(295.0));
        for thickness_mm in [5.999, 28.001] {
            assert!(resolve_steel_material_strength(&material, thickness_mm).is_err());
        }
        let material = steel("BCP325", Some(325.0));
        assert_eq!(resolve_nominal_steel_f(Some(&material), 9.0), Ok(325.0));
        assert!(resolve_steel_f(Some(&material), Some(9.0)).is_err());
    }

    #[test]
    fn missing_material_or_known_grade_thickness_cannot_be_replaced_by_fy_or_defaults() {
        assert!(resolve_steel_f(None, Some(20.0)).is_err());
        let mut material = steel("SS400", Some(999.0));
        for thickness in [
            None,
            Some(0.0),
            Some(-1.0),
            Some(f64::NAN),
            Some(f64::INFINITY),
            Some(100.001),
        ] {
            assert!(resolve_steel_f(Some(&material), thickness).is_err());
        }
        material.name = "SM520B".into();
        assert!(resolve_steel_f(Some(&material), Some(100.001)).is_err());
        material.category = MaterialCategory::Concrete;
        assert!(resolve_steel_f(Some(&material), Some(20.0)).is_err());
    }
}

#[cfg(test)]
mod sm520_contract_tests {
    use super::*;
    #[test]
    fn sm520_notice_boundaries_and_invalid_thickness_are_fixed() {
        for name in ["SM520", "SM520B", "SM520C", " SM520B "] {
            for (t, expected) in [
                (40.0, Some(355.0)),
                (40.001, Some(335.0)),
                (75.0, Some(335.0)),
                (75.001, Some(325.0)),
                (100.0, Some(325.0)),
                (100.001, None),
            ] {
                assert_eq!(steel_f_value_prefix(name, t), expected, "{name} t={t}");
            }
            for t in [0.0, -1.0, f64::NAN, f64::INFINITY, f64::NEG_INFINITY] {
                assert_eq!(steel_f_value_prefix(name, t), None);
                assert!(steel_f_value_issue(name, t).unwrap().contains("適用範囲"));
            }
        }
    }
}
