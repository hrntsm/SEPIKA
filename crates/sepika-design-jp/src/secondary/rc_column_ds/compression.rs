use super::super::rc_column_shape::ColumnRankShape;
use super::*;
use sepika_core::material_grade::{
    material_strength_factor_main_rebar, rc_standard_deformed_rebar_fy,
};
use sepika_core::model::Material;
use sepika_section::rc_capacity::BalancedSection;

pub(super) fn column_balance(
    shape: &SectionShape,
    strong: bool,
    fc_mpa: f64,
) -> Result<(f64, f64), &'static str> {
    let SectionShape::RcColumnRect { b, d, rebar } = shape else {
        return Err("矩形柱の断面を確認できません");
    };
    let bars = rebar
        .bar_positions(*b, *d)
        .map_err(|_| "柱主筋の位置を確認できません")?;
    let depth_mm = if strong { *d } else { *b };
    let distance_mm = bars
        .iter()
        .map(|p| if strong { p.y.abs() } else { p.x.abs() })
        .sum::<f64>();
    let g1 = 2. * distance_mm / (bars.len() as f64 * depth_mm);
    if !(0.0..1.).contains(&g1) {
        return Err("柱主筋の重心間距離が不明です");
    }
    Ok((g1, 0.22 * (1. + g1) * b * d * fc_mpa))
}

/// 普通コンクリートの矩形通し筋柱。経路最大圧縮力 \[N\] が本体のNb以下かつ袖壁圧縮時の釣合軸力未満かを調べる。
/// 設計用FDとする理由をエラーで返す。構造規定には柱の支点間距離 \[mm\] を用いる。
pub fn check_column_compression(
    shape: &SectionShape,
    concrete: &Material,
    main: &Material,
    strong: bool,
    rank: &ColumnRankShape,
    span_mm: f64,
    max_axial_n: f64,
) -> Result<f64, String> {
    let SectionShape::RcColumnRect { b, d, rebar: r } = shape else {
        return Err("矩形柱の対象外".into());
    };
    let fc = concrete
        .fc
        .filter(|v| (18.0..=60.).contains(v))
        .ok_or("適用強度外")?;
    if !concrete.is_standard_concrete()
        || !positive(span_mm)
        || !max_axial_n.is_finite()
        || r.x.len() != 1
        || r.y.len() != 1
        || r.hoop.legs_x < 2
        || r.hoop.legs_y < 2
    {
        return Err("普通コンクリート・外周一段・帯筋・支点間距離・経路軸力の条件外".into());
    }
    let (_, nb_n) = column_balance(shape, strong, fc)?;
    let checks = crate::rc::column_provisions_at_length(shape, concrete, span_mm)
        .ok_or("柱の構造規定を確認できません")?;
    if !checks.errors.is_empty() || !checks.warnings.is_empty() {
        return Err(checks
            .errors
            .into_iter()
            .chain(checks.warnings.into_iter().map(|d| d.message))
            .collect::<Vec<_>>()
            .join("、"));
    }
    if max_axial_n > nb_n {
        return Err(format!("経路最大圧縮力がNb={:.1} kNを超過", nb_n / 1000.));
    }
    let fy = rc_standard_deformed_rebar_fy(main, r.main_dia).ok_or("規格主筋の強度が不明")?
        * material_strength_factor_main_rebar(main);
    if !positive(fy) || !positive(main.young) {
        return Err("主筋の強度・ヤング係数が不明".into());
    }
    let (depth, width) = if strong { (*d, *b) } else { (*b, *d) };
    let bars = r.bar_positions(*b, *d).map_err(|_| "柱配筋が不明")?;
    for (side, w) in rank.wings.iter().enumerate() {
        if w.length_mm == 0. {
            continue;
        }
        let start = w.length_mm;
        let plane = BalancedSection::new(
            fc,
            concrete.young,
            start + depth - r.first_layer_mm(),
            fy / main.young,
        )
        .ok_or("袖壁の圧縮強度時ひずみが不明")?;
        let mut limit_n = plane.strip_n(start, depth, width, None);
        for bar in &bars {
            let y = if strong { bar.y } else { bar.x };
            let x = start + 0.5 * depth + if side == 0 { y } else { -y };
            limit_n += r.main_dia.area_mm2() * plane.steel_mpa(x, main.young, fy);
        }
        for (index, wing) in rank.wings.iter().enumerate() {
            if wing.length_mm == 0. {
                continue;
            }
            let (e, sy) = rank.wing_steel_mpa[index].ok_or("袖壁の材料が不明")?;
            let rho = wing.ratios[0].ok_or("袖壁の縦筋比が不明")?;
            if !positive(e)
                || !positive(sy)
                || !positive(rho)
                || rho >= 1.
                || !positive(wing.thickness_mm)
                || !positive(wing.length_mm)
            {
                return Err("袖壁の圧縮断面が不明".into());
            }
            limit_n += plane.strip_n(
                if index == side { 0. } else { start + depth },
                wing.length_mm,
                wing.thickness_mm,
                Some((rho, e, sy)),
            );
        }
        if !limit_n.is_finite() || max_axial_n >= limit_n {
            return Err(format!(
                "袖壁圧縮側で柱主筋の降伏先行を確認できません（釣合軸力 {:.1} kN）",
                limit_n / 1000.
            ));
        }
    }
    Ok(nb_n)
}
