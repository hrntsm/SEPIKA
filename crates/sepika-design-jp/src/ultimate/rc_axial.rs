//! RC柱の軸終局耐力と確定総応答に対する照査。圧縮正、引張負。

use sepika_core::material_grade::{
    main_rebar_material_strength_issue, material_strength_factor_main_rebar, rebar_yield_strength,
};
use sepika_core::model::{Material, MaterialCategory};
use sepika_core::section_shape::SectionShape;

/// RC 柱の軸終局耐力（圧縮・引張）`[N]`。
#[derive(Clone, Copy, Debug)]
pub struct RcAxialUltimate {
    /// 軸圧縮耐力 `[N]`（圧縮正）。
    pub nuc: f64,
    /// 軸引張耐力 `[N]`（引張負）。
    pub nut: f64,
}

/// 確定総応答に対するRC柱の独立軸力照査。
#[derive(Clone, Copy, Debug)]
pub struct RcColumnAxialCheck {
    pub capacity: RcAxialUltimate,
    /// 圧縮力 `[N]`。圧縮が作用しない場合は 0。
    pub compression_n: f64,
    /// 引張力 `[N]`（引張負）。引張が作用しない場合は 0。
    pub tension_n: f64,
}

impl RcColumnAxialCheck {
    /// 圧縮・引張の順。需要が 0 の側の余裕度は無限大。
    pub fn margins(self) -> [f64; 2] {
        [self.compression_n, self.tension_n].map(|n| rc_axial_margin(&self.capacity, n))
    }

    /// 圧縮・引張の両方がそれぞれの耐力以下なら true。
    pub fn is_ok(self) -> bool {
        self.compression_n <= self.capacity.nuc && self.tension_n >= self.capacity.nut
    }
}

pub(super) fn confirmed_column_axial_capacity(
    shape: &SectionShape,
    concrete: &Material,
    main_rebar: Option<&Material>,
) -> Result<RcAxialUltimate, String> {
    let fc = concrete
        .fc
        .filter(|fc| concrete.category == MaterialCategory::Concrete && fc.is_finite() && *fc > 0.0)
        .ok_or("軸終局耐力に用いるコンクリート強度 Fc を確認できません")?;
    let material = main_rebar
        .filter(|material| material.category == MaterialCategory::Rebar)
        .ok_or("軸終局耐力に用いる主筋材料を確認できません")?;
    if let Some(reason) = main_rebar_material_strength_issue(material) {
        return Err(reason);
    }
    let fy = rebar_yield_strength(Some(material))
        .filter(|fy| fy.is_finite())
        .ok_or("軸終局耐力に用いる主筋の降伏強度 Fy を確認できません")?;
    shape.validate_rebar().map_err(|err| err.to_string())?;
    let steel_area_mm2 = match shape {
        SectionShape::RcColumnRect { rebar, .. } => rebar.total_main_area(),
        SectionShape::RcColumnCircle { rebar, .. } => rebar.total_main_area(),
        _ => return Err("軸終局耐力の対象となるRC柱断面を確認できません".into()),
    };
    let concrete_n = shape.try_calc_area()? * fc;
    let steel_n = steel_area_mm2 * (fy * material_strength_factor_main_rebar(material));
    let compression_n = concrete_n + steel_n;
    if concrete_n > 0.0 && steel_n > 0.0 && compression_n.is_finite() {
        Ok(RcAxialUltimate {
            nuc: compression_n,
            nut: -steel_n,
        })
    } else {
        Err("軸終局耐力を正の有限値として算定できません".into())
    }
}

pub(super) fn check_confirmed_column_axial(
    capacity: RcAxialUltimate,
    range_n: Option<[f64; 2]>,
) -> Result<RcColumnAxialCheck, String> {
    let [min_n, max_n] = range_n
        .filter(|[min, max]| min.is_finite() && max.is_finite() && min <= max)
        .ok_or("採用ステップのRC柱の実フェース間で軸力の最小・最大を確認できません")?;
    Ok(RcColumnAxialCheck {
        capacity,
        compression_n: max_n.max(0.0),
        tension_n: min_n.min(0.0),
    })
}

/// 静的・両端ヒンジ略算の参考軸耐力を算定する。
///
/// ```text
/// Nuc = b·D·Fc          （軸圧縮強度、圧縮正）
/// Nut = −ag·σy          （軸引張強度、引張負）
/// ```
/// - `b`,`d`: 柱の幅・せい `[mm]`、`fc`: Fc [N/mm²]、`ag`: 全主筋断面積 `[mm²]`、
///   `sigma_y`: 主筋降伏強度 [N/mm²]。
/// - 不正入力（いずれかが負）は 0 にクランプして評価する。
pub fn rc_column_axial_ultimate(b: f64, d: f64, fc: f64, ag: f64, sigma_y: f64) -> RcAxialUltimate {
    let nuc = (b.max(0.0) * d.max(0.0) * fc.max(0.0)).max(0.0);
    let nut = -(ag.max(0.0) * sigma_y.max(0.0));
    RcAxialUltimate { nuc, nut }
}

/// 軸力に対する終局検定の余裕率。
///
/// 技術基準解説書の規定に従い、設計用柱軸力 `n_design`（**圧縮正**）に対し:
/// ```text
/// N ≥ 0（圧縮）: 余裕率 = Nuc / N
/// N < 0（引張）: 余裕率 = |Nut| / |N|
/// ```
/// を返す（余裕率 ≥ 1.0 で OK）。`n_design = 0` のときは軸力の余裕は無限大と
/// みなし `f64::INFINITY` を返す。
pub fn rc_axial_margin(axial: &RcAxialUltimate, n_design: f64) -> f64 {
    if n_design > 0.0 {
        if axial.nuc > 0.0 {
            axial.nuc / n_design
        } else {
            0.0
        }
    } else if n_design < 0.0 {
        let nut_abs = axial.nut.abs();
        if nut_abs > 0.0 {
            nut_abs / (-n_design)
        } else {
            0.0
        }
    } else {
        f64::INFINITY
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_rc_column_axial_ultimate_matches_handcalc() {
        // b=600, D=600, Fc=24, ag=8-D25(=8·490.87), σy=345。
        let ag = 8.0 * std::f64::consts::PI / 4.0 * 25.0 * 25.0;
        let ax = rc_column_axial_ultimate(600.0, 600.0, 24.0, ag, 345.0);
        assert!((ax.nuc - 600.0 * 600.0 * 24.0).abs() < 1e-6);
        assert!((ax.nut - (-ag * 345.0)).abs() < 1e-3);
        assert!(ax.nuc > 0.0 && ax.nut < 0.0);
    }

    #[test]
    fn test_rc_axial_margin_compression_and_tension() {
        let ax = RcAxialUltimate {
            nuc: 8_640_000.0,
            nut: -1_000_000.0,
        };
        // 圧縮 N=+4,000,000 → 余裕率 = Nuc/N = 2.16。
        assert!((rc_axial_margin(&ax, 4_000_000.0) - 8_640_000.0 / 4_000_000.0).abs() < 1e-9);
        // 引張 N=−500,000 → 余裕率 = |Nut|/|N| = 2.0。
        assert!((rc_axial_margin(&ax, -500_000.0) - 2.0).abs() < 1e-9);
        assert!(rc_axial_margin(&ax, 0.0).is_infinite());
    }
}
