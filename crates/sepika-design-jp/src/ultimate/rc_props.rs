//! 断面形状から RC 検定方向の諸元を導く中立型。
//!
//! 実配筋モデル（梁・矩形柱・円形柱）の差異を [`rc_bar_props`] が吸収し、
//! 検定ロジックへ共通の [`RcBarProps`] を渡す。

use sepika_core::rc_rebar_geom::{shear_reinforcement_ratio, RectEdge};
use sepika_core::section_shape::RebarSize;
use sepika_core::section_shape::{
    RcBeamRebar, RcCircleColumnRebar, RcRectColumnRebar, SectionShape,
};

/// RC 検定の検討方向。
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) enum RcDirection {
    /// 強軸方向。
    Strong,
    /// 弱軸方向。
    Weak,
}

/// RC 検定方向の諸元。実配筋モデルの各用途を共通化する。
///
/// `b_dir`・`d_dir` は検討方向の幅・せい [mm]、`at`・`ag` は引張側・全主筋断面積 [mm²]。
/// `dt` は引張縁〜引張鉄筋重心 [mm]、`d_eff` は有効せい [mm]。
/// `pw` は検討方向のせん断補強筋比。`top_bar` は梁の上端主筋を引張側とする場合 true で、
/// 付着検定の上端筋低減（`αt`）に用いる。
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct RcBarProps {
    pub b_dir: f64,
    pub d_dir: f64,
    pub at: f64,
    pub ag: f64,
    pub d_eff: f64,
    pub dt: f64,
    pub main_dia: RebarSize,
    pub n_tension: u32,
    pub cover: f64,
    pub shear_dia: RebarSize,
    pub shear_pitch: f64,
    pub shear_legs: u32,
    pub pw: f64,
    pub top_bar: bool,
}

/// 断面形状から、指定方向・指定引張側の RC 諸元を返す。
///
/// 対象外（RC 以外・対応しない形状）・未入力・実配筋を生成できない配筋・
/// 有効せいが 0 以下なら `None`。
/// `tension_is_top` は梁・矩形柱の強軸曲げの引張側。弱軸・円形柱では無視する。
pub(crate) fn rc_bar_props(
    shape: &SectionShape,
    direction: RcDirection,
    tension_is_top: bool,
) -> Option<RcBarProps> {
    match shape {
        SectionShape::RcBeamRect { b, d, rebar } => {
            rc_beam_rect_props(*b, *d, rebar, direction, tension_is_top)
        }
        SectionShape::RcColumnRect { b, d, rebar } => {
            rc_column_rect_props(*b, *d, rebar, direction, tension_is_top)
        }
        SectionShape::RcColumnCircle { d, rebar } => rc_column_circle_props(*d, rebar),
        _ => None,
    }
}

/// 強軸曲げは正で下端引張、負で上端引張。符号を選べないときは算定できる側のうち
/// 引張鉄筋量の小さい側を使い、同量なら下端とする。
pub(crate) fn strong_bar_props(shape: &SectionShape, mz_nmm: f64) -> Option<RcBarProps> {
    let props = |top| rc_bar_props(shape, RcDirection::Strong, top);
    if mz_nmm < 0.0 {
        return props(true);
    }
    if mz_nmm > 0.0 {
        return props(false);
    }
    match (props(true), props(false)) {
        (Some(top), Some(bottom)) if top.at < bottom.at => Some(top),
        (top, bottom) => bottom.or(top),
    }
}

/// `RcBeamRect`（強軸のみ）の諸元。弱軸は `None`。
fn rc_beam_rect_props(
    b: f64,
    d: f64,
    rebar: &RcBeamRebar,
    direction: RcDirection,
    tension_is_top: bool,
) -> Option<RcBarProps> {
    if direction == RcDirection::Weak {
        return None;
    }
    if rebar.is_unset() {
        return None;
    }
    rebar.validate(b, d).ok()?;
    let steel = rebar.bending_steel(d, tension_is_top).tension;
    if steel.effective_depth_mm <= 0.0 {
        return None;
    }
    Some(RcBarProps {
        b_dir: b,
        d_dir: d,
        at: steel.area_mm2,
        ag: rebar.total_main_area(),
        d_eff: steel.effective_depth_mm,
        dt: steel.centroid_from_edge_mm,
        main_dia: rebar.main_dia,
        n_tension: steel.count as u32,
        cover: rebar.cover,
        shear_dia: rebar.stirrup.dia,
        shear_pitch: rebar.stirrup.pitch,
        shear_legs: rebar.stirrup.legs,
        pw: rebar.pw(b),
        top_bar: tension_is_top,
    })
}

/// `RcColumnRect` の諸元。強軸は上下辺、弱軸は左右辺の最外段 1 列を引張側とする。
fn rc_column_rect_props(
    b: f64,
    d: f64,
    rebar: &RcRectColumnRebar,
    direction: RcDirection,
    tension_is_top: bool,
) -> Option<RcBarProps> {
    if rebar.is_unset() {
        return None;
    }
    rebar.validate(b, d).ok()?;
    let (b_dir, d_dir, edge, aw, shear_legs) = match direction {
        RcDirection::Strong => (
            b,
            d,
            if tension_is_top {
                RectEdge::Top
            } else {
                RectEdge::Bottom
            },
            rebar.aw_x_mm2(),
            rebar.hoop.legs_x,
        ),
        RcDirection::Weak => (d, b, RectEdge::Left, rebar.aw_y_mm2(), rebar.hoop.legs_y),
    };
    let steel = rebar.edge_steel(edge, b, d);
    if steel.effective_depth_mm <= 0.0 {
        return None;
    }
    Some(RcBarProps {
        b_dir,
        d_dir,
        at: steel.area_mm2,
        ag: rebar.total_main_area(),
        d_eff: steel.effective_depth_mm,
        dt: steel.centroid_from_edge_mm,
        main_dia: rebar.main_dia,
        n_tension: steel.count as u32,
        cover: rebar.cover,
        shear_dia: rebar.hoop.dia,
        shear_pitch: rebar.hoop.pitch,
        shear_legs,
        pw: if rebar.hoop.pitch <= 0.0 {
            0.0
        } else {
            shear_reinforcement_ratio(aw, b_dir, rebar.hoop.pitch)
        },
        top_bar: false,
    })
}

/// `RcColumnCircle` の諸元。等価正方形断面として扱い、方向によらず同じ値を返す。
///
/// 円形帯筋は 1 組 2 本（閉鎖フープ、検討方向あたり 2 本）として `shear_legs`・`pw` を算定する。
fn rc_column_circle_props(d: f64, rebar: &RcCircleColumnRebar) -> Option<RcBarProps> {
    if rebar.is_unset() {
        return None;
    }
    rebar.validate(d).ok()?;
    let side = rebar.equivalent_square_side_mm(d);
    let d_eff = rebar.equivalent_effective_depth_mm(d);
    if side <= 0.0 || d_eff <= 0.0 {
        return None;
    }
    let n_tension = (f64::from(rebar.count) / 4.0).round() as u32;
    Some(RcBarProps {
        b_dir: side,
        d_dir: side,
        at: rebar.equivalent_tension_area_mm2(),
        ag: rebar.total_main_area(),
        d_eff,
        dt: rebar.first_layer_mm(),
        main_dia: rebar.main_dia,
        n_tension,
        cover: rebar.cover,
        shear_dia: rebar.hoop.dia,
        shear_pitch: rebar.hoop.pitch,
        shear_legs: 2,
        pw: rebar.pw(side),
        top_bar: false,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rc_bar_model::{beam_shape, column_circle_shape, column_rect_shape};

    #[test]
    fn beam_tension_face_selects_area_count_and_centroid() {
        let shape = beam_shape(vec![4, 2], vec![3, 2]);
        for (top, count, at_mm2, dt_mm) in [
            (true, 6, 2_280.796_266_506_19, 79.333_333_333_333_33),
            (false, 5, 1_900.663_555_421_825, 83.0),
        ] {
            let p = rc_bar_props(&shape, RcDirection::Strong, top).unwrap();
            assert!((p.at - at_mm2).abs() < 1e-9);
            assert!((p.dt - dt_mm).abs() < 1e-9);
            assert!((p.ag - 4_181.459_821_928_015).abs() < 1e-9);
            assert_eq!(p.n_tension, count);
            assert_eq!(p.top_bar, top);
        }
    }

    #[test]
    fn 強軸曲げがゼロなら引張鉄筋量の小さい側を同量なら下端を採る() {
        for (top, bottom, expected_top) in [(2, 3, true), (3, 2, false), (3, 3, false)] {
            let shape = beam_shape(vec![top], vec![bottom]);
            let p = strong_bar_props(&shape, 0.0).unwrap();
            assert_eq!(p.top_bar, expected_top, "上端 {top} 本、下端 {bottom} 本");
        }
    }

    #[test]
    fn test_rc_beam_rect_weak_none() {
        assert!(
            rc_bar_props(&beam_shape(vec![4, 2], vec![3, 2]), RcDirection::Weak, true).is_none()
        );
    }

    #[test]
    fn rectangular_column_uses_directional_hoops_and_outer_bars() {
        let shape = column_rect_shape(vec![4, 2], vec![4]);
        for (direction, b_mm, d_mm, effective_mm, legs, pw) in [
            (
                RcDirection::Strong,
                600.,
                700.,
                639.,
                2,
                0.002_617_993_877_991_494_5,
            ),
            (
                RcDirection::Weak,
                700.,
                600.,
                539.,
                3,
                0.003_365_992_128_846_206_6,
            ),
        ] {
            let p = rc_bar_props(&shape, direction, true).unwrap();
            assert!((p.b_dir - b_mm).abs() < 1e-9);
            assert!((p.d_dir - d_mm).abs() < 1e-9);
            assert!((p.at - 1_520.530_844_337_46).abs() < 1e-9);
            assert!((p.ag - 4_561.592_533_012_38).abs() < 1e-9);
            assert!((p.dt - 61.0).abs() < 1e-9);
            assert!((p.d_eff - effective_mm).abs() < 1e-9);
            assert_eq!(p.n_tension, 4);
            assert_eq!(p.shear_legs, legs);
            assert!(!p.top_bar);
            assert!((p.pw - pw).abs() < 1e-15);
        }
    }

    #[test]
    fn test_rc_column_circle_equivalent_square() {
        let shape = column_circle_shape(8, 100.0);
        let p = rc_bar_props(&shape, RcDirection::Strong, true).unwrap();
        let side = 531.736_155_271_654_8;
        assert!((p.b_dir - side).abs() < 1e-9);
        assert!((p.d_dir - side).abs() < 1e-9);
        assert!((p.at - 760.265_422_168_73).abs() < 1e-9);
        assert!((p.ag - 3_041.061_688_674_92).abs() < 1e-9);
        assert!((p.dt - 61.0).abs() < 1e-9);
        assert_eq!(p.n_tension, 2);
        assert_eq!(p.shear_legs, 2);
        assert!(!p.top_bar);
        assert!((p.pw - 0.002_954_089_751_509_193_4).abs() < 1e-15);
        let weak = rc_bar_props(&shape, RcDirection::Weak, false).unwrap();
        assert_eq!(p, weak);
    }

    #[test]
    fn test_rc_column_circle_hoop_contributes_to_shear() {
        use crate::rc::{axis_props_from_shape, rc_allow, shear_capacity};
        use crate::LoadTerm;
        use sepika_core::units::ConcreteClass;

        let with_hoop = column_circle_shape(8, 100.0);
        let without_hoop = column_circle_shape(8, 100_000.0);

        let props = axis_props_from_shape(&with_hoop, RcDirection::Strong, true).unwrap();
        let props0 = axis_props_from_shape(&without_hoop, RcDirection::Strong, true).unwrap();
        assert!(props.pw > 0.0, "円形柱の pw が正: pw={}", props.pw);
        assert!(props0.pw < props.pw, "pitch 大では pw が小さい");

        let allow = rc_allow(24.0, ConcreteClass::Normal, Some("SD345"), false);
        let qa = shear_capacity(&props, &allow, Some(1.5), LoadTerm::Short, true, true).unwrap();
        let qa0 = shear_capacity(&props0, &allow, Some(1.5), LoadTerm::Short, true, true).unwrap();
        assert!(qa > qa0, "許容せん断: with={qa}, without={qa0}");
    }

    #[test]
    fn test_rc_props_unset_none() {
        for shape in [
            beam_shape(vec![], vec![]),
            column_rect_shape(vec![], vec![]),
            column_circle_shape(0, 100.0),
        ] {
            assert!(
                rc_bar_props(&shape, RcDirection::Strong, true).is_none(),
                "{shape:?}"
            );
        }
    }

    #[test]
    fn test_rc_props_inconsistent_column_none() {
        let column = column_rect_shape(vec![4, 2], vec![3]);
        assert!(rc_bar_props(&column, RcDirection::Strong, true).is_none());
        assert!(rc_bar_props(&column, RcDirection::Weak, true).is_none());
    }

    #[test]
    fn test_rc_props_non_rc_none() {
        let shape = SectionShape::SteelH {
            root_r: Some(0.0),
            height: 500.0,
            width: 200.0,
            web_thick: 9.0,
            flange_thick: 16.0,
        };
        assert!(rc_bar_props(&shape, RcDirection::Strong, true).is_none());
    }
}
