//! RC 部材の許容応力度検定に用いる断面諸元。

use sepika_core::section_shape::SectionShape;

use crate::ultimate::rc_props::{rc_bar_props, RcBarProps, RcDirection};

/// 検討方向 1 軸分の断面諸元。
#[derive(Clone, Copy)]
pub(crate) struct AxisProps {
    /// 検討方向の幅 [mm]（強軸曲げなら sec.width 等）。
    pub(crate) b: f64,
    /// 検討方向のせい D [mm]。
    pub(crate) d_full: f64,
    /// 有効せい d = D - dt [mm]。
    pub(crate) d: f64,
    /// 引張鉄筋断面積 at [mm²]（片側）。
    pub(crate) at: f64,
    /// 応力中心間距離 j = 7d/8 [mm]。
    pub(crate) j: f64,
    /// せん断補強筋比 pw。
    pub(crate) pw: f64,
}

impl From<RcBarProps> for AxisProps {
    fn from(p: RcBarProps) -> Self {
        Self {
            b: p.b_dir,
            d_full: p.d_dir,
            d: p.d_eff,
            at: p.at,
            j: 7.0 * p.d_eff / 8.0,
            pw: p.pw,
        }
    }
}

/// 指定方向・引張側の断面諸元。対象外・未入力・不整合・有効せい 0 以下は None。
pub(crate) fn axis_props_from_shape(
    shape: &SectionShape,
    direction: RcDirection,
    tension_is_top: bool,
) -> Option<AxisProps> {
    rc_bar_props(shape, direction, tension_is_top).map(AxisProps::from)
}

/// 柱の指定方向の配筋諸元と交点の重複を除いた全主筋本数。
pub(super) fn column_bar_props(
    shape: &SectionShape,
    direction: RcDirection,
) -> Option<(RcBarProps, u32)> {
    let props = rc_bar_props(shape, direction, true)?;
    let count = match shape {
        SectionShape::RcColumnRect { rebar, .. } => u32::try_from(rebar.main_count()).ok()?,
        SectionShape::RcColumnCircle { rebar, .. } => rebar.count,
        _ => return None,
    };
    Some((props, count))
}

/// 柱の両軸の配筋諸元と、等価断面に換算する前の寸法・面積。
pub(super) struct ColumnProps {
    pub strong: RcBarProps,
    pub weak: RcBarProps,
    pub main_count: u32,
    pub min_width_mm: f64,
    pub gross_area_mm2: f64,
    pub is_circle: bool,
}

impl ColumnProps {
    pub(super) fn from_shape(shape: &SectionShape) -> Option<Self> {
        let (strong, main_count) = column_bar_props(shape, RcDirection::Strong)?;
        let (weak, min_width_mm, gross_area_mm2, is_circle) = match *shape {
            SectionShape::RcColumnRect { b, d, .. } => (
                rc_bar_props(shape, RcDirection::Weak, true)?,
                b.min(d),
                b * d,
                false,
            ),
            SectionShape::RcColumnCircle { d, .. } => {
                (strong, d, std::f64::consts::PI * d * d / 4.0, true)
            }
            _ => return None,
        };
        Some(Self {
            strong,
            weak,
            main_count,
            min_width_mm,
            gross_area_mm2,
            is_circle,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rc_bar_model::{
        beam_shape, column_circle_shape, column_rect_shape, rectangular_column,
    };

    #[test]
    fn test_axis_props_from_shape_rect() {
        let shape = rectangular_column(300., 600., 2, vec![3], vec![2]);
        let strong = axis_props_from_shape(&shape, RcDirection::Strong, true).unwrap();
        assert!((strong.b - 300.0).abs() < 1e-9);
        assert!((strong.d_full - 600.0).abs() < 1e-9);
        assert!((strong.d - 539.0).abs() < 1e-9);
        assert!((strong.at - 1_140.398_133_253_095).abs() < 1e-9);
        assert!((strong.j - 471.625).abs() < 1e-9);
        assert!((strong.pw - 0.005_235_987_755_982_989).abs() < 1e-15);
        let weak = axis_props_from_shape(&shape, RcDirection::Weak, true).unwrap();
        assert!((weak.b - 600.0).abs() < 1e-9);
        assert!((weak.d_full - 300.0).abs() < 1e-9);
        assert!((weak.d - 239.0).abs() < 1e-9);
        assert!((weak.at - 760.265_422_168_73).abs() < 1e-9);
    }

    #[test]
    fn test_axis_props_from_shape_beam_top_tension() {
        let p = axis_props_from_shape(
            &beam_shape(vec![4, 2], vec![3, 2]),
            RcDirection::Strong,
            true,
        )
        .unwrap();
        assert!((p.at - 2_280.796_266_506_19).abs() < 1e-9);
        assert!((p.d - 520.666_666_666_666_6).abs() < 1e-9);
        assert!((p.j - 455.583_333_333_333_3).abs() < 1e-9);
    }

    #[test]
    fn test_axis_props_from_shape_circle_equivalent_square() {
        let shape = column_circle_shape(8, 100.0);
        let p = axis_props_from_shape(&shape, RcDirection::Strong, true).unwrap();
        // 直径 600 mm と等面積の正方形。引張筋は直径 22 mm の 2 本分。
        assert!((p.b - 531.736_155_271_654_8).abs() < 1e-12);
        assert!((p.d_full - 531.736_155_271_654_8).abs() < 1e-12);
        assert!((p.d - 470.736_155_271_654_75).abs() < 1e-12);
        assert!((p.at - 760.265_422_168_73).abs() < 1e-12);
        assert!((p.pw - 0.002_954_089_751_509_193_4).abs() < 1e-15);
    }

    #[test]
    fn test_axis_props_from_shape_none() {
        let unset_beam = beam_shape(vec![], vec![]);
        assert!(axis_props_from_shape(&unset_beam, RcDirection::Strong, true).is_none());
        assert!(axis_props_from_shape(&unset_beam, RcDirection::Weak, true).is_none());

        let steel = SectionShape::SteelH {
            root_r: Some(0.0),
            height: 500.0,
            width: 200.0,
            web_thick: 9.0,
            flange_thick: 16.0,
        };
        assert!(axis_props_from_shape(&steel, RcDirection::Strong, true).is_none());
    }

    #[test]
    fn 多段配筋の矩形柱は交点の主筋を一度だけ数える() {
        let wide = column_rect_shape(vec![4, 2], vec![4]);
        let narrow = rectangular_column(300., 600., 2, vec![4, 2], vec![4]);
        for shape in [wide, narrow] {
            let column = ColumnProps::from_shape(&shape).unwrap();
            assert_eq!(column.main_count, 12);
            assert_eq!(column.strong.main_dia.designation_or_diameter_mm(), 22.);
            assert!((column.strong.ag - 4_561.592_533_012_38).abs() < 1e-9);
            assert_eq!(column.strong.shear_pitch, 100.);
            assert!(!column.is_circle);
            assert!((column.strong.at - 1_520.530_844_337_46).abs() < 1e-9);
            assert!((column.weak.at - 1_520.530_844_337_46).abs() < 1e-9);
        }
    }

    #[test]
    fn 円形柱は全主筋本数と元の直径を保持する() {
        for (count, area_mm2) in [(6, 2_280.796_266_506_19), (8, 3_041.061_688_674_92)] {
            let column = ColumnProps::from_shape(&column_circle_shape(count, 100.)).unwrap();
            assert_eq!(column.strong.main_dia.designation_or_diameter_mm(), 22.);
            assert_eq!(column.main_count, count);
            assert!((column.strong.ag - area_mm2).abs() < 1e-9);
            assert_eq!(column.strong.shear_pitch, 100.);
            assert!(column.is_circle);
            assert_eq!(column.min_width_mm, 600.);
            assert!((column.gross_area_mm2 - 282_743.338_823_081_4).abs() < 1e-9);
        }
    }

    #[test]
    fn 柱の諸元は梁断面と未入力の柱を受け付けない() {
        for shape in [
            beam_shape(vec![4], vec![3]),
            column_rect_shape(vec![], vec![]),
            column_circle_shape(0, 100.0),
        ] {
            assert!(ColumnProps::from_shape(&shape).is_none(), "{shape:?}");
        }
    }

    #[test]
    fn test_inconsistent_column_rebar_none() {
        let shape = column_rect_shape(vec![4, 2], vec![3]);
        assert!(axis_props_from_shape(&shape, RcDirection::Strong, true).is_none());
        assert!(axis_props_from_shape(&shape, RcDirection::Weak, true).is_none());
        assert!(ColumnProps::from_shape(&shape).is_none());
    }
}
