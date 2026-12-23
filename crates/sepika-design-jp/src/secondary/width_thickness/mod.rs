//! 炭素鋼の柱・梁の幅厚比種別と、準備計算用の代表幅厚比。

mod member_rank;
mod ratio;

pub use member_rank::{s_member_rank_by_kihon, SteelMemberUse};
pub use ratio::max_width_thickness;

/// 鋼柱・鋼梁に用いる幅厚比表の行を返す。筋かい等は対象外。
pub fn steel_member_use_of(
    elem: &sepika_core::model::ElementData,
    model: &sepika_core::model::Model,
) -> Option<SteelMemberUse> {
    match crate::MemberKind::try_of_element(elem, model).ok()? {
        crate::MemberKind::Column => Some(SteelMemberUse::Column),
        crate::MemberKind::Girder => Some(SteelMemberUse::Beam),
        crate::MemberKind::Brace => None,
    }
}

#[cfg(test)]
use super::holding_capacity::MemberRank;

#[cfg(test)]
mod tests {
    use super::*;

    use sepika_core::section_shape::{
        CircleColumnHoop, RcCircleColumnRebar, RcRectColumnRebar, RectColumnHoop, SectionShape,
    };

    fn dummy_rect_rebar() -> RcRectColumnRebar {
        RcRectColumnRebar {
            main_dia: sepika_core::section_shape::RebarSize::DiameterMm(16.0),
            x: vec![2],
            y: vec![2],
            cover: 40.0,
            hoop: RectColumnHoop {
                dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                pitch: 100.0,
                legs_x: 2,
                legs_y: 2,
            },
        }
    }

    fn dummy_circle_rebar() -> RcCircleColumnRebar {
        RcCircleColumnRebar {
            main_dia: sepika_core::section_shape::RebarSize::DiameterMm(16.0),
            count: 8,
            cover: 40.0,
            hoop: CircleColumnHoop {
                kind: sepika_core::section_shape::CircleColumnHoopKind::Other,
                dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                pitch: 100.0,
            },
        }
    }

    #[test]
    fn test_max_width_thickness_steel_h() {
        let shape = SectionShape::SteelH {
            root_r: Some(0.0),
            height: 300.0,
            width: 200.0,
            web_thick: 10.0,
            flange_thick: 16.0,
        };
        let wt = max_width_thickness(&shape).unwrap();
        assert!((wt - 26.8).abs() < 1e-9, "expected 26.8, got {}", wt);
    }

    #[test]
    fn test_max_width_thickness_steel_box() {
        let shape = SectionShape::SteelBox {
            height: 200.0,
            width: 150.0,
            thick: 9.0,
            horizontal_thick: 9.0,
            corner_r: Some(0.0),
        };
        let wt = max_width_thickness(&shape).unwrap();
        assert!((wt - 22.22222222222222).abs() < 1e-9);
    }

    #[test]
    fn test_max_width_thickness_steel_channel() {
        let shape = SectionShape::SteelChannel {
            height: 200.0,
            width: 90.0,
            web_thick: 8.0,
            flange_thick: 12.0,
        };
        let wt = max_width_thickness(&shape).unwrap();
        assert!((wt - 22.0).abs() < 1e-9, "expected 22.0, got {}", wt);
    }

    #[test]
    fn test_max_width_thickness_steel_tee() {
        let shape = SectionShape::SteelTee {
            height: 200.0,
            width: 200.0,
            web_thick: 10.0,
            flange_thick: 15.0,
        };
        let wt = max_width_thickness(&shape).unwrap();
        assert!((wt - 18.5).abs() < 1e-9, "expected 18.5, got {}", wt);
    }

    #[test]
    fn test_max_width_thickness_steel_angle() {
        let shape = SectionShape::SteelAngle {
            leg_a: 150.0,
            leg_b: 100.0,
            thick: 12.0,
        };
        let wt = max_width_thickness(&shape).unwrap();
        assert!((wt - 12.5).abs() < 1e-9, "expected 12.5, got {}", wt);
    }

    #[test]
    fn 円形鋼管の代表値は外径による径厚比() {
        let shape = SectionShape::SteelPipe {
            outer_dia: 318.5,
            thick: 9.0,
        };
        assert!((max_width_thickness(&shape).unwrap() - 35.388888889).abs() < 1e-8);
    }

    #[test]
    fn test_max_width_thickness_rc_is_none() {
        let rect = SectionShape::RcColumnRect {
            b: 500.0,
            d: 500.0,
            rebar: dummy_rect_rebar(),
        };
        assert!(max_width_thickness(&rect).is_none());
        let circle = SectionShape::RcColumnCircle {
            d: 600.0,
            rebar: dummy_circle_rebar(),
        };
        assert!(max_width_thickness(&circle).is_none());
    }

    #[test]
    fn test_max_width_thickness_zero_thickness_is_none() {
        let shape = SectionShape::SteelH {
            root_r: Some(0.0),
            height: 300.0,
            width: 200.0,
            web_thick: 0.0,
            flange_thick: 16.0,
        };
        assert!(max_width_thickness(&shape).is_none());
    }

    #[test]
    fn test_max_width_thickness_negative_thickness_is_none() {
        let shape = SectionShape::SteelBox {
            height: 200.0,
            width: 150.0,
            thick: -9.0,
            horizontal_thick: -9.0,
            corner_r: Some(0.0),
        };
        assert!(max_width_thickness(&shape).is_none());
    }

    /// 柱 H形フランジのみが効く形状を作る（ウェブは常に FA になるよう十分厚くする）。
    /// flange_wt = width / (2*flange_thick)。web_wt = (height-2*flange_thick)/web_thick
    /// は height=220, flange_thick=10, web_thick=60 で 200/60≈3.33（常に FA）。
    fn steel_h_flange_only(width: f64) -> SectionShape {
        SectionShape::SteelH {
            root_r: Some(0.0),
            height: 220.0,
            width,
            web_thick: 60.0,
            flange_thick: 10.0,
        }
    }

    #[test]
    fn test_s_member_rank_by_kihon_column_h_flange_boundaries() {
        for (width, expected) in [
            (190.0, MemberRank::FA),
            (192.0, MemberRank::FB),
            (310.0, MemberRank::FC),
            (312.0, MemberRank::FD),
        ] {
            let shape = steel_h_flange_only(width);
            let rank = s_member_rank_by_kihon(&shape, SteelMemberUse::Column, "SN400B").unwrap();
            assert_eq!(rank, expected, "width={width}");
        }
    }

    // ウェブの幅厚比は内法で46.75（FC）、全せいで50（FD）となり、ランクの境界をまたぐ。
    #[test]
    fn test_s_member_rank_by_kihon_h_worst_of_flange_and_web() {
        let shape = SectionShape::SteelH {
            root_r: Some(0.0),
            height: 400.0,
            width: 200.0,
            web_thick: 8.0,
            flange_thick: 13.0,
        };
        let rank = s_member_rank_by_kihon(&shape, SteelMemberUse::Column, "SN400B").unwrap();
        assert_eq!(rank, MemberRank::FC);
    }

    #[test]
    fn test_s_member_rank_by_kihon_bcr295_box_boundaries() {
        for (height, expected) in [
            (294.53, MemberRank::FA),
            (294.54, MemberRank::FB),
            (330.23, MemberRank::FB),
            (330.24, MemberRank::FC),
            (428.41, MemberRank::FC),
            (428.42, MemberRank::FD),
        ] {
            let shape = SectionShape::SteelBox {
                height,
                width: height,
                thick: 10.0,
                horizontal_thick: 10.0,
                corner_r: Some(0.0),
            };
            let rank = s_member_rank_by_kihon(&shape, SteelMemberUse::Column, "BCR295").unwrap();
            assert_eq!(rank, expected, "height={height}");
        }
    }

    // 全せいでの幅厚比33.33と内法での31.33がFAの上限33を挟む。
    #[test]
    fn test_s_member_rank_by_kihon_box_uses_full_height_not_clear() {
        let shape = SectionShape::SteelBox {
            height: 400.0,
            width: 300.0,
            thick: 12.0,
            horizontal_thick: 12.0,
            corner_r: Some(0.0),
        };
        let rank = s_member_rank_by_kihon(&shape, SteelMemberUse::Column, "STKR400").unwrap();
        assert_eq!(rank, MemberRank::FB);
    }

    #[test]
    fn test_s_member_rank_by_kihon_pipe_490_boundaries() {
        for (outer_dia, expected) in [
            (361.53, MemberRank::FA),
            (361.54, MemberRank::FB),
            (506.15, MemberRank::FB),
            (506.16, MemberRank::FC),
            (723.07, MemberRank::FC),
            (723.08, MemberRank::FD),
        ] {
            let shape = SectionShape::SteelPipe {
                outer_dia,
                thick: 10.0,
            };
            let rank = s_member_rank_by_kihon(&shape, SteelMemberUse::Column, "STK490").unwrap();
            assert_eq!(rank, expected, "D={outer_dia}");
        }
    }

    #[test]
    fn 炭素鋼の鋼管梁に柱の行を流用しない() {
        let pipe = SectionShape::SteelPipe {
            outer_dia: 360.0,
            thick: 10.0,
        };
        let tube = SectionShape::SteelBox {
            height: 300.0,
            width: 400.0,
            thick: 12.0,
            horizontal_thick: 12.0,
            corner_r: Some(0.0),
        };
        for (shape, grade, column) in [
            (pipe, "STK490", MemberRank::FA),
            (tube, "STKR400", MemberRank::FB),
        ] {
            assert_eq!(
                s_member_rank_by_kihon(&shape, SteelMemberUse::Column, grade),
                Ok(column)
            );
            assert!(s_member_rank_by_kihon(&shape, SteelMemberUse::Beam, grade)
                .unwrap_err()
                .contains("鋼管梁"));
        }
    }

    #[test]
    fn 角形鋼管柱の鋼種別の丸め値を使わない() {
        for (width, expected) in [
            (280.0, MemberRank::FA),
            (320.0, MemberRank::FC),
            (410.0, MemberRank::FD),
        ] {
            let shape = SectionShape::SteelBox {
                height: 250.0,
                width,
                thick: 10.0,
                horizontal_thick: 10.0,
                corner_r: Some(0.0),
            };
            assert_eq!(
                s_member_rank_by_kihon(&shape, SteelMemberUse::Column, "STKR490"),
                Ok(expected)
            );
        }
    }

    #[test]
    fn h形梁の鋼種と板厚から一般表の境界を求める() {
        use MemberRank::{FA, FB, FC, FD};
        for (grade, width, tf, expected) in [
            ("SM490A", 153.0, 10.0, FA),
            ("SM490A", 187.074, 10.0, FB),
            ("SM490A", 187.075, 10.0, FC),
            ("SM490A", 188.0, 10.0, FC),
            ("SM490B", 188.0, 10.0, FC),
            ("SN490B", 188.0, 10.0, FC),
            ("SN490B", 376.0, 20.0, FC),
            ("SN490C", 376.0, 20.0, FC),
            ("SM490A", 264.0, 10.0, FD),
            ("SS490", 188.0, 10.0, FB),
            ("SN400B", 920.0, 50.0, FA),
            ("SM490A", 760.0, 40.0, FC),
            ("SM490A", 779.0, 41.0, FB),
            ("SM520B", 720.0, 40.0, FC),
            ("SM520B", 738.0, 41.0, FB),
            ("SM520C", 1395.0, 75.0, FC),
            ("SM520C", 1413.6, 76.0, FB),
        ] {
            let shape = SectionShape::SteelH {
                height: 300.0,
                width,
                web_thick: 10.0,
                flange_thick: tf,
                root_r: Some(0.0),
            };
            assert_eq!(
                s_member_rank_by_kihon(&shape, SteelMemberUse::Beam, grade),
                Ok(expected),
                "{grade} B={width} tf={tf}"
            );
        }
    }

    #[test]
    fn フランジとウェブが板厚区分をまたぐときもウェブ自身の基準強度で判定する() {
        use MemberRank::{FA, FB, FC, FD};
        use SteelMemberUse::{Beam, Column};
        for (usage, height, expected) in [
            (Column, 465.6, FA),
            (Column, 465.7, FB),
            (Column, 482.7, FC),
            (Column, 508.2, FD),
            (Beam, 610.3, FB),
            (Beam, 652.8, FC),
            (Beam, 703.8, FD),
        ] {
            let shape = SectionShape::SteelH {
                height,
                width: 300.0,
                web_thick: 10.0,
                flange_thick: 50.0,
                root_r: Some(0.0),
            };
            assert_eq!(
                s_member_rank_by_kihon(&shape, usage, "SN490B"),
                Ok(expected),
                "{usage:?} H={height}"
            );
        }
    }

    #[test]
    fn 適用外の強度や片方だけ適用外の製品板厚は判定しない() {
        let shape = SectionShape::SteelH {
            height: 300.0,
            width: 300.0,
            web_thick: 20.0,
            flange_thick: 40.0,
            root_r: Some(0.0),
        };
        for grade in ["LY100", "TMCP385", "SA440"] {
            assert!(
                s_member_rank_by_kihon(&shape, SteelMemberUse::Column, grade)
                    .unwrap_err()
                    .contains("205～375")
            );
        }
        assert_eq!(
            s_member_rank_by_kihon(&shape, SteelMemberUse::Column, "LY225"),
            Ok(MemberRank::FA)
        );
        assert!(s_member_rank_by_kihon(
            &steel_h_flange_only(200.0),
            SteelMemberUse::Column,
            "TMCP355"
        )
        .unwrap_err()
        .contains("10 mm"));
    }

    #[test]
    fn 幅厚比による柱種別の変更が部材群と必要保有水平耐力に反映される() {
        use crate::secondary::{
            ds_group::{ds_steel, member_group, rank_index_for_group, GroupType},
            holding_capacity::required_capacity_n,
        };
        for (width_mm, expected_group, expected_ds, expected_qun_n) in [
            (294.0, GroupType::A, 0.25, 250_000.0),
            (300.0, GroupType::B, 0.30, 300_000.0),
            (335.0, GroupType::C, 0.35, 350_000.0),
        ] {
            let column = SectionShape::SteelBox {
                height: width_mm,
                width: width_mm,
                thick: 10.0,
                horizontal_thick: 10.0,
                corner_r: Some(0.0),
            };
            let rank = s_member_rank_by_kihon(&column, SteelMemberUse::Column, "BCR295").unwrap();
            let group =
                member_group(&[(rank_index_for_group(rank), 600_000.0), (0, 400_000.0)]).unwrap();
            assert_eq!(group, expected_group);
            let ds = ds_steel(GroupType::A, 0.0, group);
            assert_eq!(ds, expected_ds);
            assert_eq!(
                required_capacity_n(ds, 1.0, 1_000_000.0),
                Ok(expected_qun_n)
            );
        }
    }

    #[test]
    fn width_thickness_rank_requires_a_supported_steel_grade() {
        let shape = steel_h_flange_only(190.0);
        assert!(s_member_rank_by_kihon(&shape, SteelMemberUse::Column, "UNKNOWN999").is_err());
        let rank_400 = s_member_rank_by_kihon(&shape, SteelMemberUse::Column, "SN400B").unwrap();
        let rank_490 = s_member_rank_by_kihon(&shape, SteelMemberUse::Column, "SM490A").unwrap();
        assert_eq!(rank_400, MemberRank::FA);
        assert_eq!(rank_490, MemberRank::FB);
    }

    #[test]
    fn test_s_member_rank_by_kihon_high_strength_over_325_tightens_limit() {
        let shape = SectionShape::SteelH {
            root_r: Some(0.0),
            height: 220.0, // web_clear=200, web=200/60≈3.33 で常に FA
            width: 158.0,  // (158/2)/10 = 7.9
            web_thick: 60.0,
            flange_thick: 10.0,
        };
        // F=325（490級）: 7.9 <= 8.078 → FA。
        assert_eq!(
            s_member_rank_by_kihon(&shape, SteelMemberUse::Column, "SM490A").unwrap(),
            MemberRank::FA
        );
        // F=355（SM520, t<=40）: 7.9 > 7.729 → FB（高強度で限界が厳しくなる）。
        assert_eq!(
            s_member_rank_by_kihon(&shape, SteelMemberUse::Column, "SM520").unwrap(),
            MemberRank::FB
        );
    }

    #[test]
    fn test_s_member_rank_by_kihon_unsupported_shape_is_error() {
        let rc = SectionShape::RcColumnRect {
            b: 500.0,
            d: 500.0,
            rebar: dummy_rect_rebar(),
        };
        assert!(s_member_rank_by_kihon(&rc, SteelMemberUse::Column, "SN400B").is_err());

        let angle = SectionShape::SteelAngle {
            leg_a: 150.0,
            leg_b: 100.0,
            thick: 12.0,
        };
        assert!(s_member_rank_by_kihon(&angle, SteelMemberUse::Column, "SN400B").is_err());
    }
}
