//! 鉄骨部材の幅厚比による部材ランク判定（昭55建告1792号・技術基準解説書の
//! 「幅厚比の検討（部材ランク）」表）。2007年版建築物の構造関係技術基準解説書＝
//! 構造規定の表に対応する。一次資料: `crate::secondary::member_rank`（後方互換の
//! 簡易判定）に対し、本モジュールは構造規定の表そのものを実装した正式版。
//!
//! # モジュール構成
//! - `ratio` — 鋼断面の代表最大幅厚比の算定（[`max_width_thickness`]）。
//! - `member_rank` — 構造規定の幅厚比表による S 部材ランク判定（[`s_member_rank_by_kihon`]）。

mod member_rank;
mod ratio;

pub use member_rank::{s_member_rank_by_kihon, SteelMemberUse};
pub use ratio::max_width_thickness;

/// 幅厚比ランク表の行（柱／梁）を部材から選ぶ。柱以外（梁・ブレース）は梁の行を用いる。
pub fn steel_member_use_of(
    elem: &sepika_core::model::ElementData,
    model: &sepika_core::model::Model,
) -> SteelMemberUse {
    if matches!(
        elem.kind,
        sepika_core::model::ElementKind::Wall | sepika_core::model::ElementKind::PanelZone
    ) {
        return SteelMemberUse::Beam;
    }
    match crate::MemberKind::of_element(elem, model) {
        crate::MemberKind::Column => SteelMemberUse::Column,
        _ => SteelMemberUse::Beam,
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
        assert!(
            (wt - 182.0 / 9.0).abs() < 1e-9,
            "expected {}, got {}",
            182.0 / 9.0,
            wt
        );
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
    fn test_max_width_thickness_steel_pipe_is_none() {
        let shape = SectionShape::SteelPipe {
            outer_dia: 216.3,
            thick: 8.2,
        };
        assert!(max_width_thickness(&shape).is_none());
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
            let rank =
                s_member_rank_by_kihon(&shape, SteelMemberUse::Column, "SN400B").expect("Some");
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
        let rank = s_member_rank_by_kihon(&shape, SteelMemberUse::Column, "SN400B").expect("Some");
        assert_eq!(rank, MemberRank::FC);
    }

    #[test]
    fn test_s_member_rank_by_kihon_bcr295_box_boundaries() {
        for (height, expected) in [
            (300.0, MemberRank::FA),
            (430.0, MemberRank::FC),
            (431.0, MemberRank::FD),
        ] {
            let shape = SectionShape::SteelBox {
                height,
                width: height,
                thick: 10.0,
                horizontal_thick: 10.0,
                corner_r: Some(0.0),
            };
            let rank =
                s_member_rank_by_kihon(&shape, SteelMemberUse::Column, "BCR295").expect("Some");
            assert_eq!(rank, expected, "height={height}");
        }
    }

    // 全せいでの幅厚比33.33と内法での31.33がFAの上限33を挟む。
    #[test]
    fn test_s_member_rank_by_kihon_box_uses_full_height_not_clear() {
        let shape = SectionShape::SteelBox {
            height: 400.0,
            width: 1000.0,
            thick: 12.0,
            horizontal_thick: 12.0,
            corner_r: Some(0.0),
        };
        let rank = s_member_rank_by_kihon(&shape, SteelMemberUse::Column, "STKR400").expect("Some");
        assert_eq!(rank, MemberRank::FB);
    }

    #[test]
    fn test_s_member_rank_by_kihon_pipe_490_boundaries() {
        for (outer_dia, expected) in [(360.0, MemberRank::FA), (730.0, MemberRank::FC)] {
            let shape = SectionShape::SteelPipe {
                outer_dia,
                thick: 10.0,
            };
            let rank =
                s_member_rank_by_kihon(&shape, SteelMemberUse::Column, "SM490A").expect("Some");
            assert_eq!(rank, expected, "D={outer_dia}");
        }
    }

    #[test]
    fn test_s_member_rank_by_kihon_beam_pipe_and_box_use_column_row() {
        let pipe = SectionShape::SteelPipe {
            outer_dia: 360.0,
            thick: 10.0,
        };
        let column_pipe_rank =
            s_member_rank_by_kihon(&pipe, SteelMemberUse::Column, "SM490A").unwrap();
        let beam_pipe_rank = s_member_rank_by_kihon(&pipe, SteelMemberUse::Beam, "SM490A").unwrap();
        assert_eq!(column_pipe_rank, beam_pipe_rank);

        let box_shape = SectionShape::SteelBox {
            height: 400.0,
            width: 400.0,
            thick: 12.0,
            horizontal_thick: 12.0,
            corner_r: Some(0.0),
        };
        let column_box_rank =
            s_member_rank_by_kihon(&box_shape, SteelMemberUse::Column, "STKR400").unwrap();
        let beam_box_rank =
            s_member_rank_by_kihon(&box_shape, SteelMemberUse::Beam, "STKR400").unwrap();
        assert_eq!(column_box_rank, beam_box_rank);
    }

    #[test]
    fn width_thickness_rank_requires_a_supported_steel_grade() {
        let shape = steel_h_flange_only(190.0);
        assert_eq!(
            s_member_rank_by_kihon(&shape, SteelMemberUse::Column, "UNKNOWN999"),
            None
        );
        let rank_400 =
            s_member_rank_by_kihon(&shape, SteelMemberUse::Column, "SN400B").expect("Some");
        let rank_490 =
            s_member_rank_by_kihon(&shape, SteelMemberUse::Column, "SM490A").expect("Some");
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
        // F=325（490級）: 7.9 <= 8.0 → FA。
        assert_eq!(
            s_member_rank_by_kihon(&shape, SteelMemberUse::Column, "SM490A").expect("Some"),
            MemberRank::FA
        );
        // F=355（SM520, t<=40）: 7.9 > 7.65 → FB（高強度で限界が厳しくなる）。
        assert_eq!(
            s_member_rank_by_kihon(&shape, SteelMemberUse::Column, "SM520").expect("Some"),
            MemberRank::FB
        );
    }

    #[test]
    fn test_s_member_rank_by_kihon_unsupported_shape_is_none() {
        let rc = SectionShape::RcColumnRect {
            b: 500.0,
            d: 500.0,
            rebar: dummy_rect_rebar(),
        };
        assert!(s_member_rank_by_kihon(&rc, SteelMemberUse::Column, "SN400B").is_none());

        let angle = SectionShape::SteelAngle {
            leg_a: 150.0,
            leg_b: 100.0,
            thick: 12.0,
        };
        assert!(s_member_rank_by_kihon(&angle, SteelMemberUse::Column, "SN400B").is_none());
    }
}
