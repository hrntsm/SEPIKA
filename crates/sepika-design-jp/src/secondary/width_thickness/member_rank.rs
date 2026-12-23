use crate::secondary::holding_capacity::MemberRank;
use crate::secondary::member_rank::worst_rank;
use sepika_core::material_grade::{steel_design_f_by_name, steel_product_shape_issue};
use sepika_core::section_shape::SectionShape;

/// 幅厚比表の用途区分。
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, serde::Serialize, serde::Deserialize)]
pub enum SteelMemberUse {
    Column,
    Beam,
}

fn strength_ratio(f_mpa: f64) -> Result<f64, String> {
    if !(205.0..=375.0).contains(&f_mpa) {
        return Err(format!(
            "基準強度 F = {f_mpa} N/mm² は炭素鋼の部材種別表の範囲（205～375 N/mm²）外です"
        ));
    }
    Ok(235.0 / f_mpa)
}

fn rank(ratio: f64, factors: [f64; 3], scale: f64) -> MemberRank {
    let [fa, fb, fc] = factors.map(|factor| factor * scale);
    if ratio <= fa {
        MemberRank::FA
    } else if ratio <= fb {
        MemberRank::FB
    } else if ratio <= fc {
        MemberRank::FC
    } else {
        MemberRank::FD
    }
}

/// 炭素鋼のH形柱・梁と等厚角形鋼管柱・円形鋼管柱の幅厚比種別を求める。
/// 表にない組合せ、適用範囲外の鋼材・板厚、不正な寸法には未算定理由を返す。
pub fn s_member_rank_by_kihon(
    shape: &SectionShape,
    member_use: SteelMemberUse,
    grade_name: &str,
) -> Result<MemberRank, String> {
    if let Some(reason) = steel_product_shape_issue(grade_name, Some(shape)) {
        return Err(reason);
    }
    let scale = |thickness_mm| strength_ratio(steel_design_f_by_name(grade_name, thickness_mm)?);
    match *shape {
        SectionShape::SteelH {
            height,
            width,
            web_thick,
            flange_thick,
            ..
        } => {
            shape.validate_surface_radius()?;
            let (flange_ratio, web_ratio) =
                super::ratio::h_ratios(height, width, web_thick, flange_thick);
            let (flange, web) = match member_use {
                SteelMemberUse::Column => ([9.5, 12.0, 15.5], [43.0, 45.0, 48.0]),
                SteelMemberUse::Beam => ([9.0, 11.0, 15.5], [60.0, 65.0, 71.0]),
            };
            let flange_rank = rank(flange_ratio, flange, scale(flange_thick)?.sqrt());
            let web_rank = rank(web_ratio, web, scale(web_thick)?.sqrt());
            Ok(worst_rank(&[flange_rank, web_rank]).expect("フランジとウェブの2値"))
        }
        SectionShape::SteelBox { thick, .. } | SectionShape::SteelPipe { thick, .. } => {
            if member_use == SteelMemberUse::Beam {
                return Err("炭素鋼の部材種別表には鋼管梁の行がありません".into());
            }
            if shape.has_unequal_box_thickness() {
                return Err("異厚BOXは幅厚比種別の自動判定対象外です".into());
            }
            let factor = scale(thick)?;
            let ratio = super::max_width_thickness(shape).ok_or("鋼管の断面寸法が不正です")?;
            if matches!(shape, SectionShape::SteelPipe { .. }) {
                Ok(rank(ratio, [50.0, 70.0, 100.0], factor))
            } else {
                Ok(rank(ratio, [33.0, 37.0, 48.0], factor.sqrt()))
            }
        }
        _ => Err("炭素鋼の部材種別表に該当する断面形状がありません".into()),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn 基準強度の上下限を含み範囲外には外挿しない() {
        for f_mpa in [205.0, 375.0] {
            assert!(strength_ratio(f_mpa).is_ok());
        }
        for f_mpa in [204.999, 375.001, f64::NAN] {
            assert!(strength_ratio(f_mpa).is_err());
        }
    }

    #[test]
    fn sm520_out_of_range_shape_cannot_receive_a_steel_rank() {
        let shapes = [
            SectionShape::SteelH {
                height: 1000.0,
                width: 400.0,
                web_thick: 100.001,
                flange_thick: 80.0,
                root_r: Some(0.0),
            },
            SectionShape::SteelBox {
                height: 1000.0,
                width: 1000.0,
                thick: 100.001,
                horizontal_thick: 100.001,
                corner_r: Some(0.0),
            },
            SectionShape::SteelPipe {
                outer_dia: 1000.0,
                thick: 100.001,
            },
        ];
        for shape in shapes {
            for usage in [SteelMemberUse::Column, SteelMemberUse::Beam] {
                for name in ["SM520", "SM520B", "SM520C"] {
                    assert!(s_member_rank_by_kihon(&shape, usage, name).is_err());
                }
                assert!(s_member_rank_by_kihon(&shape, usage, "SM490").is_err());
                assert!(s_member_rank_by_kihon(&shape, usage, "任意鋼材").is_err());
            }
        }
    }
}
