use sepika_core::section_shape::{RebarSize, RectColumnHoop};

/// 隣接柱端の帯筋仕様と、柱断面幅 [b, d] [mm] から接合部帯筋の間隔上限を返す。
/// 呼び出し側で配筋範囲と有効脚を確定しておく。
pub(super) fn recommend(
    adjacent: &[(&RectColumnHoop, Option<&str>)],
    joint_widths_mm: [f64; 2],
) -> Result<String, String> {
    let Some(&(pattern, _)) = adjacent.first() else {
        return Err("隣接柱端の帯筋仕様を確認できません".into());
    };
    let positive = |value: f64| value.is_finite() && value > 0.0;
    if !joint_widths_mm.into_iter().all(positive) {
        return Err("接合部帯筋の配筋対象幅を確認できません".into());
    }

    let mut pitch_limit_mm: f64 = 150.0;
    for &(hoop, grade) in adjacent {
        if hoop.dia != pattern.dia || hoop.legs_x != pattern.legs_x || hoop.legs_y != pattern.legs_y
        {
            return Err(
                "隣接柱端の帯筋径または脚数が異なり、共通の帯筋仕様を確定できません".into(),
            );
        }
        if !positive(hoop.pitch) || hoop.legs_x < 2 || hoop.legs_y < 2 {
            return Err("隣接柱端の帯筋間隔または両方向の有効脚数を確認できません".into());
        }
        let round = matches!(grade.map(str::trim), Some("SR235" | "SR295"));
        match hoop.dia {
            RebarSize::Standard(_) if round => {
                return Err("標準異形鉄筋の呼び名と丸鋼の帯筋材種が一致しません".into());
            }
            RebarSize::DiameterMm(diameter_mm) if !round => {
                return Err(format!(
                    "帯筋の数値径 {diameter_mm} mm から丸鋼または異形鉄筋の呼び名を確定できません"
                ));
            }
            RebarSize::DiameterMm(diameter_mm) if !diameter_mm.is_finite() || diameter_mm < 9.0 => {
                return Err("接合部の丸鋼帯筋は直径 9 mm 以上が必要です".into());
            }
            _ => {}
        }
        pitch_limit_mm = pitch_limit_mm.min(1.5 * hoop.pitch);
    }

    let dia = pattern.dia;
    let bar_area_mm2 = dia.area_mm2();
    let [width_x_mm, width_y_mm] = joint_widths_mm;
    let legs_x = pattern.legs_x;
    let legs_y = pattern.legs_y;
    let pitch_limit_mm = pitch_limit_mm
        .min(f64::from(legs_x) * bar_area_mm2 / (0.002 * width_x_mm))
        .min(f64::from(legs_y) * bar_area_mm2 / (0.002 * width_y_mm));
    if !positive(bar_area_mm2) || !positive(pitch_limit_mm) {
        return Err("接合部の帯筋比を満たす間隔上限を算定できません".into());
    }
    Ok(format!(
        "接合部帯筋 {dia}（断面X方向 {legs_x} 脚・Y方向 {legs_y} 脚）、間隔 {pitch_limit_mm} mm 以下"
    ))
}

#[cfg(test)]
mod tests {
    use super::*;
    use sepika_core::section_shape::StandardRebar;

    fn d10_hoop(pitch: f64) -> RectColumnHoop {
        RectColumnHoop {
            dia: RebarSize::Standard(StandardRebar::D10),
            pitch,
            legs_x: 2,
            legs_y: 3,
        }
    }

    #[test]
    fn applies_the_larger_cross_section_width_with_its_own_leg_count() {
        let hoop = d10_hoop(100.0);
        let detail = recommend(&[(&hoop, Some("SD295"))], [500.0, 1000.0]).unwrap();
        assert_eq!(
            detail,
            "接合部帯筋 D10（断面X方向 2 脚・Y方向 3 脚）、間隔 106.995 mm 以下"
        );

        let detail = recommend(&[(&hoop, Some("SD295"))], [1000.0, 500.0]).unwrap();
        assert!(detail.ends_with("間隔 71.33 mm 以下"));
    }

    #[test]
    fn applies_both_adjacent_end_pitches_and_the_absolute_cap() {
        let upper = d10_hoop(100.0);
        let lower = d10_hoop(80.0);
        let detail = recommend(&[(&upper, None), (&lower, None)], [350.0, 350.0]).unwrap();
        assert!(detail.ends_with("間隔 120 mm 以下"));

        let only = d10_hoop(110.0);
        let detail = recommend(&[(&only, None)], [350.0, 350.0]).unwrap();
        assert!(detail.ends_with("間隔 150 mm 以下"));
    }

    #[test]
    fn rejects_indeterminate_patterns_and_unusable_pitches() {
        let a = d10_hoop(100.0);
        let b = RectColumnHoop {
            legs_x: 3,
            ..d10_hoop(80.0)
        };
        assert!(recommend(&[(&a, None), (&b, None)], [350.0, 350.0])
            .unwrap_err()
            .contains("共通の帯筋仕様"));

        let invalid_pitch = d10_hoop(f64::NAN);
        assert!(recommend(&[(&invalid_pitch, None)], [350.0, 350.0]).is_err());
        assert!(recommend(&[(&a, None)], [350.0, 0.0]).is_err());
    }

    #[test]
    fn confirms_material_and_diameter_for_round_bars() {
        let mut hoop = RectColumnHoop {
            dia: RebarSize::DiameterMm(9.0),
            ..d10_hoop(80.0)
        };
        assert!(recommend(&[(&hoop, Some("SR235"))], [350.0, 350.0]).is_ok());
        assert!(recommend(&[(&hoop, None)], [350.0, 350.0]).is_err());
        hoop.dia = RebarSize::DiameterMm(8.9);
        assert!(recommend(&[(&hoop, Some("SR235"))], [350.0, 350.0]).is_err());

        let d10 = d10_hoop(80.0);
        assert!(recommend(&[(&d10, Some("SR235"))], [350.0, 350.0]).is_err());
    }
}
