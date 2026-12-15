//! 地震波 CSV の読み込み。

use crate::settings::{AnalysisSettings, ThDir};
use sepika_solver::dynamic::timehistory::GroundMotion;

/// 単方向は最終列、X+Y は先頭 2 列を gal から mm/s² へ換算する。
/// 有効な行が 2 行未満、または X+Y で列が不足するとエラーを返す。
pub fn ground_motion_from_wave_content(
    cfg: &AnalysisSettings,
    content: &str,
) -> Result<GroundMotion, String> {
    let (first, second) = parse_wave_csv(content, cfg.th_dir)?;
    Ok(match cfg.th_dir {
        ThDir::X | ThDir::Y => crate::build_ground_motion(cfg.th_dt, cfg.th_dir, first),
        ThDir::Xy => GroundMotion {
            dt: cfg.th_dt,
            accel_x: first,
            accel_y: second,
            accel_theta: None,
        },
    })
}

fn parse_wave_csv(content: &str, dir: ThDir) -> Result<(Vec<f64>, Option<Vec<f64>>), String> {
    match dir {
        ThDir::X | ThDir::Y => {
            let accel: Vec<f64> = content
                .lines()
                .filter_map(|l| {
                    let field = l.split(',').next_back()?.trim();
                    field.parse::<f64>().ok()
                })
                .map(|gal| gal * 10.0)
                .collect();
            if accel.len() < 2 {
                return Err(
                    "波形データが読み取れませんでした（数値が 2 点未満）。1 行 1 値の CSV を指定してください。"
                        .to_string(),
                );
            }
            Ok((accel, None))
        }
        ThDir::Xy => {
            let mut xs = Vec::new();
            let mut ys = Vec::new();
            for line in content.lines() {
                let line = line.trim();
                if line.is_empty() {
                    continue;
                }
                let mut fields = line.split(',');
                let (Some(x), Some(y)) = (fields.next(), fields.next()) else {
                    return Err("X+Y には2列のCSVが必要です".to_string());
                };
                let (Ok(x), Ok(y)) = (x.trim().parse::<f64>(), y.trim().parse::<f64>()) else {
                    continue;
                };
                xs.push(x * 10.0);
                ys.push(y * 10.0);
            }
            if xs.len() < 2 {
                return Err(
                    "波形データが読み取れませんでした（数値が 2 点未満）。X+Y には2列のCSVが必要です。"
                        .to_string(),
                );
            }
            Ok((xs, Some(ys)))
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn test_parse_wave_csv_single_column_x_or_y() {
        let content = "10.0\n20.0\n30.0\n";
        let (accel, second) = parse_wave_csv(content, ThDir::X).unwrap();
        assert_eq!(accel, vec![100.0, 200.0, 300.0]); // gal→mm/s²(×10)
        assert!(second.is_none());

        let content_csv = "0.0,10.0\n0.01,20.0\n0.02,30.0\n";
        let (accel, second) = parse_wave_csv(content_csv, ThDir::Y).unwrap();
        assert_eq!(accel, vec![100.0, 200.0, 300.0]);
        assert!(second.is_none());

        let (accel, _) = parse_wave_csv("acc\n10.0\n20.0\n", ThDir::X).unwrap();
        assert_eq!(accel, vec![100.0, 200.0]);
    }

    #[test]
    fn test_parse_wave_csv_xy_two_columns() {
        let content = "10.0,5.0\n20.0,15.0\n30.0,25.0\n";
        let (xs, ys) = parse_wave_csv(content, ThDir::Xy).unwrap();
        assert_eq!(xs, vec![100.0, 200.0, 300.0]);
        assert_eq!(ys, Some(vec![50.0, 150.0, 250.0]));

        let (xs, ys) = parse_wave_csv("x,y\n10.0,5.0\n20.0,15.0\n", ThDir::Xy).unwrap();
        assert_eq!(xs, vec![100.0, 200.0]);
        assert_eq!(ys, Some(vec![50.0, 150.0]));

        let (xs, ys) = parse_wave_csv(
            "\n x,y,ignored\n1, \n ,2\n 1.5, -2.5,unused\n -3,4,999\n",
            ThDir::Xy,
        )
        .unwrap();
        assert_eq!(xs, vec![15.0, -30.0]);
        assert_eq!(ys, Some(vec![-25.0, 40.0]));
    }

    #[test]
    fn test_parse_wave_csv_errors() {
        assert!(parse_wave_csv("10.0\n", ThDir::X).is_err());
        assert!(parse_wave_csv("", ThDir::X).is_err());
        let err = parse_wave_csv("10.0,5.0\n20.0\n30.0,25.0\n", ThDir::Xy).unwrap_err();
        assert_eq!(err, "X+Y には2列のCSVが必要です");
        assert!(parse_wave_csv("10.0,5.0\n", ThDir::Xy).is_err());
        assert_eq!(
            parse_wave_csv("header\n1,2\n3,4\n", ThDir::Xy).unwrap_err(),
            "X+Y には2列のCSVが必要です"
        );
        assert_eq!(
            parse_wave_csv("1,\n,2\n", ThDir::Xy).unwrap_err(),
            "波形データが読み取れませんでした（数値が 2 点未満）。X+Y には2列のCSVが必要です。"
        );
    }
}
