//! 地震波 CSV の読み込み。

use sepika_core::units::to_internal::acceleration_gal;

/// 最後の列の加速度 \[gal\] を [mm/s²] で返す。数値を読める行が 2 行未満ならエラー。
pub fn parse_single(content: &str) -> Result<Vec<f64>, String> {
    let accel_mm_s2: Vec<f64> = content
        .lines()
        .filter_map(|l| {
            let field = l.split(',').next_back()?.trim();
            field.parse::<f64>().ok()
        })
        .map(acceleration_gal)
        .collect();
    if accel_mm_s2.len() < 2 {
        return Err(
            "波形データが読み取れませんでした（数値が 2 点未満）。1 行 1 値の CSV を指定してください。"
                .to_string(),
       );
    }
    Ok(accel_mm_s2)
}

/// 先頭 2 列の加速度 \[gal\] を X・Y 順に [mm/s²] で返す。
/// 非空行の列不足、または両列が数値の行が 2 行未満ならエラー。
pub fn parse_xy(content: &str) -> Result<[Vec<f64>; 2], String> {
    let mut x_mm_s2 = Vec::new();
    let mut y_mm_s2 = Vec::new();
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
        x_mm_s2.push(acceleration_gal(x));
        y_mm_s2.push(acceleration_gal(y));
    }
    if x_mm_s2.len() < 2 {
        return Err(
            "波形データが読み取れませんでした（数値が 2 点未満）。X+Y には2列のCSVが必要です。"
                .to_string(),
        );
    }
    Ok([x_mm_s2, y_mm_s2])
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_single_direction_csv_converts_gal_to_mm_per_s2() {
        let content = "10.0\n20.0\n30.0\n";
        let accel = parse_single(content).unwrap();
        assert_eq!(accel, vec![100.0, 200.0, 300.0]);

        let content_csv = "0.0,10.0\n0.01,20.0\n0.02,30.0\n";
        let accel = parse_single(content_csv).unwrap();
        assert_eq!(accel, vec![100.0, 200.0, 300.0]);

        let accel = parse_single("acc\n10.0\n20.0\n").unwrap();
        assert_eq!(accel, vec![100.0, 200.0]);
    }

    #[test]
    fn test_parse_wave_csv_xy_two_columns() {
        let content = "10.0,5.0\n20.0,15.0\n30.0,25.0\n";
        let [xs, ys] = parse_xy(content).unwrap();
        assert_eq!(xs, vec![100.0, 200.0, 300.0]);
        assert_eq!(ys, vec![50.0, 150.0, 250.0]);

        let [xs, ys] = parse_xy("x,y\n10.0,5.0\n20.0,15.0\n").unwrap();
        assert_eq!(xs, vec![100.0, 200.0]);
        assert_eq!(ys, vec![50.0, 150.0]);

        let [xs, ys] =
            parse_xy("\n x,y,ignored\n1, \n ,2\n 1.5, -2.5,unused\n -3,4,999\n").unwrap();
        assert_eq!(xs, vec![15.0, -30.0]);
        assert_eq!(ys, vec![-25.0, 40.0]);
    }

    #[test]
    fn test_parse_wave_csv_errors() {
        assert!(parse_single("10.0\n").is_err());
        assert!(parse_single("").is_err());
        let err = parse_xy("10.0,5.0\n20.0\n30.0,25.0\n").unwrap_err();
        assert_eq!(err, "X+Y には2列のCSVが必要です");
        assert!(parse_xy("10.0,5.0\n").is_err());
        assert_eq!(
            parse_xy("header\n1,2\n3,4\n").unwrap_err(),
            "X+Y には2列のCSVが必要です"
        );
        assert_eq!(
            parse_xy("1,\n,2\n").unwrap_err(),
            "波形データが読み取れませんでした（数値が 2 点未満）。X+Y には2列のCSVが必要です。"
        );
    }
}
