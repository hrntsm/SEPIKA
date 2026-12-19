//! 層応答グラフの方向選択、描画座標と目盛り。

pub use sepika_app::story_response::StoryResponseKind;

/// 層応答分布グラフの方向選択（記録済みの X・Y いずれかの層応答）。
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum StoryRespDir {
    #[default]
    X,
    Y,
}

/// 層応答分布グラフの Y 軸ラベル。整数グリッドのみラベルを返し（ズーム時の
/// 補助グリッドは空文字）、`y=0` は地盤面（GL）、`y=k`（1≦k≦stories数）は
/// `story_names[k-1]`（層 k-1 の上端＝階 k の床）とする。
pub fn story_axis_label(story_names: &[String], y: f64) -> String {
    let rounded = y.round();
    if (y - rounded).abs() > 1e-6 {
        return String::new();
    }
    let k = rounded as i64;
    if k == 0 {
        return "GL".to_string();
    }
    if k >= 1 && (k as usize) <= story_names.len() {
        return story_names[(k - 1) as usize].clone();
    }
    String::new()
}

/// 層量（層せん断力・層せん断力係数）の階段状プロット用点列 `[value, y]`。
/// 層内は応答量を一定にした縦線、層境界は隣り合う値を結ぶ横線とする。
pub fn story_step_points(values: &[f64]) -> Vec<[f64; 2]> {
    let mut pts = Vec::with_capacity(values.len() * 2);
    for (i, &v) in values.iter().enumerate() {
        pts.push([v, i as f64]);
        pts.push([v, (i + 1) as f64]);
    }
    pts
}

/// 階量（階加速度・階速度・階変位）のプロット用点列 `[value, y]`。
/// 階 i の値は `y=i+1`（層 i の上端＝階 i+1 の床）に置く。
pub fn floor_points(values: &[f64]) -> Vec<[f64; 2]> {
    values
        .iter()
        .enumerate()
        .map(|(i, &v)| [v, (i + 1) as f64])
        .collect()
}

/// 層応答分布グラフのホバー位置（プロット座標の y）から、対応する層・階の
/// 添字（0 始まり）を求める。層量（`is_story_quantity=true`）は `y` を含む区間
/// `[i, i+1)` の `i`、階量は最寄りの `y=k` の `k-1`。返り値は `0..n_story` に
/// クランプする（範囲外ホバーでも安全に最寄りの層を指す）。
pub fn hover_story_index(y: f64, n_story: usize, is_story_quantity: bool) -> usize {
    if n_story == 0 {
        return 0;
    }
    let idx = if is_story_quantity {
        y.floor() as i64
    } else {
        y.round() as i64 - 1
    };
    idx.clamp(0, n_story as i64 - 1) as usize
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_story_axis_label() {
        let names = vec!["1F".to_string(), "2F".to_string(), "RF".to_string()];
        assert_eq!(story_axis_label(&names, 0.0), "GL");
        assert_eq!(story_axis_label(&names, 1.0), "1F");
        assert_eq!(story_axis_label(&names, 2.0), "2F");
        assert_eq!(story_axis_label(&names, 3.0), "RF");
        assert_eq!(story_axis_label(&names, 4.0), "");
        assert_eq!(story_axis_label(&names, -1.0), "");
        assert_eq!(story_axis_label(&names, 0.5), "");
    }

    #[test]
    fn test_story_step_points_shape() {
        let pts = story_step_points(&[10.0, 20.0]);
        assert_eq!(
            pts,
            vec![[10.0, 0.0], [10.0, 1.0], [20.0, 1.0], [20.0, 2.0]]
        );
    }

    #[test]
    fn test_floor_points_shape() {
        let pts = floor_points(&[1.0, 2.0, 3.0]);
        assert_eq!(pts, vec![[1.0, 1.0], [2.0, 2.0], [3.0, 3.0]]);
    }

    #[test]
    fn test_hover_story_index() {
        assert_eq!(hover_story_index(0.4, 3, true), 0);
        assert_eq!(hover_story_index(1.9, 3, true), 1);
        assert_eq!(hover_story_index(-1.0, 3, true), 0, "範囲外は最寄りへ");
        assert_eq!(hover_story_index(10.0, 3, true), 2, "範囲外は最寄りへ");
        assert_eq!(hover_story_index(1.0, 3, false), 0);
        assert_eq!(hover_story_index(2.2, 3, false), 1);
        assert_eq!(hover_story_index(0.0, 3, false), 0, "範囲外は最寄りへ");
    }
}
