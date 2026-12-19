//! 変形図・モード形・時刻歴の表示倍率。

use crate::app::App;
use sepika_app::deformation::{beam_deflection_scale_limit, max_translation_mm};

/// 変形図・モード形で梁の曲げ変形曲線を描く際の要素分割数（点数は +1）。
pub(super) const DEFORM_CURVE_SEGMENTS: usize = 12;

/// 変形図の実効表示倍率（自動倍率 × 手動係数）を算定する。変位がない（`None`）・
/// 全並進成分がゼロなら 0 を返す（変形を描かない）。
///
/// 自動倍率は次の小さい方:
/// - **バウンディングボックス基準**: 最大並進変位がモデル対角長の 10% で表示される
///   倍率 `0.1 · model_size / δ_max`。
/// - **梁スパン基準**（`use_beam_interpolation` が真のときのみ）: 各梁の Hermite 内部
///   たわみがスパンの一定割合を超えない上限（[`beam_deflection_scale_limit`]）。
///   内部たわみ OFF（梁を直線で描く）ではふくらみが生じないため併用しない。
///
/// これに手動係数 `factor`（スライダー）を掛けた値を実効倍率とする。
pub(super) fn deform_display_scale(
    model: &sepika_app::model::Model,
    disp: Option<&[[f64; 6]]>,
    model_size: f64,
    use_beam_interpolation: bool,
    factor: f32,
) -> f64 {
    let Some(d) = disp else {
        return 0.0;
    };
    let max_disp = max_translation_mm(d);
    if max_disp <= 1e-12 {
        return 0.0;
    }
    let bbox_scale = model_size * 0.1 / max_disp;
    let auto = if use_beam_interpolation {
        beam_deflection_scale_limit(model, d, 0.1).map_or(bbox_scale, |lim| bbox_scale.min(lim))
    } else {
        bbox_scale
    };
    auto * factor as f64
}

/// 時刻歴アニメーションの変形倍率キャッシュ（高-2）。
///
/// 通常の変形図（`deform_display_scale`）は現在フレームの変位から自動倍率を
/// 算定するため、時刻歴アニメーションへそのまま適用すると振幅の小さいフレームで
/// 倍率が発散し、逆に無変形（初期状態）フレームでは 0 になって表示が消える。
/// 記録全体のピーク変位から 1 回だけ算定した固定倍率を使うことでこれを避ける。
///
/// `auto_scale` は手動係数（`App::deform_scale_factor`）を掛ける前の自動倍率。
/// 記録の同一性は「フレーム数＋ピーク変位」で判定する（解析をやり直すと
/// フレーム数かピーク値のいずれかが変わるため、それで十分にキャッシュを無効化できる）。
/// モデルサイズ・内部たわみ表示 ON/OFF が変わった場合も再計算する。
#[derive(Clone, Copy, Debug, Default)]
pub struct TimeHistoryScaleCache {
    n_frames: usize,
    peak_max_disp: f64,
    model_size: f64,
    use_beam_interpolation: bool,
    auto_scale: f64,
}

/// 時刻歴アニメーションの実効表示倍率（自動倍率 × 手動係数）。
/// `app.ui.view.th_scale_cache` を記録の同一性で使い回し、フレーム切替のたびに
/// 自動倍率を再計算しない（高-2）。時刻歴の詳細記録・結果がなければ 0。
pub(super) fn time_history_deform_scale_with_view(
    view: &mut crate::viewer::ViewportState,
    app: &mut App,
    model_size: f64,
) -> f64 {
    let Some(result) = view.spatial_result(app) else {
        view.th_scale_cache = None;
        return 0.0;
    };
    let n_frames = result.recording.as_ref().map_or(0, |r| r.frame_time.len());
    let peak_max_disp = max_translation_mm(&result.peak_disp);
    let use_beam_interpolation = view.show_beam_interpolation;

    let reuse = view.th_scale_cache.is_some_and(|c| {
        c.n_frames == n_frames
            && c.peak_max_disp == peak_max_disp
            && c.model_size == model_size
            && c.use_beam_interpolation == use_beam_interpolation
    });
    let auto_scale = if reuse {
        view.th_scale_cache.expect("reuse implies Some").auto_scale
    } else {
        let auto = deform_display_scale(
            &app.session.state().model,
            Some(&result.peak_disp),
            model_size,
            use_beam_interpolation,
            1.0,
        );
        view.th_scale_cache = Some(TimeHistoryScaleCache {
            n_frames,
            peak_max_disp,
            model_size,
            use_beam_interpolation,
            auto_scale: auto,
        });
        auto
    };
    auto_scale * view.deform_scale_factor as f64
}

pub(super) fn frame_bbox(
    model: &sepika_app::model::Model,
    frame: &sepika_app::geometry::Frame,
) -> Option<([f64; 3], [f64; 3])> {
    let mut min = [f64::MAX; 3];
    let mut max = [f64::MIN; 3];
    let mut found = false;
    for (i, e) in model.elements.iter().enumerate() {
        if !frame.elem_on.get(i).copied().unwrap_or(false) {
            continue;
        }
        for nid in &e.nodes {
            let Some(n) = model.nodes.get(nid.index()) else {
                continue;
            };
            found = true;
            for k in 0..3 {
                min[k] = min[k].min(n.coord[k]);
                max[k] = max[k].max(n.coord[k]);
            }
        }
    }
    found.then_some((min, max))
}

/// バウンディングボックスの対角線長。
pub(super) fn bbox_diagonal(min: [f64; 3], max: [f64; 3]) -> f64 {
    let d =
        ((max[0] - min[0]).powi(2) + (max[1] - min[1]).powi(2) + (max[2] - min[2]).powi(2)).sqrt();
    if d > 1e-9 {
        d
    } else {
        1.0
    }
}

#[cfg(test)]
#[path = "../../../sepika-app/tests/support/deformation_model.rs"]
mod deformation_model;

#[cfg(test)]
mod tests {
    use super::*;
    use deformation_model::{test_beam, test_node};
    use sepika_app::deformation::model_bbox_size;
    use sepika_core::Model;

    #[test]
    fn 表示倍率は変位なし又は全ゼロでゼロ() {
        let mut model = Model::default();
        model.nodes.push(test_node(0, [0.0, 0.0, 0.0]));
        model.nodes.push(test_node(1, [10000.0, 0.0, 0.0]));
        let size = model_bbox_size(&model);
        assert_eq!(deform_display_scale(&model, None, size, true, 1.0), 0.0);
        let zero = vec![[0.0; 6], [0.0; 6]];
        assert_eq!(
            deform_display_scale(&model, Some(&zero), size, true, 1.0),
            0.0
        );
    }

    #[test]
    fn 内部たわみオフの表示倍率はbox基準に手動係数を掛ける() {
        let mut model = Model::default();
        model.nodes.push(test_node(0, [0.0, 0.0, 0.0]));
        model.nodes.push(test_node(1, [10000.0, 0.0, 0.0]));
        let disp = vec![[0.0; 6], [100.0, 0.0, 0.0, 0.0, 0.0, 0.0]];
        let size = model_bbox_size(&model);
        let s = deform_display_scale(&model, Some(&disp), size, false, 2.0);
        assert!((s - 20.0).abs() < 1e-9, "s={}", s);
    }

    #[test]
    fn 内部たわみオンは梁スパン上限で倍率が制限される() {
        let mut model = Model::default();
        model.nodes.push(test_node(0, [0.0, 0.0, 0.0]));
        model.nodes.push(test_node(1, [6000.0, 0.0, 0.0]));
        model.elements.push(test_beam(0, 0, 1));
        let disp = vec![
            [0.0, 0.0, 0.0, 0.0, 0.0, 0.01],
            [0.001, 0.0, 0.0, 0.0, 0.0, -0.01],
        ];
        let size = model_bbox_size(&model);
        let on = deform_display_scale(&model, Some(&disp), size, true, 1.0);
        let off = deform_display_scale(&model, Some(&disp), size, false, 1.0);
        assert!(on < off, "on={on} off={off}");
        assert!((on - 40.5).abs() < 1e-6, "on={on}");
    }
}
