//! 記録済み層応答の階名と、画面・帳票で共用する最大値。

use sepika_core::ids::StoryId;
use sepika_core::model::Model;
use sepika_core::units::to_display;
use sepika_solver::dynamic::timehistory::StoryResponse;

/// 記録時の階 ID 順で現在の階名を返す。削除された階は「(削除済み階)」とする。
pub fn story_display_names(model: &Model, recorded: &[StoryId]) -> Vec<String> {
    recorded
        .iter()
        .map(|id| {
            model
                .stories
                .iter()
                .find(|s| s.id == *id)
                .map(|s| s.name.clone())
                .unwrap_or_else(|| "(削除済み階)".into())
        })
        .collect()
}

/// 層応答分布グラフの表示項目（横軸に取る量）。
#[derive(Clone, Copy, Debug, PartialEq, Eq, Default)]
pub enum StoryResponseKind {
    /// 層せん断力 `[kN]`（層量、階段状）
    #[default]
    Shear,
    /// 層せん断力係数 Ci [-]（層量、階段状）
    ShearCoeff,
    /// 階絶対加速度 `[gal]`（階量、点＋折れ線）
    Accel,
    /// 階速度(相対) [m/s]（階量、点＋折れ線）
    Vel,
    /// 階変位(相対) `[mm]`（階量、点＋折れ線）
    Disp,
}

impl StoryResponseKind {
    /// フレーム記録は間引かれるため、全ステップで更新された最大値を各項目の表示単位で返す。
    pub fn peaks(self, story: &StoryResponse) -> impl Iterator<Item = f64> + '_ {
        let (values, convert): (&[f64], fn(f64) -> f64) = match self {
            Self::Shear => (&story.peak_story_shear, to_display::force_kn),
            Self::ShearCoeff => (&story.peak_shear_coeff, std::convert::identity),
            Self::Accel => (&story.peak_floor_accel, to_display::acceleration_gal),
            Self::Vel => (&story.peak_floor_vel, to_display::length_m),
            Self::Disp => (&story.peak_floor_disp, std::convert::identity),
        };
        values.iter().copied().map(convert)
    }

    pub fn is_story_quantity(self) -> bool {
        matches!(self, Self::Shear | Self::ShearCoeff)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_story_names_use_recorded_ids_and_mark_deleted_stories() {
        let mut model = Model {
            stories: vec![
                sepika_core::model::Story::new(StoryId(1), "2F".into(), Some(3000.0), None),
                sepika_core::model::Story::new(StoryId(0), "1F".into(), Some(0.0), None),
            ],
            ..Model::default()
        };
        let recorded = [StoryId(0), StoryId(1)];
        assert_eq!(story_display_names(&model, &recorded), ["1F", "2F"]);
        model.stories.remove(0);
        assert_eq!(
            story_display_names(&model, &recorded),
            ["1F", "(削除済み階)"]
        );
    }

    #[test]
    fn peak_values_use_full_step_records_and_display_units() {
        use StoryResponseKind::*;
        let story = StoryResponse {
            story_shear: vec![vec![1.0]],
            peak_story_shear: vec![4500.0],
            peak_shear_coeff: vec![0.35],
            peak_floor_accel: vec![125.0],
            peak_floor_vel: vec![300.0],
            peak_floor_disp: vec![6.0],
            ..Default::default()
        };
        assert_eq!(
            [Shear, ShearCoeff, Accel, Vel, Disp].map(|k| k.peaks(&story).next().unwrap()),
            [4.5, 0.35, 12.5, 0.3, 6.0]
        );
    }
}
