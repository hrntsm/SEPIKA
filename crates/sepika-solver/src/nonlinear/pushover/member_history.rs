use super::MemberHistory;
#[cfg(test)]
use super::MemberStepState;
use sepika_element::factory::AnalysisHingeModel;

impl MemberHistory {
    /// i・j 端の [回転角の絶対値 (rad), モーメントの絶対値 (N·mm)] を確定順に返す。
    /// 独立した材端集中ばねの強軸には端ばね変形を用いる。
    pub fn m_theta_series(
        &self,
        axis_z: bool,
        model: AnalysisHingeModel,
    ) -> (Vec<[f64; 2]>, Vec<[f64; 2]>) {
        self.records
            .iter()
            .map(|r| {
                let [i, j] = r.moment_rotation(axis_z, model.uses_spring_rotation());
                (i.map(f64::abs), j.map(f64::abs))
            })
            .unzip()
    }

    /// 原点と各確定ステップの [指定軸のモーメント (N·mm), 軸力 (N、圧縮正)]。
    pub fn n_m_response_path(&self, axis_z: bool, end: Option<usize>) -> Vec<[f64; 2]> {
        let mut path = vec![[0.0, 0.0]];
        path.extend(self.records.iter().map(|r| r.n_m_point(axis_z, end)));
        path
    }

    /// 原点と各確定ステップの選択端（未指定は合成曲げが大きい端）の [My, Mz (N·mm), N (N、引張正)]。
    pub fn mn_surface_path(&self, axis_z: bool, end: Option<usize>) -> Vec<[f64; 3]> {
        let mut path = vec![[0.0, 0.0, 0.0]];
        path.extend(self.records.iter().map(|r| r.mn_surface_point(axis_z, end)));
        path
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sepika_core::ids::ElemId;

    fn history(records: Vec<MemberStepState>) -> MemberHistory {
        MemberHistory {
            elem: ElemId(0),
            records,
        }
    }

    fn step(mz_i: f32, mz_j: f32, my_i: f32, my_j: f32, n: f32) -> MemberStepState {
        MemberStepState {
            n_ends: [n; 2],
            my_i,
            mz_i,
            my_j,
            mz_j,
            ..Default::default()
        }
    }

    #[test]
    fn dominant_bend_axis_z_picks_larger_axis() {
        let s = step(50.0, -10.0, 5.0, 5.0, 0.0);
        assert!(s.bend_axis_z(AnalysisHingeModel::Fiber));
    }

    #[test]
    fn dominant_bend_axis_z_picks_weak_axis_when_larger() {
        let s = step(5.0, 5.0, 50.0, -10.0, 0.0);
        assert!(!s.bend_axis_z(AnalysisHingeModel::Fiber));
    }

    #[test]
    fn dominant_bend_axis_z_ties_favor_strong_axis() {
        let s = step(10.0, 0.0, 10.0, 0.0, 0.0);
        assert!(s.bend_axis_z(AnalysisHingeModel::Fiber));
    }

    /// 2 点列の近似一致（レコードは f32 格納のため f64 リテラルとの完全一致は
    /// 期待できない。f32 の丸め幅を許容する）。
    fn assert_pts_near(actual: &[[f64; 2]], expected: &[[f64; 2]]) {
        assert_eq!(actual.len(), expected.len(), "点数が一致すること");
        for (a, e) in actual.iter().zip(expected) {
            for k in 0..2 {
                assert!(
                    (a[k] - e[k]).abs() <= e[k].abs().max(1.0) * 1e-6,
                    "{:?} ≈ {:?}",
                    actual,
                    expected
                );
            }
        }
    }

    #[test]
    fn m_theta_series_extracts_strong_axis_abs_values() {
        let mut records = vec![step(100.0, -50.0, 1.0, 1.0, 0.0)];
        records[0].rz_i = -0.01;
        records[0].rz_j = 0.02;
        let (i_pts, j_pts) = history(records).m_theta_series(true, AnalysisHingeModel::Fiber);
        assert_pts_near(&i_pts, &[[0.01, 100.0]]);
        assert_pts_near(&j_pts, &[[0.02, 50.0]]);
    }

    #[test]
    fn m_theta_series_uses_spring_rotation_for_concentrated_spring() {
        let mut records = vec![step(100.0, -50.0, 1.0, 1.0, 0.0)];
        records[0].rz_i = -0.10;
        records[0].rz_j = 0.20;
        records[0].spring_rz_i = -0.01;
        records[0].spring_rz_j = 0.02;
        let (i_pts, j_pts) =
            history(records).m_theta_series(true, AnalysisHingeModel::ConcentratedSpring);
        assert_pts_near(&i_pts, &[[0.01, 100.0]]);
        assert_pts_near(&j_pts, &[[0.02, 50.0]]);
    }

    #[test]
    fn m_theta_series_extracts_weak_axis_when_selected() {
        let mut records = vec![step(0.0, 0.0, 30.0, -20.0, 0.0)];
        records[0].ry_i = 0.005;
        records[0].ry_j = -0.006;
        let (i_pts, j_pts) = history(records).m_theta_series(false, AnalysisHingeModel::Fiber);
        assert_pts_near(&i_pts, &[[0.005, 30.0]]);
        assert_pts_near(&j_pts, &[[0.006, 20.0]]);
    }

    #[test]
    fn m_theta_series_empty_input() {
        let (i_pts, j_pts) = history(vec![]).m_theta_series(true, AnalysisHingeModel::Fiber);
        assert!(i_pts.is_empty());
        assert!(j_pts.is_empty());
    }

    #[test]
    fn axial_member_load_pairs_each_end_moment_with_its_own_signed_force() {
        let records = history(vec![MemberStepState {
            n_ends: [6000., -2000.],
            ..step(80., -30., -40., 120., 0.)
        }]);
        assert_eq!(records.n_m_response_path(true, None)[1], [-80., 6000.]);
        assert_eq!(records.n_m_response_path(true, Some(1))[1], [-30., -2000.]);
        assert_eq!(records.mn_surface_path(true, None)[1], [120., -30., 2000.]);
        assert_eq!(
            records.mn_surface_path(true, Some(0))[1],
            [40., -80., -6000.]
        );
    }

    #[test]
    fn n_m_response_path_picks_larger_end_signed() {
        let records = vec![step(-80.0, 30.0, 0.0, 0.0, 1000.0)];
        let path = history(records).n_m_response_path(true, None);
        assert_eq!(path.len(), 2);
        assert_eq!(path[0], [0.0, 0.0]);
        assert!((path[1][0] - 80.0).abs() < 1e-12);
        assert!((path[1][1] - 1000.0).abs() < 1e-9);
    }

    #[test]
    fn n_m_response_path_uses_weak_axis_when_selected() {
        let records = vec![step(0.0, 0.0, 40.0, -90.0, 0.0)];
        let path = history(records).n_m_response_path(false, None);
        assert!((path[1][0] - (-90.0)).abs() < 1e-12);
    }

    #[test]
    fn n_m_response_path_empty_input_returns_origin_only() {
        let path = history(vec![]).n_m_response_path(true, None);
        assert_eq!(path, vec![[0.0, 0.0]]);
    }

    #[test]
    fn n_m_response_path_keeps_tension_signed() {
        let records = vec![step(-80.0, 30.0, 0.0, 0.0, -1000.0)];
        let steps = history(records);
        let path = steps.n_m_response_path(true, None);
        assert!(path[1][1] < 0.0, "2D は引張を負の N として描く");
        let path_3d = steps.mn_surface_path(true, None);
        assert!(path_3d[1][2] > 0.0, "3D は引張正へ符号反転する");
    }

    #[test]
    fn mn_surface_path_prepends_origin_and_picks_larger_end() {
        let records = vec![step(0.0, 0.0, 50.0, 80.0, 1000.0)];
        let path = history(records).mn_surface_path(true, None);
        assert_eq!(path.len(), 2);
        assert_eq!(path[0], [0.0, 0.0, 0.0]);
        assert!((path[1][0] - 80.0).abs() < 1e-9);
        assert!((path[1][2] - (-1000.0)).abs() < 1e-9);
    }
}
