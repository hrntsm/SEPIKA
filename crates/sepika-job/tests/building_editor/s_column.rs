use super::*;
use sepika_design_jp::{
    steel::SteelDesign, CheckKind, CheckOutcome, DesignCheck, DesignCtx, LoadTerm, MemberForcesAt,
    MemberKind,
};

#[test]
fn s例題の全柱の表示応力と座屈長から両端の長期軸曲げ検定比を照合する() {
    let (model, _) = steel_example();
    // 断面計算詳細の順。X1〜X4、各Y1・Y2で1〜3階。座屈長X・Y [m]、圧縮 [kN]、
    // 柱脚・柱頭の各方向曲げ [kN·m]、せん断力 [kN]、軸曲げ検定比（柱脚、柱頭）。
    let cases: [[f64; 11]; 24] = [
        [6.49, 8.45, 200.0, 7.0, 6.0, 6.0, 8.0, 4.0, 4.0, 0.25, 0.25],
        [3.87, 6.21, 132.0, 8.0, 9.0, 7.0, 8.0, 5.0, 6.0, 0.19, 0.18],
        [3.81, 5.93, 65.0, 8.0, 9.0, 9.0, 13.0, 6.0, 8.0, 0.19, 0.23],
        [6.49, 8.45, 200.0, 7.0, 6.0, 6.0, 8.0, 4.0, 4.0, 0.25, 0.25],
        [3.87, 6.21, 133.0, 8.0, 10.0, 7.0, 9.0, 5.0, 6.0, 0.2, 0.19],
        [3.81, 5.93, 65.0, 8.0, 10.0, 9.0, 13.0, 6.0, 8.0, 0.2, 0.23],
        [6.93, 8.45, 160.0, 4.0, 7.0, 8.0, 8.0, 4.0, 4.0, 0.2, 0.23],
        [4.41, 6.21, 106.0, 9.0, 9.0, 9.0, 8.0, 6.0, 5.0, 0.18, 0.17],
        [4.3, 5.93, 53.0, 8.0, 10.0, 13.0, 16.0, 7.0, 8.0, 0.19, 0.27],
        [6.93, 8.45, 186.0, 3.0, 7.0, 7.0, 8.0, 3.0, 4.0, 0.22, 0.25],
        [4.41, 6.21, 122.0, 7.0, 9.0, 7.0, 8.0, 4.0, 6.0, 0.18, 0.17],
        [4.3, 5.93, 58.0, 6.0, 10.0, 11.0, 16.0, 5.0, 9.0, 0.17, 0.26],
        [6.93, 8.45, 151.0, 7.0, 7.0, 9.0, 8.0, 5.0, 4.0, 0.21, 0.23],
        [4.41, 6.21, 101.0, 13.0, 9.0, 11.0, 7.0, 8.0, 5.0, 0.2, 0.18],
        [
            4.3, 5.93, 52.0, 16.0, 10.0, 21.0, 16.0, 12.0, 9.0, 0.25, 0.34,
        ],
        [6.93, 8.45, 169.0, 7.0, 6.0, 8.0, 7.0, 4.0, 4.0, 0.22, 0.24],
        [4.41, 6.21, 113.0, 11.0, 7.0, 9.0, 6.0, 7.0, 4.0, 0.19, 0.17],
        [
            4.3, 5.93, 58.0, 14.0, 10.0, 19.0, 16.0, 11.0, 9.0, 0.24, 0.32,
        ],
        [8.45, 8.45, 136.0, 6.0, 4.0, 10.0, 5.0, 5.0, 3.0, 0.18, 0.21],
        [6.21, 6.21, 93.0, 11.0, 5.0, 11.0, 5.0, 7.0, 3.0, 0.16, 0.16],
        [5.93, 5.93, 46.0, 12.0, 8.0, 21.0, 12.0, 11.0, 7.0, 0.2, 0.3],
        [8.45, 8.45, 137.0, 6.0, 5.0, 11.0, 5.0, 5.0, 3.0, 0.18, 0.22],
        [6.21, 6.21, 92.0, 11.0, 6.0, 10.0, 5.0, 7.0, 4.0, 0.17, 0.15],
        [5.93, 5.93, 46.0, 12.0, 8.0, 21.0, 12.0, 11.0, 7.0, 0.2, 0.3],
    ];
    let mut max = [0f64; 2];
    for (index, [lx, ly, n, xi, yi, xj, yj, qx, qy, ri, rj]) in cases.into_iter().enumerate() {
        let i = NodeId((index / 3 + index % 3 * 9) as u32);
        let column = model
            .elements
            .iter()
            .find(|e| e.nodes.as_slice() == [i, NodeId(i.0 + 9)])
            .unwrap();
        let ctx = DesignCtx {
            term: LoadTerm::Long,
            kind: MemberKind::Column,
            length: model.member_length(column),
            lk_y: Some(ly * 1000.),
            lk_z: Some(lx * 1000.),
            ..Default::default()
        };
        for (end, (x, y, reference)) in [(xi, yi, ri), (xj, yj, rj)].into_iter().enumerate() {
            let sec = model
                .member_section_at(column, MemberPosition::end(end))
                .unwrap();
            let forces = MemberForcesAt::from_local(
                end as f64,
                [-n * 1e3, qx * 1e3, qy * 1e3, 0., y * 1e6, x * 1e6],
            )
            .unwrap();
            let result = SteelDesign.check(
                &forces,
                sec,
                &model.materials[sec.material.unwrap().index()],
                &ctx,
            );
            let CheckOutcome::Checked(check) = result else {
                panic!("{result:?}")
            };
            assert!(check
                .components
                .iter()
                .any(|c| c.kind == CheckKind::Shear && c.detail.contains("直線部2面")));
            let ratio = check
                .components
                .iter()
                .find(|c| c.kind == CheckKind::AxialBending)
                .unwrap()
                .ratio;
            if index == 0 {
                eprintln!("X1-Y1の1階柱端{end} {ratio:.6} / {reference}");
            }
            max[end] = max[end].max((ratio - reference).abs());
        }
    }
    eprintln!("鋼柱24本の長期軸曲げ比の最大絶対差 [柱脚, 柱頭] {max:?}");
    assert!(max.iter().all(|&d| d < 0.006), "{max:?}");
}

#[test]
fn 一階x2y2柱頭の短期二軸曲げを表示応力で照合する() {
    let (model, _) = steel_example();
    let column = model
        .elements
        .iter()
        .find(|e| e.nodes.as_slice() == [NodeId(3), NodeId(12)])
        .unwrap();
    let sec = model
        .member_section_at(column, MemberPosition::end(1))
        .unwrap();
    let ctx = DesignCtx {
        term: LoadTerm::Short,
        kind: MemberKind::Column,
        length: model.member_length(column),
        lk_y: Some(8450.),
        lk_z: Some(6930.),
        ..Default::default()
    };
    // 断面計算詳細37頁。軸力の増減に対し主方向56、直交方向8 kN·mを共通に使用。
    for (n_kn, ratio) in [(230., 0.40), (142., 0.35)] {
        let loads = MemberForcesAt::from_local(1., [-n_kn * 1000., 0., 0., 0., 8e6, 56e6]).unwrap();
        let CheckOutcome::Checked(result) = SteelDesign.check(
            &loads,
            sec,
            &model.materials[sec.material.unwrap().index()],
            &ctx,
        ) else {
            panic!("柱頭が未検定")
        };
        let interaction = result
            .components
            .iter()
            .find(|c| c.kind == CheckKind::AxialBending)
            .unwrap();
        assert!((interaction.ratio - ratio).abs() < 0.005, "{interaction:?}");
    }
}
