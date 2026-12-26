use super::{HysteresisMaterial, HysteresisRule};
use crate::uniaxial::UniaxialMaterial;
use approx::assert_relative_eq;

fn spring(alpha: f64) -> HysteresisMaterial {
    HysteresisMaterial::new(HysteresisRule::Takeda {
        crack: (3., 1.),
        yield_point: (7., 4.),
        ultimate: (7., 30.),
        alpha,
    })
}

fn load(spring: &mut HysteresisMaterial, x_mm: f64) -> (f64, f64) {
    let response = spring.trial(x_mm);
    spring.commit();
    response
}

// 折点をすべて通り、始終点の変位と力が一致する経路だけを積分する。
fn cycle_work_n_mm(
    spring: &mut HysteresisMaterial,
    vertices: &[(f64, f64)],
    divisions: usize,
) -> f64 {
    assert_eq!(vertices.first(), vertices.last());
    let (mut x_mm, start_n) = vertices[0];
    let mut force_n = load(spring, x_mm).0;
    assert_relative_eq!(force_n, start_n, epsilon = 1e-11);
    let mut work_n_mm = 0.;
    for &(end_mm, expected_n) in &vertices[1..] {
        let start_mm = x_mm;
        for i in 1..=divisions {
            let next_mm = start_mm + (end_mm - start_mm) * i as f64 / divisions as f64;
            let next_n = load(spring, next_mm).0;
            work_n_mm += (force_n + next_n) * (next_mm - x_mm) / 2.;
            x_mm = next_mm;
            force_n = next_n;
        }
        assert_relative_eq!(force_n, expected_n, epsilon = 1e-11);
    }
    work_n_mm
}

#[test]
fn 降伏後の外側ループは正負のゼロ荷重点と最大点を結ぶ面積を毎回吸収する() {
    for (alpha, zero_mm, area_n_mm) in [
        (0., 7., 98.),
        (0.4, 5.351_037_042_551_291, 74.914_518_595_718_08),
    ] {
        let mut s = spring(alpha);
        load(&mut s, -10.5);
        let path = [
            (10.5, 7.),
            (zero_mm, 0.),
            (-10.5, -7.),
            (-zero_mm, 0.),
            (10.5, 7.),
        ];
        for divisions in [1, 8] {
            assert_relative_eq!(
                cycle_work_n_mm(&mut s, &path, divisions),
                area_n_mm,
                epsilon = 1e-10
            );
        }
    }
}

#[test]
fn 内部ループは正負を入れ替えても同じ面積で閉じて外側の載荷を再開する() {
    for sign in [-1., 1.] {
        let mut s = spring(0.);
        load(&mut s, sign * 10.5);
        load(&mut s, -sign * 10.5);
        let path = [
            (1.75, 3.5),
            (-0.75, 0.),
            (-5.625, -3.5),
            (-3.125, 0.),
            (1.75, 3.5),
        ]
        .map(|(x, f)| (sign * x, sign * f));
        let mut sum_n_mm = 0.;
        for divisions in [1, 8, 4] {
            let area_n_mm = cycle_work_n_mm(&mut s, &path, divisions);
            assert_relative_eq!(area_n_mm, 8.3125, epsilon = 1e-10);
            sum_n_mm += area_n_mm;
        }
        assert_relative_eq!(sum_n_mm, 24.9375, epsilon = 1e-10);
        let (force_n, tangent_n_per_mm) = load(&mut s, sign * 3.5);
        assert_relative_eq!(force_n, sign * 4.2, epsilon = 1e-11);
        assert_relative_eq!(tangent_n_per_mm, 0.4, epsilon = 1e-11);
    }
}

#[test]
fn 剛性低下指数が既定値の内部ループでは低下後の除荷剛性に七割を適用する() {
    let mut s = spring(0.4);
    load(&mut s, 10.5);
    load(&mut s, -10.5);
    let path = [
        (2.574_481_478_724_354, 3.5),
        (-1.103_349_205_167_581, 0.),
        (-5.801_674_602_583_79, -3.5),
        (-2.123_843_918_691_855, 0.),
        (2.574_481_478_724_354, 3.5),
    ];
    assert_relative_eq!(
        cycle_work_n_mm(&mut s, &path, 8),
        3.571_731_497_334_96,
        epsilon = 1e-10
    );
}

#[test]
fn 二重の再反転では骨格を指向しない途中の折点を飛ばして閉じる() {
    let mut s = spring(0.);
    load(&mut s, 10.5);
    load(&mut s, -10.5);
    let path = [
        (1.75, 3.5),
        (-0.75, 0.),
        (-5.625, -3.5),
        (-3.125, 0.),
        (-0.6875, 1.75),
        (-1.9375, 0.),
        (-3.78125, -1.75),
        (-2.53125, 0.),
        (-0.6875, 413. / 274.),
        (1.75, 3.5),
    ];
    assert_relative_eq!(
        cycle_work_n_mm(&mut s, &path, 4),
        8.832_031_25,
        epsilon = 1e-10
    );
}

#[test]
fn ゼロ荷重に達しない往復では仕事が相殺し次の除荷は元の剛性に戻る() {
    let mut s = spring(0.);
    load(&mut s, 10.5);
    load(&mut s, -10.5);
    let path = [(1.75, 3.5), (0., 1.05), (1.75, 3.5)];
    assert_relative_eq!(cycle_work_n_mm(&mut s, &path, 4), 0., epsilon = 1e-11);
    assert_relative_eq!(load(&mut s, 3.5).0, 4.2, epsilon = 1e-11);
    let (force_n, tangent_n_per_mm) = load(&mut s, 3.);
    assert_relative_eq!(force_n, 3.2, epsilon = 1e-11);
    assert_relative_eq!(tangent_n_per_mm, 2., epsilon = 1e-11);
}

#[test]
fn 直前の載荷勾配が元の除荷剛性の七割を上回るときは同じ直線を戻り面積がゼロになる() {
    let mut s = spring(0.);
    load(&mut s, 5.);
    load(&mut s, -5.);
    let path = [
        (1.75, 3.5),
        (-0.75, 0.),
        (-2.875, -3.5),
        (-0.75, 0.),
        (1.75, 3.5),
    ];
    assert_relative_eq!(cycle_work_n_mm(&mut s, &path, 4), 0., epsilon = 1e-11);
}
