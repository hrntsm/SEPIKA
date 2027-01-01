use sepika_core::model::{LoadCase, MemberLoad, MemberLoadKind};

/// 節点荷重・部材荷重の全体座標系の合力 \[N\]。モーメント成分と方向ゼロの部材荷重を除く。
pub fn total_force_n(case: &LoadCase) -> [f64; 3] {
    let mut sum_n = [0.0; 3];
    for load in &case.nodal {
        for (total, force_n) in sum_n.iter_mut().zip(load.values) {
            *total += force_n;
        }
    }
    for load in &case.member {
        for (total, component_n) in sum_n.iter_mut().zip(member_force_n(load)) {
            *total += component_n;
        }
    }
    sum_n
}

/// 部材荷重の全体座標系の合力 [N]。方向ゼロは集計しない。
pub(crate) fn member_force_n(load: &MemberLoad) -> [f64; 3] {
    let magnitude_n = match load.kind {
        MemberLoadKind::Point { p, .. } => p,
        MemberLoadKind::Distributed { a, b, w1, w2 } => 0.5 * (w1 + w2) * (b - a),
    };
    let norm = sepika_core::geom::vec3::norm(load.dir);
    if norm <= 0.0 {
        return [0.; 3];
    }
    load.dir.map(|component| magnitude_n * component / norm)
}

/// 節点・部材荷重を生成元別に集計した全体 −Z 方向の合力 \[N\]。
#[derive(Default, Debug)]
pub struct VerticalLoads {
    pub automatic_n: f64,
    pub manual_n: f64,
}

impl VerticalLoads {
    pub fn from_loads(nodal: &[sepika_core::model::NodalLoad], member: &[MemberLoad]) -> Self {
        let mut loads = Self::default();
        let mut add = |auto: bool, z_n: f64| {
            if auto {
                loads.automatic_n -= z_n;
            } else {
                loads.manual_n -= z_n;
            }
        };
        for load in nodal {
            add(load.source.is_auto(), load.values[2]);
        }
        for load in member {
            add(load.source.is_auto(), member_force_n(load)[2]);
        }
        loads
    }
}

#[test]
fn sums_point_and_trapezoidal_forces_in_global_axes_without_moments() {
    use sepika_core::ids::{ElemId, NodeId};
    use sepika_core::model::{default_load_cases, MemberLoad, NodalLoad};

    let mut case = default_load_cases().remove(0);
    case.nodal
        .push(NodalLoad::manual(NodeId(0), [2., -1., 5., 6., 7., 8.]));
    case.member = vec![
        MemberLoad::manual(
            ElemId(0),
            [3., 4., 0.],
            MemberLoadKind::Point { a: 20., p: 10. },
        ),
        MemberLoad::manual(
            ElemId(1),
            [0., 0., -2.],
            MemberLoadKind::Distributed {
                a: 10.,
                b: 30.,
                w1: 2.,
                w2: 5.,
            },
        ),
        MemberLoad::manual(
            ElemId(2),
            [0.; 3],
            MemberLoadKind::Point { a: 20., p: 100. },
        ),
    ];
    assert_eq!(total_force_n(&case), [8., 7., -65.]);
}
