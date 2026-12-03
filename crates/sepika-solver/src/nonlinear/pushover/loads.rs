use sepika_core::ids::LoadCaseId;
use sepika_core::model::{LoadCase, LoadCaseKind, MemberLoadKind, Model};

pub(super) struct PhysicalPushoverLoads {
    pub(super) gravity: LoadCase,
    pub(super) reference: LoadCase,
}

impl PhysicalPushoverLoads {
    #[cfg(test)]
    pub(super) fn empty() -> Self {
        Self {
            gravity: empty_case("増分解析の重力荷重"),
            reference: empty_case(""),
        }
    }

    pub(super) fn new(
        model: &Model,
        terms: &[(LoadCaseId, f64)],
        reference: LoadCase,
    ) -> Result<Self, String> {
        let mut gravity = empty_case("増分解析の重力荷重");
        for &(id, factor) in terms {
            let source = model
                .load_cases
                .iter()
                .find(|case| case.id == id)
                .ok_or_else(|| format!("増分解析: 重力荷重ケース {} がありません", id.0))?;
            append_scaled_loads(&mut gravity, source, factor);
        }
        Ok(Self { gravity, reference })
    }

    /// 固定した長期荷重に、荷重係数を掛けた基準水平荷重を加える。
    pub(super) fn case_at(&self, load_factor: f64) -> LoadCase {
        let mut combined = self.gravity.clone();
        append_scaled_loads(&mut combined, &self.reference, load_factor);
        combined
    }
}

fn empty_case(name: &str) -> LoadCase {
    LoadCase {
        origin: Default::default(),
        id: LoadCaseId(0),
        name: name.into(),
        nodal: Vec::new(),
        member: Vec::new(),
        kind: LoadCaseKind::Other,
    }
}

fn append_scaled_loads(target: &mut LoadCase, source: &LoadCase, factor: f64) {
    target
        .nodal
        .extend(source.nodal.iter().cloned().map(|mut load| {
            load.values = load.values.map(|value| value * factor);
            load
        }));
    target
        .member
        .extend(source.member.iter().cloned().map(|mut load| {
            match &mut load.kind {
                MemberLoadKind::Point { p, .. } => *p *= factor,
                MemberLoadKind::Distributed { w1, w2, .. } => {
                    *w1 *= factor;
                    *w2 *= factor;
                }
            }
            load
        }));
}

#[cfg(test)]
mod tests {
    use super::*;
    use sepika_core::ids::{ElemId, NodeId};
    use sepika_core::model::{MemberLoad, NodalLoad};

    #[test]
    fn load_factor_scales_only_the_reference_after_applying_gravity_coefficients() {
        let nodal = |force| NodalLoad::manual(NodeId(0), [force, 0.0, 0.0, 0.0, 0.0, 0.0]);
        let case = |id, force, kind| LoadCase {
            id: LoadCaseId(id),
            nodal: vec![nodal(force)],
            member: vec![MemberLoad::manual(ElemId(0), [1.0, 0.0, 0.0], kind)],
            ..empty_case("")
        };
        let model = Model {
            load_cases: vec![
                case(
                    1,
                    10.0,
                    MemberLoadKind::Distributed {
                        a: 100.0,
                        b: 200.0,
                        w1: 3.0,
                        w2: -2.0,
                    },
                ),
                case(2, 10.0, MemberLoadKind::Point { a: 300.0, p: 12.0 }),
            ],
            ..Default::default()
        };
        let loads = PhysicalPushoverLoads::new(
            &model,
            &[(LoadCaseId(1), 2.0), (LoadCaseId(2), 0.5)],
            case(3, -30.0, MemberLoadKind::Point { a: 400.0, p: -8.0 }),
        )
        .unwrap();

        for (factor, reference_nodal, reference_member) in [(0.0, 0.0, 0.0), (1.5, -45.0, -12.0)] {
            let recorded = loads.case_at(factor);
            assert_eq!(
                recorded.nodal,
                [nodal(20.0), nodal(5.0), nodal(reference_nodal)]
            );
            assert_eq!(recorded.member.len(), 3);
            assert_eq!(
                recorded.member[0].kind,
                MemberLoadKind::Distributed {
                    a: 100.0,
                    b: 200.0,
                    w1: 6.0,
                    w2: -4.0
                }
            );
            assert_eq!(
                recorded.member[1].kind,
                MemberLoadKind::Point { a: 300.0, p: 6.0 }
            );
            assert_eq!(
                recorded.member[2].kind,
                MemberLoadKind::Point {
                    a: 400.0,
                    p: reference_member
                }
            );
        }
    }
}
