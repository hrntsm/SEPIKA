use super::MemberDemand;
use sepika_core::ids::ElemId;
use sepika_solver::nonlinear::pushover::PushoverMemberResponse;
use std::collections::HashMap;

/// 確定総応答から需要を返す。長期せん断力 \[N\] は省略可能。
/// 空、壁を含む応答、必要な成分が非有限の場合は None。
pub fn member_demand_from_pushover(
    member_response: &[PushoverMemberResponse],
    q_long_by_elem: Option<&HashMap<ElemId, f64>>,
) -> Option<Vec<(ElemId, MemberDemand)>> {
    if member_response.is_empty()
        || member_response.iter().any(|r| {
            r.wall_shear_signed.is_some()
                || [
                    r.axial,
                    r.m_strong,
                    r.m_weak,
                    r.shear_strong,
                    r.shear_weak,
                    r.rp,
                ]
                .iter()
                .any(|v| !v.is_finite())
        })
    {
        return None;
    }
    Some(
        member_response
            .iter()
            .map(|r| {
                let mut d = MemberDemand::from_pushover(
                    r.axial,
                    r.m_strong,
                    r.m_weak,
                    r.shear_strong,
                    r.shear_weak,
                    r.rp,
                );
                d.member_section_forces = r.member_section_forces;
                d.rc_ultimate_shear = r.rc_ultimate_shear;
                d.rc_column_axial_range_n = r.rc_column_actions.and_then(|actions| {
                    let [start_mm, end_mm] = actions.face_positions_mm;
                    (start_mm.is_finite() && end_mm.is_finite() && start_mm < end_mm)
                        .then_some(actions.axial_range_n)
                });
                d.rc_beam_ultimate_shear = r.rc_beam_ultimate_shear;
                d.q_long = q_long_by_elem.and_then(|m| m.get(&r.elem).copied());
                (r.elem, d)
            })
            .collect(),
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn pushover_empty_returns_none() {
        assert!(member_demand_from_pushover(&[], None).is_none());
    }

    #[test]
    fn pushover_maps_response_and_optional_ql() {
        use sepika_solver::nonlinear::pushover::RcColumnConfirmedActions;

        let resp = [PushoverMemberResponse {
            elem: ElemId(3),
            axial: 2000.0,
            m_strong: 3.0e6,
            m_weak: 1.0e6,
            shear_strong: 40_000.0,
            shear_weak: 5_000.0,
            rp: 0.01,
            horizontal_force: 0.0,
            wall_shear_signed: None,
            member_section_forces: None,
            rc_ultimate_shear: None,
            rc_beam_ultimate_shear: None,
            rc_column_actions: Some(RcColumnConfirmedActions {
                face_positions_mm: [100.0, 2_850.0],
                axial_range_n: [-5_000.0, 3_000.0],
                path_min_axial_n: Some(-10_000.0),
                path_max_axial_n: None,
                max_shear_n: [40_000.0, 5_000.0],
                max_moment_nmm: [3.0e6, 1.0e6],
                max_torsion_nmm: 0.0,
                path_directions: None,
                gravity_absent: false,
            }),
            rc_column_table_compression_n: None,
            rc_column_table_shear_n: None,
            rc_column_force_issue: None,
        }];
        let mut ql = HashMap::new();
        ql.insert(ElemId(3), 8_000.0);
        let demand = member_demand_from_pushover(&resp, Some(&ql)).unwrap();
        assert_eq!(demand.len(), 1);
        let (id, d) = &demand[0];
        assert_eq!(*id, ElemId(3));
        assert_eq!(d.q_long, Some(8_000.0));
        assert!((d.n_axial - 2000.0).abs() < 1e-12);
        assert_eq!(d.rp, Some(0.01));
        let invalid_rp = PushoverMemberResponse {
            rp: f64::NAN,
            ..resp[0]
        };
        assert!(member_demand_from_pushover(&[invalid_rp], None).is_none());
        assert_eq!(d.q_long, Some(8_000.0));
        assert_eq!(d.rc_column_axial_range_n, Some([-5_000.0, 3_000.0]));
        let mut invalid_span = resp[0];
        invalid_span
            .rc_column_actions
            .as_mut()
            .unwrap()
            .face_positions_mm = [2_850.0, 100.0];
        assert_eq!(
            member_demand_from_pushover(&[invalid_span], None).unwrap()[0]
                .1
                .rc_column_axial_range_n,
            None
        );
        for axial in [-2000.0, 0.0, 2000.0] {
            let signed = [PushoverMemberResponse { axial, ..resp[0] }];
            assert_eq!(
                member_demand_from_pushover(&signed, None).unwrap()[0]
                    .1
                    .n_axial,
                axial
            );
        }
    }

    #[test]
    fn line_demand_rejects_legacy_wall_zero_and_nonfinite_but_preserves_measured_zero() {
        let mut response = PushoverMemberResponse {
            elem: ElemId(0),
            m_strong: 0.0,
            m_weak: 0.0,
            shear_strong: 0.0,
            shear_weak: 0.0,
            axial: 0.0,
            rp: 0.0,
            horizontal_force: 0.0,
            wall_shear_signed: None,
            member_section_forces: None,
            rc_ultimate_shear: None,
            rc_beam_ultimate_shear: None,
            rc_column_actions: None,
            rc_column_table_compression_n: None,
            rc_column_table_shear_n: None,
            rc_column_force_issue: None,
        };
        let demand = member_demand_from_pushover(&[response], None).unwrap();
        assert_eq!(demand.len(), 1);
        assert_eq!(demand[0].1.n_axial, 0.0);
        response.wall_shear_signed = Some(0.0);
        assert!(member_demand_from_pushover(&[response], None).is_none());
        response.wall_shear_signed = None;
        response.m_strong = f64::NAN;
        assert!(member_demand_from_pushover(&[response], None).is_none());
    }
}
