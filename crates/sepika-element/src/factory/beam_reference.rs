//! RC梁の材端別基準と全荷重による可撓区間の断面力分布の照合。
use super::springs::{directional_areas, rc_reference_yield_moment};
use super::StrengthBasis;
use crate::frame::member_load::{quadratic_roots, FrameForceProfile, LoadedFrameSection};
use sepika_core::adjacency::NodeAdjacency;
use sepika_core::diagnostic::Diagnostic;
use sepika_core::face_distance::{rc_girder_faces_mm, rc_girder_rebar_boundaries_mm};
use sepika_core::ids::ElemId;
use sepika_core::model::{ElementData, MemberPosition, Model};
use std::collections::BTreeMap;

/// 増分解析で材端別の曲げ骨格を使う梁に限る。
pub fn applies(model: &Model, elem: &ElementData) -> bool {
    directional_areas(elem, model).is_some()
        && !crate::frame::beam::is_elastic_wall_girder(model, elem)
        && super::resolves_to_concentrated_spring(elem, model)
}

/// i端・中央・j端の順、各断面は下端・上端引張の順。
pub struct Reference {
    boundaries_mm: Option<[f64; 2]>,
    limits_nmm: [[Option<f64>; 2]; 3],
}

/// 可撓区間の全荷重時の応答。軸力は引張正、反曲点は可撓i端から測る。
#[derive(Clone, Copy, Debug, serde::Serialize, serde::Deserialize)]
pub struct Step {
    pub axial_range_n: [f64; 2],
    pub half_span_mm: f64,
    pub spans_mm: [Option<f64>; 2],
    pub crossings: usize,
    pub indeterminate_crossing: bool,
    pub first_crossing_mm: Option<f64>,
    pub last_crossing_mm: Option<f64>,
    pub interior_yield: Option<bool>,
}

impl Reference {
    pub fn prepare(model: &Model, elem: &ElementData, adjacency: &NodeAdjacency) -> Self {
        let boundaries_mm =
            rc_girder_faces_mm(model, elem, adjacency).map(rc_girder_rebar_boundaries_mm);
        let areas = directional_areas(elem, model).unwrap_or_default();
        let limits_nmm =
            [MemberPosition::I, MemberPosition::Center, MemberPosition::J].map(|pos| {
                let member = model.member_at_position(elem, pos);
                [false, true].map(|top| {
                    // 材端の定着筋量から材途中の定着長や連続性は確定しない。
                    if top && model.slab_attachment(elem.id).is_some() && areas != [Some(0); 2] {
                        return None;
                    }
                    rc_reference_yield_moment(
                        &member,
                        model,
                        StrengthBasis::MaterialStrength,
                        top,
                        0.,
                    )
                    .ok()
                    .filter(|v| v.is_finite() && *v > 0.)
                })
            });
        Self {
            boundaries_mm,
            limits_nmm,
        }
    }

    pub fn check(&self, section: &LoadedFrameSection) -> Option<Step> {
        self.evaluate(&section.strong_bending_profile()?)
    }

    fn evaluate(&self, profile: &FrameForceProfile) -> Option<Step> {
        let intervals = &profile.intervals;
        let left = intervals.first()?.range_mm[0];
        let right = intervals.last()?.range_mm[1];
        let mut result = Step {
            axial_range_n: [f64::INFINITY, f64::NEG_INFINITY],
            half_span_mm: (right - left) / 2.,
            spans_mm: [None; 2],
            crossings: 0,
            indeterminate_crossing: false,
            first_crossing_mm: None,
            last_crossing_mm: None,
            interior_yield: Some(false),
        };
        let mut last_sign = None;
        let mut previous = None::<f64>;
        for interval in intervals {
            let [a, b] = interval.range_mm;
            let width = b - a;
            let [[n, l, h], [q, s, t], _] = interval.coefficients_n;
            let m = interval.start_moment_nmm?[0];
            let moment = |u: f64| m + width * u * (q + u * (s / 2. + u * t / 3.));
            let span = |m: f64, q: f64| Some((m / q).abs()).filter(|v| v.is_finite());
            if a == left {
                result.spans_mm[0] = span(m, q);
            }
            if b == right {
                result.spans_mm[1] = span(moment(1.), q + s + t);
            }
            let scale = q.abs().max(s.abs()).max(t.abs());
            if let Some(prev) = previous {
                let tol = 64. * f64::EPSILON * prev.abs().max(m.abs()).max(width * scale);
                if (prev - m).abs() > tol {
                    result.indeterminate_crossing = true;
                    last_sign = None;
                }
            }
            previous = Some(moment(1.));
            for u in [0., 1., -0.5 * l / h]
                .into_iter()
                .filter(|v| (0.0..=1.0).contains(v))
            {
                let value = n + u * (l + h * u);
                if !value.is_finite() {
                    return None;
                }
                result.axial_range_n[0] = result.axial_range_n[0].min(value);
                result.axial_range_n[1] = result.axial_range_n[1].max(value);
            }

            // Qy の零点で分けると Mz は各区間で単調。配筋切替位置では両側の耐力を使う。
            let mut points = vec![0., 1.];
            if scale > 0. {
                let scaled = [t, s, q].map(|v| v / scale);
                if [t, s, q]
                    .into_iter()
                    .zip(scaled)
                    .any(|(v, r)| v != 0. && r == 0.)
                {
                    return None;
                }
                points.extend(
                    quadratic_roots(scaled[0], scaled[1], scaled[2])
                        .into_iter()
                        .flatten()
                        .filter(|&v| v > 0. && v < 1.),
                );
            } else if m == 0. {
                // 曲げゼロの区間では反曲点を一意に定められない。
                result.indeterminate_crossing = true;
                last_sign = None;
            }
            if let Some(bounds) = self.boundaries_mm {
                points.extend(
                    bounds
                        .into_iter()
                        .filter(|&x| a < x && x < b)
                        .map(|x| (x - a) / width),
                );
            }
            points.sort_by(f64::total_cmp);
            points.dedup();
            for pair in points.windows(2) {
                let (lo, hi) = (pair[0], pair[1]);
                let (ml, mr) = (moment(lo), moment(hi));
                if !ml.is_finite() || !mr.is_finite() {
                    return None;
                }
                let mid = a + width * lo.midpoint(hi);
                let limit = |top: usize| {
                    if let Some(bounds) = self.boundaries_mm {
                        self.limits_nmm[bounds.partition_point(|&x| x < mid)][top]
                    } else {
                        let value = self.limits_nmm[1][top];
                        self.limits_nmm
                            .iter()
                            .all(|v| v[top] == value)
                            .then_some(value)
                            .flatten()
                    }
                };
                for (u, value) in [(lo, ml), (hi, mr)] {
                    if value == 0. || result.interior_yield == Some(true) {
                        continue;
                    }
                    let Some(my) = limit(usize::from(value < 0.)) else {
                        result.interior_yield = None;
                        continue;
                    };
                    let end = (a == left && u == 0.) || (b == right && u == 1.);
                    if value.abs() > my || value.abs() == my && (!end || scale == 0.) {
                        result.interior_yield = Some(true);
                    }
                }
                if mr != 0. {
                    let negative = mr < 0.;
                    let prior = if ml == 0. { last_sign } else { Some(ml < 0.) };
                    if prior.is_some_and(|v| v != negative) {
                        let (mut l, mut r) = (lo, hi);
                        if ml != 0. {
                            for _ in 0..60 {
                                let u = l.midpoint(r);
                                let v = moment(u);
                                if v == 0. {
                                    l = u;
                                    break;
                                }
                                if (v < 0.) == negative {
                                    r = u;
                                } else {
                                    l = u;
                                }
                            }
                        }
                        let x = (a - left) + width * l;
                        result.crossings += 1;
                        result.first_crossing_mm.get_or_insert(x);
                        result.last_crossing_mm = Some(x);
                    }
                    last_sign = Some(negative);
                } else if ml != 0. {
                    last_sign = Some(ml < 0.);
                }
            }
        }
        Some(result)
    }
}

/// 同一部材の確定順（0始まり）。記録が欠けている場合も未確認として通知する。
pub fn diagnostic(
    id: ElemId,
    steps: impl Iterator<Item = Option<Step>>,
    count: usize,
) -> Option<(Diagnostic, Vec<u32>)> {
    let warning = |message: String| {
        Diagnostic::warning("D03006", message)
            .member(id)
            .at("増分解析")
    };
    let mut reasons = BTreeMap::<&str, Vec<u32>>::new();
    let mut affected = Vec::new();
    let mut recorded = 0;
    for (i, step) in steps.enumerate() {
        recorded += 1;
        let mut note = |reason| {
            reasons.entry(reason).or_default().push(i as u32);
            if affected.last() != Some(&(i as u32)) {
                affected.push(i as u32);
            }
        };
        let Some(s) = step else {
            note("断面力分布または反曲点を判定不能");
            continue;
        };
        let half = |x: f64| (x - s.half_span_mm).abs() <= 64. * f64::EPSILON * s.half_span_mm;
        if s.axial_range_n[0] < 0. {
            note("圧縮軸力");
        }
        if s.axial_range_n[1] > 0. {
            note("引張軸力");
        }
        for (end, span) in s.spans_mm.into_iter().enumerate() {
            match span {
                None => note(["i端M/Qを判定不能", "j端M/Qを判定不能"][end]),
                Some(v) if !half(v) => note(
                    [
                        "i端の|M/Q|が半スパンと不一致",
                        "j端の|M/Q|が半スパンと不一致",
                    ][end],
                ),
                _ => {}
            }
        }
        if s.indeterminate_crossing {
            note("反曲点を判定不能");
        } else {
            match s.crossings {
                0 => note("反曲点なし"),
                1 if !s.first_crossing_mm.is_some_and(half) => note("反曲点が中央以外"),
                1 => {}
                _ => note("反曲点が複数"),
            }
        }
        match s.interior_yield {
            Some(true) => note("材途中で曲げ降伏耐力に到達"),
            None => note("材途中の曲げ降伏を判定不能"),
            _ => {}
        }
    }
    if count == 0 || count != recorded {
        return Some((
            warning("確定ステップの照査記録が不足しています。".into()),
            Vec::new(),
        ));
    }
    if reasons.is_empty() {
        return None;
    }
    let details = reasons
        .into_iter()
        .map(|(r, indices)| format!("{r}（{}）", sepika_core::diagnostic::step_list(&indices)))
        .collect::<Vec<_>>()
        .join("、");
    Some((warning(format!("全荷重時の照査。括弧内は確定ステップ。{details}。無軸力・半スパンの曲げ骨格では変形や局所応力を過小評価するおそれがあります。")),affected))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::frame::member_load::FrameDeadLoadMap;
    use crate::transform::LocalFrame;
    use sepika_core::model::{MemberLoad, MemberLoadKind};

    fn response(loads: &[MemberLoad], axial: f64, q: f64, m: f64) -> LoadedFrameSection {
        let frame = LocalFrame {
            rot: [[1., 0., 0.], [0., 1., 0.], [0., 0., 1.]],
        };
        let map = FrameDeadLoadMap::new(loads, &frame, 6000., 0., 0.).unwrap();
        let mut forces = [0.; 12];
        forces[0] = -axial;
        forces[1] = q;
        forces[5] = -m;
        LoadedFrameSection::new(map, forces)
    }

    fn beam() -> Reference {
        Reference {
            boundaries_mm: Some([1500., 4500.]),
            limits_nmm: [[Some(80e6); 2], [Some(25e6), Some(80e6)], [Some(80e6); 2]],
        }
    }

    #[test]
    fn 無軸力逆対称曲げは中央反曲で警告なし() {
        let section = response(&[], 0., 20000., -60e6);
        let mut r = beam();
        assert_eq!(r.check(&section).unwrap().interior_yield, Some(true));
        r.limits_nmm[1][0] = Some(40e6);
        let check = r.check(&section).unwrap();
        assert_eq!(check.spans_mm, [Some(3000.); 2]);
        assert_eq!(check.first_crossing_mm, Some(3000.));
        assert_eq!(check.interior_yield, Some(false));
        assert!(diagnostic(ElemId(1), [Some(check)].into_iter(), 1).is_none());
    }
    #[test]
    fn 固定端等分布荷重の反曲点は二つで材端より中央が先に降伏する() {
        let load = MemberLoad::manual(
            ElemId(1),
            [0., -1., 0.],
            MemberLoadKind::Distributed {
                a: 0.,
                b: 6000.,
                w1: 20.,
                w2: 20.,
            },
        );
        let check = beam().check(&response(&[load], 0., 60000., -60e6)).unwrap();
        assert_eq!(check.spans_mm, [Some(1000.); 2]);
        assert_eq!(check.crossings, 2);
        assert!((check.first_crossing_mm.unwrap() - 1267.949192).abs() < 1e-6);
        assert!((check.last_crossing_mm.unwrap() - 4732.050808).abs() < 1e-6);
        assert_eq!(check.interior_yield, Some(true));
    }
    #[test]
    fn 集中荷重の左右で圧縮と引張を区別し不連続なステップを集約する() {
        let load = MemberLoad::manual(
            ElemId(1),
            [1., 0., 0.],
            MemberLoadKind::Point { a: 3000., p: 12. },
        );
        let check = beam().check(&response(&[load], 5., 0., -10e6)).unwrap();
        assert_eq!(check.axial_range_n, [-7., 5.]);
        assert_eq!(check.spans_mm, [None, None]);
        let (msg, steps) = diagnostic(
            ElemId(1),
            [Some(check), Some(check), None, Some(check)].into_iter(),
            4,
        )
        .unwrap();
        assert_eq!(steps, [0, 1, 2, 3]);
        for expected in [
            "引張軸力（0～1、3）",
            "圧縮軸力（0～1、3）",
            "i端M/Qを判定不能",
            "反曲点なし",
            "判定不能（2）",
        ] {
            assert!(msg.contains(expected), "{msg}");
        }
    }
    #[test]
    fn 配筋切替の片側だけの降伏と切替位置の未確認を区別する() {
        let section = response(&[], 0., 10000., 0.);
        let mut r = beam();
        assert_eq!(r.check(&section).unwrap().interior_yield, Some(true));
        r.boundaries_mm = None;
        assert_eq!(r.check(&section).unwrap().interior_yield, None);
        assert!(diagnostic(ElemId(1), std::iter::empty(), 1).is_some());
    }
    #[test]
    fn 曲げゼロ区間でも引張軸力を残す() {
        let check = beam().check(&response(&[], 1., 0., 0.)).unwrap();
        assert_eq!(check.axial_range_n, [1., 1.]);
        assert!(check.indeterminate_crossing);
    }
}
