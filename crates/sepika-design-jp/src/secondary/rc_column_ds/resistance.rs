use super::super::rc_column_shape::ColumnWing;
use super::*;

pub(super) fn column_resistance(
    shape: &SectionShape,
    g: &Geometry,
    input: RcColumnDsInput<'_>,
    actions: RcColumnDsShearActions<'_>,
    fy: f64,
) -> Result<(ShearResistance, f64), &'static str> {
    let conditions = input.shear_conditions;
    let comparison = !matches!(conditions.basis, ColumnShearBasis::Evaluation);
    let primary = match conditions.basis {
        ColumnShearBasis::PrimaryYield {
            faces,
            main_strength_mpa,
        } => {
            if !positive(main_strength_mpa)
                || faces.iter().any(|f| {
                    ![
                        f.gravity_axial_n,
                        f.seismic_axial_n,
                        f.shear_n,
                        f.moment_nmm,
                    ]
                    .into_iter()
                    .all(f64::is_finite)
                })
            {
                return Err("一次応力または柱主筋の材料強度が不明です");
            }
            Some((faces, main_strength_mpa))
        }
        _ => None,
    };
    let (m, q) = if let Some(([a, b], _)) = primary {
        (
            a.moment_nmm.abs().max(b.moment_nmm.abs()),
            a.shear_n.abs().max(b.shear_n.abs()),
        )
    } else {
        (actions.max_moment_nmm, actions.max_shear_n)
    };
    if q == 0. && m == 0. {
        return Err("曲げモーメントとせん断力がともにゼロのためせん断スパン比を定められません");
    }
    let span_mm = m / q;
    let raw_ratio = span_mm / g.effective_depth_mm;
    let fc = input.fc_mpa;
    let mut resistance = ShearResistance {
        zero_axial_n: 0.,
        axial_coefficient: 0.1 * g.bj_mm2() / g.area_mm2,
        axial_reference_n: g.area_mm2 * fc,
        circular: g.circular,
        yield_axial_n: None,
        yield_tension: false,
        wing_zero_n: None,
    };
    let ratio = match input.shear_section {
        ColumnShearSection::Unknown => return Err("柱と袖壁の接合または断面が未確定です"),
        ColumnShearSection::Body if g.circular => {
            if comparison || !within_closed_range(raw_ratio, 1.85, 2.45) {
                return Err("円形RC柱のせん断スパン比が自動照査範囲の1.85〜2.45を外れています");
            }
            resistance.zero_axial_n = circular_arakawa_min(g, fc, fy, raw_ratio)?;
            raw_ratio
        }
        ColumnShearSection::Body => {
            let lambda = arakawa_mean_span_ratio(raw_ratio);
            resistance.zero_axial_n = rc_qsu_arakawa_mean(
                &RcCapacityInput {
                    b: g.width_mm,
                    d: g.depth_mm,
                    at: g.shear_tension_area_mm2,
                    d_eff: g.effective_depth_mm,
                    sigma_y: 0.,
                    fc,
                    pw: g.hoop_ratio,
                    sigma_wy: fy,
                    clear_span: 0.,
                    sigma_0: 0.,
                },
                lambda,
            );
            if let Some((faces, strength)) = primary {
                let SectionShape::RcColumnRect { b, d, rebar } = shape else {
                    return Err("矩形柱の断面を確認できません");
                };
                let points = rebar
                    .bar_positions(*b, *d)
                    .map_err(|_| "柱主筋の位置を確認できません")?;
                let distance = points
                    .iter()
                    .map(|p| {
                        if input.strong_axis {
                            p.y.abs()
                        } else {
                            p.x.abs()
                        }
                    })
                    .sum::<f64>();
                let g1 = 2. * distance / (points.len() as f64 * g.depth_mm);
                let steel_n = points.len() as f64 * rebar.main_dia.area_mm2() * strength;
                let concrete_n = resistance.axial_reference_n;
                let nb = 0.22 * (1. + g1) * concrete_n;
                let nmax = concrete_n + steel_n;
                let moment = |n: f64| {
                    let base = 0.5 * steel_n * g1;
                    g.depth_mm
                        * if n < 0. {
                            base + 0.5 * n * g1
                        } else if n <= nb {
                            base + 0.5 * n * (1. - n / concrete_n)
                        } else {
                            (base + 0.024 * (1. + g1) * (3.6 - g1) * concrete_n) * (nmax - n)
                                / (nmax - nb)
                        }
                };
                let ns = yield_forces(faces, moment)?;
                resistance.zero_axial_n += resistance.axial_coefficient * ns[0].min(ns[1]);
                resistance.axial_coefficient = 0.;
                resistance.yield_tension = ns.iter().any(|&n| n < 0.);
                resistance.yield_axial_n = Some(ns);
            }
            lambda
        }
        ColumnShearSection::WithWings {
            wings, gross_mm2, ..
        } => {
            if g.circular {
                return Err("円形柱の袖壁は別途照査が必要です");
            }
            let wall_steel_mm = wing_steel_width(g, wings, conditions.slit_wing_anchorage)?;
            let be = gross_mm2 / (g.depth_mm + wings[0].length_mm + wings[1].length_mm);
            let pwe = ((g.hoop_ratio * g.width_mm + wall_steel_mm) / be).min(0.012);
            let (coefficient, area) = if comparison {
                (0.068, g.width_mm * g.effective_depth_mm)
            } else {
                (0.053, g.area_mm2)
            };
            let pt = 100. * g.shear_tension_area_mm2 / area;
            let mut results = [(0., 0., None); 2];
            for (out, w) in results.iter_mut().zip(wings) {
                let de = g.effective_depth_mm + w.length_mm;
                let lambda = (span_mm / de).clamp(0.5, 2.);
                let mut value = (coefficient * pt.powf(0.23) * (fc + 18.) / (lambda + 0.12)
                    + 0.85 * (pwe * fy).sqrt())
                    * be
                    * (7. / 8.)
                    * de;
                let mut yield_n = None;
                if let Some((faces, strength)) = primary {
                    let beta = w.length_mm / g.depth_mm;
                    let steel_n = g.shear_tension_area_mm2 * strength;
                    // N=0でも連続になるようNの分母を消す。
                    let moment = |n: f64| {
                        g.depth_mm
                            * ((0.9 + beta) * steel_n
                                + 0.5
                                    * (n * (1. + 2. * beta)
                                        - (n + steel_n).powi(2) / (be * g.depth_mm * fc)))
                    };
                    let ns = yield_forces(faces, moment)?;
                    value += 0.1 * ns[0].min(ns[1]);
                    resistance.yield_tension |= ns.iter().any(|&n| n < 0.);
                    yield_n = Some(ns);
                }
                if !positive(value) {
                    return Err("袖壁付き柱の耐力を正値として求められません");
                }
                *out = (value, lambda, yield_n)
            }
            let (zero, lambda, ns) = results[usize::from(results[1].0 < results[0].0)];
            resistance.zero_axial_n = zero;
            resistance.wing_zero_n = Some(results.map(|r| r.0));
            resistance.axial_coefficient = if primary.is_some() { 0. } else { 0.1 };
            resistance.yield_axial_n = ns;
            lambda
        }
    };
    if !positive(resistance.zero_axial_n)
        || !positive(resistance.axial_reference_n)
        || !nonnegative(resistance.axial_coefficient)
    {
        return Err("せん断耐力を有限な正値として求められません");
    }
    Ok((resistance, ratio))
}

fn wing_steel_width(
    g: &Geometry,
    wings: [ColumnWing; 2],
    confirmed: bool,
) -> Result<f64, &'static str> {
    let mut steel_mm = f64::INFINITY;
    for w in wings {
        if w.length_mm == 0. {
            continue;
        }
        let [Some(pv), Some(ph)] = w.ratios else {
            return Err("袖壁の縦横筋が未確認です");
        };
        if !positive(w.length_mm)
            || w.length_mm > 2. * g.depth_mm
            || !positive(w.thickness_mm)
            || w.thickness_mm < 150.
            || w.thickness_mm < 0.25 * g.width_mm
            || ![pv, ph].iter().all(|&p| p.is_finite() && p >= 0.0025)
        {
            return Err("袖壁の長さ・厚さ・縦横筋比が付1.3-42の適用範囲外です");
        }
        if w.beam_slit && !confirmed {
            return Err("梁際スリットのある袖壁の定着・一体性と偏心の影響が未確認です");
        }
        steel_mm = steel_mm.min(ph * w.thickness_mm);
    }
    if !positive(steel_mm) {
        return Err("袖壁の横筋量を確認できません");
    }
    Ok(steel_mm)
}

fn yield_forces(
    faces: [PrimaryColumnFace; 2],
    moment: impl Fn(f64) -> f64,
) -> Result<[f64; 2], &'static str> {
    let mut ns = [0.; 2];
    for (n, face) in ns.iter_mut().zip(faces) {
        let axial = |t: f64| face.gravity_axial_n + t * face.seismic_axial_n;
        let residual = |t: f64| moment(axial(t)) - t * face.moment_nmm.abs();
        if !positive(residual(0.)) {
            return Err("長期軸力が柱の曲げ耐力線の内側にありません");
        }
        if face.seismic_axial_n == 0. {
            *n = face.gravity_axial_n;
            continue;
        }
        let mut hi = 1.;
        while residual(hi) > 0. && hi < 1e12 {
            hi *= 2.;
        }
        if !residual(hi).is_finite() || residual(hi) > 0. {
            return Err("一次応力と柱の曲げ耐力線の交点を確認できません");
        }
        let mut lo = 0.;
        for _ in 0..64 {
            let mid = (lo + hi) * 0.5;
            if residual(mid) > 0. {
                lo = mid
            } else {
                hi = mid
            }
        }
        *n = axial(hi);
    }
    Ok(ns)
}
