use super::{
    ElemId, ElementData, HashMap, LoadCaseKind, LoadTerm, MemberDesignCheckOptions, MemberForces,
    MemberForcesAt, Model,
};
use sepika_core::model::{standard_seismic_case_axis, wall_is_seismic, StoryLevelKind};
use sepika_solver::statics::linear::wall_group_flags;

#[derive(Clone, Copy)]
pub(super) struct Minimum {
    ci: f64,
    projection: [f64; 2],
    sign: f64,
}

type Target = Result<Option<Minimum>, &'static str>;

pub(super) fn targets(
    model: &Model,
    options: &MemberDesignCheckOptions<'_>,
) -> HashMap<ElemId, Target> {
    let mut result = HashMap::new();
    if options.term != LoadTerm::Short || !model.elements.iter().any(|e| wall_is_seismic(e, model))
    {
        return result;
    }
    let mut cases = options
        .load
        .response_terms()
        .unwrap_or_default()
        .iter()
        .filter_map(|&(id, k)| {
            let case = model.load_case(id)?;
            (case.kind == LoadCaseKind::Seismic && k != 0.)
                .then_some((standard_seismic_case_axis(&case.name)?, k))
        });
    let Some((axis, k)) = cases.next() else {
        return result;
    };
    let groups = wall_group_flags(model, axis);
    let layers = model.layers();
    let multiple = cases.next().is_some();
    let gravity = options.gravity_load_terms.unwrap_or_default();
    let has = |kind| {
        gravity.iter().any(|&(id, f)| {
            f.is_finite() && f > 0. && model.load_case(id).is_some_and(|c| c.kind == kind)
        })
    };
    let support_known = has(LoadCaseKind::Dead)
        && has(LoadCaseKind::Live)
        && (!options.heavy_snow_zone || has(LoadCaseKind::Snow));
    for (index, e) in model
        .elements
        .iter()
        .enumerate()
        .filter(|(_, e)| super::is_rc_column_target(model, e))
    {
        let determine = || -> Target {
            if multiple {
                return Err("最低地震力の加力方向を一つに特定できません");
            }
            if groups
                .as_ref()
                .map_err(|_| "最低地震力の壁端柱を特定できません")?[index]
            {
                return Ok(None);
            }
            let [a, b] = nodes(model, e).ok_or("最低地震力の対象階を特定できません")?;
            let layer = layers
                .iter()
                .find(|l| {
                    model.on_diaphragm_level(l.bottom, a[2].min(b[2]))
                        && model.on_diaphragm_level(l.top, a[2].max(b[2]))
                })
                .ok_or("最低地震力の対象階を特定できません")?;
            if matches!(layer.level_kind, StoryLevelKind::Basement { .. }) {
                return Ok(None);
            }
            let share = options
                .rc_wall_shares
                .get(layer.index)
                .filter(|s| s.layer_name == layer.name && s.bottom_sl_mm == layer.bottom_sl_mm)
                .and_then(|s| s.result.as_ref().ok())
                .filter(|s| s.ratio.is_finite())
                .ok_or("最低地震力の判定に必要な標準地震時の壁負担割合が不明です")?;
            if share.ratio <= 0.5 {
                return Ok(None);
            }
            if !support_known {
                return Err("最低地震力の支持荷重（固定・積載、多雪区域の積雪）を確認できません");
            }
            let weight_n = layers[layer.index..]
                .iter()
                .map(|l| l.weight.filter(|w| w.is_finite() && *w >= 0.))
                .sum::<Option<f64>>()
                .ok_or("最低地震力の上部地震用重量が不明です")?;
            let ci = share.total_n.abs() / weight_n;
            if !ci.is_finite() || ci <= 0. {
                return Err("最低地震力の層せん断力係数を確定できません");
            }
            let [i, j] = model
                .primary_frame_axis_ends(e)
                .map_err(|_| "最低地震力の柱軸が不明です")?
                .unwrap_or([a, b]);
            let axes = sepika_core::geom::vec3::local_frame_axes(i, j, e.local_axis.ref_vector)?;
            if axes[0][0].abs().max(axes[0][1].abs()) > 1e-10 {
                return Err("傾斜柱の最低地震力は別途照査してください");
            }
            Ok(Some(Minimum {
                ci,
                projection: [axes[1][axis], axes[2][axis]],
                sign: k.signum() * axes[0][2].signum(),
            }))
        };
        result.insert(e.id, determine());
    }
    result
}

fn nodes(model: &Model, e: &ElementData) -> Option<[[f64; 3]; 2]> {
    Some([
        model.node(*e.nodes.first()?)?.coord,
        model.node(*e.nodes.get(1)?)?.coord,
    ])
}

pub(super) fn saved(forces: Option<&MemberForces>, pos: f64) -> Option<[Option<f64>; 6]> {
    let mut rows = forces?.at.iter().filter(|(p, _)| *p == pos);
    let (_, f) = rows.next()?;
    rows.next().is_none().then(|| f.map(Some))
}

impl Minimum {
    pub(super) fn additional(
        self,
        forces: &MemberForcesAt,
        gravity: Option<[Option<f64>; 6]>,
        length_mm: f64,
        proportional: bool,
    ) -> Result<Option<(MemberForcesAt, String)>, String> {
        let l = gravity.ok_or("最低地震力と組み合わせる同じ位置の長期断面力がありません")?;
        let nl = -l[0]
            .filter(|n| n.is_finite() && *n < 0.)
            .ok_or("最低地震力の支持荷重を正の長期圧縮軸力から確認できません")?;
        let minimum_n = 0.25 * self.ci * nl;
        let mut f = forces.components();
        let [y, z] = self.projection;
        let e = |i: usize| {
            f[i].zip(l[i])
                .map(|(s, g)| s - g)
                .filter(|n| n.is_finite())
                .ok_or("最低地震力に必要な地震時増分が不明です")
        };
        let q_n = y * e(1)? + z * e(2)?;
        if q_n.abs() >= minimum_n {
            return Ok(None);
        }
        let method = if proportional {
            if q_n == 0. {
                return Err("地震時せん断力がゼロのため最低地震力への同率割増はできません".into());
            }
            let factor = minimum_n / q_n.abs();
            let inc = [e(0)?, e(1)?, e(2)?, e(4)?, e(5)?];
            for (i, x) in [0, 1, 2, 4, 5].into_iter().zip(inc) {
                f[i] = Some(l[i].unwrap() + factor * x);
            }
            format!("地震時N・M・Qを{factor:.4}倍")
        } else {
            let q = minimum_n.copysign(if q_n == 0. { self.sign } else { q_n });
            let m = y * e(5)? - z * e(4)?;
            let dm = q * (forces.pos - 0.5) * length_mm - m;
            for (i, delta) in [
                (1, y * (q - q_n)),
                (2, z * (q - q_n)),
                (4, -z * dm),
                (5, y * dm),
            ] {
                f[i] = f[i].map(|v| v + delta);
            }
            "柱中央反曲点・地震時軸力維持".to_string()
        };
        let label = format!(
            "告示594号 最低地震力 Ci={:.5} 支持荷重 {:.3} kN、地震時Q {:.3} → {:.3} kN（{method}）",
            self.ci,
            nl / 1000.,
            q_n.abs() / 1000.,
            minimum_n / 1000.
        );
        Ok(Some((
            MemberForcesAt::from_components(forces.pos, f)?,
            label,
        )))
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn 最低せん断力は長期と直交方向を残し増分だけで中央反曲点をとる() {
        let target = Minimum {
            ci: 0.2,
            projection: [0., 1.],
            sign: 1.,
        };
        let f =
            MemberForcesAt::from_local(0.25, [-530000., 1200., -11000., 0., -12e6, 8e6]).unwrap();
        let g = Some([-500000., 1000., -1000., 0., 4e6, 3e6].map(Some));
        let check = |mode| {
            target
                .additional(&f, g, 4000., mode)
                .unwrap()
                .unwrap()
                .0
                .components()
                .map(Option::unwrap)
        };
        assert_eq!(check(false), [-530000., 1200., -26000., 0., -21e6, 8e6]);
        assert_eq!(check(true), [-575000., 1500., -26000., 0., -36e6, 15.5e6]);
        assert!(target.additional(&f, None, 4000., false).is_err());
    }
    #[test]
    fn 最低値以上では追加せず支持荷重が引張なら保留する() {
        let target = Minimum {
            ci: 0.2,
            projection: [1., 0.],
            sign: 1.,
        };
        let f = MemberForcesAt::from_local(0., [-500000., 25000., 0., 0., 0., 0.]).unwrap();
        let run = |n, q| target.additional(&f, Some([n, q, 0., 0., 0., 0.].map(Some)), 4000., true);
        assert!(run(-500000., 0.).unwrap().is_none());
        assert!(run(1000., 0.).is_err());
        assert!(run(-500000., 25000.).is_err());
    }
}
