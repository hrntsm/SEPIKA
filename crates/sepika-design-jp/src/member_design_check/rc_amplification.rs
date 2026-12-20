use crate::RcShearAmplification;
use sepika_core::ids::{LoadCaseId, NodeId};
use sepika_core::model::{standard_seismic_case_axis, LoadCaseKind, Model};
use std::collections::HashMap;

#[derive(Default)]
pub(super) struct Factors {
    pub base: f64,
    columns: HashMap<[NodeId; 2], Result<f64, &'static str>>,
}

impl Factors {
    pub fn resolve(
        model: &Model,
        terms: Option<&[(LoadCaseId, f64)]>,
        settings: [RcShearAmplification; 2],
    ) -> Result<Self, &'static str> {
        if settings[0] == settings[1] && !settings[0].route_two {
            return Ok(Self {
                base: settings[0].confirmed()?,
                ..Default::default()
            });
        }
        let mut axes = [0.; 2];
        let unknown = "RC柱・梁の割増に必要な地震方向をEXまたはEYの一方向に確定できません";
        for &(id, k) in terms.ok_or(unknown)? {
            if !k.is_finite() {
                return Err(unknown);
            }
            if k == 0. {
                continue;
            }
            let case = model.load_case(id).ok_or(unknown)?;
            if case.kind == LoadCaseKind::Seismic {
                axes[standard_seismic_case_axis(&case.name).ok_or(unknown)?] += k;
            }
        }
        let axis = match axes.map(|k| k != 0.) {
            [true, false] => 0,
            [false, true] => 1,
            _ => return Err(unknown),
        };
        let base = settings[axis].confirmed()?;
        let mut result = Self {
            base,
            ..Default::default()
        };
        if !settings[axis].route_two {
            return Ok(result);
        }
        for (nodes, dir, opening_mm) in
            sepika_element::wall::misc_wall::attached_opening_columns(model)
        {
            if dir[axis].abs() < 1e-9 {
                continue;
            }
            let n = result.columns.entry(nodes).or_insert(Ok(base));
            let height_mm = model
                .stories
                .windows(2)
                .find(|w| w[0].node_ids.contains(&nodes[0]) && w[1].node_ids.contains(&nodes[1]))
                .and_then(|w| w[1].heights_from_mm(&w[0])[0]);
            if dir[1 - axis].abs() > 1e-9 {
                *n = Err("斜めの雑壁が取り付く柱のせん断力割増は未算定です");
                continue;
            }
            *n = n.and_then(|current| {
                with_opening(
                    current,
                    height_mm,
                    opening_mm.ok_or("腰壁・垂れ壁の開口位置と高さを確認できません")?,
                )
            });
        }
        Ok(result)
    }

    pub fn for_column(&self, nodes: &[NodeId]) -> Result<f64, &'static str> {
        let [a, b] = nodes else {
            return Err("柱両端の節点を確認できません");
        };
        self.columns
            .get(&[*a, *b])
            .or_else(|| self.columns.get(&[*b, *a]))
            .copied()
            .unwrap_or(Ok(self.base))
    }
}

fn with_opening(
    current: f64,
    height_mm: Option<f64>,
    opening_mm: f64,
) -> Result<f64, &'static str> {
    let issue = "腰壁・垂れ壁付き柱の階高または開口部高さを確認できません";
    let h = height_mm
        .filter(|h| h.is_finite() && *h > 0.)
        .ok_or(issue)?;
    let ratio = h / opening_mm;
    if !ratio.is_finite() || ratio <= 0. {
        return Err(issue);
    }
    Ok(current.max(ratio))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn 正負同じ方向の下限を使い混合と下限未満は保留する() {
        let m = Model {
            load_cases: sepika_core::model::default_load_cases(),
            ..Default::default()
        };
        let case = |name: &str| m.load_cases.iter().find(|c| c.name == name).unwrap().id;
        let (x, y) = (case("EX"), case("EY"));
        let settings = [
            RcShearAmplification::default(),
            RcShearAmplification {
                route_two: true,
                factor: None,
            },
        ];
        for (id, n) in [(x, 1.5), (y, 2.)] {
            let factors = Factors::resolve(&m, Some(&[(id, -1.)]), settings).unwrap();
            assert_eq!(factors.base, n);
        }
        assert!(Factors::resolve(&m, Some(&[(x, 1.), (y, 1.)]), settings).is_err());
        for mut setting in settings {
            setting.factor = Some(setting.minimum() - 0.01);
            assert!(setting.confirmed().is_err());
        }
    }

    #[test]
    fn 追加割増は小さい開口で決まり高さ不明なら保留する() {
        let n = with_opening(2., Some(3800.), 1200.).unwrap();
        assert_eq!(with_opening(n, Some(3800.), 1500.), Ok(19. / 6.));
        assert_eq!(with_opening(2.4, Some(3800.), 2000.), Ok(2.4));
        assert!(with_opening(2., None, 1200.).is_err());
        assert!(with_opening(2., Some(3800.), 0.).is_err());
    }
}
