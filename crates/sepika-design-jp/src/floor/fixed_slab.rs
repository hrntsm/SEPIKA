use super::{SlabBarCheck, SLAB_DEFAULT_COVER};
use sepika_core::model::{FixedSlabReinforcement, SlabSpanBasis};

/// 等分布荷重を受ける周辺固定の矩形床。位置の順序は入力配筋と同じ。
#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct FixedSlabCheck {
    #[serde(default = "SlabSpanBasis::before_span_selection")]
    pub span_basis: SlabSpanBasis,
    /// 採用したX、Y方向のスパン \[mm\]。
    #[serde(alias = "clear_spans_mm")]
    pub spans_mm: [f64; 2],
    pub checks: [SlabBarCheck; 6],
}

fn short_axis([x_mm, y_mm]: [f64; 2]) -> usize {
    usize::from(x_mm > y_mm)
}

impl FixedSlabCheck {
    /// 採用スパンで決めた短手方向。床のXが0、Yが1、正方形はX。
    pub fn short_axis(&self) -> usize {
        short_axis(self.spans_mm)
    }

    pub fn short_axis_label(&self) -> &'static str {
        ["X", "Y"][self.short_axis()]
    }

    pub(super) fn calculate(
        spans_mm: [f64; 2],
        thickness_mm: f64,
        w_n_per_mm2: f64,
        layout: FixedSlabReinforcement,
    ) -> Result<Self, String> {
        if !w_n_per_mm2.is_finite()
            || w_n_per_mm2 < 0.
            || spans_mm.iter().any(|v| !v.is_finite() || *v <= 0.)
        {
            return Err("正のスパンと非負の等分布荷重が必要です".into());
        }
        let short = short_axis(spans_mm);
        let lx_mm = spans_mm[short];
        let ly_mm = spans_mm[1 - short];
        let w_lx2 = w_n_per_mm2 * lx_mm * lx_mm;
        let wx_lx2 = w_lx2 / (1. + (lx_mm / ly_mm).powi(4));
        let diameter_mm = layout.bars.map(|b| {
            b.pattern
                .pair()
                .map(|size| size.standard_layout_mm().0)
                .into_iter()
                .fold(0., f64::max)
        });
        // 長手の端部筋は短手の両端と交差するため、有効せいが小さくなる側で照合する。
        let top_outer_mm = diameter_mm[3 * short].max(diameter_mm[3 * short + 2]);
        let bottom_outer_mm = diameter_mm[3 * (1 - short) + 1];
        let distance_mm: [f64; 6] = std::array::from_fn(|i| {
            let center = i % 3 == 1;
            let is_short = i / 3 == short;
            let mut distance = SLAB_DEFAULT_COVER;
            if center == is_short {
                let outer = if center {
                    bottom_outer_mm
                } else {
                    top_outer_mm
                };
                distance += (outer + diameter_mm[i]) / 2.;
            }
            distance
        });
        let inner_face_mm = |i: usize| distance_mm[i] + diameter_mm[i] / 2.;
        let long_start = 3 * (1 - short);
        let layers_mm = inner_face_mm(long_start).max(inner_face_mm(long_start + 2))
            + inner_face_mm(3 * short + 1);
        if !thickness_mm.is_finite() || thickness_mm <= layers_mm {
            return Err("板厚内に上下の配筋を離して配置できません".into());
        }
        let position = |i: usize| {
            let moment = match (i / 3 == short, i % 3 == 1) {
                (true, false) => -wx_lx2 / 12.,
                (true, true) => wx_lx2 / 18.,
                (false, false) => -w_lx2 / 24.,
                (false, true) => w_lx2 / 36.,
            };
            SlabBarCheck::check(moment, thickness_mm - distance_mm[i], layout.bars[i])
                .ok_or("必要鉄筋量を算定できません")
        };
        Ok(Self {
            span_basis: layout.span_basis,
            spans_mm,
            checks: [
                position(0)?,
                position(1)?,
                position(2)?,
                position(3)?,
                position(4)?,
                position(5)?,
            ],
        })
    }

    /// 最大検定比の位置（同率は入力順の先頭）と照合結果。
    pub fn governing(&self) -> (usize, &SlabBarCheck) {
        self.checks
            .iter()
            .enumerate()
            .rev()
            .max_by(|a, b| a.1.ratio.total_cmp(&b.1.ratio))
            .unwrap()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use sepika_core::model::SlabBars;

    fn layout() -> FixedSlabReinforcement {
        FixedSlabReinforcement {
            span_basis: SlabSpanBasis::Clear,
            bars: [SlabBars::choices().nth(2).unwrap(); 6],
        }
    }

    #[test]
    fn 長手は全荷重と短辺内法で算定し短手の上下関係を維持する() {
        for (spans, x, y) in [([3000., 6000.], 0, 3), ([6000., 3000.], 3, 0)] {
            let r = FixedSlabCheck::calculate(spans, 150., 0.005, layout()).unwrap();
            assert_eq!(r.short_axis(), x / 3);
            let c = r.checks;
            assert!((c[x].moment_nmm_per_mm + 3529.411765).abs() < 1e-6);
            assert!((c[x + 1].moment_nmm_per_mm - 2352.941176).abs() < 1e-6);
            assert_eq!(c[x].depth_mm, 120.);
            assert_eq!(c[x + 1].depth_mm, 109.);
            assert_eq!(c[y].moment_nmm_per_mm, -1875.);
            assert_eq!(c[y + 1].moment_nmm_per_mm, 1250.);
            assert_eq!(c[y].depth_mm, 109.);
            assert_eq!(c[y + 1].depth_mm, 120.);
            assert_eq!(c[x], c[x + 2]);
            assert_eq!(c[y], c[y + 2]);
            assert_eq!(r.governing().0, x);
        }
    }

    #[test]
    fn 正方形は上端の外側がxで交互は大径とし端部別に判定する() {
        let mut l = layout();
        l.bars[0] = SlabBars::choices().nth(9).unwrap();
        l.bars[1] = SlabBars::choices().nth(3).unwrap();
        let r = FixedSlabCheck::calculate([6000.; 2], 150., 0.005, l).unwrap();
        assert_eq!(
            r.checks.map(|c| c.depth_mm),
            [120., 107., 120., 105., 120., 105.]
        );
        assert_eq!(
            r.checks.map(|c| c.ok),
            [true, true, false, false, true, false]
        );
        assert_eq!(r.short_axis_label(), "X");
        assert_eq!(r.governing().0, 3);
        assert_eq!(r.checks[3].moment_nmm_per_mm, -7500.);
    }

    #[test]
    fn 重なる配筋と適用外荷重は未検定() {
        for (t, w) in [
            (93., 0.005),
            (150., -0.01),
            (150., f64::NAN),
            (150., f64::MAX),
        ] {
            assert!(FixedSlabCheck::calculate([3000.; 2], t, w, layout()).is_err());
        }
    }
}
