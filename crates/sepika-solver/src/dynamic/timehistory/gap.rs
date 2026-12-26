//! 反復上限後に最後の補正区間だけを調べる。試行点は解として採用しない。

use crate::common::newton::l2_norm;

pub(crate) const GAP_MESSAGE: &str = "降伏などの剛性切替境界で減衰力が不連続になり、最後の補正方向の残差がゼロを飛び越えています。この境界で釣合い解が得られません。時間刻みと減衰条件を確認してください。";

struct Sample {
    fraction: f64,
    residual: f64,
    damping: f64,
}

pub(crate) struct GapCheck {
    start: Vec<f64>,
    du: Vec<f64>,
    norm: f64,
    tolerance: f64,
    left: Sample,
    right: Option<Sample>,
    fraction: f64,
}

impl GapCheck {
    pub(crate) fn new(
        start: &[f64],
        du: &[f64],
        residual: &[f64],
        damping: &[f64],
        tolerance: f64,
    ) -> Option<Self> {
        let norm = l2_norm(du);
        if !(norm > 0. && norm.is_finite() && tolerance > 0. && tolerance.is_finite()) {
            return None;
        }
        let left = sample(du, norm, 0., residual, damping, tolerance)?;
        Some(Self {
            start: start.to_vec(),
            du: du.to_vec(),
            norm,
            tolerance,
            left,
            right: None,
            fraction: 1.,
        })
    }

    /// 最後の補正後の点から開始。次の診断点を上書きし、終了時だけ判定を返す。
    pub(crate) fn observe(
        &mut self,
        trial: &mut [f64],
        residual: &[f64],
        damping: &[f64],
    ) -> Option<bool> {
        let Some(point) = sample(
            &self.du,
            self.norm,
            self.fraction,
            residual,
            damping,
            self.tolerance,
        ) else {
            return Some(false);
        };
        if point.residual.signum() == self.left.residual.signum() {
            self.left = point;
        } else {
            self.right = Some(point);
        }
        let Some(right) = &self.right else {
            return Some(false);
        };
        let width = right.fraction - self.left.fraction;
        if width <= 2f64.powi(-36) {
            // 減衰力を除いた残差も飛ぶ場合は、減衰の切替に帰属できない。
            let other_jump =
                (right.residual + right.damping) - (self.left.residual + self.left.damping);
            return Some(other_jump.abs() <= self.tolerance);
        }
        self.fraction = self.left.fraction + 0.5 * width;
        for ((u, x), du) in trial.iter_mut().zip(&self.start).zip(&self.du) {
            *u = x + self.fraction * du;
        }
        None
    }
}

fn sample(
    du: &[f64],
    norm: f64,
    fraction: f64,
    r: &[f64],
    cv: &[f64],
    tolerance: f64,
) -> Option<Sample> {
    let project = |v: &[f64]| du.iter().zip(v).map(|(d, f)| d * f).sum::<f64>() / norm;
    let residual = project(r);
    let damping = project(cv);
    (residual.is_finite() && damping.is_finite() && residual.abs() > tolerance).then_some(Sample {
        fraction,
        residual,
        damping,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn 連続な零点と復元力の飛びと符号不変を減衰の飛びと区別する() {
        fn detected(force: impl Fn(f64) -> (f64, f64)) -> bool {
            let (r, c) = force(0.);
            let mut check = GapCheck::new(&[0.], &[1.], &[r], &[c], 1e-8).unwrap();
            let mut u = [1.];
            loop {
                let (r, c) = force(u[0]);
                if let Some(found) = check.observe(&mut u, &[r], &[c]) {
                    return found;
                }
            }
        }
        assert!(!detected(|x| (0.37 - x, x)));
        assert!(!detected(|x| (if x < 0.37 { 1. } else { -1. }, x)));
        assert!(!detected(|x| (1. + x, -x)));
        assert!(detected(|x| {
            let c = if x < 0.37 { 1. } else { 3. };
            (2. - c, c)
        }));
    }
}
