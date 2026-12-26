//! 武田型の反転とゼロ荷重をまたぐ載荷経路。

use super::{reload_line, HysteresisMaterial};

type Point = (f64, f64);

#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
pub(super) struct History {
    sides: [Side; 2],
    path: Path,
}

#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
struct Side {
    /// 骨格への復帰点。
    target: Option<Point>,
    /// 骨格へ向かう直線上の既往点。そこを目指す途中の反転点では上書きしない。
    via: Option<Point>,
    unloading: f64,
}

#[derive(Clone, Debug, Default, PartialEq, serde::Serialize, serde::Deserialize)]
enum Path {
    #[default]
    Skeleton,
    Unloading {
        turn: Point,
        stiffness: f64,
    },
    Loading {
        start: Point,
        crossed_zero: bool,
    },
}

impl History {
    pub(super) fn on_skeleton(&self) -> bool {
        matches!(self.path, Path::Skeleton)
    }

    pub(super) fn advance(&mut self, mat: &HysteresisMaterial, x: f64, dir: f64) -> Point {
        let c = &mat.committed;
        if dir != c.dir && !matches!(self.path, Path::Unloading { .. }) {
            self.reverse(mat, -dir);
        }
        if let Path::Unloading { turn, stiffness } = self.path {
            let zero = turn.0 - turn.1 / stiffness;
            let side = turn.1.signum();
            if side * (x - turn.0) >= 0. {
                // ゼロ荷重に達する前の再反転では、除荷を始めた経路を再開する。
                let dest = &mut self.sides[usize::from(side < 0.)];
                if dest.via == Some(turn) {
                    dest.via = None;
                }
                self.path = Path::Loading {
                    start: turn,
                    crossed_zero: false,
                };
            } else if side * (x - zero) >= 0. {
                return (stiffness * (x - zero), stiffness);
            } else {
                self.start_loading(mat, dir, zero, stiffness);
            }
        }
        let dest = &mut self.sides[usize::from(dir < 0.)];
        if let Path::Loading {
            mut start,
            crossed_zero,
        } = self.path
        {
            if let Some(via) = dest.via {
                if dir * (x - via.0) < 0. {
                    return reload_line(start, via, x);
                }
                dest.via = None;
                start = via;
                self.path = Path::Loading {
                    start,
                    crossed_zero,
                };
            }
            if let Some((target_x, _)) = dest.target {
                if dir * (x - target_x) < 0. {
                    let target = (target_x, mat.rule_for(dir).skeleton(target_x).0);
                    return reload_line(start, target, x);
                }
            }
            self.path = Path::Skeleton;
        }
        mat.rule_for(x).skeleton(x)
    }

    fn reverse(&mut self, mat: &HysteresisMaterial, side: f64) {
        let c = &mat.committed;
        let turn = (c.theta, c.m);
        let i = usize::from(side < 0.);
        let opposite = &self.sides[1 - i];
        let rule = mat.rule_for(side);
        let other = mat.rule_for(-side);
        let stiffness = match self.path {
            Path::Skeleton => {
                let peak = if side > 0. { c.max_pos } else { c.max_neg };
                let ku = if turn.0.abs() >= rule.yield_deformation() {
                    rule.takeda_unloading(other, peak.0)
                        .expect("武田型の降伏点とひび割れ点")
                } else if opposite.target.is_some_and(|p| p.1.abs() > turn.1.abs()) {
                    opposite.unloading
                } else {
                    let (fc, dc) = other.crack_point().unwrap();
                    (turn.1.abs() + fc) / (turn.0.abs() + dc)
                };
                self.sides[i] = Side {
                    target: Some(turn),
                    via: None,
                    unloading: ku,
                };
                ku
            }
            Path::Loading { crossed_zero, .. } => {
                let dest = &mut self.sides[i];
                if dest.via.is_none() {
                    dest.via = Some(turn);
                }
                if crossed_zero {
                    (0.7 * dest.unloading).max(c.kt)
                } else {
                    dest.unloading
                }
            }
            Path::Unloading { .. } => unreachable!(),
        };
        self.path = Path::Unloading { turn, stiffness };
    }

    fn start_loading(&mut self, mat: &HysteresisMaterial, dir: f64, zero: f64, ku: f64) {
        let rule = mat.rule_for(dir);
        let (fy, dy) = rule.yield_point();
        let (fc, dc) = rule.crack_point().unwrap();
        let dest = &mut self.sides[usize::from(dir < 0.)];
        let peak = if dir > 0. {
            mat.committed.max_pos
        } else {
            mat.committed.max_neg
        };
        let yield_point = (dir * dy, dir * fy);
        // 規則6の途中では、骨格へ戻る前にひび割れ荷重を超えることがある。
        let cracked = peak.0 != 0. || dest.via.is_some_and(|p| p.1.abs() > fc);
        if !cracked && mat.has_yielded(&mat.committed) {
            // 未ひび割れ側では、ひび割れ変位でなくひび割れ荷重まで除荷直線を延ばす。
            dest.via = Some((zero + dir * fc / ku, dir * fc));
            dest.target = Some(yield_point);
            dest.unloading = ku;
        } else if dest.target.is_none() {
            dest.target = Some((dir * dc, dir * fc));
            dest.unloading = ku;
        } else if peak.0.abs() < dy {
            let (x, force) = dest.via.or(dest.target).unwrap();
            if fy * (dir * (x - zero)) > dir * force * (dy - dir * zero) {
                dest.target = Some(yield_point);
                dest.via = None;
            }
        }
        self.path = Path::Loading {
            start: (zero, 0.),
            crossed_zero: true,
        };
    }
}
