use super::{BeamElement, ElementData, ElementUpdateError, Model, StrengthBasis};
use crate::rc_beam_backbone::{rc_beam_second_slope, rc_beam_yield_evaluation, span_stiffness};
use sepika_core::{rc_rebar_geom::RectEdge, section_shape::SectionShape};
use sepika_section::{
    rc_capacity::{rc_crack_moment, rc_member_alpha_y_checked},
    rc_column_surface::{ColumnSurface, Limit, QUADRANT},
};

pub(super) struct End {
    pub surface: ColumnSurface,
    axes: [Axis; 2],
}
struct Axis {
    pt: f64,
    span_ratio: f64,
    effective_ratio: f64,
    initial: f64,
}
#[derive(Clone, Copy)]
pub(super) struct Branch {
    pub crack: f64,
    pub limit: f64,
    pub elastic: f64,
    pub compliance: f64,
}
impl Branch {
    fn rotation(self, m: f64) -> f64 {
        (m.abs() - self.crack).max(0.) * m.signum() * self.compliance
    }
    fn unconstrained(self, p: f64, k: f64) -> f64 {
        let a = k * self.compliance;
        p - p.signum() * (p.abs() - self.crack).max(0.) * a / (1. + a)
    }
}
pub(super) struct Slice {
    pub axes: [Branch; 2],
    pub boundary: [Limit; QUADRANT + 1],
}
impl End {
    pub fn new(
        data: &ElementData,
        model: &Model,
        basis: StrengthBasis,
        beam: &BeamElement,
    ) -> Result<Self, String> {
        let Some(SectionShape::RcColumnRect { b, d, rebar }) =
            model.element_section(data).and_then(|s| s.shape.as_ref())
        else {
            return Err("端部にも矩形RC柱断面が必要です".into());
        };
        let mat = model.element_material(data).ok_or("コンクリート未指定")?;
        let fc = crate::frame::fiber::validate_newrc_material(mat)?;
        let steel = model.element_rebar_material(data).ok_or("主筋材料未指定")?;
        let fy = sepika_core::material_grade::rebar_yield_strength(Some(steel))
            .ok_or("主筋の降伏点未指定")?
            * basis.main_rebar_factor(Some(steel));
        let mut envelope = sepika_material::newrc::NewRcEnvelope::new(fc);
        envelope.set_initial_tangent(mat.young);
        let surface = ColumnSurface::new(*b, *d, rebar, envelope, steel.young, fy)?;
        let [ly, lz] = beam.flex_lengths_mm();
        let axis = |edge, depth, span, ei| {
            let bar = rebar.edge_steel_all_layers(edge, *b, *d);
            Ok::<_, String>(Axis {
                pt: bar.area_mm2 / surface.area_mm2,
                span_ratio: span / depth,
                effective_ratio: bar.effective_depth_mm / depth,
                initial: span_stiffness(ei, span).map_err(|e| e.to_string())?,
            })
        };
        let axes = [
            axis(RectEdge::Left, *b, lz * 0.5, beam.e * beam.iy)?,
            axis(RectEdge::Top, *d, ly * 0.5, beam.e * beam.iz)?,
        ];
        let result = Self { surface, axes };
        result.slice(0.).map_err(|e| e.to_string())?;
        Ok(result)
    }
    pub fn slice(&self, n: f64) -> Result<Slice, ElementUpdateError> {
        let s = &self.surface;
        let sigma = n / s.area_mm2;
        if !(-1e-10..=10.).contains(&sigma) {
            return Err(
                format!("柱の曲げひび割れ式の軸応力度範囲0～10 N/mm²外です（{sigma}）").into(),
            );
        }
        let boundary = s.slice(n).ok_or("柱断面の純軸限界に達しました")?;
        let axis = |a: usize, limit: f64| -> Result<Branch, String> {
            let d = s.depths_mm[a];
            let axis = &self.axes[a];
            let crack =
                rc_crack_moment(s.concrete.fc, 2. * s.transformed_i_mm4[a] / d) + n * d / 6.;
            let alpha = rc_member_alpha_y_checked(
                axis.pt,
                axis.span_ratio,
                axis.effective_ratio,
                s.n_ratio,
                sigma / s.concrete.fc,
            )
            .map_err(|e| e.to_string())?;
            let elastic = axis.initial;
            let eval =
                rc_beam_yield_evaluation(limit, alpha, elastic).map_err(|e| e.to_string())?;
            let f = eval.additional_flexibility.map_err(|e| e.to_string())?;
            rc_beam_second_slope(crack, limit, crack / elastic, eval.total_rotation_rad)
                .map_err(|e| e.to_string())?;
            Ok(Branch {
                crack,
                limit,
                elastic,
                compliance: f * limit / (limit - crack),
            })
        };
        Ok(Slice {
            axes: [
                axis(0, boundary[0].moments_nmm[0])?,
                axis(1, boundary[QUADRANT].moments_nmm[1])?,
            ],
            boundary,
        })
    }
}

type Pair = [f64; 2];
pub(super) fn dot(x: Pair, y: Pair) -> f64 {
    x[0] * y[0] + x[1] * y[1]
}
fn cross(x: Pair, y: Pair) -> f64 {
    x[0] * y[1] - x[1] * y[0]
}
#[derive(Default, Clone, Copy)]
pub(super) struct Return {
    pub rotation: Pair,
    pub plastic: Pair,
    pub compression: bool,
    pub cracked: bool,
    pub yielded: bool,
    pub moment: Pair,
}
impl Slice {
    fn radial(&self, dir: Pair) -> (f64, bool) {
        let i = self
            .boundary
            .partition_point(|p| cross(p.moments_nmm, dir) > 0.)
            .clamp(1, QUADRANT);
        let [a, b] = [self.boundary[i - 1], self.boundary[i]];
        let x = cross(a.moments_nmm, dir).max(0.);
        let y = cross(dir, b.moments_nmm).max(0.);
        (
            cross(a.moments_nmm, b.moments_nmm) / (x + y),
            if x == 0. {
                a.concrete
            } else if y == 0. {
                b.concrete
            } else {
                a.concrete || b.concrete
            },
        )
    }

    // ひび割れ後の追加柔性を含む補エネルギーを、断面の各境界線分上で最小化する。
    fn project(&self, trial: Pair, k: Pair) -> (Pair, bool) {
        let p = trial.map(f64::abs);
        let free = std::array::from_fn(|a| self.axes[a].unconstrained(p[a], k[a]));
        let signed = |m: Pair| [m[0].copysign(trial[0]), m[1].copysign(trial[1])];
        if free == [0.; 2] || self.radial(free).0 > 1. + 1e-12 {
            return (signed(free), false);
        }
        let mut best = f64::INFINITY;
        let mut selected = ([0.; 2], false);
        for line in self.boundary.windows(2) {
            let start = line[0].moments_nmm;
            let delta: Pair = std::array::from_fn(|a| line[1].moments_nmm[a] - start[a]);
            let at = |t: f64| -> Pair { std::array::from_fn(|a| start[a] + t * delta[a]) };
            let slope = |t| {
                let m = at(t);
                dot(
                    delta,
                    std::array::from_fn(|a| (m[a] - p[a]) / k[a] + self.axes[a].rotation(m[a])),
                )
            };
            let t = if slope(0.) >= 0. {
                0.
            } else if slope(1.) <= 0. {
                1.
            } else {
                let (mut lo, mut hi) = (0., 1.);
                for _ in 0..42 {
                    let mid = (lo + hi) * 0.5;
                    if slope(mid) > 0. {
                        hi = mid
                    } else {
                        lo = mid
                    }
                }
                (lo + hi) * 0.5
            };
            let m = at(t);
            let energy = (0..2)
                .map(|a| {
                    (p[a] - m[a]).powi(2) / k[a]
                        + self.axes[a].compliance * (m[a] - self.axes[a].crack).max(0.).powi(2)
                })
                .sum::<f64>();
            if energy < best {
                best = energy;
                selected = (
                    signed(m),
                    (t < 1. && line[0].concrete) || (t > 0. && line[1].concrete),
                );
            }
        }
        selected
    }

    pub fn solve(&self, trial: Pair, k: Pair, retained: Option<Pair>) -> Return {
        if k == [0.; 2] {
            return Return::default();
        }
        let (moment, rotation, compression) = if let Some(t) = retained {
            // 壁面内解放後に残る一方向だけで釣合いを解く。解放方向は塑性履歴に加えない。
            let stiffness = k[0] + k[1];
            let p = dot(t, trial);
            let (cap, concrete) = self.radial(t.map(f64::abs));
            let demand = |m: f64| {
                m + stiffness * dot(t, std::array::from_fn(|a| self.axes[a].rotation(m * t[a])))
            };
            let reached = demand(cap) <= p.abs();
            let m = if reached {
                cap
            } else if demand(p.abs()) == p.abs() {
                p.abs()
            } else {
                let (mut lo, mut hi) = (0., p.abs().min(cap));
                for _ in 0..46 {
                    let mid = (lo + hi) * 0.5;
                    if demand(mid) > p.abs() {
                        hi = mid
                    } else {
                        lo = mid
                    }
                }
                (lo + hi) * 0.5
            }
            .copysign(p);
            (
                t.map(|v| m * v),
                t.map(|v| (p - m) * v / stiffness),
                reached && concrete,
            )
        } else {
            let (m, compression) = self.project(trial, k);
            (
                m,
                std::array::from_fn(|a| (trial[a] - m[a]) / k[a]),
                compression,
            )
        };
        let mut crack = std::array::from_fn(|a| self.axes[a].rotation(moment[a]));
        if let Some(t) = retained {
            crack = t.map(|v| v * dot(t, crack));
        }
        let yielded = moment != [0.; 2] && self.radial(moment.map(f64::abs)).0 <= 1. + 1e-11;
        let plastic = if yielded {
            std::array::from_fn(|a| rotation[a] - crack[a])
        } else {
            [0.; 2]
        };
        Return {
            rotation,
            plastic,
            compression,
            yielded,
            moment,
            cracked: crack.iter().any(|r| r.abs() > 1e-14),
        }
    }
}
