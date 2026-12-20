use super::{CheckOutcome, DesignCtx, LoadTerm, MemberForcesAt, SectionShape};
use crate::rc::{main_rebar_grade, rc_allow, rebar_allowable_tension};
use sepika_core::model::Material;
use sepika_core::rc_rebar_geom::{RectEdge, SteelSide};

struct Section {
    b_mm: f64,
    d_mm: f64,
    steel: SteelSide,
    fc_mpa: f64,
    ft_mpa: f64,
    n: f64,
}

impl Section {
    fn limit(&self, t: f64) -> (f64, f64) {
        let d = self.d_mm;
        let edge = t + 1. - t.abs();
        let slope = 2. * (1. - t.abs()) / d;
        let dt = self.steel.centroid_from_edge_mm;
        let top = self.n * (edge - slope * dt);
        let bottom = self.n * (edge - slope * (d - dt));
        let scale = (self.fc_mpa / edge.max(0.)).min(self.ft_mpa / top.abs().max(bottom.abs()));
        let h = if slope == 0. {
            if edge > 0. {
                d
            } else {
                0.
            }
        } else {
            (edge / slope).clamp(0., d)
        };
        let c = self.b_mm * h * (edge - slope * h / 2.);
        let steel = self.steel.area_mm2;
        let axial = c + steel * (top + bottom);
        let moment = c * d / 2. - self.b_mm * h * h * (edge / 2. - slope * h / 3.)
            + steel * (top - bottom) * (d / 2. - dt);
        (axial * scale, moment * scale)
    }

    fn allowable_nmm(&self, compression_n: f64) -> Option<f64> {
        let (mut lo, mut hi) = (-1., 1.);
        if compression_n <= self.limit(lo).0 || compression_n >= self.limit(hi).0 {
            return None;
        }
        for _ in 0..60 {
            let t = (lo + hi) / 2.;
            if self.limit(t).0 < compression_n {
                lo = t;
            } else {
                hi = t;
            }
        }
        let (p, m) = self.limit((lo + hi) / 2.);
        (m.is_finite() && m > 0. && (p - compression_n).abs() < 1e-5).then_some(m)
    }
}

pub(super) struct Reference<'a> {
    pub shape: &'a SectionShape,
    pub mat: &'a Material,
    pub ctx: &'a DesignCtx,
    pub gravity: Option<[Option<f64>; 6]>,
    pub node: Option<[Option<f64>; 6]>,
}

impl Reference<'_> {
    fn note(&self, f: &MemberForcesAt) -> Option<String> {
        let SectionShape::RcColumnRect { b, d, rebar } = self.shape else {
            return None;
        };
        if rebar.x.len() != 1 || rebar.y.len() != 1 {
            return None;
        }
        let long = self.ctx.term == LoadTerm::Long;
        let allow = rc_allow(self.mat.fc?, self.mat.concrete_class, None, long);
        let ft = rebar_allowable_tension(
            main_rebar_grade(self.ctx.rebar_material.as_ref()),
            rebar.main_dia.designation_or_diameter_mm(),
            long,
        )?;
        let m = |axis: usize| -> Option<f64> {
            let node = self.node?[axis]?.abs();
            Some(if long {
                node
            } else {
                node + (f.components()[axis]? - self.gravity?[axis]?).abs()
            })
        };
        let axis = |edge, b_mm, d_mm| -> Option<f64> {
            Section {
                b_mm,
                d_mm,
                steel: rebar.edge_steel(edge, *b, *d),
                fc_mpa: allow.fc,
                ft_mpa: ft,
                n: allow.n_ratio?,
            }
            .allowable_nmm(-f.n?)
        };
        let mz = axis(RectEdge::Top, *b, *d)?;
        let my = axis(RectEdge::Left, *d, *b)?;
        let ratio = m(5)? / mz + m(4)? / my;
        ratio.is_finite().then(||format!("参考・本体二面配筋 単軸許容Mz {:.3}、My {:.3} kN·m、曲げ比の和 {:.5}（長期は端で節点、増分は検定位置、絶対値和。判定外）",mz/1e6,my/1e6,ratio))
    }

    pub(super) fn append(&self, f: &MemberForcesAt, outcome: &mut CheckOutcome) {
        if let CheckOutcome::Checked(r) = outcome {
            if let Some(c) = r
                .components
                .iter_mut()
                .find(|c| c.kind == crate::CheckKind::AxialBending)
            {
                c.detail.push('。');
                c.detail.push_str(&self.note(f).unwrap_or_else(|| {
                    "参考・単軸曲げ比の和は未算定（矩形一段配筋・軸力範囲・長期応力を要確認）"
                        .into()
                }));
            }
        }
    }
}
