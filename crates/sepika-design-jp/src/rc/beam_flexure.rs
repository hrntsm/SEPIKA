use sepika_core::section_shape::{RebarPoint, SectionShape};

use super::beam_bending_slab::{BeamFlange, SlabBending};
use super::RcAllow;
use crate::{DesignCtx, MemberForcesAt};

#[derive(Clone, Copy)]
struct SteelLayer {
    depth_mm: f64,
    area_mm2: f64,
    on_tension_face: bool,
}

pub(crate) struct BeamFlexure {
    width_mm: f64,
    depth_mm: f64,
    pub(super) flange: Option<BeamFlange>,
    layers: Vec<SteelLayer>,
    fc: f64,
    n_ratio: f64,
    centroid_comparison: bool,
}

pub(crate) struct BeamMoment {
    pub(crate) ma_c: f64,
    pub(crate) ma_t: f64,
    pub(crate) ma: f64,
    pub(crate) xn_mm: f64,
    pub(crate) uses_lever_arm: bool,
}

fn compression_strip(width_mm: f64, from_mm: f64, to_mm: f64, xn_mm: f64) -> (f64, f64) {
    let thickness_mm = to_mm - from_mm;
    let area_mm2 = width_mm * thickness_mm;
    let lever_mm = xn_mm - (from_mm + to_mm) / 2.0;
    (
        area_mm2 * lever_mm,
        area_mm2 * (lever_mm.powi(2) + thickness_mm.powi(2) / 12.0),
    )
}

impl BeamFlexure {
    pub(crate) fn tension_area_mm2(&self) -> f64 {
        self.layers
            .iter()
            .filter(|layer| layer.on_tension_face)
            .map(|layer| layer.area_mm2)
            .sum()
    }

    pub(crate) fn effective_depth_mm(&self) -> f64 {
        self.layers
            .iter()
            .filter(|layer| layer.on_tension_face)
            .map(|layer| layer.depth_mm * layer.area_mm2)
            .sum::<f64>()
            / self.tension_area_mm2()
    }

    pub(super) fn centroid_capacity(mut self, ft: f64) -> Option<BeamMoment> {
        let d_mm = self.effective_depth_mm();
        for layer in &mut self.layers {
            layer.depth_mm = if layer.on_tension_face {
                d_mm
            } else {
                self.depth_mm - d_mm
            };
        }
        self.centroid_comparison = true;
        self.exact_capacity(1., ft)
    }

    pub(crate) fn capacity(&self, tension_area_scale: f64, ft: f64) -> Option<BeamMoment> {
        self.solve(tension_area_scale, ft, true)
    }

    pub(crate) fn exact_capacity(&self, tension_area_scale: f64, ft: f64) -> Option<BeamMoment> {
        self.solve(tension_area_scale, ft, false)
    }

    pub(super) fn signed_stress_at(&self, moment_nmm: f64) -> Option<(f64, impl Fn(f64) -> f64)> {
        let (xn_mm, icr_mm4) = self.neutral_axis(&self.layers)?;
        let tolerance_mm = self.neutral_tolerance_mm();
        let tension_moment = self
            .layers
            .iter()
            .map(|layer| {
                let lever_mm = layer.depth_mm - xn_mm;
                if lever_mm > tolerance_mm {
                    [layer.area_mm2 * layer.depth_mm, layer.area_mm2]
                } else {
                    [0.0; 2]
                }
            })
            .fold([0.0; 2], |[sum, area], [first, layer_area]| {
                [sum + first, area + layer_area]
            });
        let d_mm = tension_moment[0] / tension_moment[1];
        let gradient = self.n_ratio * moment_nmm.abs() / icr_mm4;
        (d_mm.is_finite() && d_mm > 0.0 && gradient.is_finite()).then_some((
            d_mm,
            move |depth_mm: f64| {
                let lever_mm = depth_mm - xn_mm;
                if lever_mm.abs() <= tolerance_mm {
                    0.0
                } else {
                    gradient * lever_mm
                }
            },
        ))
    }

    fn neutral_tolerance_mm(&self) -> f64 {
        32.0 * f64::EPSILON * self.depth_mm
    }

    fn section_moments(&self, xn_mm: f64, layers: &[SteelLayer]) -> (f64, f64) {
        let (mut first, mut second) = compression_strip(self.width_mm, 0.0, xn_mm, xn_mm);
        if let Some(flange) = self.flange {
            let (flange_first, flange_second) = compression_strip(
                flange.extra_width_mm,
                0.0,
                flange.thickness_mm.min(xn_mm),
                xn_mm,
            );
            first += flange_first;
            second += flange_second;
        }
        for layer in layers {
            let distance_mm = xn_mm - layer.depth_mm;
            let n_factor = self.n_ratio - f64::from(!self.centroid_comparison && distance_mm > 0.0);
            let area_mm2 = n_factor * layer.area_mm2;
            first += area_mm2 * distance_mm;
            second += area_mm2 * distance_mm.powi(2);
        }
        (first, second)
    }

    fn neutral_axis(&self, layers: &[SteelLayer]) -> Option<(f64, f64)> {
        let mut lower_mm = 0.0_f64;
        let mut upper_mm = self.depth_mm;
        for _ in 0..56 {
            let mid_mm = lower_mm.midpoint(upper_mm);
            let (residual, _) = self.section_moments(mid_mm, layers);
            if !residual.is_finite() {
                return None;
            }
            if residual < 0.0 {
                lower_mm = mid_mm;
            } else {
                upper_mm = mid_mm;
            }
        }
        let xn_mm = lower_mm.midpoint(upper_mm);
        let (_, icr_mm4) = self.section_moments(xn_mm, layers);
        (icr_mm4.is_finite() && icr_mm4 > 0.0).then_some((xn_mm, icr_mm4))
    }

    fn solve(&self, tension_area_scale: f64, ft: f64, allow_lever_arm: bool) -> Option<BeamMoment> {
        if !tension_area_scale.is_finite() || tension_area_scale < 0.0 {
            return None;
        }
        let scaled_layers = (tension_area_scale != 1.0).then(|| {
            self.layers
                .iter()
                .map(|layer| SteelLayer {
                    area_mm2: layer.area_mm2
                        * if layer.on_tension_face {
                            tension_area_scale
                        } else {
                            1.0
                        },
                    ..*layer
                })
                .collect::<Vec<_>>()
        });
        let layers = scaled_layers.as_deref().unwrap_or(&self.layers);
        let (xn_mm, icr_mm4) = self.neutral_axis(layers)?;
        let neutral_tolerance_mm = self.neutral_tolerance_mm();
        let mut tension_lever_mm = 0.0_f64;
        let mut tension_first_mm3 = 0.0;
        let mut layers_on_expected_side = true;
        for layer in layers.iter().filter(|layer| layer.area_mm2 > 0.0) {
            let lever_mm = layer.depth_mm - xn_mm;
            if lever_mm > neutral_tolerance_mm {
                tension_lever_mm = tension_lever_mm.max(lever_mm);
                tension_first_mm3 += layer.depth_mm * layer.area_mm2;
                layers_on_expected_side &= layer.on_tension_face;
            } else if lever_mm < -neutral_tolerance_mm {
                layers_on_expected_side &= !layer.on_tension_face;
            }
        }
        let concrete_gradient = self.fc / xn_mm;
        let tension_gradient = ft / (self.n_ratio * tension_lever_mm);
        let uses_lever_arm =
            allow_lever_arm && layers_on_expected_side && tension_gradient <= concrete_gradient;
        let ma_t = if uses_lever_arm {
            7.0 / 8.0 * ft * tension_first_mm3
        } else {
            tension_gradient * icr_mm4
        };
        let ma_c = concrete_gradient * icr_mm4;
        (ma_c.is_finite() && ma_t.is_finite() && ma_c > 0.0 && ma_t > 0.0).then_some(BeamMoment {
            ma_c,
            ma_t,
            ma: ma_c.min(ma_t),
            xn_mm,
            uses_lever_arm,
        })
    }
}

pub(crate) fn flexure_at(
    forces: &MemberForcesAt,
    ctx: &DesignCtx,
    shape: &SectionShape,
    allow: &RcAllow,
) -> Result<(BeamFlexure, Option<&'static str>), &'static str> {
    let SectionShape::RcBeamRect { b, d, rebar } = shape else {
        return Err("RC梁の断面形状を確認できません");
    };
    let mz = forces.mz.ok_or("曲げモーメントMzが欠落しています")?;
    let tension_is_top = mz < 0.0;
    let (flange, note) = if tension_is_top {
        (None, None)
    } else {
        let section = ctx
            .rc_beam_bending
            .as_ref()
            .and_then(|beam| beam.section_at(forces.pos));
        match section {
            Some(section)
                if section.seismic == Some(true) && section.slab != SlabBending::Absent =>
            {
                (
                    None,
                    Some("スラブの圧縮寄与を見込まず、梁本体の矩形断面で検定"),
                )
            }
            Some(section)
                if section.seismic.is_none()
                    && matches!(
                        section.slab,
                        SlabBending::Present(_) | SlabBending::Incomplete(_)
                    ) =>
            {
                return Err("短期地震荷重を含むか確認できないため、梁端のT形断面を選べません");
            }
            Some(section) => match section.slab {
                SlabBending::Present(flange) => (Some(flange), None),
                SlabBending::Absent => (None, None),
                SlabBending::Unverified => (
                    None,
                    Some("スラブの取付き・一体性を確認できないため、梁本体の矩形断面で検定"),
                ),
                SlabBending::Incomplete(reason) => return Err(reason),
            },
            None if ctx.beam_has_slab => (
                None,
                Some("スラブの取付き・一体性を確認できないため、梁本体の矩形断面で検定"),
            ),
            None => (None, None),
        }
    };
    let bars = rebar
        .bar_positions(*b, *d)
        .map_err(|_| "梁の段別の主筋配置を求められません")?;
    let flexure = beam_section(
        *b,
        *d,
        &bars,
        rebar.main_dia.area_mm2(),
        tension_is_top,
        flange,
        allow,
    )?;
    Ok((flexure, note))
}

fn beam_section(
    width_mm: f64,
    depth_mm: f64,
    bars: &[RebarPoint],
    area_mm2: f64,
    tension_is_top: bool,
    flange: Option<BeamFlange>,
    allow: &RcAllow,
) -> Result<BeamFlexure, &'static str> {
    let n_ratio = allow
        .n_ratio
        .ok_or(super::allowable::UNSUPPORTED_YOUNG_RATIO)?;
    let mut layers: Vec<SteelLayer> = Vec::new();
    for bar in bars {
        let y_mm = if tension_is_top { -bar.y } else { bar.y };
        let layer_depth_mm = depth_mm / 2.0 - y_mm;
        if let Some(layer) = layers
            .last_mut()
            .filter(|layer| layer.depth_mm == layer_depth_mm)
        {
            layer.area_mm2 += area_mm2;
        } else {
            layers.push(SteelLayer {
                depth_mm: layer_depth_mm,
                area_mm2,
                on_tension_face: y_mm < 0.0,
            });
        }
    }
    if !layers.iter().any(|layer| layer.on_tension_face) {
        return Err("引張側の主筋がありません");
    }
    Ok(BeamFlexure {
        width_mm,
        depth_mm,
        flange,
        layers,
        fc: allow.fc,
        n_ratio,
        centroid_comparison: false,
    })
}

/// 梁の断面中心に対する主筋位置 \[mm\] と鉄筋応力度 [N/mm²]。引張正・圧縮負。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct RcBeamBarStress {
    pub position_mm: RebarPoint,
    pub stress_mpa: f64,
}

/// 矩形梁本体の軸力（引張正）\[N\] と強軸曲げ（下端引張正）[N·mm] による主筋応力度を配筋座標順に返す。
/// Fc [N/mm²] を用い、弱軸曲げ、断面力の欠落、全断面引張・全断面圧縮はエラーとする。
pub fn rc_beam_bar_stresses(
    shape: &SectionShape,
    fc_mpa: f64,
    forces: &MemberForcesAt,
) -> Result<Vec<RcBeamBarStress>, String> {
    let SectionShape::RcBeamRect { b, d, rebar } = shape else {
        return Err("矩形RC梁の断面形状を確認できません".into());
    };
    let (Some(axial_n), Some(my), Some(mz)) = (forces.n, forces.my, forces.mz) else {
        return Err("RC梁の軸力または曲げが欠落しています".into());
    };
    if my != 0.0 || !axial_n.is_finite() || !mz.is_finite() {
        return Err("RC梁の軸力と強軸単軸曲げの条件を確認できません".into());
    }
    let bars = rebar.bar_positions(*b, *d).map_err(|e| e.to_string())?;
    if bars.is_empty() {
        return Err("RC梁の主筋が未入力です".into());
    }
    let area = rebar.main_dia.area_mm2();
    let stresses = if axial_n == 0.0 {
        let allow = super::rc_allow(fc_mpa, super::ConcreteClass::Normal, None, true);
        let flexure = beam_section(*b, *d, &bars, area, mz < 0.0, None, &allow)?;
        let (_, stress) = flexure
            .signed_stress_at(mz)
            .ok_or("梁主筋の応力度を確認できません")?;
        bars.iter()
            .map(|bar| stress(depth_from_compression_mm(*d, mz, *bar)))
            .collect()
    } else {
        let ratio =
            super::young_ratio_n(fc_mpa).ok_or(super::allowable::UNSUPPORTED_YOUNG_RATIO)?;
        super::section_stress::beam_axial_stresses(*b, *d, &bars, area, ratio, axial_n, mz)?
    };
    if !stresses.iter().all(|s| s.is_finite()) {
        return Err("梁主筋の応力度が有限ではありません".into());
    }
    Ok(bars
        .into_iter()
        .zip(stresses)
        .map(|(position_mm, stress_mpa)| RcBeamBarStress {
            position_mm,
            stress_mpa,
        })
        .collect())
}

pub(super) fn depth_from_compression_mm(depth_mm: f64, mz_nmm: f64, bar: RebarPoint) -> f64 {
    depth_mm / 2.0 + if mz_nmm < 0.0 { bar.y } else { -bar.y }
}
