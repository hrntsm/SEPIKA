//! 一体の壁を含む指定断面。せん断補強は梁と柱で縦横を読み替える。
use super::{
    section_props::AxisProps,
    wall::{RcWallInput, WallSideColumn},
    RcAllow,
};
use crate::{DesignCtx, LoadTerm};
use sepika_core::{
    model::{ElementData, MaterialCategory, Model, Section},
    section_shape::SectionShape,
};
use sepika_element::frame::beam::attached_strips;

#[derive(Debug, Clone)]
pub(super) struct Strip {
    pub plane: usize,
    pub start_mm: f64,
    pub end_mm: f64,
    pub thickness_mm: f64,
    pub longitudinal: Option<f64>,
    pub transverse: Option<f64>,
    pub long_ft: Option<f64>,
    pub short_ft: Option<f64>,
    pub shear_ft: Option<f64>,
}

/// 検定位置の一体の壁。既定は壁なし。
#[derive(Debug, Default)]
pub struct AttachedSection {
    pub(super) strips: Vec<Strip>,
    openings: Vec<(sepika_core::ids::WallPlateId, usize, Option<f64>)>,
    pub(super) issue: Option<String>,
}
impl AttachedSection {
    pub(crate) fn resolve(model: &Model, elem: &ElementData, sec: &Section) -> Self {
        let (b, d, column) = match sec.shape.as_ref() {
            Some(SectionShape::RcColumnRect { b, d, .. }) => (*b, *d, true),
            Some(SectionShape::RcBeamRect { b, d, .. }) => (*b, *d, false),
            _ => return Self::default(),
        };
        let mut result = Self::default();
        let mut collect = || -> Result<(), String> {
            for part in attached_strips(model, elem, [d, b])? {
                if part.detached {
                    continue;
                }
                let wall = model.wall_plate(part.plate).ok_or("壁版がありません")?;
                let opening_mm = wall
                    .openings
                    .iter()
                    .map(|o| if column { o.height } else { o.width })
                    .reduce(f64::min)
                    .filter(|x| x.is_finite() && *x > 0.);
                result.openings.push((part.plate, part.plane, opening_mm));
                if part.length_mm <= 0. {
                    continue;
                }
                let section = model
                    .wall_plate_section(wall)
                    .ok_or("壁の断面がありません")?;
                let Some(SectionShape::RcWall {
                    thickness,
                    pwh_ratio,
                    pwv_ratio,
                    ..
                }) = section.shape.as_ref()
                else {
                    return Err("壁の配筋を確認できません".into());
                };
                let mat = sec
                    .material
                    .and_then(|id| model.materials.get(id.index()))
                    .ok_or("部材材料がありません")?;
                let cm = model
                    .wall_plate_material(wall)
                    .ok_or("壁の材料がありません")?;
                if cm.fc != mat.fc
                    || cm.concrete_class != mat.concrete_class
                    || part.projection.abs() < 1. - 1e-8
                    || !(*thickness > 0. && *thickness <= [b, d][part.plane])
                {
                    return Err(
                        "壁と本体のコンクリートの同一性、取付方向または壁厚を確認できません".into(),
                    );
                }
                let get = |id: Option<sepika_core::ids::MaterialId>| {
                    id.and_then(|id| model.materials.get(id.index()))
                        .filter(|m| m.category == MaterialCategory::Rebar)
                        .map(|m| m.name.as_str())
                };
                let mut ratios = [*pwv_ratio, *pwh_ratio]
                    .map(|r| r.filter(|p| p.is_finite() && *p > 0. && *p < 1.));
                let mut grades = [
                    get(section.rebar_material),
                    get(section.shear_rebar_material),
                ];
                if !column {
                    ratios.reverse();
                    grades.reverse();
                }
                // 壁筋径は入力にないため、長期は径28 mm超の低い区分を使う。
                let limits = grades[0].and_then(|grade| {
                    sepika_core::material_grade::rebar_tension_limits(grade, 29.)
                });
                let start_mm = part.projection.signum() * [d, b][part.plane] / 2.;
                let end_mm = start_mm + part.projection.signum() * part.length_mm;
                if result
                    .strips
                    .iter()
                    .any(|s| s.plane == part.plane && s.start_mm == start_mm)
                {
                    return Err("同じ面に複数の壁が重なるため壁付き断面を確認できません".into());
                }
                result.strips.push(Strip {
                    plane: part.plane,
                    start_mm,
                    end_mm,
                    thickness_mm: *thickness,
                    longitudinal: ratios[0],
                    transverse: ratios[1],
                    long_ft: limits.map(|v| v.0),
                    short_ft: limits.map(|v| v.1),
                    shear_ft: grades[1].and_then(|g| super::rebar_allowable_shear(g, false)),
                });
            }
            Ok(())
        };
        result.issue = collect().err();
        result
    }
    pub(crate) fn has_opening(&self, id: sepika_core::ids::WallPlateId) -> bool {
        self.issue.is_none()
            && self.active()
            && self
                .openings
                .iter()
                .any(|&(plate, _, length)| plate == id && length.is_some())
    }
    pub(crate) fn active(&self) -> bool {
        !self.strips.is_empty() || self.issue.is_some()
    }
    pub(super) fn in_plane(&self, plane: usize) -> bool {
        self.strips.iter().any(|s| s.plane == plane)
    }
    pub(super) fn span(&self, plane: usize, face_mm: f64) -> Result<f64, &'static str> {
        self.openings
            .iter()
            .filter(|s| s.1 == plane)
            .try_fold(face_mm, |l, s| {
                Ok(l.min(s.2.ok_or("壁付き部材の開口内法を確認できません")?))
            })
    }
}

pub(super) fn shear(
    ctx: &DesignCtx,
    plane: usize,
    props: &AxisProps,
    allow: &RcAllow,
    fc: f64,
    class: sepika_core::units::ConcreteClass,
) -> Result<(f64, String), String> {
    let long = ctx.term == LoadTerm::Long;
    let attached = &ctx.rc_attached;
    if let Some(reason) = &attached.issue {
        return Err(reason.clone());
    }
    let mut panels = Vec::new();
    let mut clear = 0.;
    for s in attached.strips.iter().filter(|s| s.plane == plane) {
        let len = (s.end_mm - s.start_mm).abs();
        clear += len;
        let (ps, w_ft, side_columns) = if long {
            (0., 0., vec![])
        } else {
            let ps = s
                .transverse
                .ok_or("壁せん断補強筋比が未指定")?
                .min(2. * s.longitudinal.ok_or("壁の材軸方向の筋比が未指定")?);
            (
                ps,
                s.shear_ft.ok_or("壁せん断補強筋の材種が未確認")?,
                vec![WallSideColumn {
                    b: props.b,
                    d_eff: props.d,
                    pw: props.pw,
                    w_ft: allow.w_ft.ok_or("本体のせん断補強筋が未確認")?,
                    fs: allow.fs,
                }],
            )
        };
        panels.push(RcWallInput {
            t: s.thickness_mm,
            l: 0.,
            l_clear: len,
            fc,
            concrete_class: class,
            ps,
            w_ft,
            side_columns,
            opening_reduction: 1.,
            q_design: 0.,
            long_term: long,
        });
    }
    let mut whole = panels.first().ok_or("壁がありません")?.clone();
    if panels.iter().any(|p| p.t != whole.t) {
        return Err("両側の壁厚が異なるため第19条の壁厚を特定できません".into());
    }
    whole.l_clear = clear;
    whole.l = props.d_full + clear;
    let safety = !long && !ctx.rc_damage_control;
    super::wall::capacity_with_panels(&whole, safety, None, panels.iter())
        .map_err(|issue| issue.reason)
}

pub(super) fn end_yield(
    model: &Model,
    sec: &Section,
    walls: &AttachedSection,
    plane: usize,
    compression_n: f64,
) -> Result<[f64; 2], String> {
    let fc = sec
        .material
        .and_then(|id| model.materials.get(id.index())?.fc)
        .ok_or("壁付き断面のFcが未確認")?;
    let fy = sec
        .rebar_material
        .and_then(|id| model.materials.get(id.index()))
        .filter(|m| m.category == MaterialCategory::Rebar)
        .and_then(|m| sepika_core::material_grade::standard_deformed_rebar_strength(&m.name))
        .ok_or("壁付き断面の主筋規格降伏点が未確認")?;
    super::section_stress::first_yield(
        sec.shape.as_ref().ok_or("壁付き断面の配筋が未確認")?,
        walls,
        plane,
        fc,
        fy,
        compression_n,
    )
}

pub(super) fn select_shear(
    ctx: &DesignCtx,
    plane: usize,
    props: &AxisProps,
    allow: &RcAllow,
    material: &sepika_core::model::Material,
    bare: Option<f64>,
    incomplete: &mut Option<String>,
) -> (Option<f64>, String) {
    if !ctx.rc_attached.in_plane(plane) && ctx.rc_attached.issue.is_none() {
        return (bare, String::new());
    }
    let name = ["Qy", "Qz"][plane];
    let label = if ctx.rc_attached_shear {
        "第19条"
    } else {
        "第15条"
    };
    let reference = bare.map_or_else(|| "未算定".into(), |q| format!("{q:.1} N"));
    let wall = shear(
        ctx,
        plane,
        props,
        allow,
        material.fc.unwrap_or(f64::NAN),
        material.concrete_class,
    );
    let (capacity, detail) = match wall {
        Ok((q, detail)) => (Some(q), detail),
        Err(reason) => {
            if ctx.rc_attached_shear {
                *incomplete = crate::member_design_check::combine_incomplete_reasons(
                    incomplete.take(),
                    Some(&format!("壁付き{name}の許容せん断力未算定: {reason}")),
                );
            }
            (None, format!("未算定（{reason}）"))
        }
    };
    let selected = if ctx.rc_attached_shear {
        capacity
    } else {
        bare
    };
    let mut note = format!("。{name}は{label}を採用。本体QA={reference}、壁付き {detail}");
    if let Some(qd) = ctx
        .seismic_qd
        .as_ref()
        .filter(|_| ctx.kind == crate::MemberKind::Column && !ctx.rc_damage_control)
    {
        if qd.method != crate::QdMethod::Qd2 {
            if let Ok(span) = ctx.rc_attached.span(plane, qd.clear_length) {
                note.push_str(&format!("。両柱端初降伏、QD1用内法 {span:.1} mm"));
                if let Some(Ok(Some(sum))) =
                    ctx.column_sum_my.as_ref().map(|m| [&m.qy, &m.qz][plane])
                {
                    note.push_str(&format!("、ΣMy={sum:.1} N·mm"));
                }
            }
        }
        if ctx.rc_attached_shear && qd.method != crate::QdMethod::Qd1 {
            note.push_str("。QD2=n|QE|");
        }
    }
    (selected, note)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rc::{section_stress, tests::rc_rect_shape};
    use approx::assert_relative_eq;
    fn layer(plane: usize, start_mm: f64, end_mm: f64) -> Strip {
        Strip {
            plane,
            start_mm,
            end_mm,
            thickness_mm: 100.,
            longitudinal: Some(0.004),
            transverse: Some(0.003),
            long_ft: Some(195.),
            short_ft: Some(295.),
            shear_ft: Some(295.),
        }
    }
    #[test]
    fn 両側の壁筋が最初に引張降伏する曲げを一定軸力で求める() {
        let shape = rc_rect_shape(400., 600., 4, 20., 1, 30., 10., 100., 2);
        let mut w = AttachedSection::default();
        w.strips
            .extend([layer(0, 300., 500.), layer(0, -300., -500.)]);
        // 圧縮側を三角形・台形に分けた一次元の釣合いで中立軸は中心から222.385、76.778 mm。
        for (axial, moment) in [(0., 91956035.833), (500000., 219345135.746)] {
            let pair = section_stress::first_yield(&shape, &w, 0, 21., 345., axial).unwrap();
            for m in pair {
                assert_relative_eq!(m, moment, epsilon = 0.01);
            }
        }
        w.strips[0].longitudinal = None;
        assert!(section_stress::first_yield(&shape, &w, 0, 21., 345., 0.).is_err());
    }

    #[test]
    fn 直交する二枚の袖壁を柱芯基準の二軸応力に算入する() {
        use std::f64::consts::PI;
        let shape = rc_rect_shape(400., 600., 4, 20., 1, 30., 10., 100., 2);
        let mut ctx = DesignCtx {
            term: LoadTerm::Short,
            ..Default::default()
        };
        ctx.rc_attached
            .strips
            .extend([layer(0, -300., -500.), layer(1, 200., 400.)]);
        // 全圧縮の平面 5 + 0.004x - 0.005y。壁一枚の換算断面積は21120 mm²。
        let n = 5. * (240000. + 5600. * PI) + 21120. * (6.2 + 7.);
        let my = -0.004 * (3.2e9 + 5600. * PI * 150_f64.powi(2) + 20000. * 10000. / 12.)
            - 21120. * (6.2 * 300. + 40. / 3.);
        let mz = -0.005 * (7.2e9 + 5600. * PI * 250_f64.powi(2) + 20000. * 10000. / 12.)
            - 21120. * (7. * 400. + 50. / 3.);
        let stress = section_stress::attached_stress(&shape, 15., &ctx, n, my, mz).unwrap();
        assert_relative_eq!(stress.concrete_compression_mpa, 7.7, epsilon = 1e-9);
        assert_relative_eq!(stress.wall_ratio, 112.5 / 295., epsilon = 1e-9);
        assert_relative_eq!(stress.steel_compression_mpa, 102.75, epsilon = 1e-9);
    }
    #[test]
    fn 梁の壁付きせん断は二枚の壁板に梁一本だけを加え補強筋比を制限する() {
        let mut ctx = DesignCtx {
            term: LoadTerm::Short,
            ..Default::default()
        };
        let mut w = layer(0, 300., 500.);
        w.transverse = Some(0.02);
        w.longitudinal = Some(0.001);
        ctx.rc_attached.strips.extend([w, layer(0, -300., -500.)]);
        let props = AxisProps {
            b: 400.,
            d_full: 600.,
            dt: 50.,
            d: 550.,
            j: 481.25,
            at: 600.,
            ac: 600.,
            pw: 0.002,
        };
        let allow = super::super::rc_allow(21., Default::default(), Some("SD295"), false);
        let qa = |ctx: &DesignCtx| {
            shear(ctx, 0, &props, &allow, 21., Default::default())
                .unwrap()
                .0
        };
        // Q1=105 kN、Qc=202.125 kN、Qw=10.62+15.93 kN。
        assert_relative_eq!(qa(&ctx), 228675., epsilon = 1e-7);
        ctx.term = LoadTerm::Long;
        assert_relative_eq!(qa(&ctx), 70000., epsilon = 1e-7);
        ctx.rc_attached.strips[0].thickness_mm = 120.;
        assert!(shear(&ctx, 0, &props, &allow, 21., Default::default()).is_err());
    }
}
