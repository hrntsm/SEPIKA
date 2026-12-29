use sepika_core::ids::ElemId;
use sepika_core::model::{
    EdgePlan, EdgeShape, EdgeSlab, EdgeTip, MemberLoad, MemberLoadKind, Model,
};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum EdgeAction {
    SelfWeight,
    Finish,
    Tip,
    Dead,
    Live,
}

impl EdgeAction {
    pub fn label(self) -> &'static str {
        match self {
            Self::SelfWeight => "版自重",
            Self::Finish => "仕上げ等",
            Self::Tip => "先端荷重",
            Self::Dead => "固定 DL",
            Self::Live => "架構用 LL",
        }
    }
}

pub enum EdgeCase {
    Dead,
    Physical,
    Frame,
    Seismic,
    Selected(EdgeAction),
}

fn intensities(model: &Model, s: &EdgeSlab, case: &EdgeCase) -> Result<(f64, f64), String> {
    let sec = model
        .section(s.section)
        .ok_or("張出し床板の断面がありません")?;
    let thickness = sec.thickness.ok_or("張出し床板の板厚がありません")?;
    let material = sec
        .material
        .and_then(|id| model.materials.get(id.index()))
        .ok_or("張出し床板の材料がありません")?;
    let unit = match case {
        EdgeCase::Frame | EdgeCase::Selected(EdgeAction::Live) => return Ok((s.frame_n_mm2, 0.)),
        EdgeCase::Seismic => return Ok((s.seismic_n_mm2, 0.)),
        EdgeCase::Dead | EdgeCase::Selected(_) => {
            material.validate_design_self_weight(s.name(), "設計DL・地震用重量")?;
            material.design_unit_weight_n_per_mm3()
        }
        EdgeCase::Physical => {
            if !material.density.is_finite() || material.density < 0. {
                return Err("張出し床板の材料密度が不正です".into());
            }
            sepika_core::units::to_internal::mass_to_weight_n(material.density)
        }
    };
    let tip = match s.tip {
        EdgeTip::LineNPerMm(v) => v,
        EdgeTip::Upstand {
            width_mm,
            height_mm,
        } => width_mm * height_mm * unit,
    };
    Ok(match case {
        EdgeCase::Selected(EdgeAction::SelfWeight) => (thickness * unit, 0.),
        EdgeCase::Selected(EdgeAction::Finish) => (s.finish_n_mm2, 0.),
        EdgeCase::Selected(EdgeAction::Tip) => (0., tip),
        _ => (thickness * unit + s.finish_n_mm2, tip),
    })
}

fn line(out: &mut Vec<MemberLoad>, id: ElemId, a: f64, b: f64, w1: f64, w2: f64) {
    if w1 == 0. && w2 == 0. {
        return;
    }
    let kind = if a < b {
        MemberLoadKind::Distributed { a, b, w1, w2 }
    } else {
        MemberLoadKind::Distributed {
            a: b,
            b: a,
            w1: w2,
            w2: w1,
        }
    };
    out.push(MemberLoad::auto(id, [0., 0., -1.], kind));
}

/// 支持梁の実材軸に作用する鉛直荷重 [N, N/mm]。支持辺からの張出しによる偶力は加えない。
pub fn member_loads(
    model: &Model,
    shapes: &[EdgeShape],
    case: EdgeCase,
) -> Result<Vec<MemberLoad>, String> {
    if shapes.len() != model.edge_slabs.len() {
        return Err("張出し床板の支持形状が一致しません".into());
    }
    let mut out = vec![];
    for (s, shape) in model.edge_slabs.iter().zip(shapes) {
        append_loads(model, s, shape, &case, &mut out)?;
    }
    Ok(out)
}

pub(crate) struct EdgeBasis {
    pub area_mm2: f64,
    pub intensity_n_mm2: f64,
    pub tip_mm: f64,
    pub tip_n_mm: f64,
    pub total_n: f64,
}

pub(crate) fn append_loads(
    model: &Model,
    s: &EdgeSlab,
    shape: &EdgeShape,
    case: &EdgeCase,
    out: &mut Vec<MemberLoad>,
) -> Result<EdgeBasis, String> {
    let (q, tip) = intensities(model, s, case)?;
    let first = out.len();
    match &s.plan {
        EdgePlan::Strip { profile_mm, .. } => {
            for w in profile_mm.windows(2) {
                let [[a, d], [b, e]] = [w[0], w[1]];
                if a == b {
                    if tip > 0. {
                        out.push(MemberLoad::auto(
                            s.beam,
                            [0., 0., -1.],
                            MemberLoadKind::Point {
                                a,
                                p: tip * (e - d).abs(),
                            },
                        ));
                    }
                    continue;
                }
                let w_tip = tip * (b - a).hypot(e - d) / (b - a);
                line(out, s.beam, a, b, q * d + w_tip, q * e + w_tip);
            }
        }
        EdgePlan::Corner {
            sides_mm: [x, y], ..
        } => {
            // 共有隅からの45度線で分ける。直交する自由辺のうち当該梁に近い部分は支持辺の終点に集まる。
            let short = x.min(*y);
            for support in &shape.supports {
                let [a, b] = support.range_mm;
                let knee = if (b - a).abs() <= short {
                    b
                } else {
                    a + (b - a).signum() * short
                };
                line(out, support.beam, a, knee, 0., q * short);
                if knee != b {
                    line(out, support.beam, knee, b, q * short + tip, q * short + tip);
                }
                if tip > 0. {
                    out.push(MemberLoad::auto(
                        support.beam,
                        [0., 0., -1.],
                        MemberLoadKind::Point {
                            a: b,
                            p: tip * short,
                        },
                    ));
                }
            }
        }
    }
    let area_mm2 = sepika_core::geom::polygon::area_xy(&shape.outline);
    let tip_mm = shape
        .free_tip
        .windows(2)
        .map(|w| sepika_core::geom::vec3::dist(w[0], w[1]))
        .sum::<f64>();
    let expected = q * area_mm2 + tip * tip_mm;
    let mut sum = 0.;
    for load in &out[first..] {
        let length_mm = model.member_length(&model.elements[load.elem.index()]);
        let (i, j) = crate::floor::simple_reactions(&load.kind, length_mm)?;
        sum += i + j;
    }
    if !expected.is_finite()
        || !sum.is_finite()
        || (sum - expected).abs() > 1e-8 * expected.abs().max(1.)
    {
        return Err(format!(
            "{} #{} の鉛直荷重の合計が一致しません",
            s.name(),
            s.beam.0
        ));
    }
    Ok(EdgeBasis {
        area_mm2,
        intensity_n_mm2: q,
        tip_mm,
        tip_n_mm: tip,
        total_n: expected,
    })
}
