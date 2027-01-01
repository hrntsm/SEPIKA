use super::attached_strips;
use sepika_core::{
    ids::WallPlateId,
    model::{ElementData, Material, Model, Section},
    section_shape::{SectionShape, WallBar},
};

/// 本体中心からの局所 y・z 座標 \[mm\]。壁筋の向きは部材軸に対するもの。
pub struct RcAttachedStrip<'a> {
    pub plate: WallPlateId,
    pub plane: usize,
    pub start_mm: f64,
    pub end_mm: f64,
    pub thickness_mm: f64,
    pub axial: WallBar,
    pub transverse: WallBar,
    pub axial_material: Option<&'a Material>,
    pub transverse_material: Option<&'a Material>,
}

#[derive(Default)]
pub struct RcAttachments<'a> {
    pub strips: Vec<RcAttachedStrip<'a>>,
    /// 壁が本体面まで開口して張出しがなくても、内法の照査には開口寸法 \[mm\] が必要。
    pub openings: Vec<(WallPlateId, usize, Option<f64>)>,
}

/// 矩形RC柱梁と一体の壁。端指定時はその端のスリットを除き、未指定時は両端が切れた壁を除く。
pub fn rc_attachments<'a>(
    model: &'a Model,
    data: &ElementData,
    sec: &Section,
    end: Option<usize>,
) -> Result<RcAttachments<'a>, String> {
    let (b, d, column) = match sec.shape.as_ref() {
        Some(SectionShape::RcColumnRect { b, d, .. }) => (*b, *d, true),
        Some(SectionShape::RcBeamRect { b, d, .. }) => (*b, *d, false),
        _ => return Ok(RcAttachments::default()),
    };
    if end.is_some_and(|i| i > 1) {
        return Err("端部位置は i 端または j 端を指定してください".into());
    }
    let mut result = RcAttachments::default();
    if model.wall_plates.is_empty() {
        return Ok(result);
    }
    for part in attached_strips(model, data, [d, b])? {
        if end.map_or(part.detached, |i| part.cut_at_end[i]) {
            continue;
        }
        let wall = model.wall_plate(part.plate).ok_or("壁版がありません")?;
        if end.is_none() {
            let opening_mm = wall
                .openings
                .iter()
                .map(|o| if column { o.height } else { o.width })
                .reduce(f64::min)
                .filter(|x| x.is_finite() && *x > 0.);
            result.openings.push((part.plate, part.plane, opening_mm));
        }
        if part.length_mm <= 0. {
            continue;
        }
        let section = model
            .wall_plate_section(wall)
            .ok_or("壁の断面がありません")?;
        let Some(SectionShape::RcWall { thickness, bars }) = section.shape.as_ref() else {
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
        let directions = [
            (bars.vertical, section.rebar_material),
            (bars.horizontal, section.shear_rebar_material),
        ];
        let [(axial, along), (transverse, across)] = if column {
            directions
        } else {
            [directions[1], directions[0]]
        };
        let start_mm = part.projection.signum() * [d, b][part.plane] / 2.;
        let end_mm = start_mm + part.projection.signum() * part.length_mm;
        if result
            .strips
            .iter()
            .any(|s: &RcAttachedStrip| s.plane == part.plane && s.start_mm == start_mm)
        {
            return Err("同じ面に複数の壁が重なるため壁付き断面を確認できません".into());
        }
        result.strips.push(RcAttachedStrip {
            plate: part.plate,
            plane: part.plane,
            start_mm,
            end_mm,
            thickness_mm: *thickness,
            axial,
            transverse,
            axial_material: along.and_then(|id| model.materials.get(id.index())),
            transverse_material: across.and_then(|id| model.materials.get(id.index())),
        });
    }
    Ok(result)
}
