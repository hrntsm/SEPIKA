use super::story_metrics::is_above_ground;
use sepika_core::ids::{StoryId, WallPlateId};
use sepika_core::model::{
    is_rc_wall, opening_pier_ranges_mm, rc_wall_opening_unresolved_reason, wall_element_geometry,
    wall_is_framed, wall_is_seismic, Model, WallOpening, DIAPHRAGM_LEVEL_TOL_MM,
};

/// 地上の一層の上下梁に連続する開口間の方立て壁。座標は全体XY [mm]。
#[derive(Clone, Debug, PartialEq)]
pub struct OpeningPier {
    pub plate: WallPlateId,
    pub story: StoryId,
    pub start_mm: [f64; 2],
    pub end_mm: [f64; 2],
    pub thickness_mm: f64,
}

/// RC雑壁の開口水平投影から方立て壁を抽出する。耐震壁と梁際スリットは対象外。
pub fn opening_piers(model: &Model) -> Vec<OpeningPier> {
    if !model.wall_plates.iter().any(|p| p.openings.len() >= 2) {
        return Vec::new();
    }
    let model = sepika_core::wall_expand::with_wall_elements(model);
    let layers = model.layers();
    let mut result = Vec::new();
    for e in &model.elements {
        let Some(p) = model
            .generated_wall_origins
            .get(&e.id)
            .and_then(|&id| model.wall_plate(id))
        else {
            continue;
        };
        if p.openings.len() < 2
            || p.slit.beam_face.contains(&true)
            || !is_rc_wall(e, &model)
            || !wall_is_framed(e, &model)
            || wall_is_seismic(e, &model)
            || rc_wall_opening_unresolved_reason(e, &model).is_some()
        {
            continue;
        }
        let Some(g) = wall_element_geometry(e, &model) else {
            continue;
        };
        let [a, b] = g.bottom.map(|id| model.nodes[id.index()].coord);
        let [c, d] = g.top.map(|id| model.nodes[id.index()].coord);
        if (a[0] == b[0]) == (a[1] == b[1]) || a[..2] != c[..2] || b[..2] != d[..2] {
            continue;
        }
        let Some(layer) = layers.iter().find(|l| {
            is_above_ground(l)
                && [a, b]
                    .iter()
                    .all(|pt| (pt[2] - l.bottom_sl_mm).abs() <= DIAPHRAGM_LEVEL_TOL_MM)
                && [c, d]
                    .iter()
                    .all(|pt| (pt[2] - l.top_sl_mm).abs() <= DIAPHRAGM_LEVEL_TOL_MM)
        }) else {
            continue;
        };
        let Some(thickness_mm) = model.wall_plate_thickness(p) else {
            continue;
        };
        let Some(rects) = p
            .openings
            .iter()
            .map(WallOpening::rect)
            .collect::<Option<Vec<_>>>()
        else {
            continue;
        };
        if rects
            .iter()
            .any(|r| r[0] < 0. || r[1] < 0. || r[2] > g.lw || r[3] > g.h)
        {
            continue;
        }
        let xy = |s: f64| [a[0] + g.ex_bottom[0] * s, a[1] + g.ex_bottom[1] * s];
        for [lo, hi] in opening_pier_ranges_mm(&rects) {
            result.push(OpeningPier {
                plate: p.id,
                story: layer.top,
                start_mm: xy(lo),
                end_mm: xy(hi),
                thickness_mm,
            });
        }
    }
    result
}
