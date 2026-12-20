use super::eccentricity::{center_of_rigidity, eccentricity, ColumnStiffness, Eccentricity};
use sepika_core::ids::{ElemId, StoryId};
use sepika_core::model::{
    wall_element_geometry, wall_is_seismic, AdditionalWall, ElementKind, FrameSectionUse, Model,
    WallStiffnessBasis,
};

#[derive(Clone, Debug, PartialEq)]
pub struct RigidityCase {
    pub center_mm: [f64; 2],
    pub stiffness_n_per_mm: [f64; 2],
    pub eccentricity: Eccentricity,
}

impl RigidityCase {
    fn calculate(cols: &[ColumnStiffness], gravity_mm: [f64; 2]) -> Result<Self, String> {
        let center_mm = center_of_rigidity(cols)?;
        Ok(Self {
            center_mm,
            stiffness_n_per_mm: [
                cols.iter().map(|c| c.dx).sum(),
                cols.iter().map(|c| c.dy).sum(),
            ],
            eccentricity: eccentricity(cols, gravity_mm, center_mm)?,
        })
    }
}

#[derive(Clone, Debug, PartialEq)]
pub struct RigidityCases {
    pub gravity_mm: [f64; 2],
    pub bare: RigidityCase,
    pub added: RigidityCase,
}

fn overlaps([a, b]: [[f64; 2]; 2], [c, d]: [[f64; 2]; 2], axis: usize) -> bool {
    let cross = 1 - axis;
    let tol = sepika_core::model::DIAPHRAGM_LEVEL_TOL_MM;
    (a[cross] - c[cross]).abs() <= tol
        && (a[cross] - d[cross]).abs() <= tol
        && a[axis].min(b[axis]).max(c[axis].min(d[axis]))
            < a[axis].max(b[axis]).min(c[axis].max(d[axis]))
}

fn wall_input(model: &Model, i: usize, w: &AdditionalWall) -> Result<(usize, f64), String> {
    let ends = [w.start_mm, w.end_mm];
    let [a, b] = ends;
    if ends.iter().flatten().any(|v| !v.is_finite())
        || !(w.thickness_mm > 0. && w.thickness_mm.is_finite())
    {
        return Err("厚さまたは座標が不正です".into());
    }
    let axis = match (a[0] == b[0], a[1] == b[1]) {
        (false, true) => 0,
        (true, false) => 1,
        _ => return Err("長さが正のXまたはY方向の壁区間を指定してください".into()),
    };
    if model.stress_cfg.irregularity.walls[..i]
        .iter()
        .any(|other| other.story == w.story && overlaps(ends, [other.start_mm, other.end_mm], axis))
    {
        return Err("別途加算する壁区間が重複しています".into());
    }
    let layer = super::story_columns::story_layer(model, w.story).ok_or("対象層がありません")?;
    if !super::story_metrics::is_above_ground(&layer) {
        return Err("地上層を指定してください".into());
    }
    for e in model
        .elements
        .iter()
        .filter(|e| e.kind == ElementKind::Wall && wall_is_seismic(e, model))
    {
        let g = wall_element_geometry(e, model).ok_or("耐震壁の位置を確認できません")?;
        if g.bottom_center[2] < layer.top_sl_mm
            && g.top_center[2] > layer.bottom_sl_mm
            && overlaps(
                ends,
                g.bottom.map(|id| {
                    let [x, y, _] = model.nodes[id.index()].coord;
                    [x, y]
                }),
                axis,
            )
        {
            return Err(format!("耐震壁{}と重複します", e.id.0));
        }
    }
    let unit = match w.stiffness {
        WallStiffnessBasis::Column { element, factor } => {
            let section = model
                .element(element)
                .filter(|e| e.kind == ElementKind::Beam)
                .and_then(|e| model.element_section(e))
                .filter(|s| s.frame_use == Some(FrameSectionUse::Column))
                .ok_or("基準柱を確認できません")?;
            if !super::story_columns::analysis_story_columns(model, w.story)?
                .iter()
                .any(|c| c.segments.last() == Some(&element))
            {
                return Err("基準柱が対象層の切断面にありません".into());
            }
            if !factor.is_finite() || factor < 1. || !section.area.is_finite() || section.area <= 0.
            {
                return Err("倍率は1以上、基準柱断面積は正の有限値としてください".into());
            }
            factor / section.area
        }
        WallStiffnessBasis::UnitArea { n_per_mm3 } => n_per_mm3,
    };
    let k = unit * (b[axis] - a[axis]).abs() * w.thickness_mm;
    if !k.is_finite() || k <= 0. {
        return Err("加算剛性が正の有限値ではありません".into());
    }
    Ok((axis, k))
}

/// 準備計算時に壁の重複、層、基準柱、入力値を検証する。
pub fn validate_additional_walls(model: &Model) -> Result<(), String> {
    let walls = &model.stress_cfg.irregularity.walls;
    if walls.is_empty() {
        return Ok(());
    }
    let expanded = sepika_core::wall_expand::with_wall_elements(model);
    for (i, w) in walls.iter().enumerate() {
        wall_input(&expanded, i, w).map_err(|reason| format!("加算雑壁{}: {reason}", i + 1))?;
    }
    Ok(())
}

fn wall(
    model: &Model,
    i: usize,
    w: &AdditionalWall,
    columns: &[(ElemId, ColumnStiffness)],
) -> Result<ColumnStiffness, String> {
    let [a, b] = [w.start_mm, w.end_mm];
    let (axis, scale) = wall_input(model, i, w)?;
    let k = match w.stiffness {
        WallStiffnessBasis::Column { element, .. } => {
            let (_, c) = columns
                .iter()
                .find(|(id, _)| *id == element)
                .ok_or("基準柱の水平剛性がありません")?;
            scale * [c.dx, c.dy][axis]
        }
        WallStiffnessBasis::UnitArea { .. } => scale,
    };
    if !k.is_finite() || k <= 0. {
        return Err("基準柱から正の有限な水平剛性が求まりません".into());
    }
    let mut values = [0.; 2];
    values[axis] = k;
    Ok(ColumnStiffness {
        pos: [0, 1].map(|j| (a[j] + b[j]) * 0.5),
        dx: values[0],
        dy: values[1],
    })
}

pub(super) fn evaluate(
    model: &Model,
    story: StoryId,
    gravity_mm: [f64; 2],
    columns: &[(ElemId, ColumnStiffness)],
) -> Result<RigidityCases, String> {
    let mut cols: Vec<_> = columns.iter().map(|(_, c)| *c).collect();
    let bare = RigidityCase::calculate(&cols, gravity_mm)?;
    let mut added = bare.clone();
    for (i, w) in model.stress_cfg.irregularity.walls.iter().enumerate() {
        if w.story == story {
            cols.push(
                wall(model, i, w, columns)
                    .map_err(|reason| format!("加算雑壁{}: {reason}", i + 1))?,
            );
        }
    }
    if cols.len() > columns.len() {
        added = RigidityCase::calculate(&cols, gravity_mm)?;
    }
    Ok(RigidityCases {
        gravity_mm,
        bare,
        added,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::secondary::eccentricity::test_support::build_symmetric_frame;
    #[test]
    fn unit_area_moves_only_the_transverse_center_and_updates_torsion() {
        let (mut m, story) = build_symmetric_frame(None);
        let cols = [
            (
                ElemId(0),
                ColumnStiffness {
                    pos: [0., 0.],
                    dx: 1000.,
                    dy: 1000.,
                },
            ),
            (
                ElemId(1),
                ColumnStiffness {
                    pos: [6000., 6000.],
                    dx: 1000.,
                    dy: 1000.,
                },
            ),
        ];
        m.stress_cfg.irregularity.walls.push(AdditionalWall {
            story,
            start_mm: [2000., 0.],
            end_mm: [4000., 0.],
            thickness_mm: 100.,
            stiffness: WallStiffnessBasis::UnitArea { n_per_mm3: 0.01 },
        });
        let pair = evaluate(&m, story, [3000.; 2], &cols).unwrap();
        assert_eq!(pair.bare.center_mm, [3000.; 2]);
        assert_eq!(pair.added.center_mm, [3000., 1500.]);
        assert_eq!(pair.added.stiffness_n_per_mm, [4000., 2000.]);
        assert_eq!(pair.added.eccentricity.kr, 45_000_000_000.);
        assert_eq!(pair.added.eccentricity.re_y, Ok(0.));
        for end in [[2000., 0.], [2001., 100.], [f64::NAN, 0.]] {
            m.stress_cfg.irregularity.walls[0].end_mm = end;
            assert!(validate_additional_walls(&m).is_err());
        }
    }
}
