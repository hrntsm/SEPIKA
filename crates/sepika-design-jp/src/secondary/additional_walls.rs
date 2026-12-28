use super::eccentricity::{center_of_rigidity, eccentricity, ColumnStiffness, Eccentricity};
use sepika_core::ids::{ElemId, StoryId};
use sepika_core::model::{
    wall_element_geometry, wall_is_seismic, AdditionalWall, ElementKind, FrameSectionUse, Model,
    WallStiffnessBasis,
};

#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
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

#[derive(Clone, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct RigidityCases {
    pub gravity_mm: [f64; 2],
    pub bare: RigidityCase,
    pub added: RigidityCase,
    /// 方向別の偏心率を採用する際に確認が必要な連成の要因。
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub coupling_warning: Option<String>,
}

fn overlaps([a, b]: [[f64; 2]; 2], [c, d]: [[f64; 2]; 2], axis: usize) -> bool {
    let cross = 1 - axis;
    let tol = sepika_core::model::DIAPHRAGM_LEVEL_TOL_MM;
    (a[cross] - c[cross]).abs() <= tol
        && (a[cross] - d[cross]).abs() <= tol
        && a[axis].min(b[axis]).max(c[axis].min(d[axis]))
            < a[axis].max(b[axis]).min(c[axis].max(d[axis]))
}

fn wall_input(
    model: &Model,
    previous: &[AdditionalWall],
    w: &AdditionalWall,
) -> Result<(usize, f64), String> {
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
    if previous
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

pub(super) fn for_metrics(model: &Model) -> Vec<AdditionalWall> {
    let piers = if model.stress_cfg.irregularity.opening_piers.is_empty() {
        Vec::new()
    } else {
        super::opening_piers::opening_piers(model)
    };
    resolved(model, &piers)
}

fn resolved(model: &Model, piers: &[super::opening_piers::OpeningPier]) -> Vec<AdditionalWall> {
    let cfg = &model.stress_cfg.irregularity;
    let mut walls = cfg.walls.clone();
    walls.extend(piers.iter().filter_map(|p| {
        Some(AdditionalWall {
            story: p.story,
            start_mm: p.start_mm,
            end_mm: p.end_mm,
            thickness_mm: p.thickness_mm,
            stiffness: *cfg.opening_piers.get(&p.story)?,
        })
    }));
    walls
}

/// 加算区間と指定層を検証し、方立て壁の認識結果を準備計算に返す。
pub fn validate_additional_walls(
    model: &Model,
) -> Result<Vec<sepika_core::diagnostic::Diagnostic>, String> {
    use sepika_core::diagnostic::{DiagSeverity, Diagnostic};
    let cfg = &model.stress_cfg.irregularity;
    let expanded = sepika_core::wall_expand::with_wall_elements(model);
    let piers = super::opening_piers::opening_piers(&expanded);
    let walls = resolved(model, &piers);
    let mut notices = Vec::new();
    for story in cfg.opening_piers.keys() {
        if !piers.iter().any(|p| p.story == *story) {
            notices.push(Diagnostic::warning("D07000",format!("上端階ID {}: 加算対象の方立て壁がありません。開口・梁際スリット・層の設定を確認してください。",story.0)).at(format!("上端階 {}",story.0)));
        }
    }
    for layer in model.layers() {
        let count = piers.iter().filter(|p| p.story == layer.top).count();
        if count == 0 {
            continue;
        }
        let status = if cfg.opening_piers.contains_key(&layer.top) {
            "偏心率・剛性率に別途加算"
        } else {
            "加算条件未指定のため自動加算なし"
        };
        notices.push(
            Diagnostic::new(
                "D07001",
                DiagSeverity::Info,
                format!("{}: 方立て壁{count}区間を認識。{status}。", layer.name),
            )
            .at(layer.name.clone()),
        );
    }
    if !piers.is_empty() {
        notices.push(Diagnostic::warning("D07002","方立て壁は独立した解析部材にしていません。重量は壁版で計上します。上下剛接の場合、周辺柱・梁への付加応力を別途確認してください。ルート1・2-1の許容応力度設計で重量以外を無視する場合は、Awに算入できない壁か確認してください。"));
    }
    for (i, w) in walls.iter().enumerate() {
        wall_input(&expanded, &walls[..i], w)
            .map_err(|reason| format!("加算雑壁{}: {reason}", i + 1))?;
    }
    Ok(notices)
}

fn wall(
    model: &Model,
    previous: &[AdditionalWall],
    w: &AdditionalWall,
    columns: &[(ElemId, ColumnStiffness)],
) -> Result<ColumnStiffness, String> {
    let [a, b] = [w.start_mm, w.end_mm];
    let (axis, scale) = wall_input(model, previous, w)?;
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
    walls: &[AdditionalWall],
    story: StoryId,
    gravity_mm: [f64; 2],
    columns: &[(ElemId, ColumnStiffness)],
    coupling_warning: Option<String>,
) -> Result<RigidityCases, String> {
    let mut cols: Vec<_> = columns.iter().map(|(_, c)| *c).collect();
    let bare = RigidityCase::calculate(&cols, gravity_mm)?;
    let mut added = bare.clone();
    for (i, w) in walls.iter().enumerate() {
        if w.story == story {
            cols.push(
                wall(model, &walls[..i], w, columns)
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
        coupling_warning,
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
        let pair = evaluate(
            &m,
            &m.stress_cfg.irregularity.walls,
            story,
            [3000.; 2],
            &cols,
            None,
        )
        .unwrap();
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
