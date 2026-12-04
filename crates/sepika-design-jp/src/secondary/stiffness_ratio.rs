//! 上下階SL節点の層間変位と、応答比較用の重心位置変位を算定する。
//! 設計用の剛性率Rsには、剛床の回転を拘束した専用解析の並進変位を用いる。

use std::borrow::Cow;
use std::collections::HashSet;

use sepika_core::ids::{ElemId, NodeId, StoryId, WallPlateId};
use sepika_core::model::{wall_element_geometry, wall_is_seismic, ElementKind, Model};
use sepika_core::wall_expand::{expand_wall_elements, model_has_wall_plates_to_expand};

use super::story_columns::{drift_story_columns, story_layer, StoryColumn};

/// 柱 1 本の層間変位（加力方向）。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ColumnDrift {
    pub elem: ElemId,
    /// 柱頭の平面位置 (x, y) `[mm]`。
    pub pos: [f64; 2],
    /// 層間変位 δ = |上端床変位 − 下端床変位| `[mm]`（加力方向の水平成分）。
    pub drift: f64,
}

/// 上下階SLを結ぶ非分岐柱の水平変位差の絶対値 `[mm]` を返す。
/// `disp` は節点ID順、`dir` は0=X・1=Y。対象変位の欠測・非有限値はErr。
/// 対象柱のいずれかで上下階SL間の区間を一意に特定できない場合は層全体をErrとする。
pub fn column_drifts(
    model: &Model,
    disp: &[[f64; 6]],
    dir: usize,
    story: StoryId,
) -> Result<Vec<ColumnDrift>, String> {
    if dir > 1 {
        return Err(format!("層間変形角: 水平方向{dir}が不正です"));
    }
    drift_story_columns(model, story)?
        .into_iter()
        .map(|col| evaluate_column_drift(model, disp, dir, &col))
        .collect()
}

fn evaluate_column_drift(
    model: &Model,
    disp: &[[f64; 6]],
    dir: usize,
    col: &StoryColumn,
) -> Result<ColumnDrift, String> {
    let top = &model.nodes[col.top.index()];
    let displacement = |node: NodeId| {
        disp.get(node.index())
            .map(|u| u[dir])
            .filter(|u| u.is_finite())
            .ok_or_else(|| {
                format!(
                    "柱{} 節点{}の変位が欠落又は非有限です",
                    col.top_elem.0, node.0
                )
            })
    };
    let drift = (displacement(col.top)? - displacement(col.bottom)?).abs();
    if !drift.is_finite() {
        return Err(format!("柱{}の変位差が非有限です", col.top_elem.0));
    }
    Ok(ColumnDrift {
        elem: col.top_elem,
        pos: [top.coord[0], top.coord[1]],
        drift,
    })
}

/// 最大柱層間変位 `[mm]` と同じ対象のID・柱頭位置を返す。
/// 対象なしはOk(None)、対象変位・接続の不整合はErr。
pub fn max_column_drift(
    model: &Model,
    disp: &[[f64; 6]],
    dir: usize,
    story: StoryId,
) -> Result<Option<ColumnDrift>, String> {
    Ok(column_drifts(model, disp, dir, story)?
        .into_iter()
        .max_by(|a, b| a.drift.total_cmp(&b.drift)))
}

/// 最大層間変位を与える柱または耐震壁端。
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DriftTarget {
    Column(ElemId),
    /// 壁要素・生成元の壁版と、壁要素の幾何で対応付けた辺の番号（0・1）。
    WallEdge {
        wall: ElemId,
        plate: Option<WallPlateId>,
        edge: usize,
    },
}

/// 最大層間変位と同じ対象の位置およびID。
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MemberDrift {
    pub target: DriftTarget,
    /// 上端節点の平面位置 (x, y) `[mm]`。
    pub pos: [f64; 2],
    /// 上下SL節点の加力方向の水平変位差の絶対値 `[mm]`。
    pub drift: f64,
}

/// 算定できた対象の最大値と、別途照査が必要な壁端の診断。
#[derive(Debug, Default, PartialEq)]
pub struct StoryDriftEvaluation {
    pub maximum: Option<MemberDrift>,
    pub separate_checks: Vec<String>,
}

/// 指定層の柱および耐震壁端の最大層間変位 `[mm]` を返す。
/// `disp` は節点ID順、`dir` は0=X・1=Y。柱の接続・変位の不整合はErr。
pub fn max_story_drift(
    model: &Model,
    disp: &[[f64; 6]],
    dir: usize,
    story: StoryId,
) -> Result<StoryDriftEvaluation, String> {
    if dir > 1 {
        return Err(format!("層間変形角: 水平方向{dir}が不正です"));
    }
    let Some(layer) = story_layer(model, story) else {
        return Err(format!("上端階{}の上下階SL又はFL間高さが不正です", story.0));
    };
    let columns = drift_story_columns(model, story)?;
    let mut column_ends = HashSet::new();
    let mut evaluation = StoryDriftEvaluation::default();
    for column in columns {
        let drift = evaluate_column_drift(model, disp, dir, &column)?;
        column_ends.insert((column.bottom, column.top));
        if evaluation
            .maximum
            .is_none_or(|max| max.drift <= drift.drift)
        {
            evaluation.maximum = Some(MemberDrift {
                target: DriftTarget::Column(drift.elem),
                pos: drift.pos,
                drift: drift.drift,
            });
        }
    }
    let wall_model =
        if model.generated_wall_origins.is_empty() && model_has_wall_plates_to_expand(model) {
            Cow::Owned(expand_wall_elements(model).0)
        } else {
            Cow::Borrowed(model)
        };
    let story_label = format!("上端階{}", story.0);
    for wall in wall_model
        .elements
        .iter()
        .filter(|wall| wall.kind == ElementKind::Wall)
    {
        let (mut min_z, mut max_z) = (f64::INFINITY, f64::NEG_INFINITY);
        for node in wall.nodes.iter().take(4) {
            if let Some(node) = wall_model.nodes.get(node.index()) {
                min_z = min_z.min(node.coord[2]);
                max_z = max_z.max(node.coord[2]);
            }
        }
        if max_z.is_finite()
            && (max_z <= layer.bottom_sl_mm
                || min_z >= layer.top_sl_mm
                || model.on_diaphragm_level(layer.bottom, max_z)
                || model.on_diaphragm_level(layer.top, min_z))
        {
            continue;
        }
        let plate = wall_model.generated_wall_origins.get(&wall.id).copied();
        let label = || match plate {
            Some(plate) => format!("壁版{}", plate.0),
            None => format!("壁要素{}", wall.id.0),
        };
        let Some(geometry) = wall_element_geometry(wall, &wall_model) else {
            evaluation.separate_checks.push(format!(
                "{story_label} {}: 壁端の対応を特定できません",
                label()
            ));
            continue;
        };
        if !wall_is_seismic(wall, &wall_model) {
            continue;
        }
        for (edge, (bottom, top)) in geometry.bottom.into_iter().zip(geometry.top).enumerate() {
            if column_ends.contains(&(bottom, top)) {
                continue;
            }
            let bottom_node = &wall_model.nodes[bottom.index()];
            let top_node = &wall_model.nodes[top.index()];
            if !model.on_diaphragm_level(layer.bottom, bottom_node.coord[2])
                || !model.on_diaphragm_level(layer.top, top_node.coord[2])
            {
                evaluation.separate_checks.push(format!(
                    "{story_label} {} 辺{}: 上下階SLの接合節点を特定できません",
                    label(),
                    edge + 1
                ));
                continue;
            }
            let drift = disp
                .get(top.index())
                .zip(disp.get(bottom.index()))
                .map(|(top, bottom)| (top[dir] - bottom[dir]).abs())
                .filter(|drift| drift.is_finite());
            let Some(drift) = drift else {
                evaluation.separate_checks.push(format!(
                    "{story_label} {} 辺{}: 変位が欠落又は非有限です",
                    label(),
                    edge + 1
                ));
                continue;
            };
            if evaluation.maximum.is_none_or(|max| max.drift < drift) {
                evaluation.maximum = Some(MemberDrift {
                    target: DriftTarget::WallEdge {
                        wall: wall.id,
                        plate,
                        edge,
                    },
                    pos: [top_node.coord[0], top_node.coord[1]],
                    drift,
                });
            }
        }
    }
    Ok(evaluation)
}

/// 応答比較用に、指定階のSL節点の水平変位の質量加重平均 `[mm]` を返す。
/// 質量未定義の節点は重み0とし、総質量が0の場合は単純平均を用いる。
/// `dir` は0=X・1=Y。階・質量・変位の不整合はErr。
pub fn cog_horizontal_disp(
    model: &Model,
    disp: &[[f64; 6]],
    dir: usize,
    story: StoryId,
) -> Result<f64, String> {
    if dir > 1 || !model.stories.iter().any(|s| s.id == story) {
        return Err(format!(
            "重心位置変位: 階{}又は加力方向{}が不正です",
            story.0, dir
        ));
    }
    let nodes = model
        .nodes
        .iter()
        .filter(|n| n.story == Some(story) && model.on_diaphragm_level(story, n.coord[2]));
    let mut node_count = 0;
    let mut total_mass = 0.0;
    let mut weighted_disp = 0.0;
    let mut sum_disp = 0.0;
    for node in nodes {
        node_count += 1;
        let mass = node.mass.map(|m| m[0]).unwrap_or(0.0);
        let u = disp.get(node.id.index()).ok_or_else(|| {
            format!(
                "重心位置変位: 階{}の節点{}の変位がありません",
                story.0, node.id.0
            )
        })?[dir];
        if !mass.is_finite() || mass < 0.0 || !u.is_finite() {
            return Err(format!(
                "重心位置変位: 階{}の節点{}の質量又は変位が不正です",
                story.0, node.id.0
            ));
        }
        total_mass += mass;
        weighted_disp += mass * u;
        sum_disp += u;
    }
    if node_count == 0 {
        return Err(format!(
            "重心位置変位: 階{}の床レベルに節点がありません",
            story.0
        ));
    }
    let result = if total_mass > 0.0 {
        weighted_disp / total_mass
    } else {
        sum_disp / node_count as f64
    };
    if !total_mass.is_finite() || !weighted_disp.is_finite() || !result.is_finite() {
        return Err(format!("重心位置変位: 階{}の変位を算定できません", story.0));
    }
    Ok(result)
}

/// 応答比較用に、上下階の重心位置の水平変位差の絶対値 `[mm]` を下層から上層の順で返す。
/// dir は 0=X・1=Y。階対応・必要節点変位の欠損、不正値・演算不能は Err。
pub fn cog_story_drifts(model: &Model, disp: &[[f64; 6]], dir: usize) -> Result<Vec<f64>, String> {
    let layers = model.layers();
    if dir > 1 || layers.is_empty() {
        return Err("重心位置の層間変位: 層又は水平加力方向がありません".into());
    }
    let mut previous_top = None;
    layers
        .into_iter()
        .map(|layer| {
            let top = cog_horizontal_disp(model, disp, dir, layer.top)?;
            let bottom = match previous_top {
                Some((story, value)) if story == layer.bottom => value,
                _ => cog_horizontal_disp(model, disp, dir, layer.bottom)?,
            };
            previous_top = Some((layer.top, top));
            let drift = (top - bottom).abs();
            if !drift.is_finite() {
                Err(format!(
                    "重心位置の層間変位: 上端階{}の変位差を算定できません",
                    layer.top.0
                ))
            } else {
                Ok(drift)
            }
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use sepika_core::dof::Dof6Mask;
    use sepika_core::ids::{ElemId, NodeId, SectionId, WallRegionId};
    use sepika_core::model::{
        ElementData, ElementKind, EndCondition, ForceRegime, FrameSectionUse, LocalAxis, Node,
        RigidZone, Section, Story, WallPlate, WallRegion,
    };
    use sepika_core::section_shape::SectionShape;
    use smallvec::SmallVec;

    /// 1 層 3 本柱（2 本鉛直・1 本斜め）のテストモデル。
    /// 柱1: (0,0), 柱2: (6000,0), 斜め柱: 脚(3000,0)→頭(3000+1500,0)。
    /// 1 層モデル。層の上端の階は `StoryId(1)`（`StoryId(0)` は基部の床。
    /// 階は床であり、その先頭が基部であることが `Model::layers` の不変条件）。
    fn build_model() -> (Model, StoryId) {
        let base = StoryId(0);
        let s0 = StoryId(1);
        let mut nodes = Vec::new();
        let feet = [[0.0, 0.0], [6000.0, 0.0], [3000.0, 0.0]];
        for (i, &[x, y]) in feet.iter().enumerate() {
            nodes.push(Node {
                id: NodeId(i as u32),
                coord: [x, y, 0.0],
                restraint: Dof6Mask::FIXED,
                mass: None,
                story: Some(base),
                support_spring: None,
            });
        }
        let heads = [[0.0, 0.0], [6000.0, 0.0], [4500.0, 0.0]];
        let masses = [2.0, 1.0, 1.0];
        for (i, &[x, y]) in heads.iter().enumerate() {
            nodes.push(Node {
                id: NodeId((i + 3) as u32),
                coord: [x, y, 3000.0],
                restraint: Dof6Mask::FREE,
                mass: Some([masses[i], masses[i], masses[i], 0.0, 0.0, 0.0]),
                story: Some(s0),
                support_spring: None,
            });
        }
        let elements: Vec<ElementData> = (0..3)
            .map(|i| ElementData {
                id: ElemId(i as u32),
                kind: ElementKind::Beam,
                nodes: {
                    let mut v: SmallVec<[NodeId; 8]> = SmallVec::new();
                    v.push(NodeId(i as u32));
                    v.push(NodeId((i + 3) as u32));
                    v
                },
                section: Some(SectionId(0)),
                local_axis: LocalAxis {
                    ref_vector: [0.0, 1.0, 0.0],
                },
                end_cond: [EndCondition::Fixed, EndCondition::Fixed],
                force_regime: ForceRegime::default(),
                rigid_zone: RigidZone::default(),
                end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
                plastic_zone: None,
                spring: None,
            })
            .collect();
        let base_story = Story {
            wall_weights: Vec::new(),
            id: base,
            name: "1F".to_string(),
            elevation: Some(0.0),
            sl_offset_mm: Some(0.0),
            node_ids: vec![NodeId(0), NodeId(1), NodeId(2)],
            seismic_weight: None,
            weight_override: None,
            structure: Default::default(),
            level_kind: Default::default(),
            dynamic_mass: None,
            standard_floor_load: None,
            column_finish_area_weight: 0.0,
            fireproof: Default::default(),
        };
        let story = Story {
            wall_weights: Vec::new(),
            id: s0,
            name: "2F".to_string(),
            elevation: Some(3000.0),
            sl_offset_mm: Some(0.0),
            node_ids: vec![NodeId(3), NodeId(4), NodeId(5)],
            seismic_weight: None,
            weight_override: None,
            structure: Default::default(),
            level_kind: Default::default(),
            dynamic_mass: None,
            standard_floor_load: None,
            column_finish_area_weight: 0.0,
            fireproof: Default::default(),
        };
        let model = Model {
            nodes,
            elements,
            sections: vec![{
                let mut section = Section::zero(SectionId(0), "C".into());
                section.frame_use = Some(FrameSectionUse::Column);
                section
            }],
            stories: vec![base_story, story],
            ..Default::default()
        };
        (model, s0)
    }

    /// 変位場: 柱頭 X 変位 = [10, 20, 15]、柱脚 0。
    fn disp_field() -> Vec<[f64; 6]> {
        let mut d = vec![[0.0; 6]; 6];
        d[3][0] = 10.0;
        d[4][0] = 20.0;
        d[5][0] = 15.0;
        d
    }

    #[test]
    fn test_max_column_drift_includes_inclined() {
        let (model, s0) = build_model();
        let disp = disp_field();
        let drifts = column_drifts(&model, &disp, 0, s0).unwrap();

        assert_eq!(drifts.len(), 3);
        let max = max_column_drift(&model, &disp, 0, s0).unwrap().unwrap();
        assert_eq!(max.elem, ElemId(1));
        assert!((max.drift - 20.0).abs() < 1e-12);
    }

    fn add_wall_without_side_columns(model: &mut Model, top_mm: f64) {
        for (id, x_mm, z_mm, story) in [
            (6, 0.0, 0.0, 0),
            (7, 6000.0, 0.0, 0),
            (8, 0.0, top_mm, 1),
            (9, 6000.0, top_mm, 1),
        ] {
            let mut node = model.nodes[story * 3].clone();
            node.id = NodeId(id);
            node.coord = [x_mm, 4000.0, z_mm];
            model.nodes.push(node);
            model.stories[story].node_ids.push(NodeId(id));
        }

        let mut girder_section = Section::zero(SectionId(1), "G".into());
        girder_section.frame_use = Some(FrameSectionUse::Girder);
        model.sections.push(girder_section);
        let mut wall_section = Section::zero(SectionId(2), "W".into());
        wall_section.shape = Some(SectionShape::RcWall {
            thickness: 180.0,
            ps: 0.0025,
            pwh_ratio: None,
            pwv_ratio: None,
        });
        model.sections.push(wall_section);

        for (id, nodes) in [(3, [6, 7]), (4, [8, 9])] {
            let mut girder = model.elements[0].clone();
            girder.id = ElemId(id);
            girder.section = Some(SectionId(1));
            girder.nodes = nodes.map(NodeId).into_iter().collect();
            model.elements.push(girder);
        }
        let mut wall = model.elements[0].clone();
        wall.id = ElemId(5);
        wall.kind = ElementKind::Wall;
        wall.section = Some(SectionId(2));
        wall.nodes = [8, 6, 9, 7].map(NodeId).into_iter().collect();
        model.elements.push(wall);
    }

    #[test]
    fn max_story_drift_can_be_governed_by_a_wall_without_side_columns() {
        let (mut model, story) = build_model();
        add_wall_without_side_columns(&mut model, 3000.0);
        let mut disp = disp_field();
        disp.resize(10, [0.0; 6]);
        disp[6][0] = 8.0;
        disp[7][0] = 7.0;
        disp[8][0] = 30.0;
        disp[9][0] = 35.0;

        let evaluated = max_story_drift(&model, &disp, 0, story).unwrap();
        assert_eq!(
            evaluated.maximum,
            Some(MemberDrift {
                target: DriftTarget::WallEdge {
                    wall: ElemId(5),
                    plate: None,
                    edge: 1
                },
                pos: [6000.0, 4000.0],
                drift: 28.0,
            })
        );
        assert!(evaluated.separate_checks.is_empty());

        let mut side_column = model.elements[0].clone();
        side_column.id = ElemId(6);
        side_column.nodes = [7, 9].map(NodeId).into_iter().collect();
        model.elements.push(side_column);
        let evaluated = max_story_drift(&model, &disp, 0, story).unwrap();
        assert_eq!(
            evaluated.maximum.unwrap().target,
            DriftTarget::Column(ElemId(6))
        );
        assert!(evaluated.separate_checks.is_empty());
    }

    #[test]
    fn wall_without_sl_connections_requires_separate_check() {
        let (mut model, story) = build_model();
        add_wall_without_side_columns(&mut model, 2800.0);
        let mut disp = disp_field();
        disp.resize(10, [0.0; 6]);
        disp[9][0] = 35.0;

        let evaluated = max_story_drift(&model, &disp, 0, story).unwrap();
        assert_eq!(
            evaluated.maximum.unwrap().target,
            DriftTarget::Column(ElemId(1))
        );
        assert_eq!(evaluated.separate_checks.len(), 2);
        assert!(evaluated
            .separate_checks
            .iter()
            .all(|reason| reason.contains("壁要素5") && reason.contains("上下階SL")));
    }

    #[test]
    fn max_story_drift_identifies_the_source_wall_plate() {
        let (mut model, story) = build_model();
        add_wall_without_side_columns(&mut model, 3000.0);
        model.elements.pop().unwrap();
        let boundary = [6, 7, 9, 8].map(NodeId);
        let plate = model.add_enclosed_wall_plate_from_nodes(
            &boundary,
            WallPlate {
                id: WallPlateId(0),
                section: Some(SectionId(2)),
                self_weight_shares: vec![],
                opening_weight: 0.0,
                openings: vec![],
                opening_height_uses_beam_tops: false,
                loads: vec![],
                slit: Default::default(),
                dl_support: None,
            },
        );
        model.wall_regions.push(WallRegion {
            id: WallRegionId(0),
            name: String::new(),
            boundary: boundary.to_vec(),
            wall_plate_ids: vec![plate],
            posts: vec![],
        });
        let mut disp = disp_field();
        disp.resize(10, [0.0; 6]);
        disp[9][0] = 35.0;

        let evaluated = max_story_drift(&model, &disp, 0, story).unwrap();
        let maximum = evaluated.maximum.unwrap();
        assert!(
            matches!(maximum.target, DriftTarget::WallEdge { plate: Some(source), .. } if source == plate)
        );
        assert_eq!(maximum.pos, [6000.0, 4000.0]);
        assert_eq!(maximum.drift, 35.0);
        assert!(evaluated.separate_checks.is_empty());
    }

    #[test]
    fn test_cog_disp_mass_weighted() {
        let (model, s0) = build_model();
        let disp = disp_field();
        // δg = (2·10 + 1·20 + 1·15) / 4 = 13.75（斜め柱の節点も質量として重心には寄与）
        let dg = cog_horizontal_disp(&model, &disp, 0, s0).unwrap();
        assert!((dg - 13.75).abs() < 1e-12, "δg={dg}");
        let drifts = cog_story_drifts(&model, &disp, 0).unwrap();
        assert_eq!(drifts.len(), 1);
        assert!((drifts[0] - 13.75).abs() < 1e-12);
    }

    #[test]
    fn test_cog_disp_unmassed_falls_back_to_average() {
        let (mut model, s0) = build_model();
        for n in &mut model.nodes {
            n.mass = None;
        }
        let disp = disp_field();
        let dg = cog_horizontal_disp(&model, &disp, 0, s0).unwrap();
        assert!((dg - 15.0).abs() < 1e-12, "単純平均 (10+20+15)/3, got {dg}");
    }

    #[test]
    fn fes718_cog_drift_rejects_missing_nonfinite_and_invalid_direction() {
        let (mut model, story) = build_model();
        let mut disp = disp_field();
        assert!(cog_story_drifts(&model, &disp[..5], 0).is_err());
        assert!(cog_story_drifts(&model, &disp, 2).is_err());
        assert!(cog_horizontal_disp(&model, &disp, 0, StoryId(99)).is_err());
        disp[3][0] = f64::NAN;
        assert!(cog_story_drifts(&model, &disp, 0).is_err());
        disp[3][0] = f64::INFINITY;
        assert!(cog_story_drifts(&model, &disp, 0).is_err());
        model.nodes.retain(|node| node.story != Some(story));
        assert!(cog_story_drifts(&model, &disp, 0).is_err());
    }

    /// 中間節点（z=2000）で 2 分割された 1 本柱（z=0, 2000, 4000）。
    fn build_split_column_model() -> (Model, StoryId) {
        let base = StoryId(0);
        let top_story = StoryId(1);
        let nodes = vec![
            Node {
                id: NodeId(0),
                coord: [0.0, 0.0, 0.0],
                restraint: Dof6Mask::FIXED,
                mass: None,
                story: Some(base),
                support_spring: None,
            },
            Node {
                id: NodeId(1),
                coord: [0.0, 0.0, 2000.0],
                restraint: Dof6Mask::FREE,
                mass: Some([1.0, 1.0, 1.0, 0.0, 0.0, 0.0]),
                story: Some(top_story),
                support_spring: None,
            },
            Node {
                id: NodeId(2),
                coord: [0.0, 0.0, 4000.0],
                restraint: Dof6Mask::FREE,
                mass: Some([1.0, 1.0, 1.0, 0.0, 0.0, 0.0]),
                story: Some(top_story),
                support_spring: None,
            },
        ];
        let mk_elem = |id: u32, n0: u32, n1: u32| ElementData {
            id: ElemId(id),
            kind: ElementKind::Beam,
            nodes: {
                let mut v: SmallVec<[NodeId; 8]> = SmallVec::new();
                v.push(NodeId(n0));
                v.push(NodeId(n1));
                v
            },
            section: Some(SectionId(0)),
            local_axis: LocalAxis {
                ref_vector: [0.0, 1.0, 0.0],
            },
            end_cond: [EndCondition::Fixed, EndCondition::Fixed],
            force_regime: ForceRegime::default(),
            rigid_zone: RigidZone::default(),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            plastic_zone: None,
            spring: None,
        };
        let elements = vec![mk_elem(0, 1, 2), mk_elem(1, 0, 1)];
        let base_story = Story {
            wall_weights: Vec::new(),
            id: base,
            name: "1F".to_string(),
            elevation: Some(0.0),
            sl_offset_mm: Some(0.0),
            node_ids: vec![NodeId(0)],
            seismic_weight: None,
            weight_override: None,
            structure: Default::default(),
            level_kind: Default::default(),
            dynamic_mass: None,
            standard_floor_load: None,
            column_finish_area_weight: 0.0,
            fireproof: Default::default(),
        };
        let top = Story {
            wall_weights: Vec::new(),
            id: top_story,
            name: "2F".to_string(),
            elevation: Some(4000.0),
            sl_offset_mm: Some(0.0),
            node_ids: vec![NodeId(2)],
            seismic_weight: None,
            weight_override: None,
            structure: Default::default(),
            level_kind: Default::default(),
            dynamic_mass: None,
            standard_floor_load: None,
            column_finish_area_weight: 0.0,
            fireproof: Default::default(),
        };
        let model = Model {
            nodes,
            elements,
            sections: vec![{
                let mut section = Section::zero(SectionId(0), "C".into());
                section.frame_use = Some(FrameSectionUse::Column);
                section
            }],
            stories: vec![base_story, top],
            ..Default::default()
        };
        (model, top_story)
    }

    /// 分割柱の層間変位は上下端床節点間 |u(上端)−u(下端)| であること。
    #[test]
    fn test_column_drift_uses_full_story_height_for_split_column() {
        let (model, top) = build_split_column_model();
        let mut disp = vec![[0.0; 6]; 3];
        disp[0][0] = 0.0;
        disp[1][0] = 6.0;
        disp[2][0] = 10.0;
        let drifts = column_drifts(&model, &disp, 0, top).unwrap();
        assert_eq!(drifts.len(), 1);
        assert!(
            (drifts[0].drift - 10.0).abs() < 1e-12,
            "層間変位は |10−0|=10、got {}",
            drifts[0].drift
        );
    }

    #[test]
    fn drift_1607_requires_unique_sl_ends_of_an_ordinary_split_column() {
        let (mut model, top) = build_split_column_model();
        model.stories[1].elevation = Some(3000.0);
        model.nodes[2].coord[2] = 3000.0;
        model.elements.swap(0, 1);
        model.elements[0].id = ElemId(0);
        model.elements[1].id = ElemId(1);
        let mut disp = [[0.0; 6]; 3];
        disp[1][0] = 18.0;
        disp[2][0] = 2.0;

        for (middle_mm, ambiguous_link) in [
            (2999.5, "上階SLの柱1"),
            (3000.5, "上階SLの柱1"),
            (0.5, "下階SLの柱0"),
        ] {
            model.nodes[1].coord[2] = middle_mm;
            let reason = column_drifts(&model, &disp, 0, top).unwrap_err();
            assert!(reason.contains(ambiguous_link), "{reason}");
            assert!(reason.contains("一意に特定できません"), "{reason}");
            assert_eq!(max_column_drift(&model, &disp, 0, top), Err(reason.clone()));
            assert_eq!(max_story_drift(&model, &disp, 0, top), Err(reason));
        }

        model.nodes[1].coord[2] = 1500.0;
        let expected = ColumnDrift {
            elem: ElemId(1),
            pos: [0.0, 0.0],
            drift: 2.0,
        };
        assert_eq!(column_drifts(&model, &disp, 0, top), Ok(vec![expected]));
        assert_eq!(max_column_drift(&model, &disp, 0, top), Ok(Some(expected)));
    }

    #[test]
    fn drift_1607_distinguishes_a_link_at_an_eligible_column_from_an_excluded_branch() {
        let (mut model, top) = build_split_column_model();
        for (id, z) in [(3, 3999.5), (4, 2500.0), (5, -4000.0)] {
            let mut node = model.nodes[1].clone();
            node.id = NodeId(id);
            node.coord[2] = z;
            model.nodes.push(node);
        }
        for (id, nodes) in [(2, [2, 3]), (3, [1, 4]), (4, [3, 5])] {
            let mut member = model.elements[0].clone();
            member.id = ElemId(id);
            member.nodes = nodes.map(NodeId).into_iter().collect();
            model.elements.push(member);
        }
        let disp = [[0.0; 6]; 6];
        assert_eq!(max_column_drift(&model, &disp, 0, top), Ok(None));

        model.elements.remove(3);
        let reason = max_column_drift(&model, &disp, 0, top).unwrap_err();
        assert!(reason.contains("上階SLの柱2"), "{reason}");
    }

    /// 重心変位は中間節点（床レベル外）の変位を混ぜないこと。
    #[test]
    fn test_cog_disp_excludes_mid_height_nodes() {
        let (model, top) = build_split_column_model();
        let mut disp = vec![[0.0; 6]; 3];
        disp[0][0] = 0.0;
        disp[1][0] = 100.0;
        disp[2][0] = 10.0;
        let dg = cog_horizontal_disp(&model, &disp, 0, top).unwrap();
        assert!(
            (dg - 10.0).abs() < 1e-12,
            "床レベル節点のみの平均 10、got {dg}"
        );
    }
}
