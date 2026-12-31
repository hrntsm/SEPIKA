//! 自重の荷重ケース内容の生成（標準構成では「DL」ケースへ同期される）。
//!
//! **地震用重量との関係:** 本内容を含む「DL」ケースを地震用重量の重力ケースに
//! 算入する場合、階の自動生成では密度からの自重直接算入を行わず、DL の設計自重を
//! 物理質量へ置換する `generate_stories_with_synced_self_weight` を使う
//! （密度から直接算入すると二重計上になる）。

use std::cell::OnceCell;
use std::collections::HashMap;

use sepika_core::adjacency::NodeAdjacency;
use sepika_core::ids::SlabId;
use sepika_core::model::{
    ElementData, FloorPlateAssignmentRegion, LoadCfg, MemberLoad, MemberLoadKind, Model, NodalLoad,
    PlateAssignment, ResolvedSlabPlacement, SupportBoundary, SupportMemberId,
};

use crate::story_gen::{enumerate_self_weight, SelfWeightItem};

mod beam_upstand;
mod girder_overlap;
pub(crate) use beam_upstand::indexed_upstand_segments;
pub use beam_upstand::{all_beam_upstand_segments, beam_upstand_segments, BeamUpstandSegment};
pub use girder_overlap::{girder_self_weight_breakdown, GirderSelfWeightBreakdown};
pub(crate) use girder_overlap::{indexed_girder_weight, secondary_design_loads};

pub(crate) struct BeamWeightIndex<'a> {
    model: &'a Model,
    pub(crate) adjacency: NodeAdjacency,
    contacts: HashMap<SupportMemberId, Vec<(&'a FloorPlateAssignmentRegion, &'a SupportBoundary)>>,
    placements: HashMap<SlabId, OnceCell<Result<ResolvedSlabPlacement, String>>>,
    intervals_mm: Vec<OnceCell<Result<[f64; 2], String>>>,
}

impl<'a> BeamWeightIndex<'a> {
    pub(crate) fn new(model: &'a Model) -> Self {
        let mut contacts = HashMap::new();
        let mut placements = HashMap::new();
        for region in &model.floor_assignment_regions.regions {
            if let PlateAssignment::Plate(id) = region.assignment {
                placements.entry(id).or_default();
            }
            for edge in &region.boundary {
                contacts
                    .entry(edge.support)
                    .or_insert_with(Vec::new)
                    .push((region, edge));
            }
        }
        Self {
            model,
            adjacency: NodeAdjacency::self_weight(model),
            contacts,
            placements,
            intervals_mm: vec![OnceCell::new(); model.elements.len()],
        }
    }

    fn contacts(
        &self,
        member: SupportMemberId,
    ) -> &[(&FloorPlateAssignmentRegion, &SupportBoundary)] {
        self.contacts
            .get(&member)
            .map(Vec::as_slice)
            .unwrap_or_default()
    }

    // 未使用の床板の入力不備を、先に検査する部材のエラーより先に返さない。
    fn placement(&self, id: SlabId) -> Result<&ResolvedSlabPlacement, String> {
        self.placements[&id]
            .get_or_init(|| self.model.resolved_slab_placement(id))
            .as_ref()
            .map_err(Clone::clone)
    }

    pub(crate) fn girder_interval_mm(&self, elem: &ElementData) -> Result<[f64; 2], String> {
        let resolve = || {
            sepika_core::face_distance::girder_self_weight_interval_with_adjacency(
                self.model,
                elem,
                &self.adjacency,
            )
        };
        let i = elem.id.index();
        if self
            .model
            .elements
            .get(i)
            .is_some_and(|e| std::ptr::eq(e, elem))
        {
            self.intervals_mm[i].get_or_init(resolve).clone()
        } else {
            resolve()
        }
    }
}

/// 同じモデルの嵩上げ区間と大梁自重内訳をこの順に求める。
pub fn beam_weight_details(
    model: &Model,
) -> Result<(Vec<BeamUpstandSegment>, Vec<GirderSelfWeightBreakdown>), String> {
    let weights = BeamWeightIndex::new(model);
    let upstands = beam_upstand::all_indexed_upstands(&weights)?;
    let girders = model
        .elements
        .iter()
        .filter(|e| !model.uses_damper_total_weight(e))
        .filter_map(|e| indexed_girder_weight(&weights, e).transpose())
        .collect::<Result<_, _>>()?;
    Ok((upstands, girders))
}

/// 重力方向（全体座標系 −Z）。
const DIR_DOWN: [f64; 3] = [0.0, 0.0, -1.0];

/// 自重の荷重ケース内容（節点荷重・部材荷重）を生成する。
///
/// - **柱（2 節点の鉛直 Beam）**: 上端節点へ `total/2`、下端節点へ
///   `total/2 + extra_bottom` の節点荷重（下端は z 座標が低い側）。`extra_bottom` は
///   下階柱なしの RC で基礎梁下面までを下端のみへ加える追加自重 `[N]`。
/// - **梁・ブレース（非柱の線材）**: 総重量（自重算定長・スラブ厚控除・仕上げ・
///   付加線重量を反映済み）を節点間全長で均した等分布荷重
///   `w = total/len [N/mm]`（dir = −Z）として与える。梁は自重による曲げ
///   （③梁自重による CMoQ 相当）を生じる。自重算定長の規則は
///   総量に反映済みであり、分布は全長均しとする（総量保存）。
///   K型ブレースの基準節点配分規則（地震用重量の集計規約）は応力解析には
///   適用せず、物理的な等分布のままとする。
/// - **二次部材（小梁・間柱）**: ここでは扱わない。逐次伝達（[`crate::cascade`]）が
///   床分配の辺荷重と一緒に受け持ち、主架構まで運ぶ。
/// - **ダンパー**: 入力総重量を両端節点へ 1/2 ずつの節点荷重とする。
/// - **囲まれた壁版**: 共通総量を明示DL方式・任意辺率で実支持梁へ伝える。
///   二次支持は床分配／逐次反力伝達が扱う。
///
/// 同一節点への荷重は 1 件の `NodalLoad` に合算して返す。
/// 壁属性の参照先が不正なら、入力種別と部材番号を含むエラーを返す。
pub fn self_weight_case_content(
    model: &Model,
    load_cfg: &LoadCfg,
) -> Result<(Vec<NodalLoad>, Vec<MemberLoad>), String> {
    self_weight_case_with_details(model, load_cfg, None)
}

/// 付加分を含む主架構線材の設計自重 [N、下向き正]。節点は元材の端番号順。
#[derive(Default, Debug)]
pub struct MemberWeight {
    pub ends_n: [f64; 2],
    pub line_n: f64,
    pub upstand_n: f64,
}

pub type MemberWeights = std::collections::BTreeMap<sepika_core::ids::ElemId, MemberWeight>;

/// 自重の節点集約前に元材の負担分を記録する。算定失敗時は記録を破棄すること。
pub fn self_weight_case_with_details(
    model: &Model,
    load_cfg: &LoadCfg,
    weights: Option<&mut MemberWeights>,
) -> Result<(Vec<NodalLoad>, Vec<MemberLoad>), String> {
    let (nodal, mut member) = frame_weights(model, load_cfg, weights, None)?;
    for plate in &model.wall_plates {
        model.wall_weight(plate)?;
        crate::wall_plate_load::dl_ratios(model, plate)?;
    }
    let wall = crate::wall_plate_load::distribute_enclosed_wall_plates(model)?;
    member.extend(wall_member_loads(model, &wall.primary)?);
    Ok((nodal, member))
}

pub(crate) fn wall_member_loads(
    model: &Model,
    primary: &[crate::floor::BeamLoad],
) -> Result<Vec<MemberLoad>, String> {
    let (nodal_wall, mut members_wall) = crate::slab_load::slab_load_case_content(model, primary);
    if !nodal_wall.is_empty() || members_wall.len() != primary.len() {
        return Err("壁自重を支持部材の分布荷重へ変換できません".into());
    }
    for load in &mut members_wall {
        load.source = sepika_core::model::LoadSource::WallSelfWeight;
    }
    Ok(members_wall)
}

pub(crate) fn frame_weights(
    model: &Model,
    load_cfg: &LoadCfg,
    mut weights: Option<&mut MemberWeights>,
    selected: Option<sepika_core::ids::ElemId>,
) -> Result<(Vec<NodalLoad>, Vec<MemberLoad>), String> {
    if let Some(map) = weights.as_deref_mut() {
        map.clear();
    }
    model.validate_wall_primary_materials()?;
    model
        .validate_wall_attr_refs()
        .map_err(|error| error.to_string())?;
    let mut node_force = vec![0.0_f64; model.nodes.len()];
    let mut node_moment = vec![[0.0; 3]; model.nodes.len()];
    let mut member: Vec<MemberLoad> = Vec::new();

    for item in enumerate_self_weight(model, load_cfg)? {
        if let Some(id) = selected {
            match &item {
                SelfWeightItem::Line { elem_idx, .. }
                | SelfWeightItem::Girder { elem_idx, .. }
                | SelfWeightItem::Upstand { elem_idx, .. }
                    if model.elements[*elem_idx].id == id => {}
                _ => continue,
            }
        }
        let first = member.len();
        let mut ends_n = [0.; 2];
        let mut upstand = false;
        let mut source = None;
        match item {
            SelfWeightItem::Node { node, weight_n } => node_force[node] += weight_n,
            SelfWeightItem::Girder {
                elem_idx, design, ..
            } => {
                member.push(MemberLoad::auto(
                    model.elements[elem_idx].id,
                    DIR_DOWN,
                    design,
                ));
            }
            SelfWeightItem::Upstand { elem_idx, segments } => {
                upstand = true;
                member.extend(
                    segments
                        .into_iter()
                        .filter(|segment| segment.design_weight_n > 0.0)
                        .map(|segment| {
                            MemberLoad::auto(
                                model.elements[elem_idx].id,
                                DIR_DOWN,
                                segment.design_load,
                            )
                        }),
                );
            }
            SelfWeightItem::Line {
                elem_idx,
                load,
                extra_bottom_load,
                is_column,
                ..
            } => {
                let elem = &model.elements[elem_idx];
                source = Some(elem.id);
                let ni = elem.nodes[0].index();
                let nj = elem.nodes[1].index();
                let [ci, cj] = model
                    .primary_frame_axis_ends(elem)?
                    .unwrap_or([model.nodes[ni].coord, model.nodes[nj].coord]);
                // 鉛直滑り端の節点に自重を直接渡さず、軸方向の分布荷重を間柱で受ける。
                let lumped_column = is_column
                    && model
                        .post_restraints(elem.id)
                        .is_none_or(|ends| ends.iter().all(|v| v[0]))
                    && (elem.end_offsets_mm == [[0.0; 3]; 2] || (ci[0] == cj[0] && ci[1] == cj[1]));
                if lumped_column {
                    let bottom = if ci[2] <= cj[2] { ni } else { nj };
                    for (side, node) in [ni, nj].into_iter().enumerate() {
                        let weight = load / 2.0
                            + if node == bottom {
                                extra_bottom_load
                            } else {
                                0.0
                            };
                        ends_n[side] = weight;
                        node_force[node] += weight;
                        let moment = sepika_core::geom::vec3::cross(
                            elem.end_offsets_mm[side],
                            [0.0, 0.0, -weight],
                        );
                        for (value, increment) in node_moment[node].iter_mut().zip(moment) {
                            *value += increment;
                        }
                    }
                } else if load > 0.0 {
                    let len = model.member_length(elem);
                    if len > 0.0 {
                        let w = load / len;
                        member.push(MemberLoad::auto(
                            elem.id,
                            DIR_DOWN,
                            MemberLoadKind::Distributed {
                                a: 0.0,
                                b: len,
                                w1: w,
                                w2: w,
                            },
                        ));
                    } else {
                        ends_n = [load / 2.; 2];
                        node_force[ni] += load / 2.0;
                        node_force[nj] += load / 2.0;
                    }
                }
                if is_column && !lumped_column && extra_bottom_load > 0.0 {
                    let side = usize::from(ci[2] > cj[2]);
                    let node = [ni, nj][side];
                    ends_n[side] += extra_bottom_load;
                    node_force[node] += extra_bottom_load;
                    let moment = sepika_core::geom::vec3::cross(
                        elem.end_offsets_mm[side],
                        [0.0, 0.0, -extra_bottom_load],
                    );
                    for (value, increment) in node_moment[node].iter_mut().zip(moment) {
                        *value += increment;
                    }
                }
            }
            SelfWeightItem::Damper { ni, nj, load, .. } => {
                node_force[ni] += load / 2.0;
                node_force[nj] += load / 2.0;
            }
        }
        if let Some(map) = weights.as_deref_mut() {
            if let Some(id) = source {
                map.entry(id).or_default().ends_n = ends_n;
            }
            for load in &member[first..] {
                let entry = map.entry(load.elem).or_default();
                let down_n = -crate::resultant::member_force_n(load)[2];
                if upstand {
                    entry.upstand_n += down_n;
                } else {
                    entry.line_n += down_n;
                }
            }
        }
    }

    let nodal: Vec<NodalLoad> = node_force
        .iter()
        .enumerate()
        .filter(|(_, w)| **w > 0.0)
        .map(|(i, w)| {
            NodalLoad::auto(
                sepika_core::ids::NodeId(i as u32),
                [
                    0.0,
                    0.0,
                    -w,
                    node_moment[i][0],
                    node_moment[i][1],
                    node_moment[i][2],
                ],
            )
        })
        .collect();

    Ok((nodal, member))
}

#[cfg(test)]
mod tests {
    use super::*;
    use sepika_core::dof::Dof6Mask;
    use sepika_core::ids::{ElemId, MaterialId, NodeId, SectionId};
    use sepika_core::model::MaterialCategory;
    use sepika_core::model::{
        ElementData, ElementKind, EndCondition, ForceRegime, LocalAxis, Material, Node, Section,
    };
    use sepika_core::section_shape::SectionShape;
    use sepika_core::units::GRAVITY_MM_S2;

    fn simple_node(id: u32, coord: [f64; 3]) -> Node {
        Node {
            id: NodeId(id),
            coord,
            restraint: Dof6Mask::FREE,
            mass: None,
            story: None,
            support_spring: None,
        }
    }

    fn rc_section(area: f64, width: f64, depth: f64) -> Section {
        Section {
            frame_use: Some(sepika_core::model::FrameSectionUse::Column),
            id: SectionId(0),
            name: "RC".into(),
            area,
            iy: 1.0e8,
            iz: 1.0e8,
            j: 1.0e8,
            depth,
            width,
            as_y: 0.0,
            as_z: 0.0,
            floor: None,
            panel_thickness: None,
            thickness: None,
            shape: None,
            material: Some(MaterialId(0)),
            rebar_material: None,
            shear_rebar_material: None,
            property_basis: Default::default(),
        }
    }

    fn rc_column_shape(b: f64, d: f64) -> sepika_core::section_shape::SectionShape {
        use sepika_core::section_shape::{RcRectColumnRebar, RectColumnHoop, SectionShape};
        SectionShape::RcColumnRect {
            b,
            d,
            rebar: RcRectColumnRebar {
                main_dia: sepika_core::section_shape::RebarSize::DiameterMm(22.0),
                x: vec![],
                y: vec![],
                cover: 40.0,
                hoop: RectColumnHoop {
                    dia: sepika_core::section_shape::RebarSize::DiameterMm(10.0),
                    pitch: 100.0,
                    legs_x: 2,
                    legs_y: 2,
                },
            },
        }
    }

    fn rc_material() -> Material {
        Material {
            approved_rebar: Default::default(),
            strength_factor: None,
            concrete_class: Default::default(),
            id: MaterialId(0),
            name: "Fc24".into(),
            category: MaterialCategory::Concrete,
            young: 22000.0,
            poisson: 0.2,
            density: 2.4e-9,
            shear: None,
            fc: Some(24.0),
            fy: None,
        }
    }

    fn beam_elem(id: u32, a: u32, b: u32) -> ElementData {
        ElementData {
            id: ElemId(id),
            kind: ElementKind::Beam,
            nodes: [NodeId(a), NodeId(b)].into_iter().collect(),
            section: Some(SectionId(0)),
            local_axis: LocalAxis {
                ref_vector: [0.0, 0.0, 1.0],
            },
            end_cond: [EndCondition::Fixed, EndCondition::Fixed],
            force_regime: ForceRegime::default(),
            rigid_zone: Default::default(),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            plastic_zone: None,
            spring: None,
        }
    }

    #[test]
    fn rc大梁5400とs大梁6000はdlと重量列挙で共通し物理質量を変えない() {
        use crate::story_gen::{enumerate_self_weight, SelfWeightItem};
        use sepika_core::model::FrameSectionUse;
        let mut girder = rc_section(240000.0, 400.0, 700.0);
        girder.frame_use = Some(FrameSectionUse::Girder);
        let mut column = rc_section(0.0, 600.0, 600.0);
        column.id = SectionId(1);
        column.frame_use = Some(FrameSectionUse::Column);
        column.shape = Some(rc_column_shape(600.0, 600.0));
        let mut cross = girder.clone();
        cross.id = SectionId(2);
        cross.area = 0.0;
        cross.depth = 900.0;
        let mut model = Model {
            stories: [0.0, 3000.0]
                .into_iter()
                .enumerate()
                .map(|(i, fl)| {
                    sepika_core::model::Story::new(
                        sepika_core::ids::StoryId(i as u32),
                        format!("{}F", i + 1),
                        Some(fl),
                        Some(0.0),
                    )
                })
                .collect(),
            nodes: vec![
                simple_node(0, [0.0, 0.0, 3000.0]),
                simple_node(1, [6000.0, 0.0, 3000.0]),
                simple_node(2, [0.0, 0.0, 0.0]),
                simple_node(3, [6000.0, 0.0, 0.0]),
                simple_node(4, [0.0, 4000.0, 3000.0]),
            ],
            elements: vec![
                beam_elem(0, 0, 1),
                beam_elem(1, 2, 0),
                beam_elem(2, 3, 1),
                beam_elem(3, 0, 4),
            ],
            sections: vec![girder, column, cross],
            materials: vec![rc_material()],
            ..Default::default()
        };
        for elem in &mut model.elements[1..3] {
            elem.section = Some(SectionId(1));
            elem.local_axis.ref_vector = [1.0, 0.0, 0.0];
        }
        model.elements[3].section = Some(SectionId(2));
        model.stories = crate::story_gen::generate_stories(&model, None)
            .unwrap()
            .stories;
        for structure in ["RC", "S"] {
            let steel = structure == "S";
            if steel {
                model.sections[1].shape = Some(SectionShape::SteelFlatBar {
                    width: 600.0,
                    thick: 600.0,
                });
                model.materials[0].fc = Some(24.0);
                model.materials[0].category = MaterialCategory::Steel;
                model.materials[0].density = 7.85e-9;
            }
            let cfg = LoadCfg::default();
            let items = enumerate_self_weight(&model, &cfg).unwrap();
            let SelfWeightItem::Line {
                load,
                mass_equiv,
                matrix_mass_equiv,
                ..
            } = &items[0]
            else {
                panic!("大梁の自重");
            };
            let expected_len = if steel { 6000.0 } else { 5400.0 };
            let weight =
                model.materials[0].design_unit_weight_n_per_mm3() * 240000.0 * expected_len;
            assert!((load - weight).abs() < 1e-8);
            let physical = model
                .element_mass_properties(&model.elements[0])
                .unwrap()
                .mass_per_length
                * 6000.0
                * GRAVITY_MM_S2;
            assert!((mass_equiv - physical).abs() < 1e-8);
            assert!((matrix_mass_equiv - physical).abs() < 1e-8);
            let (_, loads) = self_weight_case_content(&model, &cfg).unwrap();
            let dl: f64 = loads
                .iter()
                .filter(|l| l.elem == ElemId(0))
                .map(|l| match l.kind {
                    MemberLoadKind::Distributed { a, b, w1, w2 } => (b - a) * (w1 + w2) / 2.0,
                    MemberLoadKind::Point { p, .. } => p,
                })
                .sum();
            assert!((dl - weight).abs() < 1e-8);
        }
    }

    #[test]
    fn test_self_weight_case_totals() {
        let mut model = Model {
            stories: [0.0, 3000.0]
                .into_iter()
                .enumerate()
                .map(|(i, fl)| {
                    sepika_core::model::Story::new(
                        sepika_core::ids::StoryId(i as u32),
                        format!("{}F", i + 1),
                        Some(fl),
                        Some(0.0),
                    )
                })
                .collect(),
            nodes: vec![
                simple_node(0, [0.0, 0.0, 0.0]),
                simple_node(1, [0.0, 0.0, 3000.0]),
                simple_node(2, [6000.0, 0.0, 3000.0]),
            ],
            sections: vec![rc_section(400.0 * 600.0, 400.0, 600.0)],
            materials: vec![rc_material()],
            elements: vec![beam_elem(0, 0, 1), beam_elem(1, 1, 2)],
            ..Default::default()
        };

        model.sections[0].frame_use = Some(sepika_core::model::FrameSectionUse::Column);
        model.sections[0].shape = Some(rc_column_shape(400.0, 600.0));
        let mut girder = model.sections[0].clone();
        girder.id = SectionId(1);
        girder.frame_use = Some(sepika_core::model::FrameSectionUse::Girder);
        girder.shape = None;
        model.sections.push(girder);
        model.elements[1].section = Some(SectionId(1));
        model.elements[0].local_axis.ref_vector = [1.0, 0.0, 0.0];
        model.stories = crate::story_gen::generate_stories(&model, None)
            .unwrap()
            .stories;
        let (nodal, member) = self_weight_case_content(&model, &LoadCfg::default()).unwrap();

        assert_eq!(nodal.len(), 2, "柱の上下端に節点荷重が生じる");
        assert_eq!(member.len(), 1, "梁だけが部材荷重になる");
        let nodal_force = |node: u32| {
            nodal
                .iter()
                .find(|nl| nl.node == NodeId(node))
                .map(|nl| -nl.values[2])
                .unwrap_or(0.0)
        };

        // RC 柱は床上面から床上面（＝節点間距離 3000、フェイス控除なし）。
        let w_col = 2.4e-9 * 400.0 * 600.0 * 3000.0 * GRAVITY_MM_S2;
        // RC 梁は柱面間距離で、i 端に柱（せい 600）が取り付くので 600/2=300 を控除する。
        // j 端は取り付く直交材がないため控除は 0。
        let w_beam = 2.4e-9 * 400.0 * 600.0 * (6000.0 - 300.0) * GRAVITY_MM_S2;

        assert!(
            (nodal_force(1) - w_col / 2.0).abs() < 1e-9 * w_col,
            "上端={} W/2={}",
            nodal_force(1),
            w_col / 2.0
        );
        assert!(
            (nodal_force(0) - w_col / 2.0).abs() < 1e-9 * w_col,
            "下端={} W/2={}",
            nodal_force(0),
            w_col / 2.0
        );

        let member_total: f64 = member
            .iter()
            .map(|ml| match ml.kind {
                MemberLoadKind::Distributed { a, b, w1, w2 } => (b - a) * (w1 + w2) / 2.0,
                MemberLoadKind::Point { p, .. } => p,
            })
            .sum();
        assert!(
            (member_total - w_beam).abs() < 1e-9 * w_beam,
            "member={} w_beam={}",
            member_total,
            w_beam
        );

        let expected = w_col + w_beam;
        let total = nodal_force(0) + nodal_force(1) + member_total;
        assert!(
            (total - expected).abs() < 1e-6 * expected,
            "total={} expected={}",
            total,
            expected
        );
        assert!(member.iter().all(|ml| ml.dir == [0.0, 0.0, -1.0]));
    }

    #[test]
    fn test_self_weight_matches_story_gen_totals() {
        let mut model = Model {
            stories: [0.0, 3500.0]
                .into_iter()
                .enumerate()
                .map(|(i, fl)| {
                    sepika_core::model::Story::new(
                        sepika_core::ids::StoryId(i as u32),
                        format!("{}F", i + 1),
                        Some(fl),
                        Some(0.0),
                    )
                })
                .collect(),
            nodes: vec![
                simple_node(0, [0.0, 0.0, 0.0]),
                simple_node(1, [0.0, 0.0, 3500.0]),
                simple_node(2, [5000.0, 0.0, 3500.0]),
                simple_node(3, [5000.0, 0.0, 0.0]),
            ],
            sections: vec![rc_section(500.0 * 500.0, 500.0, 500.0)],
            materials: vec![rc_material()],
            elements: vec![beam_elem(0, 0, 1), beam_elem(1, 1, 2), beam_elem(2, 3, 2)],
            ..Default::default()
        };
        let mut girder = model.sections[0].clone();
        girder.id = SectionId(1);
        girder.name = "G".into();
        girder.frame_use = Some(sepika_core::model::FrameSectionUse::Girder);
        model.sections.push(girder);
        model.elements[1].section = Some(SectionId(1));
        model.sections[0].shape = Some(rc_column_shape(500.0, 500.0));
        for i in [0, 2] {
            model.elements[i].local_axis.ref_vector = [1.0, 0.0, 0.0];
        }

        let cfg = LoadCfg::default();
        let (nodal, member) = self_weight_case_content(&model, &cfg).unwrap();
        let load_total: f64 = nodal.iter().map(|nl| -nl.values[2]).sum::<f64>()
            + member
                .iter()
                .map(|ml| match ml.kind {
                    MemberLoadKind::Distributed { a, b, w1, w2 } => (b - a) * (w1 + w2) / 2.0,
                    MemberLoadKind::Point { p, .. } => p,
                })
                .sum::<f64>();

        let weight_total: f64 = crate::story_gen::enumerate_self_weight(&model, &cfg)
            .unwrap()
            .iter()
            .map(|item| match item {
                SelfWeightItem::Girder {
                    design, elem_idx, ..
                } => {
                    let (i, j) = crate::simple_beam::static_reactions(
                        design,
                        model.member_length(&model.elements[*elem_idx]),
                    );
                    i + j
                }
                SelfWeightItem::Upstand { segments, .. } => {
                    segments.iter().map(|s| s.design_weight_n).sum()
                }
                crate::story_gen::SelfWeightItem::Line {
                    load,
                    extra_bottom_load,
                    ..
                } => *load + *extra_bottom_load,
                SelfWeightItem::Node { weight_n, .. } => *weight_n,
                crate::story_gen::SelfWeightItem::Damper { load, .. } => *load,
            })
            .sum();

        assert!(
            (load_total - weight_total).abs() < 1e-9 * weight_total.max(1.0),
            "load_total={} weight_total={}",
            load_total,
            weight_total
        );
    }

    /// 基部節点 0 に柱(0-1, 鉛直)と水平梁(0-2, 0-3)が取り付くモデルを組み立てる。
    /// 梁は `depths` のせいを持ち area=0（自重寄与なし）で、柱脚の最大せいだけを
    /// 検証できる。`is_concrete` が false なら柱・梁とも S 材とする。
    fn base_column_with_base_beams(is_concrete: bool, depths: &[f64]) -> Model {
        let mat = if is_concrete {
            rc_material()
        } else {
            Material {
                approved_rebar: Default::default(),
                strength_factor: None,
                concrete_class: Default::default(),
                id: MaterialId(0),
                name: "SN400B".into(),
                category: MaterialCategory::Steel,
                young: 205000.0,
                poisson: 0.3,
                density: 7.85e-9,
                shear: None,
                fc: None,
                fy: None,
            }
        };
        let mut sections = vec![rc_section(90000.0, 300.0, 300.0)];
        if is_concrete {
            sections[0].shape = Some(rc_column_shape(300.0, 300.0));
        }
        let beam_nodes = [NodeId(2), NodeId(3)];
        for (k, &depth) in depths.iter().enumerate() {
            sections.push(Section {
                frame_use: Some(sepika_core::model::FrameSectionUse::Girder),
                id: SectionId((k + 1) as u32),
                name: format!("Beam{depth}"),
                area: 0.0,
                iy: 1.0e8,
                iz: 1.0e8,
                j: 1.0e8,
                depth,
                width: 300.0,
                as_y: 0.0,
                as_z: 0.0,
                floor: None,
                panel_thickness: None,
                thickness: None,
                shape: None,
                material: Some(MaterialId(0)),
                rebar_material: None,
                shear_rebar_material: None,
                property_basis: Default::default(),
            });
        }
        let mut elements = vec![beam_elem(0, 0, 1)];
        elements[0].local_axis.ref_vector = [1.0, 0.0, 0.0];
        for (k, node) in beam_nodes.iter().enumerate().take(depths.len()) {
            let mut e = beam_elem((k + 1) as u32, 0, node.0);
            e.section = Some(SectionId((k + 1) as u32));
            e.local_axis = LocalAxis {
                ref_vector: [0.0, 0.0, 1.0],
            };
            elements.push(e);
        }
        Model {
            stories: [0.0, 3000.0]
                .into_iter()
                .enumerate()
                .map(|(i, fl)| {
                    sepika_core::model::Story::new(
                        sepika_core::ids::StoryId(i as u32),
                        format!("{}F", i + 1),
                        Some(fl),
                        Some(0.0),
                    )
                })
                .collect(),
            nodes: vec![
                simple_node(0, [0.0, 0.0, 0.0]),
                simple_node(1, [0.0, 0.0, 3000.0]),
                simple_node(2, [4000.0, 0.0, 0.0]),
                simple_node(3, [0.0, 4000.0, 0.0]),
            ],
            sections,
            materials: vec![mat],
            elements,
            ..Default::default()
        }
    }

    fn node_force(nodal: &[NodalLoad], node: u32) -> f64 {
        nodal
            .iter()
            .find(|nl| nl.node == NodeId(node))
            .map(|nl| -nl.values[2])
            .unwrap_or(0.0)
    }

    #[test]
    fn test_rc_column_self_weight_is_nodal_half_half() {
        let model = base_column_with_base_beams(true, &[]);
        let (nodal, member) = self_weight_case_content(&model, &LoadCfg::default()).unwrap();
        assert!(member.is_empty(), "梁が無いので部材荷重は出ない");
        let per_mm = 2.4e-9 * 90000.0 * GRAVITY_MM_S2;
        let w_col = per_mm * 3000.0;
        assert!(
            (node_force(&nodal, 1) - w_col / 2.0).abs() < 1e-9 * w_col,
            "DL 上端={}",
            node_force(&nodal, 1)
        );
        assert!(
            (node_force(&nodal, 0) - w_col / 2.0).abs() < 1e-9 * w_col,
            "DL 下端={}",
            node_force(&nodal, 0)
        );

        let gen = crate::story_gen::generate_stories(&model, None).unwrap();
        assert!(
            (gen.stories[1].seismic_weight.unwrap() - w_col / 2.0).abs() < 1e-9 * w_col,
            "地震用重量 上端階={}",
            gen.stories[1].seismic_weight.unwrap()
        );
        assert!(
            (gen.stories[0].seismic_weight.unwrap() - w_col / 2.0).abs() < 1e-9 * w_col,
            "地震用重量 基部階={}",
            gen.stories[0].seismic_weight.unwrap()
        );
    }

    #[test]
    fn rc柱の最下端から一番低い基礎梁下面までを加算する() {
        let model = base_column_with_base_beams(true, &[600.0, 800.0]);
        let mut details = MemberWeights::new();
        let (nodal, member) =
            self_weight_case_with_details(&model, &LoadCfg::default(), Some(&mut details)).unwrap();
        let column = &details[&model.elements[0].id];
        assert_eq!(column.line_n, 0.);
        assert_eq!(
            column.ends_n,
            [node_force(&nodal, 0), node_force(&nodal, 1)]
        );
        assert!(member.is_empty(), "梁は area=0 なので部材荷重は出ない");
        let per_mm = 2.4e-9 * 90000.0 * GRAVITY_MM_S2;
        let w_col = per_mm * 3000.0;
        let wextra = per_mm * 400.0;
        assert!(
            (node_force(&nodal, 1) - w_col / 2.0).abs() < 1e-9 * w_col,
            "上端へ追加を配分しない: {}",
            node_force(&nodal, 1)
        );
        assert!(
            (node_force(&nodal, 0) - (w_col / 2.0 + wextra)).abs() < 1e-9 * w_col,
            "下端={} 期待={}",
            node_force(&nodal, 0),
            w_col / 2.0 + wextra
        );
        let total = node_force(&nodal, 0) + node_force(&nodal, 1);
        let expected = per_mm * (3000.0 + 400.0);
        assert!(
            (total - expected).abs() < 1e-9 * expected,
            "total={total} expected={expected}"
        );

        let gen = crate::story_gen::generate_stories(&model, None).unwrap();
        assert!(
            (gen.stories[1].seismic_weight.unwrap() - w_col / 2.0).abs() < 1e-9 * w_col,
            "地震用重量 上端階={}",
            gen.stories[1].seismic_weight.unwrap()
        );
        assert!(
            (gen.stories[0].seismic_weight.unwrap() - (w_col / 2.0 + wextra)).abs() < 1e-9 * w_col,
            "地震用重量 基部階={}",
            gen.stories[0].seismic_weight.unwrap()
        );
    }

    #[test]
    fn 柱設計重量は床間高さと基礎梁下面を使い実材軸を動かさない() {
        for rc in [true, false] {
            let mut model = base_column_with_base_beams(rc, &[600., 800.]);
            for (s, dz) in model.stories.iter_mut().zip([500., 300.]) {
                s.elevation = Some(s.elevation.unwrap() + dz);
                s.sl_offset_mm = Some(-dz);
            }
            model.elements[1].end_offsets_mm = [[0., 0., -200.]; 2];
            model.elements[0].nodes.reverse();
            let gamma = model.materials[0].design_unit_weight_n_per_mm3() * 90000.;
            let (nodal, _) = self_weight_case_content(&model, &LoadCfg::default()).unwrap();
            assert!((node_force(&nodal, 1) / gamma - 1400.).abs() < 1e-6);
            let bottom = if rc { 2400. } else { 1400. };
            assert!((node_force(&nodal, 0) / gamma - bottom).abs() < 1e-6);
            assert_eq!(model.member_length(&model.elements[0]), 3000.);
        }
    }

    #[test]
    fn test_steel_base_column_has_no_extra_bottom() {
        let model = base_column_with_base_beams(false, &[600.0, 800.0]);
        let (nodal, _member) = self_weight_case_content(&model, &LoadCfg::default()).unwrap();
        let per_mm = model.materials[0].design_unit_weight_n_per_mm3() * 90000.0;
        let w_col = per_mm * 3000.0;
        assert!(
            (node_force(&nodal, 1) - w_col / 2.0).abs() < 1e-9 * w_col,
            "DL 上端={}",
            node_force(&nodal, 1)
        );
        assert!(
            (node_force(&nodal, 0) - w_col / 2.0).abs() < 1e-9 * w_col,
            "S 柱は梁せい付加なし: 下端={}",
            node_force(&nodal, 0)
        );

        let gen = crate::story_gen::generate_stories(&model, None).unwrap();
        assert!(
            (gen.stories[1].seismic_weight.unwrap() - w_col / 2.0).abs() < 1e-9 * w_col,
            "地震用重量 上端階={}",
            gen.stories[1].seismic_weight.unwrap()
        );
        assert!(
            (gen.stories[0].seismic_weight.unwrap() - w_col / 2.0).abs() < 1e-9 * w_col,
            "地震用重量 基部階={}",
            gen.stories[0].seismic_weight.unwrap()
        );
    }

    #[test]
    fn rounded_design_weight_and_physical_mass_use_independent_areas() {
        for (shape, steel_area, core_area) in [
            (
                SectionShape::SteelH {
                    height: 400.0,
                    width: 200.0,
                    web_thick: 9.0,
                    flange_thick: 12.0,
                    root_r: Some(13.0),
                },
                8329.070841543,
                0.0,
            ),
            (
                SectionShape::SteelBox {
                    height: 500.0,
                    width: 300.0,
                    thick: 10.0,
                    horizontal_thick: 10.0,
                    corner_r: Some(30.0),
                },
                15170.79632679,
                0.0,
            ),
        ] {
            let mut model = Model {
                nodes: vec![simple_node(0, [0.0; 3]), simple_node(1, [0.0, 0.0, 3000.0])],
                elements: vec![beam_elem(0, 0, 1)],
                materials: vec![rc_material()],
                ..Default::default()
            };
            let mut section = shape.to_section(SectionId(0), "鋼柱".into());
            section.frame_use = Some(sepika_core::model::FrameSectionUse::Column);
            section.material = Some(MaterialId(0));
            model.sections.push(section);
            model.materials[0].density = 7.85e-9;
            if core_area == 0.0 {
                model.materials[0].category = MaterialCategory::Steel;
                model.materials[0].fc = None;
            }
            let (nodal, _) = self_weight_case_content(&model, &LoadCfg::default()).unwrap();
            let actual = node_force(&nodal, 0) + node_force(&nodal, 1);
            let expected = (78.5e-6 * steel_area + 23.0e-6 * core_area) * 3000.0;
            assert!((actual / expected - 1.0).abs() < 1.0e-10);
            let mass = model.element_mass_properties(&model.elements[0]).unwrap();
            let physical = (7.85e-9 * steel_area + 23.0e-6 / 9806.65 * core_area) * 3000.0;
            assert!((mass.total_mass(3000.0) / physical - 1.0).abs() < 1.0e-10);
            eprintln!("{shape:?}: DL={actual:.12e} N, 物理質量={physical:.12e} t");
        }
    }
}
