//! フレーム内雑壁の判定・幾何。
//!
//! 耐震壁にならなかった壁を周辺部材の断面性能として考慮するための、
//! 判定と幾何（袖壁長さ・腰壁/垂壁高さ）のみを提供する。

use sepika_core::ids::NodeId;
use sepika_core::model::{
    rc_wall_opening_unresolved_reason, ElementKind, MaterialCategory, Model, WallPlate, WallSlit,
};
use sepika_core::section_shape::SectionShape;

pub use sepika_core::model::{
    is_rc_wall, wall_frame_category_issue, wall_is_framed, wall_is_seismic,
};

/// フレーム内雑壁 1 枚分の幾何情報（壁ローカル座標: 原点=下辺 a 節点、
/// x=下辺方向 0..lw、z=鉛直 0..h）。情報源は壁版である。
pub(crate) struct InFrameMiscWallGeometry {
    /// 壁板厚 [mm]
    pub t: f64,
    /// 壁長さ（下辺基準）[mm]
    pub lw: f64,
    /// 壁高さ [mm]
    pub h: f64,
    /// 下辺の節点対 [a, b]（a が壁ローカル x=0 側）。下辺に主架構が無い壁
    pub bottom_pair: Option<[NodeId; 2]>,
    /// 上辺の節点対 [a, b]（下辺と対応付け済み）。上辺に主架構が無い壁
    pub top_pair: Option<[NodeId; 2]>,
    /// 下辺方向の水平単位ベクトル（ローカル x の向き）。節点対を持たない辺が
    /// ありうるため、向きは節点から都度求めず幾何として持つ。
    pub bottom_dir: [f64; 3],
    /// 位置付き開口の包絡矩形 [x0, z0, x1, z1]（壁ローカル）。
    /// 位置付き開口がない場合は None。
    pub envelope: Option<[f64; 4]>,
    /// 由来する壁版。
    pub plate: sepika_core::ids::WallPlateId,
    /// 耐震スリット。柱際の添字は [`Self::bottom_pair`]（＝ [`Self::wing_length`] の
    /// `side`）に、梁際の添字は 0 が下辺・1 が上辺（＝ [`Self::strip_height`] の
    /// `top`）に対応する。切れている辺の長さ・高さは 0 になる。
    pub slit: WallSlit,
}

impl InFrameMiscWallGeometry {
    /// 柱（side=0: a 側 x=0 の鉛直辺、side=1: b 側 x=lw）に取り付く
    /// 袖壁長さ [mm]（構造階高の 1/2 位置における包絡開口までの距離。
    /// 開口が h/2 を跨がない・位置不明の場合は壁を両側柱で折半 lw/2）。
    ///
    /// **柱際スリットのある側は 0 を返す。**
    pub fn wing_length(&self, side: usize) -> f64 {
        if self.slit.column_face.get(side).copied().unwrap_or(false) {
            return 0.0;
        }
        match self.envelope {
            Some([x0, z0, x1, z1]) if z0 <= self.h / 2.0 && self.h / 2.0 <= z1 => {
                if side == 0 {
                    x0.clamp(0.0, self.lw)
                } else {
                    (self.lw - x1).clamp(0.0, self.lw)
                }
            }
            _ => self.lw / 2.0,
        }
    }

    /// 梁（top=false: 下辺の梁に載る腰壁、top=true: 上辺の梁から垂れる垂壁）に
    /// 取り付く壁高さ [mm]（軸間距離の 1/2 位置における包絡開口までの距離。
    /// 開口が lw/2 を跨がない・位置不明の場合は壁を上下梁で折半 h/2）。
    ///
    /// **梁際スリットのある側は 0 を返す。**
    ///
    /// **反対側の梁が受け持たない壁は折半しない。**
    pub fn strip_height(&self, top: bool) -> f64 {
        let side = usize::from(top);
        if self.slit.beam_face[side] {
            return 0.0;
        }
        let other = usize::from(!top);
        let other_missing = self.slit.beam_face[other]
            || if top {
                self.bottom_pair.is_none()
            } else {
                self.top_pair.is_none()
            };
        let halved = if other_missing { self.h } else { self.h / 2.0 };
        match self.envelope {
            Some([x0, z0, x1, z1]) if x0 <= self.lw / 2.0 && self.lw / 2.0 <= x1 => {
                if top {
                    (self.h - z1).clamp(0.0, self.h)
                } else {
                    z0.clamp(0.0, self.h)
                }
            }
            _ => halved,
        }
    }
}

/// 剛域算定で用いる壁の最小板厚 [mm]。
pub(crate) const RIGID_ZONE_WALL_MIN_THICKNESS_MM: f64 = 100.0;

/// モデル中の全フレーム内雑壁（耐震壁として成立しない壁版）を収集する。
/// 柱際スリットのある壁も対象である。
pub(crate) fn collect_misc_walls(model: &Model) -> Vec<InFrameMiscWallGeometry> {
    collect_walls_where(model, |plate, model, _t| plate_is_misc_wall(plate, model))
}

/// 腰壁・垂れ壁と一体の柱の下端・上端、壁方向、個別の開口高さ \[mm\]。位置未確認は None。
pub fn attached_opening_columns(
    model: &Model,
) -> impl Iterator<Item = ([NodeId; 2], [f64; 3], Option<f64>)> + '_ {
    model
        .wall_plates
        .iter()
        .filter(|plate| {
            !model.wall_divided(plate.id)
                && !plate.openings.is_empty()
                && plate_is_rc_wall(plate, model)
                && !plate.slit.beam_face.iter().all(|&cut| cut)
        })
        .filter_map(|plate| {
            let wall = plate_geometry(plate, model, model.wall_plate_thickness(plate)?)?;
            let unresolved = if model.wall_plate_covers_region(plate) {
                let element = plate_wall_element(plate, model);
                if element.is_some_and(|e| wall_is_seismic(e, model)) {
                    return None;
                }
                element.is_none_or(|e| rc_wall_opening_unresolved_reason(e, model).is_some())
            } else {
                false
            };
            Some((wall.bottom_pair?, wall.top_pair?, wall, plate, unresolved))
        })
        .flat_map(|(bottom, top, wall, plate, unresolved)| {
            plate
                .openings
                .iter()
                .filter_map(move |opening| {
                    let height = match opening.offset {
                        Some([_, z])
                            if !unresolved
                                && z.is_finite()
                                && opening.height.is_finite()
                                && opening.height > 0. =>
                        {
                            let waist = !wall.slit.beam_face[0] && z > 0.;
                            let hanging = !wall.slit.beam_face[1] && z + opening.height < wall.h;
                            if !waist && !hanging {
                                return None;
                            }
                            Some(opening.height)
                        }
                        _ => None,
                    };
                    Some((wall.slit.column_face, wall.bottom_dir, height))
                })
                .flat_map(move |(cut, dir, height)| {
                    (0..2).filter_map(move |side| {
                        (!cut[side]).then_some(([bottom[side], top[side]], dir, height))
                    })
                })
        })
}

/// フレーム内雑壁として周辺部材の断面性能へ剛性算入される壁版の一覧。
/// `collect_misc_walls` の収集結果から引く。
pub fn misc_stiffness_wall_plates(model: &Model) -> Vec<sepika_core::ids::WallPlateId> {
    collect_misc_walls(model)
        .into_iter()
        .filter(|g| !model.stress_cfg.rc_frame_stiffness.slit.weight_only(g.slit))
        .map(|g| g.plate)
        .collect()
}

/// 剛域算定に用いる壁を収集する。[`collect_misc_walls`] と違い耐震壁も含む。
/// 柱際スリットのある壁も含める。
pub(crate) fn collect_rigid_zone_walls(model: &Model) -> Vec<InFrameMiscWallGeometry> {
    collect_walls_where(model, |plate, model, t| {
        plate_is_rc_wall(plate, model) && t >= RIGID_ZONE_WALL_MIN_THICKNESS_MM
    })
}

/// 壁版をフレーム内雑壁として周辺部材の断面性能へ算入するか。
/// 壁領域全体を覆っていない壁版は常に雑壁である。
/// 覆っている壁版は、生成された要素に対する [`wall_is_seismic`] が成立すれば
/// 雑壁にしない（要素は節点集合の一致で引き当てる）。
/// 要素が見つからないときは算入しない。
fn plate_is_misc_wall(plate: &WallPlate, model: &Model) -> bool {
    if model
        .wall_plate_section(plate)
        .is_some_and(|section| model.wall_section_uses_steel(section))
    {
        return false;
    }
    if !model.wall_plate_covers_region(plate) {
        return true;
    }
    plate_wall_element(plate, model).is_some_and(|e| is_resolved_misc_wall(e, model))
}

pub(super) fn is_resolved_misc_wall(e: &sepika_core::model::ElementData, model: &Model) -> bool {
    !wall_is_seismic(e, model) && rc_wall_opening_unresolved_reason(e, model).is_none()
}

fn plate_wall_element<'a>(
    plate: &WallPlate,
    model: &'a Model,
) -> Option<&'a sepika_core::model::ElementData> {
    let boundary = plate.boundary_nodes(model)?;
    model.elements.iter().find(|e| {
        matches!(e.kind, ElementKind::Wall)
            && e.nodes.len() == boundary.len()
            && boundary.iter().all(|n| e.nodes.contains(n))
    })
}

/// 壁版が RC 造の壁か（[`is_rc_wall`] の壁版版）。
fn plate_is_rc_wall(plate: &WallPlate, model: &Model) -> bool {
    let sec_is_rc_wall = model.wall_plate_section(plate).is_some_and(|s| {
        matches!(s.shape, Some(SectionShape::RcWall { .. })) && !model.wall_section_uses_steel(s)
    });
    let mat_is_rc = model
        .wall_plate_material(plate)
        .is_some_and(|m| m.category == MaterialCategory::Concrete);
    sec_is_rc_wall || mat_is_rc
}

/// 壁版を走査し、`accept` が true を返したものだけ壁ローカル座標系の
/// 幾何情報（[`InFrameMiscWallGeometry`]）へ変換して集める。
/// 柱際スリットのある壁も対象に含める。
fn collect_walls_where(
    model: &Model,
    accept: impl Fn(&WallPlate, &Model, f64) -> bool,
) -> Vec<InFrameMiscWallGeometry> {
    let mut out = Vec::new();
    for plate in &model.wall_plates {
        if model.wall_divided(plate.id) {
            continue;
        }
        let Some(t) = model.wall_plate_thickness(plate) else {
            continue;
        };
        if !accept(plate, model, t) {
            continue;
        }
        let Some(mut geom) = plate_geometry(plate, model, t) else {
            continue;
        };
        geom.envelope = opening_envelope(plate);
        out.push(geom);
    }
    out
}

/// 位置付き開口の包絡矩形 [x0, z0, x1, z1]（壁ローカル）。
fn opening_envelope(plate: &WallPlate) -> Option<[f64; 4]> {
    let mut rect: Option<[f64; 4]> = None;
    for o in &plate.openings {
        let Some([x, z]) = o.offset else { continue };
        let (w, hh) = (o.width.max(0.0), o.height.max(0.0));
        if w <= 0.0 || hh <= 0.0 {
            continue;
        }
        rect = Some(match rect {
            None => [x, z, x + w, z + hh],
            Some(r) => [r[0].min(x), r[1].min(z), r[2].max(x + w), r[3].max(z + hh)],
        });
    }
    rect
}

fn plate_geometry(plate: &WallPlate, model: &Model, t: f64) -> Option<InFrameMiscWallGeometry> {
    let boundary = plate.boundary_nodes(model)?;
    enclosed_geometry(model, t, &boundary, plate)
}

/// 柱・梁が囲む壁版の幾何。境界がちょうど 4 節点のものだけを扱う
/// （下辺 2 節点・上辺 2 節点という壁ローカル座標の前提が崩れるため）。
fn enclosed_geometry(
    model: &Model,
    t: f64,
    boundary: &[NodeId],
    plate: &WallPlate,
) -> Option<InFrameMiscWallGeometry> {
    if boundary.len() != 4 {
        return None;
    }
    let coords: Vec<[f64; 3]> = boundary
        .iter()
        .map(|nid| model.nodes.get(nid.index()).map(|n| n.coord))
        .collect::<Option<_>>()?;
    let mut order: Vec<usize> = (0..4).collect();
    order.sort_by(|&a, &b| coords[a][2].total_cmp(&coords[b][2]));
    let (b0, b1, t0, t1) = (order[0], order[1], order[2], order[3]);
    let (pa, pb) = (coords[b0], coords[b1]);
    let dxy = [pb[0] - pa[0], pb[1] - pa[1]];
    let lw = (dxy[0] * dxy[0] + dxy[1] * dxy[1]).sqrt();
    let h = 0.5 * ((coords[t0][2] + coords[t1][2]) - (pa[2] + pb[2]));
    if lw <= 0.0 || h <= 0.0 {
        return None;
    }
    let ex = [dxy[0] / lw, dxy[1] / lw];
    let proj = |p: [f64; 3]| -> f64 { (p[0] - pa[0]) * ex[0] + (p[1] - pa[1]) * ex[1] };
    let (ta, tb) = if proj(coords[t0]).abs() <= proj(coords[t1]).abs() {
        (t0, t1)
    } else {
        (t1, t0)
    };
    let faces = plate.column_face_nodes(model);
    let slit_of = |n: NodeId| -> bool {
        match faces {
            Some([f0, f1]) if f0 != f1 => {
                if n == f0 {
                    plate.slit.column_face[0]
                } else if n == f1 {
                    plate.slit.column_face[1]
                } else {
                    false
                }
            }
            _ => false,
        }
    };
    Some(InFrameMiscWallGeometry {
        t,
        lw,
        h,
        bottom_pair: Some([boundary[b0], boundary[b1]]),
        top_pair: Some([boundary[ta], boundary[tb]]),
        bottom_dir: [ex[0], ex[1], 0.0],
        envelope: None,
        plate: plate.id,
        slit: WallSlit {
            column_face: [slit_of(boundary[b0]), slit_of(boundary[b1])],
            beam_face: plate.slit.beam_face,
        },
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use sepika_core::dof::Dof6Mask;
    use sepika_core::ids::{ElemId, MaterialId, SectionId};
    use sepika_core::model::MaterialCategory;
    use sepika_core::model::{
        ElementData, EndCondition, ForceRegime, LocalAxis, Material, Node, WallAttr, WallOpening,
    };

    fn make_model(thickness: f64) -> (Model, ElementData) {
        let make_node = |id: u32, coord: [f64; 3]| Node {
            id: NodeId(id),
            coord,
            restraint: Dof6Mask::FREE,
            mass: None,
            story: None,
            support_spring: None,
        };
        let shape = SectionShape::RcWall {
            thickness,
            bars: {
                use sepika_core::section_shape::{StandardRebar, WallBar, WallBars};
                WallBars::both(WallBar::single(
                    StandardRebar::D10,
                    71.33 / (thickness * 0.0025),
                ))
            },
        };
        let model = Model {
            nodes: vec![
                make_node(0, [0.0, 0.0, 0.0]),
                make_node(1, [4000.0, 0.0, 0.0]),
                make_node(2, [4000.0, 0.0, 3000.0]),
                make_node(3, [0.0, 0.0, 3000.0]),
            ],
            sections: vec![shape.to_section(SectionId(0), "W".into())],
            materials: vec![Material {
                approved_rebar: Default::default(),
                strength_factor: None,
                concrete_class: Default::default(),
                id: MaterialId(0),
                name: "FC24".into(),
                category: MaterialCategory::Concrete,
                young: 23000.0,
                poisson: 0.2,
                density: 2.4e-9,
                shear: None,
                fc: Some(24.0),
                fy: None,
            }],
            ..Default::default()
        };
        let mut model = model;
        let data = ElementData {
            id: ElemId(0),
            kind: ElementKind::Wall,
            nodes: smallvec::smallvec![NodeId(0), NodeId(1), NodeId(2), NodeId(3)],
            section: Some(SectionId(0)),
            local_axis: LocalAxis {
                ref_vector: [0.0, 1.0, 0.0],
            },
            end_cond: [EndCondition::Fixed, EndCondition::Fixed],
            force_regime: ForceRegime::default(),
            rigid_zone: Default::default(),
            end_offsets_mm: [[0.0, 0.0, 0.0]; 2],
            plastic_zone: None,
            spring: None,
        };
        crate::wall::add_surrounding_frame(&mut model, &data);
        (model, data)
    }

    /// 壁エレメントと同じ境界・断面の壁版と、それを覆う壁領域を積む。
    ///
    /// 雑壁の幾何は壁版が情報源であり、壁エレメントになるか（＝雑壁の算入対象から
    /// 外れるか）は「壁版が壁領域全体を覆うか」で決まるため、壁領域も要る。
    fn add_wall_plate(model: &mut Model, openings: Vec<WallOpening>, slit: WallSlit) {
        let plate_id = model.add_enclosed_wall_plate_from_nodes(
            &[NodeId(0), NodeId(1), NodeId(2), NodeId(3)],
            sepika_core::model::WallPlate {
                opening_height_uses_beam_tops: false,
                dl_support: None,
                self_weight_shares: Vec::new(),
                id: sepika_core::ids::WallPlateId(0),
                section: Some(SectionId(0)),
                opening_weight: 0.0,
                openings,
                loads: vec![],
                slit,
            },
        );
        model.wall_regions.push(sepika_core::model::WallRegion {
            id: sepika_core::ids::WallRegionId(model.wall_regions.len() as u32),
            name: String::new(),
            boundary: vec![NodeId(0), NodeId(1), NodeId(2), NodeId(3)],
            wall_plate_ids: vec![plate_id],
            posts: Vec::new(),
        });
    }

    #[test]
    fn test_wall_is_seismic_judgement() {
        let (mut model, data) = make_model(150.0);
        model.elements.push(data.clone());
        assert!(wall_is_seismic(&data, &model));
        let (mut model2, data2) = make_model(100.0);
        model2.elements.push(data2.clone());
        assert!(!wall_is_seismic(&data2, &model2));
        model.wall_attrs.push(WallAttr {
            elem: ElemId(0),
            opening_area: 3.0e6,
            opening_weight: 0.0,
            slit: Default::default(),
            openings: vec![],
            finish_intensity: 0.0,
        });
        assert!(!wall_is_seismic(&data, &model));
    }

    #[test]
    fn 台形壁の開口周比は壁エレメント幾何の壁長を用いる() {
        let (mut model, data) = make_model(150.0);
        model.nodes[2].coord = [3500.0, 0.0, 3000.0];
        model.nodes[3].coord = [500.0, 0.0, 3000.0];
        model.elements.push(data.clone());

        let g = crate::wall::wall_element::wall_element_geometry(&data, &model).expect("幾何");
        assert!((g.lw_bottom - 4000.0).abs() < 1e-9);
        assert!((g.lw_top - 3000.0).abs() < 1e-9);
        assert!((g.lw - 3500.0).abs() < 1e-9);
        assert!((g.h - 3000.0).abs() < 1e-9);

        let opening_area = 1.8e6_f64;
        let r0_extent = (opening_area / (4000.0 * 3000.0)).sqrt();
        let r0_geom = (opening_area / (g.lw * g.h)).sqrt();
        assert!(r0_extent <= 0.4, "旧包絡では成立側: {r0_extent}");
        assert!(r0_geom > 0.4, "幾何壁長では不成立側: {r0_geom}");

        model.wall_attrs.push(WallAttr {
            elem: ElemId(0),
            opening_area,
            opening_weight: 0.0,
            slit: Default::default(),
            openings: vec![],
            finish_intensity: 0.0,
        });
        assert!(
            !wall_is_seismic(&data, &model),
            "台形壁の r0 は壁エレメント幾何の壁長で評価する"
        );
    }

    #[test]
    fn 上下辺に大梁がない壁は耐震壁として扱わない() {
        let (model, data) = make_model(150.0);
        assert!(wall_is_framed(&data, &model));
        assert!(wall_is_seismic(&data, &model));

        for drop_id in 1..=2u32 {
            let (mut model, data) = make_model(150.0);
            model.elements.retain(|e| e.id != ElemId(drop_id));
            assert!(
                !wall_is_seismic(&data, &model),
                "上下辺の一方（ElemId {drop_id}）が欠けた壁は耐震壁不成立"
            );
        }
    }

    #[test]
    fn 上下辺を構成するのは辺に一致する大梁のみ() {
        let (mut model, data) = make_model(150.0);
        for e in model.elements.iter_mut().filter(|e| e.id == ElemId(1)) {
            e.kind = ElementKind::Brace;
        }
        assert!(!wall_is_seismic(&data, &model), "ブレースは大梁ではない");

        let (mut model, data) = make_model(150.0);
        for e in model.elements.iter_mut().filter(|e| e.id == ElemId(2)) {
            e.nodes = smallvec::smallvec![NodeId(0), NodeId(2)];
        }
        assert!(!wall_is_seismic(&data, &model), "対角材は上辺に一致しない");
    }

    #[test]
    fn 鋼板壁は耐震壁として成立しない() {
        let (mut model, data) = make_model(150.0);
        model.sections[0].material = Some(MaterialId(0));
        assert!(wall_is_seismic(&data, &model));
        model.materials[0].category = MaterialCategory::Steel;
        assert!(!wall_is_seismic(&data, &model));
    }

    #[test]
    fn 鋼板壁版は雑壁剛性に算入しない() {
        let (mut model, data) = make_model(150.0);
        model.sections[0].material = Some(MaterialId(0));
        model.elements.push(data);
        let slit = WallSlit {
            column_face: [true, false],
            beam_face: [false, false],
        };
        model.wall_attrs.push(WallAttr {
            elem: ElemId(0),
            opening_area: 0.0,
            opening_weight: 0.0,
            slit,
            openings: vec![],
            finish_intensity: 0.0,
        });
        add_wall_plate(&mut model, vec![], slit);
        assert_eq!(misc_stiffness_wall_plates(&model).len(), 1);
        model.materials[0].category = MaterialCategory::Steel;
        assert!(misc_stiffness_wall_plates(&model).is_empty());
        assert!(collect_rigid_zone_walls(&model).is_empty());
        let reason = model.validate_wall_primary_materials().unwrap_err();
        assert!(reason.contains("鋼板壁版 ID 0"), "{reason}");
    }

    #[test]
    fn 壁と周辺架構の構造種別の食い違いを報告する() {
        let frame_section = |model: &mut Model, mat: MaterialId| -> SectionId {
            let id = SectionId(model.sections.len() as u32);
            let mut sec = SectionShape::SteelH {
                root_r: Some(0.0),
                height: 400.0,
                width: 200.0,
                web_thick: 8.0,
                flange_thick: 13.0,
            }
            .to_section(id, "G".into());
            sec.material = Some(mat);
            model.sections.push(sec);
            id
        };

        let (mut model, data) = make_model(150.0);
        let rc_sec = frame_section(&mut model, MaterialId(0));
        for e in model.elements.iter_mut().filter(|e| e.id != ElemId(0)) {
            e.section = Some(rc_sec);
        }
        assert!(wall_frame_category_issue(&data, &model).is_none());

        let (mut model, data) = make_model(150.0);
        model.materials.push(Material {
            approved_rebar: Default::default(),
            strength_factor: None,
            concrete_class: Default::default(),
            id: MaterialId(1),
            name: "SN400".into(),
            category: MaterialCategory::Steel,
            young: 205000.0,
            poisson: 0.3,
            density: 7.85e-9,
            shear: None,
            fc: None,
            fy: Some(235.0),
        });
        let steel_sec = frame_section(&mut model, MaterialId(1));
        for e in model.elements.iter_mut().filter(|e| e.id == ElemId(1)) {
            e.section = Some(steel_sec);
        }
        let msg = wall_frame_category_issue(&data, &model).expect("食い違いを報告する");
        assert!(msg.contains("構造種別を揃えて"), "是正内容を示す: {msg}");
    }

    #[test]
    fn test_collect_misc_walls_and_lengths() {
        use sepika_core::ids::StoryId;
        use sepika_core::model::{Section, Story};

        let (mut model, data) = make_model(150.0);
        model.stories = vec![
            Story::new(StoryId(0), "基部".into(), Some(0.0), Some(0.0)),
            Story::new(StoryId(1), "上階".into(), Some(3000.0), Some(0.0)),
        ];
        model.sections[0].material = Some(MaterialId(0));
        let frame = crate::wall::static_face::fixture::expanded_model();
        let support_section = |source: usize, id| Section {
            id,
            rebar_material: None,
            shear_rebar_material: None,
            ..frame.sections[source].clone()
        };
        model.sections[1] = support_section(1, SectionId(1));
        model.sections.push(support_section(0, SectionId(2)));
        model.elements.push(data);
        for (id, nodes) in [(3, [0, 3]), (4, [1, 2])] {
            model.elements.push(ElementData {
                id: ElemId(id),
                nodes: nodes.map(NodeId).into_iter().collect(),
                section: Some(SectionId(2)),
                ..frame.elements[0].clone()
            });
        }
        let openings = vec![WallOpening {
            reinforcement: None,
            width: 2400.0,
            height: 1500.0,
            offset: Some([800.0, 750.0]),
        }];
        model.wall_attrs.push(WallAttr {
            elem: ElemId(0),
            opening_area: 0.0,
            opening_weight: 0.0,
            slit: Default::default(),
            openings: openings.clone(),
            finish_intensity: 0.0,
        });
        add_wall_plate(&mut model, openings, WallSlit::default());
        let opening = sepika_core::model::rc_wall_opening_assessment(
            model.element(ElemId(0)).unwrap(),
            &model,
        )
        .unwrap()
        .unwrap();
        assert!(opening.r0() > 0.4);
        assert!(opening.r2() < 0.6);
        let walls = collect_misc_walls(&model);
        assert_eq!(walls.len(), 1);
        let w = &walls[0];
        assert!((w.lw - 4000.0).abs() < 1e-9);
        assert!((w.h - 3000.0).abs() < 1e-9);
        assert!((w.wing_length(0) - 800.0).abs() < 1e-9);
        assert!((w.wing_length(1) - 800.0).abs() < 1e-9);
        assert!((w.strip_height(false) - 750.0).abs() < 1e-9);
        assert!((w.strip_height(true) - 750.0).abs() < 1e-9);
        assert_eq!(attached_opening_columns(&model).count(), 2);
        model.wall_plates[0].slit.column_face[0] = true;
        let sides = attached_opening_columns(&model).collect::<Vec<_>>();
        assert_eq!(sides.len(), 1);
        assert_eq!(sides[0].2, Some(1500.));
        model.wall_plates[0].slit.beam_face = [true; 2];
        assert_eq!(attached_opening_columns(&model).count(), 0);
    }

    #[test]
    fn test_misc_wall_without_positioned_opening_splits_half() {
        let (mut model, data) = make_model(100.0);
        model.elements.push(data);
        add_wall_plate(&mut model, vec![], WallSlit::default());
        let walls = collect_misc_walls(&model);
        assert_eq!(walls.len(), 1);
        assert!((walls[0].wing_length(0) - 2000.0).abs() < 1e-9);
        assert!((walls[0].strip_height(true) - 1500.0).abs() < 1e-9);
    }

    #[test]
    fn test_strip_height_follows_beam_face_slit() {
        let geom = |beam_face: [bool; 2]| InFrameMiscWallGeometry {
            t: 150.0,
            lw: 4000.0,
            h: 3000.0,
            bottom_pair: Some([NodeId(0), NodeId(1)]),
            top_pair: Some([NodeId(3), NodeId(2)]),
            bottom_dir: [1.0, 0.0, 0.0],
            envelope: None,
            plate: sepika_core::ids::WallPlateId(0),
            slit: WallSlit {
                column_face: [false, false],
                beam_face,
            },
        };

        let plain = geom([false, false]);
        assert!((plain.strip_height(false) - 1500.0).abs() < 1e-9);
        assert!((plain.strip_height(true) - 1500.0).abs() < 1e-9);

        let bottom = geom([true, false]);
        assert!((bottom.strip_height(false) - 0.0).abs() < 1e-9);
        assert!((bottom.strip_height(true) - 3000.0).abs() < 1e-9);

        let top = geom([false, true]);
        assert!((top.strip_height(false) - 3000.0).abs() < 1e-9);
        assert!((top.strip_height(true) - 0.0).abs() < 1e-9);
    }

    #[test]
    fn test_any_slit_breaks_seismic_wall() {
        for slit in [
            WallSlit {
                column_face: [true, false],
                beam_face: [false, false],
            },
            WallSlit {
                column_face: [false, false],
                beam_face: [true, false],
            },
            WallSlit {
                column_face: [false, false],
                beam_face: [false, true],
            },
        ] {
            let (mut model, data) = make_model(150.0);
            model.elements.push(data.clone());
            model.wall_attrs.push(WallAttr {
                elem: ElemId(0),
                opening_area: 0.0,
                opening_weight: 0.0,
                slit,
                openings: vec![],
                finish_intensity: 0.0,
            });
            assert!(
                !wall_is_seismic(&data, &model),
                "1 辺でも切れていれば不成立: {slit:?}"
            );
        }
    }

    #[test]
    fn test_plate_without_thickness_is_not_counted_as_misc_stiffness() {
        let (mut model, data) = make_model(150.0);
        model.elements.push(data);
        model.wall_attrs.push(WallAttr {
            elem: ElemId(0),
            opening_area: 0.0,
            opening_weight: 0.0,
            slit: sepika_core::model::WallSlit {
                column_face: [true, true],
                beam_face: [false, false],
            },
            openings: vec![],
            finish_intensity: 0.0,
        });
        add_wall_plate(
            &mut model,
            vec![],
            WallSlit {
                column_face: [true, true],
                beam_face: [false, false],
            },
        );
        let walls = collect_misc_walls(&model);
        assert_eq!(walls.len(), 1);
        assert_eq!(walls[0].slit.column_face, [true, true]);
        assert_eq!(
            misc_stiffness_wall_plates(&model),
            vec![sepika_core::ids::WallPlateId(0)],
            "板厚を引ける壁版は算入対象に載る"
        );

        model.wall_plates[0].section = None;
        assert!(
            misc_stiffness_wall_plates(&model).is_empty(),
            "板厚を引けない壁版は載らない"
        );
    }

    #[test]
    fn test_column_face_slit_is_per_side() {
        let (mut model, data) = make_model(150.0);
        model.elements.push(data);
        model.wall_attrs.push(WallAttr {
            elem: ElemId(0),
            opening_area: 0.0,
            opening_weight: 0.0,
            slit: sepika_core::model::WallSlit {
                column_face: [true, false],
                beam_face: [false, false],
            },
            openings: vec![],
            finish_intensity: 0.0,
        });
        add_wall_plate(
            &mut model,
            vec![],
            WallSlit {
                column_face: [true, false],
                beam_face: [false, false],
            },
        );
        let walls = collect_misc_walls(&model);
        assert_eq!(walls.len(), 1);
        let faces = model.wall_plates[0]
            .column_face_nodes(&model)
            .expect("下辺 2 節点");
        let bottom = walls[0].bottom_pair.expect("下辺の節点対");
        let expected = [bottom[0] == faces[0], bottom[1] == faces[0]];
        assert_eq!(walls[0].slit.column_face, expected);
    }

    #[test]
    fn 未展開モデルの覆う壁版は雑壁に算入しない() {
        let (mut model, _data) = make_model(150.0);
        add_wall_plate(&mut model, vec![], WallSlit::default());
        assert!(
            model.elements.iter().all(|e| e.kind != ElementKind::Wall),
            "壁エレメントを持たないモデル"
        );
        assert!(collect_misc_walls(&model).is_empty());
    }

    #[test]
    fn test_seismic_wall_not_collected() {
        let (mut model, data) = make_model(150.0);
        model.elements.push(data);
        add_wall_plate(&mut model, vec![], WallSlit::default());
        assert!(collect_misc_walls(&model).is_empty());
    }
}
