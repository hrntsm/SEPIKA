//! 壁脚共通切断面における壁全体内力の回収。

use sepika_core::geom::vec3::{cross, dot, sub, unit};
use sepika_core::ids::ElemId;
use sepika_core::model::{ElementData, ElementKind, EndCondition, Model, SupportMemberId};
use sepika_core::section_shape::SectionShape;

type ForcesAt<'a> = &'a [(f64, [f64; 6])];

/// 同じ壁脚faceの壁全体内力。Nは圧縮正 `[N]`、Qは局所面内 `[N]`、Mは `[Nmm]`。
/// 共通壁軸はxが下→上、yが下辺a→b、z=x×yで、Qはy成分、Mはz成分。
#[derive(Clone, Copy, Debug)]
pub struct WallFaceForces {
    /// 合成項絶対値和の32·f64::EPSILON以下の相殺残差は0とする。
    pub compression_n: f64,
    pub shear_n: f64,
    pub moment_nmm: f64,
    pub physical_area_mm2: f64,
    pub depth_mm: f64,
}

impl WallFaceForces {
    /// 壁脚のせん断スパン比の絶対値。分母が非正または計算値が非有限なら None。
    pub fn shear_span_ratio(&self) -> Option<f64> {
        let denominator = self.shear_n.abs() * self.depth_mm;
        if !denominator.is_finite() || denominator <= 0.0 {
            return None;
        }
        let ratio = self.moment_nmm.abs() / denominator;
        ratio.is_finite().then_some(ratio)
    }
}

/// 同質正方形RC側柱を持つ単独無開口鉛直壁の共通faceを解決する。
pub struct StaticWallFace {
    wall: ElemId,
    columns: [ElemId; 2],
    column_positions: [f64; 2],
    column_signs: [f64; 2],
    column_axes: [[[f64; 3]; 3]; 2],
    y: [f64; 3],
    z: [f64; 3],
    face_mm: f64,
    arms_mm: [f64; 2],
    pub physical_area_mm2: f64,
    pub depth_mm: f64,
}

/// 壁脚共通断面の成立条件または内力回収に失敗した理由。
#[derive(Debug, thiserror::Error)]
pub enum WallFaceError {
    #[error("{0}")]
    Invalid(String),
    #[error("{0}")]
    MissingInput(String),
    #[error("{0}")]
    Unsupported(String),
    #[error("{0}")]
    MissingResponse(String),
    #[error("{0}")]
    ReleaseResidual(String),
}

impl From<String> for WallFaceError {
    fn from(reason: String) -> Self {
        Self::Invalid(reason)
    }
}

impl StaticWallFace {
    /// 内力バッチと同じ検証・壁展開済みModelの壁を渡す。
    /// 共通face・対応側柱の条件が未解決の場合、壁ID付きのErrを返す。
    pub fn new(wall: &ElementData, model: &Model) -> Result<Self, WallFaceError> {
        let fail = |reason: &str| format!("壁 ID {}: {reason}", wall.id.0);
        let g = sepika_core::model::wall_element_geometry(wall, model)
            .ok_or_else(|| fail("壁幾何が不明です"))?;
        if g.ex_bottom[2].abs() > 1e-9
            || unit(sub(g.top_center, g.bottom_center)).is_none_or(|x| x[2] < 1.0 - 1e-9)
            || (g.lw_bottom - g.lw_top).abs() > 1e-9 * g.lw
        {
            return Err(WallFaceError::Unsupported(fail(
                "矩形鉛直壁以外は未対応です",
            )));
        }
        if model
            .wall_attrs
            .iter()
            .any(|a| a.elem == wall.id && a.total_opening_area() != 0.0)
        {
            return Err(WallFaceError::Unsupported(fail("開口壁は未対応です")));
        }
        let beams: Vec<_> = model
            .elements
            .iter()
            .filter(|e| {
                e.kind.is_primary_frame_support()
                    && e.nodes.len() == 2
                    && g.bottom.iter().all(|n| e.nodes.contains(n))
            })
            .collect();
        if beams.len() != 1 {
            return Err(WallFaceError::Invalid(fail(
                "壁脚支持梁を一意に解決できません",
            )));
        }
        if model
            .element_section(beams[0])
            .and_then(|s| s.shape.as_ref())
            .is_none()
        {
            return Err(WallFaceError::MissingInput(fail(
                "壁脚支持梁の断面形状が不足しています",
            )));
        }
        let face_mm = sepika_core::face_distance::wall_support_face(
            model,
            SupportMemberId::Primary(beams[0].id),
            [0.0, 0.0, 1.0],
        )
        .map_err(|e| fail(&e))?;
        if !face_mm.is_finite() || face_mm < 0.0 || face_mm >= g.h / 2.0 {
            return Err(WallFaceError::Invalid(fail("壁脚支持梁のfaceが不正です")));
        }
        let mut columns = [ElemId(0); 2];
        let mut positions = [0.0; 2];
        let mut signs = [0.0; 2];
        let mut axes = [[[0.0; 3]; 3]; 2];
        let mut dimensions = [None; 2];
        let mut first_width_mm = None;
        let index = sepika_core::model::WallSideColumnIndex::build(model);
        let bindings = index.wall_replacement_bindings(wall.id).map_err(|issues| {
            issues
                .iter()
                .map(|issue| crate::factory::wall_side_column_issue_message(issue, None))
                .collect::<Vec<_>>()
                .join("; ")
        })?;
        for side in 0..2 {
            let edge = [g.bottom[side], g.top[side]];
            let matches: Vec<_> = bindings
                .iter()
                .filter(|binding| binding.side == side)
                .collect();
            if matches.len() != 1 {
                return Err(WallFaceError::Invalid(fail(
                    "必要な両側柱を一意に解決できません",
                )));
            }
            let col = model.element(matches[0].column).ok_or_else(|| {
                WallFaceError::MissingInput(fail("側柱の部材参照が不足しています"))
            })?;
            let col_fail = |reason: &str| fail(&format!("側柱 ID {}: {reason}", col.id.0));
            for support in model.elements.iter().filter(|e| {
                e.kind.is_primary_frame_support()
                    && e.nodes.len() == 2
                    && e.id != col.id
                    && e.id != beams[0].id
                    && e.nodes.contains(&edge[0])
            }) {
                let other = *support
                    .nodes
                    .iter()
                    .find(|n| **n != edge[0])
                    .ok_or_else(|| col_fail("接続材が退化しています"))?;
                let delta = sub(
                    model.nodes[other.index()].coord,
                    model.nodes[edge[0].index()].coord,
                );
                if unit(delta).is_some_and(|axis| axis[2].abs() < 1e-9) {
                    let other_face = sepika_core::face_distance::wall_support_face(
                        model,
                        SupportMemberId::Primary(support.id),
                        [0.0, 0.0, 1.0],
                    )
                    .map_err(|e| col_fail(&e))?;
                    if other_face > face_mm {
                        return Err(WallFaceError::Invalid(col_fail(&format!(
                            "接続梁 ID {} の別faceが支配します",
                            support.id.0
                        ))));
                    }
                } else if unit(delta).is_none_or(|axis| axis[2].abs() < 1.0 - 1e-9) {
                    return Err(WallFaceError::Invalid(col_fail(
                        "接続材のface平面・方向を同定できません",
                    )));
                }
            }
            if col.end_cond != [EndCondition::Fixed; 2] {
                return Err(WallFaceError::Unsupported(col_fail(
                    "元端条件が両端固定の面内解放経路以外は未対応です",
                )));
            }
            let walls = model
                .elements
                .iter()
                .filter(|e| {
                    e.kind == ElementKind::Wall
                        && e.nodes.contains(&edge[0])
                        && e.nodes.contains(&edge[1])
                })
                .filter(|e| {
                    !sepika_core::model::is_rc_wall(e, model)
                        || sepika_core::model::wall_element_geometry(e, model).is_none()
                        || !super::misc_wall::is_resolved_misc_wall(e, model)
                });
            if !walls.map(|e| e.id).eq([wall.id]) {
                return Err(WallFaceError::Unsupported(col_fail("共有側柱は未対応です")));
            }
            let section = model
                .member_section_at_node(col, edge[0])
                .ok_or_else(|| WallFaceError::MissingInput(col_fail("柱脚断面が不足しています")))?;
            let shape = section
                .shape
                .as_ref()
                .ok_or_else(|| WallFaceError::MissingInput(col_fail("断面形状が不足しています")))?;
            let SectionShape::RcColumnRect { b, d, .. } = shape else {
                return Err(WallFaceError::Unsupported(col_fail(
                    "正方形RC側柱以外は未対応です",
                )));
            };
            if b != d || first_width_mm.is_some_and(|width| width != *b) {
                return Err(WallFaceError::Unsupported(col_fail(
                    "左右同寸法の同質正方形RC側柱以外は未対応です",
                )));
            }
            first_width_mm = Some(*b);
            let mat = section
                .material
                .and_then(|id| model.materials.get(id.index()))
                .ok_or_else(|| WallFaceError::MissingInput(col_fail("材料が不足しています")))?;
            let wall_mat = model
                .element_material(wall)
                .ok_or_else(|| WallFaceError::MissingInput(fail("壁材料が不足しています")))?;
            if mat.category != wall_mat.category
                || mat.fc != wall_mat.fc
                || mat.concrete_class != wall_mat.concrete_class
                || mat.young != wall_mat.young
                || mat.poisson != wall_mat.poisson
                || mat.shear != wall_mat.shear
            {
                return Err(WallFaceError::Invalid(col_fail(
                    "壁と同質の材料ではありません",
                )));
            }
            let lower_i = col.nodes[0] == edge[0];
            let face = if lower_i {
                col.rigid_zone.face_i
            } else {
                col.rigid_zone.face_j
            };
            if face.is_none_or(|f| (f - face_mm).abs() > 1e-9 * g.h) {
                return Err(WallFaceError::Invalid(col_fail(
                    "共通壁脚faceと側柱faceが不一致または由来不明です",
                )));
            }
            let frame = crate::transform::LocalFrame::from_nodes(
                model.nodes[col.nodes[0].index()].coord,
                model.nodes[col.nodes[1].index()].coord,
                col.local_axis.ref_vector,
            )
            .map_err(col_fail)?;
            if dot(frame.rot[1], g.ex_bottom)
                .abs()
                .max(dot(frame.rot[2], g.ex_bottom).abs())
                < 1.0 - 1e-9
            {
                return Err(WallFaceError::Invalid(col_fail(
                    "断面方向が壁面内軸に平行ではありません",
                )));
            }
            columns[side] = col.id;
            positions[side] = if lower_i {
                face_mm / g.h
            } else {
                1.0 - face_mm / g.h
            };
            signs[side] = if lower_i { 1.0 } else { -1.0 };
            axes[side] = frame.rot;
            dimensions[side] = Some([*d, *b]);
        }
        let t = match model.element_section(wall).and_then(|s| s.shape.as_ref()) {
            Some(SectionShape::RcWall { thickness, .. }) => *thickness,
            _ => {
                return Err(WallFaceError::MissingInput(fail(
                    "RC壁断面が不足しています",
                )))
            }
        };
        let p =
            sepika_core::section_shape::wall_rectangular_section_properties(g.lw, t, dimensions)
                .ok_or_else(|| fail("物理断面を解決できません"))?;
        Ok(Self {
            wall: wall.id,
            columns,
            column_positions: positions,
            column_signs: signs,
            column_axes: axes,
            y: g.ex_bottom,
            z: cross([0.0, 0.0, 1.0], g.ex_bottom),
            face_mm,
            arms_mm: [-g.lw / 2.0, g.lw / 2.0],
            physical_area_mm2: p.area,
            depth_mm: g.lw + dimensions.iter().flatten().map(|d| d[0]).sum::<f64>() / 2.0,
        })
    }

    /// 壁への直接部材荷重を拒否する。側柱の軸荷重は長期N回収時だけ許す。
    pub fn ensure_loads(
        &self,
        cases: &[sepika_core::model::LoadCase],
        axial_only: bool,
    ) -> Result<(), String> {
        for load in cases.iter().flat_map(|c| &c.member) {
            if load.elem == self.wall
                || (self.columns.contains(&load.elem)
                    && (!axial_only || load.dir[0] != 0.0 || load.dir[1] != 0.0))
            {
                return Err(format!(
                    "壁 ID {}: 部材 ID {} の部材荷重は未対応です",
                    self.wall.0, load.elem.0
                ));
            }
        }
        Ok(())
    }

    /// 中央は梁心行から一度輸送し、側柱は由来を照合したface行をそのまま使う。
    pub fn recover(
        &self,
        batch: &[(ElemId, ForcesAt<'_>)],
    ) -> Result<WallFaceForces, WallFaceError> {
        let row = |id: ElemId, pos: f64| -> Result<[f64; 6], WallFaceError> {
            let matches: Vec<_> = batch.iter().filter(|(eid, _)| *eid == id).collect();
            if matches.len() != 1 {
                return Err(WallFaceError::MissingResponse(format!(
                    "壁 ID {}: 部材 ID {} の応答不足または重複です",
                    self.wall.0, id.0
                )));
            }
            let rows: Vec<_> = matches[0]
                .1
                .iter()
                .filter(|(p, _)| (*p - pos).abs() <= 16.0 * f64::EPSILON)
                .collect();
            if rows.len() != 1 || rows[0].1.iter().any(|v| !v.is_finite()) {
                return Err(WallFaceError::MissingResponse(format!(
                    "壁 ID {}: 部材 ID {} の必要face応答が不足・重複・非有限です",
                    self.wall.0, id.0
                )));
            }
            Ok(rows[0].1)
        };
        self.recover_sections(
            row(self.wall, 0.0)?,
            [
                row(self.columns[0], self.column_positions[0])?,
                row(self.columns[1], self.column_positions[1])?,
            ],
        )
    }

    /// 共通faceを横切る側柱と各側柱の材軸比を、壁の左右順に返す。
    pub fn column_queries(&self) -> [(ElemId, f64); 2] {
        std::array::from_fn(|i| (self.columns[i], self.column_positions[i]))
    }

    /// 下側梁心から壁脚共通faceまでの鉛直距離 [mm]。
    pub fn height_above_lower_beam_center_mm(&self) -> f64 {
        self.face_mm
    }

    /// 壁梁心位置と左右の側柱face位置の局所6成分を合成する。
    pub fn recover_sections(
        &self,
        central: [f64; 6],
        columns: [[f64; 6]; 2],
    ) -> Result<WallFaceForces, WallFaceError> {
        if central
            .iter()
            .chain(columns.iter().flatten())
            .any(|v| !v.is_finite())
        {
            return Err(WallFaceError::Invalid(format!(
                "壁 ID {}: 必要face応答が非有限です",
                self.wall.0
            )));
        }
        let mut compression_n = -central[0];
        let mut compression_scale_n = central[0].abs();
        let mut moment_nmm = central[5] + central[1] * self.face_mm;
        for (side, f) in columns.into_iter().enumerate() {
            let axis = self.column_axes[side];
            let s = self.column_signs[side];
            let q = s * (f[1] * dot(axis[1], self.y) + f[2] * dot(axis[2], self.y));
            let m = s * (f[4] * dot(axis[1], self.z) + f[5] * dot(axis[2], self.z));
            // 縮約の丸め残差を厳密ゼロとは同一視しない。力・モーメント各スケールで照合する。
            let force_scale = central[1].abs().max(f[0].abs()).max(1.0);
            let moment_scale = central[5].abs().max(force_scale * self.depth_mm).max(1.0);
            if q.abs() > 1e-9 * force_scale || m.abs() > 1e-9 * moment_scale {
                return Err(WallFaceError::ReleaseResidual(format!(
                    "壁 ID {}: 側柱 ID {} の面内解放残差が許容範囲外です",
                    self.wall.0, self.columns[side].0
                )));
            }
            compression_n -= f[0];
            compression_scale_n += f[0].abs();
            moment_nmm -= self.arms_mm[side] * f[0];
        }
        if !compression_n.is_finite() || !compression_scale_n.is_finite() || !moment_nmm.is_finite()
        {
            return Err(WallFaceError::Invalid(format!(
                "壁 ID {}: 合成内力が非有限です",
                self.wall.0
            )));
        }
        if compression_n.abs() <= 32.0 * f64::EPSILON * compression_scale_n {
            compression_n = 0.0;
        }
        Ok(WallFaceForces {
            compression_n,
            moment_nmm,
            shear_n: central[1],
            physical_area_mm2: self.physical_area_mm2,
            depth_mm: self.depth_mm,
        })
    }
}

#[cfg(test)]
#[path = "../../../sepika-solver/tests/support/rc_wall_side_column_model.rs"]
pub(super) mod fixture;

#[cfg(test)]
mod tests {
    use super::*;
    type ForceRows = Vec<(f64, [f64; 6])>;
    fn rows() -> Vec<(ElemId, ForceRows)> {
        vec![
            (
                ElemId(4),
                vec![
                    (0.0, [-400_000.0, 200_000.0, 0.0, 0.0, 0.0, -1.75e9]),
                    (0.5, [-9e9, -9e9, 0.0, 0.0, 0.0, 9e15]),
                ],
            ),
            (
                ElemId(0),
                vec![(0.1, [-300_000.0, 0.0, 0.0, 0.0, 0.0, 0.0])],
            ),
            (
                ElemId(1),
                vec![(0.1, [-500_000.0, 0.0, 0.0, 0.0, 0.0, 0.0])],
            ),
        ]
    }
    fn recover(model: &Model, rows: &[(ElemId, ForceRows)]) -> Result<WallFaceForces, String> {
        let batch: Vec<_> = rows
            .iter()
            .map(|(id, rows)| (*id, rows.as_slice()))
            .collect();
        StaticWallFace::new(&model.elements[4], model)
            .and_then(|face| face.recover(&batch))
            .map_err(|e| e.to_string())
    }
    #[test]
    fn axial_cancellation_uses_relative_machine_precision_and_preserves_real_and_single_tiny_forces(
    ) {
        let model = fixture::expanded_model();
        for sign in [-1.0, 1.0] {
            let mut input = rows();
            input[0].1[0].1[0] = sign * 2.918165709075992e-11;
            input[1].1[0].1[0] = sign * 28014.16136156989;
            input[2].1[0].1[0] = -sign * 28014.161361569866;
            assert_eq!(recover(&model, &input).unwrap().compression_n, 0.0);
            input[0].1[0].1[0] = sign;
            input[1].1[0].1[0] = 28000.0;
            input[2].1[0].1[0] = -28000.0;
            assert_eq!(recover(&model, &input).unwrap().compression_n, -sign);
            input[0].1[0].1[0] = sign * 1e-12;
            input[1].1[0].1[0] = 0.0;
            input[2].1[0].1[0] = 0.0;
            assert_eq!(
                recover(&model, &input).unwrap().compression_n,
                -sign * 1e-12
            );
        }
    }

    #[test]
    fn 左右の配筋が違っても同寸法の側柱で同じ壁脚断面を回収する() {
        let mut model = fixture::expanded_model();
        let mut right = model.sections[0].clone();
        right.id = sepika_core::ids::SectionId(model.sections.len() as u32);
        let Some(SectionShape::RcColumnRect { rebar, .. }) = &mut right.shape else {
            unreachable!()
        };
        rebar.x = vec![3];
        rebar.y = vec![6];
        assert_ne!(right.shape, model.sections[0].shape);
        model.elements[1].section = Some(right.id);
        model.sections.push(right);
        let state = recover(&model, &rows()).unwrap();
        assert_eq!(state.moment_nmm, -1.29e9);
        assert_eq!(state.physical_area_mm2, 1_332_000.);
        let Some(SectionShape::RcColumnRect { b, d, .. }) =
            &mut model.sections.last_mut().unwrap().shape
        else {
            unreachable!()
        };
        *b += 100.;
        *d += 100.;
        assert!(recover(&model, &rows()).is_err());
    }

    #[test]
    fn 逆向きの左右側柱はそれぞれの柱脚断面で面積と材料を判定する() {
        let mut model = fixture::expanded_model();
        model.elements[1].nodes.reverse();
        let mut input = rows();
        input[2].1[0].0 = 0.9;
        let mut foot = model.sections[0].clone();
        foot.id = sepika_core::ids::SectionId(model.sections.len() as u32);
        let Some(SectionShape::RcColumnRect { b, d, .. }) = &mut foot.shape else {
            unreachable!()
        };
        *b = 500.;
        *d = 500.;
        foot.width = 500.;
        foot.depth = 500.;
        let id = foot.id;
        model.sections.push(foot);
        model.set_member_end_sections(ElemId(0), [Some(id), None]);
        model.set_member_end_sections(ElemId(1), [None, Some(id)]);
        let state = recover(&model, &input).unwrap();
        assert_eq!(state.physical_area_mm2, 1_130_000.);
        assert_eq!(state.depth_mm, 4500.);
        model.set_member_end_sections(ElemId(1), [Some(id), None]);
        let error = recover(&model, &input).unwrap_err();
        assert!(error.contains("左右同寸法"), "{error}");
        model.set_member_end_sections(ElemId(1), [None, Some(id)]);
        let mut concrete = model.materials[0].clone();
        concrete.id = sepika_core::ids::MaterialId(model.materials.len() as u32);
        concrete.fc = Some(30.);
        model.sections[id.index()].material = Some(concrete.id);
        model.materials.push(concrete);
        let error = recover(&model, &input).unwrap_err();
        assert!(error.contains("同質の材料"), "{error}");
    }

    #[test]
    fn 隣接する耐震壁は共有側柱となり開口雑壁は壁脚内力を妨げない() {
        use sepika_core::ids::NodeId;
        use sepika_core::model::WallAttr;

        let mut model = fixture::expanded_model();
        for i in [1, 3] {
            let mut node = model.nodes[i].clone();
            node.id = NodeId(model.nodes.len() as u32);
            node.coord[0] = 8000.;
            model.nodes.push(node);
        }
        for (source, nodes) in [
            (1, vec![4, 5]),
            (2, vec![3, 5]),
            (3, vec![1, 4]),
            (4, vec![1, 4, 5, 3]),
        ] {
            let mut element = model.elements[source].clone();
            element.id = ElemId(model.elements.len() as u32);
            element.nodes = nodes.into_iter().map(NodeId).collect();
            model.elements.push(element);
        }
        assert!(recover(&model, &rows()).unwrap_err().contains("共有側柱"));
        model.wall_attrs.push(WallAttr {
            elem: ElemId(8),
            opening_area: 3_000_000.,
            opening_weight: 0.,
            slit: Default::default(),
            openings: vec![],
            finish_intensity: 0.,
        });
        assert!(recover(&model, &rows()).unwrap_err().contains("共有側柱"));
        model.wall_attrs[0]
            .openings
            .push(sepika_core::model::WallOpening {
                width: 2000.,
                height: 1500.,
                offset: Some([1000., 750.]),
                reinforcement: None,
            });
        let face = recover(&model, &rows()).unwrap();
        assert_eq!(face.compression_n, 1_200_000.);
        assert_eq!(face.shear_n, 200_000.);
        assert_eq!(face.moment_nmm, -1.29e9);
    }

    #[test]
    fn frame_representations_preserve_common_face_and_reject_invalid_bindings() {
        let kind = ElementKind::Beam;
        let mut model = fixture::expanded_model();
        for frame in &mut model.elements[..4] {
            frame.kind = kind;
        }
        let state = recover(&model, &rows()).unwrap();
        assert_eq!(state.compression_n, 1_200_000.0);
        assert_eq!(state.shear_n, 200_000.0);
        assert_eq!(state.moment_nmm, -1.29e9);
        assert_eq!(state.physical_area_mm2, 1_332_000.0);
        assert_eq!(state.depth_mm, 4600.0);
        if kind == ElementKind::Beam {
            // 柱脚の主筋を左右で減増しても、せん断ばねの正負の耐力は中央断面で決まる。
            for (column, bar_count) in [(ElemId(0), 3), (ElemId(1), 6)] {
                let mut foot = model.sections[0].clone();
                let id = sepika_core::ids::SectionId(model.sections.len() as u32);
                foot.id = id;
                let Some(SectionShape::RcColumnRect { rebar, .. }) = &mut foot.shape else {
                    unreachable!()
                };
                rebar.x = vec![bar_count];
                model.sections.push(foot);
                model.set_member_end_sections(column, [Some(id), None]);
            }
            let original_method = model.stress_cfg.rc_wall_shear_method;
            for (method, expected) in [
                (
                    sepika_core::model::RcWallShearMethod::ArakawaMin,
                    2_006_534.471365995,
                ),
                (
                    sepika_core::model::RcWallShearMethod::ArakawaMean,
                    2_676_420.1354640694,
                ),
            ] {
                model.stress_cfg.rc_wall_shear_method = method;
                let qu =
                super::super::wall_element::WallElement::directional_shear_capacity_at_reference(
                    &model.elements[4],
                    &model,
                    crate::factory::StrengthBasis::Nominal,
                    state.compression_n,
                    [6450.0 / 4600.0; 2],
                )
                .unwrap();
                assert!((qu[0] - expected).abs() < 1e-6);
                assert_eq!(qu[0], qu[1]);
            }
            model.stress_cfg.rc_wall_shear_method = original_method;
        }
        model.sections[0].frame_use = None;
        let error = recover(&model, &rows()).unwrap_err();
        assert!(error.contains("側柱には柱用断面が必要"), "{error}");
    }

    #[test]
    fn zero_shear_leaves_span_ratio_unresolved_and_zero_moment_with_shear_is_zero() {
        let state = WallFaceForces {
            compression_n: 0.0,
            shear_n: 0.0,
            moment_nmm: 0.0,
            physical_area_mm2: 1_332_000.0,
            depth_mm: 4600.0,
        };
        assert_eq!(state.shear_span_ratio(), None);
        assert_eq!(
            WallFaceForces {
                moment_nmm: 1.29e9,
                ..state
            }
            .shear_span_ratio(),
            None
        );
        for shear_n in [200_000.0, -200_000.0] {
            let at_inflection = WallFaceForces { shear_n, ..state };
            assert_eq!(at_inflection.shear_span_ratio(), Some(0.0));
        }
    }

    #[test]
    fn rotation_end_order_and_sign_changes_preserve_physical_state() {
        for rotation in [false, true] {
            for reversed in [false, true] {
                for sign in [-1.0, 1.0] {
                    let mut m = fixture::expanded_model();
                    let mut r = rows();
                    r[0].1[0].1[1] *= sign;
                    r[0].1[0].1[5] *= sign;
                    if sign == -1.0 {
                        r.swap(1, 2);
                        r[1].0 = ElemId(0);
                        r[2].0 = ElemId(1);
                    }
                    if reversed {
                        for c in &mut m.elements[..2] {
                            c.nodes.reverse();
                        }
                        r[1].1[0].0 = 0.9;
                        r[2].1[0].0 = 0.9;
                    }
                    if rotation {
                        for n in &mut m.nodes {
                            let [x, y, z] = n.coord;
                            n.coord = [-y, x, z];
                        }
                        for e in &mut m.elements {
                            let [x, y, z] = e.local_axis.ref_vector;
                            e.local_axis.ref_vector = [-y, x, z];
                        }
                    }
                    let state = recover(&m, &r).unwrap();
                    assert_eq!(state.moment_nmm.abs(), 1.29e9);
                    assert_eq!(state.shear_n.abs(), 200_000.0);
                    assert_eq!(state.compression_n, 1_200_000.0);
                }
            }
        }
    }
    #[test]
    fn missing_nonfinite_near_face_and_unproven_face_are_not_zero_response() {
        let m = fixture::expanded_model();
        for bad in 0..5 {
            let mut r = rows();
            match bad {
                0 => {
                    r.pop();
                }
                1 => r[1].1.clear(),
                2 => r[1].1[0].1[0] = f64::NAN,
                3 => r[1].1[0].0 += 1e-10,
                _ => r[0].1.remove(0).0 = 0.1,
            }
            assert!(recover(&m, &r).is_err());
        }
        for face in [None, Some(301.0)] {
            let mut m = m.clone();
            m.elements[0].rigid_zone.face_i = face;
            assert!(recover(&m, &rows()).is_err());
        }
        let mut zero = rows();
        for (_, r) in &mut zero {
            r[0].1[0] = 0.0;
        }
        assert_eq!(recover(&m, &zero).unwrap().compression_n, 0.0);
    }

    #[test]
    fn common_face_does_not_use_rigidity_length_or_apply_side_transport_twice() {
        let mut m = fixture::expanded_model();
        for c in &mut m.elements[..2] {
            c.rigid_zone.length_i = 900.0;
        }
        let state = recover(&m, &rows()).unwrap();
        assert_eq!(state.moment_nmm, -1.29e9);
        let mut wrong = rows();
        wrong[1].1[0].1[5] = 90_000_000.0;
        assert!(recover(&m, &wrong).unwrap_err().contains("面内解放残差"));
    }

    #[test]
    fn another_connected_beam_cannot_supply_common_wall_face() {
        let mut m = fixture::expanded_model();
        let mut node = m.nodes[1].clone();
        node.id = sepika_core::ids::NodeId(4);
        node.coord = [0.0, 4000.0, 0.0];
        m.nodes.push(node);
        let mut section = m.sections[1].clone();
        section.id = sepika_core::ids::SectionId(3);
        let Some(SectionShape::RcBeamRect { d, .. }) = &mut section.shape else {
            panic!()
        };
        *d = 1000.0;
        m.sections.push(section);
        let mut beam = m.elements[3].clone();
        beam.id = ElemId(5);
        beam.nodes = [sepika_core::ids::NodeId(0), sepika_core::ids::NodeId(4)]
            .into_iter()
            .collect();
        beam.section = Some(sepika_core::ids::SectionId(3));
        m.elements.push(beam);
        assert!(recover(&m, &rows()).unwrap_err().contains("別faceが支配"));
        m.sections[1].shape = None;
        assert!(recover(&m, &rows()).unwrap_err().contains("断面形状が不足"));
    }

    #[test]
    fn direct_factory_requires_explicit_finite_positive_run_capacity() {
        let m = fixture::expanded_model();
        for qu in [None, Some([0.0, 1.0]), Some([1.0, f64::NAN])] {
            assert!(std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
                crate::factory::build_nonlinear_behavior(
                    &m.elements[4],
                    &m,
                    crate::factory::StrengthBasis::Nominal,
                    sepika_core::model::AnalysisKind::TimeHistory,
                    qu,
                )
            }))
            .is_err());
        }
        for n in [-1.0, 1_332_000.0 * 24.0 * 0.4 + 1.0, f64::NAN] {
            assert!(
                super::super::wall_element::WallElement::directional_shear_capacity_at_reference(
                    &m.elements[4],
                    &m,
                    crate::factory::StrengthBasis::Nominal,
                    n,
                    [1.0; 2]
                )
                .is_err()
            );
        }
    }
}
