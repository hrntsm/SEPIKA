use crate::behavior::RoofPanelResponse;
use crate::behavior::{ElementUpdateError, PanelColumnSection};
use sepika_core::geom::vec3::dot;
use sepika_core::ids::NodeId;
use sepika_core::model::Model;
use sepika_core::panel_zone::{
    panel_joint_planes, steel_panel_face_sections, PanelAnalysisJoint, PanelShapeKind,
    PanelStrengthBasis, PANEL_DIRECTION_TOL,
};
use sepika_core::section_shape::SectionShape;

#[derive(Clone, serde::Deserialize, serde::Serialize)]
pub(super) struct PanelResponse {
    pub(super) moment: [f64; 2],
    pub(super) tangent: [[f64; 2]; 2],
    plastic: [f64; 2],
    pub(super) roof: Option<RoofPanelResponse>,
    pub(super) axial_slope: [f64; 2],
    pub(super) axial_gradient: Vec<(usize, f64)>,
}

#[derive(Clone, serde::Deserialize, serde::Serialize)]
pub(super) struct NonlinearPanelState {
    pub(super) trial: PanelResponse,
    committed: PanelResponse,
}

impl NonlinearPanelState {
    pub(super) fn commit(&mut self) {
        self.committed.clone_from(&self.trial);
    }

    pub(super) fn revert(&mut self) {
        self.trial.clone_from(&self.committed);
    }
}

pub(super) struct NonlinearPanel {
    pub(super) columns: smallvec::SmallVec<[PanelColumnSection; 2]>,
    pub(super) state: NonlinearPanelState,
    joint: PanelAnalysisJoint,
    pub(super) axes: [[f64; 3]; 2],
    diagonal_outer_radius_mm: Option<f64>,
    area_mm2: f64,
}

impl NonlinearPanel {
    pub(super) fn new(
        model: &Model,
        node: NodeId,
        mut joint: PanelAnalysisJoint,
        basis: crate::factory::StrengthBasis,
    ) -> Result<Self, String> {
        let invalid = |reason: &str| format!("接合部 ID {} の非線形仕口パネル: {reason}", node.0);
        let column = model
            .element(joint.column)
            .ok_or_else(|| invalid("採用柱がありません"))?;
        let adopted = model
            .member_section_at_node(column, node)
            .ok_or_else(|| invalid("採用柱断面がありません"))?;
        let design_material = adopted
            .material
            .and_then(|id| model.materials.get(id.index()))
            .filter(|material| {
                basis == crate::factory::StrengthBasis::MaterialStrength
                    && sepika_core::material_grade::steel_grade_base(&material.name).is_some()
            });
        let base_fy_mpa = joint.panels[0].fy;
        if let Some(material) = design_material {
            for panel in &mut joint.panels {
                panel.fy = sepika_core::material_grade::resolve_steel_material_strength(
                    material,
                    panel.product_thickness_mm,
                )
                .map_err(|reason| invalid(&reason))?;
            }
        }
        let planes = panel_joint_planes(model, node, &model.elements);
        let roof = planes.len() == 2
            && basis == crate::factory::StrengthBasis::MaterialStrength
            && joint.panels[0].geometry.kind == PanelShapeKind::SquareBox;
        if !roof && planes.len() != 1 {
            return Err(invalid(
                "標準形式の非線形復元力には単一の載荷構面が必要です",
            ));
        }
        let plane = &planes[0];
        for p in &planes {
            p.standard_applicability(node)
                .map_err(|reason| invalid(&reason))?;
        }
        let positions = *plane
            .beams
            .first()
            .ok_or_else(|| invalid("梁フランジ位置がありません"))?
            .flanges
            .as_ref()
            .map_err(|reason| invalid(reason))?;
        if roof {
            if dot(plane.axis, planes[1].axis).abs() > PANEL_DIRECTION_TOL
                || planes.iter().any(|p| {
                    !joint
                        .moment_axes
                        .iter()
                        .any(|a| dot(*a, p.axis).abs() <= PANEL_DIRECTION_TOL)
                })
                || joint.panels[0] != joint.panels[1]
            {
                return Err(invalid(
                    "二軸仕口パネルには柱主軸に沿う直交2構面と同一のパネル諸元が必要です",
                ));
            }
            for beam in planes.iter().flat_map(|p| &p.beams) {
                let f = beam.flanges.as_ref().map_err(|reason| invalid(reason))?;
                if !sepika_core::panel_zone::standard_flange_differences(
                    f.upper - positions.upper,
                    f.lower - positions.lower,
                ) {
                    return Err(invalid(
                        "二軸仕口パネルの梁フランジ位置が構面間で異なります",
                    ));
                }
            }
        }
        let normal = [-plane.axis[1], plane.axis[0], 0.0];
        let axes = if roof {
            joint.moment_axes
        } else {
            [normal, plane.axis]
        };
        let [strong, weak] = joint.moment_axes.map(|axis| dot(axis, normal).abs());
        let diagonal_outer_radius_mm = match joint.panels[0].geometry.kind {
            PanelShapeKind::H { .. } if weak <= PANEL_DIRECTION_TOL => None,
            PanelShapeKind::H { .. } => {
                return Err(invalid("H形の載荷構面が強軸と整列していません"))
            }
            PanelShapeKind::Pipe => None,
            PanelShapeKind::SquareBox if strong.min(weak) <= PANEL_DIRECTION_TOL => None,
            PanelShapeKind::SquareBox if (strong - weak).abs() <= PANEL_DIRECTION_TOL => {
                let Some(SectionShape::SteelBox {
                    corner_r: Some(radius),
                    ..
                }) = adopted.shape
                else {
                    return Err(invalid(
                        "正方形等厚鋼管の45度全塑性耐力には外側角半径が必要です",
                    ));
                };
                Some(radius)
            }
            _ => {
                return Err(invalid(
                    "正方形等厚鋼管の載荷構面は柱主軸または45度方向に限ります",
                ))
            }
        };
        let strength_basis = if design_material.is_some() {
            PanelStrengthBasis::Design
        } else {
            PanelStrengthBasis::Nominal
        };
        let columns = steel_panel_face_sections(model, node, positions, &model.elements)
            .map_err(|reason| invalid(&reason))?;
        if roof {
            let [lower] = columns.as_slice() else {
                return Err(invalid("二軸仕口パネルの対象は下柱のみの柱頭です"));
            };
            if lower.is_upper
                || lower.element != joint.column
                || lower.axis[0].hypot(lower.axis[1]) > PANEL_DIRECTION_TOL
            {
                return Err(invalid("二軸仕口パネルには鉛直の下柱1本が必要です"));
            }
            let fy = sepika_core::panel_zone::panel_column_strength_mpa(
                model,
                node,
                column,
                strength_basis,
            )
            .map_err(|reason| invalid(&reason))?;
            if fy != base_fy_mpa {
                return Err(invalid("下柱とパネルの割増前の基準強度が一致しません"));
            }
        } else {
            let pair = columns
                .as_slice()
                .try_into()
                .map_err(|_| invalid("鉛直パネル仮定の断面位置には上下柱が1本ずつ必要です"))?;
            sepika_core::panel_zone::uniform_vertical_panel_strength_mpa(
                model,
                node,
                pair,
                strength_basis,
            )
            .map_err(|reason| invalid(&reason))?;
        }
        if column.section != Some(adopted.id) {
            model
                .element_section(column)
                .ok_or_else(|| invalid("採用柱の中央断面がありません"))?
                .resolved_area()
                .map_err(|reason| invalid(&reason))?;
        }
        let area_mm2 = adopted.resolved_area().map_err(|reason| invalid(&reason))?;
        let direction = joint.panels[0];
        let perpendicular_stiffness = joint.panels[1].stiffness_n_mm;
        let trial = PanelResponse {
            moment: [0.0; 2],
            tangent: [
                [direction.stiffness_n_mm, 0.],
                [0., perpendicular_stiffness],
            ],
            plastic: [0.; 2],
            roof: None,
            axial_slope: [0.0; 2],
            axial_gradient: Vec::new(),
        };
        panel_plastic_moment(joint, area_mm2, diagonal_outer_radius_mm, 0.0)
            .ok_or_else(|| invalid("柱断面・寸法が当該載荷方向の全塑性耐力式の適用範囲外です"))?;
        Ok(Self {
            columns,
            state: NonlinearPanelState {
                committed: trial.clone(),
                trial,
            },
            joint,
            axes,
            diagonal_outer_radius_mm,
            area_mm2,
        })
    }

    pub(super) fn update(
        &mut self,
        node: NodeId,
        gamma: [f64; 2],
        axial_n: f64,
        axial_gradient: Vec<(usize, f64)>,
    ) -> Result<(), ElementUpdateError> {
        let invalid = |reason: &str| {
            ElementUpdateError::Other(format!("接合部 ID {} の非線形仕口パネル: {reason}", node.0))
        };
        let perpendicular = [self.axes[1][0] * gamma[0], self.axes[1][1] * gamma[1]];
        let perpendicular_strain = perpendicular[0] + perpendicular[1];
        let roof = self.columns.len() == 1;
        if !perpendicular_strain.is_finite()
            || !roof
                && perpendicular_strain.abs()
                    > 32.0 * f64::EPSILON * (perpendicular[0].abs() + perpendicular[1].abs())
        {
            return Err(invalid(
                "固定した載荷構面と直交するせん断変形は単一方向の適用範囲外です",
            ));
        }
        let strain = self.axes[0][0] * gamma[0] + self.axes[0][1] * gamma[1];
        let k = self.joint.panels.map(|p| p.stiffness_n_mm);
        let axial_capacity_n = self.joint.panels[0].fy * self.area_mm2;
        let ratio = axial_n.abs() / axial_capacity_n;
        if !axial_capacity_n.is_finite() || (axial_n != 0.0 && ratio == 0.0) {
            return Err(invalid("柱の実軸力比を有限値として算定できません"));
        }
        let (moment, Some(slope)) = panel_plastic_moment(
            self.joint,
            self.area_mm2,
            self.diagonal_outer_radius_mm,
            ratio,
        )
        .ok_or_else(|| invalid("柱の実軸力による全塑性耐力の適用範囲外です"))?
        else {
            return Err(invalid("軸耐力到達により有効な全塑性耐力がありません"));
        };
        let mut plastic = self.state.committed.plastic;
        let strains = [strain, perpendicular_strain];
        let mut m: [f64; 2] = std::array::from_fn(|i| k[i] * (strains[i] - plastic[i]));
        let norm = if roof { m[0].hypot(m[1]) } else { m[0].abs() };
        if !norm.is_finite() {
            return Err(invalid("試行パネルモーメントが非有限です"));
        }
        let mut tangent = [[k[0], 0.], [0., k[1]]];
        let mut axial_slope = [0.; 2];
        if norm > moment {
            let u = m.map(|x| x / norm);
            let count = if roof { 2 } else { 1 };
            for i in 0..count {
                m[i] = moment * u[i];
                plastic[i] = strains[i] - m[i] / k[i];
                axial_slope[i] = u[i] * slope * axial_n.signum() / axial_capacity_n;
                // 円の接線方向には復元力の向きが変わるため剛性が残る。
                for j in 0..count {
                    tangent[i][j] =
                        k[i] * (moment / norm) * ((if i == j { 1. } else { 0. }) - u[i] * u[j]);
                }
            }
        }
        if m.iter()
            .chain(&plastic)
            .chain(&axial_slope)
            .chain(tangent.iter().flatten())
            .any(|v| !v.is_finite())
        {
            return Err(invalid("パネルモーメントまたは連成接線が非有限です"));
        }
        let roof = if roof {
            let p = self.joint.panels[0];
            let yield_n_mm = p
                .geometry
                .steel_yield_moment_n_mm(self.joint.db, p.fy, ratio);
            if !yield_n_mm.is_finite() || yield_n_mm <= 0.0 {
                return Err(invalid("初降伏耐力を算定できません"));
            }
            Some(RoofPanelResponse {
                node,
                axial_n,
                moment_n_mm: m,
                yield_n_mm,
                plastic_n_mm: moment,
                plastic_loading: norm > moment,
            })
        } else {
            None
        };
        self.state.trial = PanelResponse {
            moment: m,
            tangent,
            axial_slope,
            axial_gradient,
            plastic,
            roof,
        };
        Ok(())
    }
}

fn panel_plastic_moment(
    joint: PanelAnalysisJoint,
    area_mm2: f64,
    diagonal_outer_radius_mm: Option<f64>,
    axial_ratio: f64,
) -> Option<(f64, Option<f64>)> {
    let direction = joint.panels[0];
    if let Some(radius) = diagonal_outer_radius_mm {
        direction
            .geometry
            .steel_diagonal_plastic_moment(
                joint.db,
                direction.fy,
                axial_ratio,
                direction.product_thickness_mm,
                radius,
            )
            .map(|(moment, slope)| (moment, Some(slope)))
    } else {
        direction.geometry.steel_plastic_moment(
            joint.db,
            direction.fy,
            area_mm2,
            axial_ratio,
            direction.product_thickness_mm,
        )
    }
}
